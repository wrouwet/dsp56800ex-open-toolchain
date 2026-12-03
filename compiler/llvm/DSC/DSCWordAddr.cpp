//===-- DSCWordAddr.cpp - Word-address induction variables for DSC --------===//
//
// Part of the LLVM Project, under the Apache License v2.0 with LLVM Exceptions.
// See https://llvm.org/LICENSE.txt for license information.
// SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
//
//===----------------------------------------------------------------------===//
//
// IR pointers are byte addresses, but X memory is word addressed: every word
// or long access through a register first shifts the byte address right
// (LSRA), and the address arithmetic happens in the accumulators. In loops,
// this pass gives word and long accesses whose address advances by a constant
// number of bytes per iteration a word-address induction variable w instead,
// and rewrites each address as (w << 1) + offset next to its access.
// Instruction selection then uses w as the base register without LSRA
// (DSCDAGToDAGISel::SelectAddrW), and DSCAGUOpt moves w into an address
// register and folds its increment into X:(Rn)+. The step may also be a
// loop-invariant register (ADDA Rm,Rn), and accesses at one loop-invariant
// distance from a group share its w: (w + d) << 1 becomes X:(Rn+N).
//
// It also copies 16 -> 32-bit sign extensions into the blocks of the
// multiplies that use them, so that they can become IMPY.L / IMAC.L, and
// gives 64-bit multiplies of sign-extended values back the 32-bit constants
// that InstCombine widened (so that they become one IMPY64).
//
//===----------------------------------------------------------------------===//

#include "DSC.h"
#include "llvm/Analysis/AssumptionCache.h"
#include "llvm/Analysis/DemandedBits.h"
#include "llvm/Analysis/LoopInfo.h"
#include "llvm/Analysis/ScalarEvolution.h"
#include "llvm/Analysis/ScalarEvolutionExpressions.h"
#include "llvm/IR/Dominators.h"
#include "llvm/IR/IRBuilder.h"
#include "llvm/IR/InstIterator.h"
#include "llvm/IR/Instructions.h"
#include "llvm/InitializePasses.h"
#include "llvm/Pass.h"
#include "llvm/Support/CommandLine.h"
#include "llvm/Transforms/Utils/Local.h"
#include "llvm/Transforms/Utils/ScalarEvolutionExpander.h"

using namespace llvm;

#define DEBUG_TYPE "dsc-word-addr"

static cl::opt<bool> UseDist("dsc-wa-dist", cl::Hidden, cl::init(true),
                             cl::desc("X:(Rn+N) for accesses at an invariant distance"));
static cl::opt<bool> UseVarStep("dsc-wa-varstep", cl::Hidden, cl::init(true),
                                cl::desc("Word-address IVs with a register step"));

namespace {
class DSCWordAddr : public FunctionPass {
public:
  static char ID;
  DSCWordAddr() : FunctionPass(ID) {}

  StringRef getPassName() const override {
    return "DSC word-address induction variables";
  }

  void getAnalysisUsage(AnalysisUsage &AU) const override {
    AU.addRequired<LoopInfoWrapperPass>();
    AU.addRequired<ScalarEvolutionWrapperPass>();
    AU.addRequired<DominatorTreeWrapperPass>();
    AU.addRequired<AssumptionCacheTracker>();
    AU.setPreservesCFG();
  }

  bool runOnFunction(Function &F) override;

private:
  struct Access {
    Instruction *I;
    int64_t Off;      // bytes from the group's start
    const SCEV *Dist; // or a loop-invariant distance in bytes (X:(Rn+N))
  };
  struct Group {
    const SCEV *Start;
    const SCEV *StepS; // bytes per iteration
    int64_t Step;      // the same if constant, else 0 (step in a register)
    SmallVector<Access, 4> Accesses;
  };

  bool processLoop(Loop *L, ScalarEvolution &SE, const DataLayout &DL);
};
} // namespace

char DSCWordAddr::ID = 0;

INITIALIZE_PASS_BEGIN(DSCWordAddr, DEBUG_TYPE, "DSC word-address IVs", false,
                      false)
INITIALIZE_PASS_DEPENDENCY(LoopInfoWrapperPass)
INITIALIZE_PASS_DEPENDENCY(ScalarEvolutionWrapperPass)
INITIALIZE_PASS_DEPENDENCY(DominatorTreeWrapperPass)
INITIALIZE_PASS_DEPENDENCY(AssumptionCacheTracker)
INITIALIZE_PASS_END(DSCWordAddr, DEBUG_TYPE, "DSC word-address IVs", false,
                    false)

FunctionPass *llvm::createDSCWordAddrPass() { return new DSCWordAddr(); }

static Value *pointerOperand(Instruction *I) {
  if (auto *LI = dyn_cast<LoadInst>(I))
    return LI->isAtomic() ? nullptr : LI->getPointerOperand();
  if (auto *SI = dyn_cast<StoreInst>(I))
    return SI->isAtomic() ? nullptr : SI->getPointerOperand();
  return nullptr;
}

// A word (2-byte) or long (4-byte) access on an even address.
static bool isWordAccess(Instruction *I, const DataLayout &DL) {
  Type *T;
  Align A;
  if (auto *LI = dyn_cast<LoadInst>(I)) {
    T = LI->getType();
    A = LI->getAlign();
  } else {
    auto *SI = cast<StoreInst>(I);
    T = SI->getValueOperand()->getType();
    A = SI->getAlign();
  }
  if (!T->isIntegerTy() && !T->isPointerTy() && !T->isFloatTy())
    return false;
  uint64_t Size = DL.getTypeStoreSize(T);
  // Longs need an even word address (and X:(Rn+d) an even d).
  return (Size == 2 && A.value() >= 2) || (Size == 4 && A.value() >= 4);
}

bool DSCWordAddr::processLoop(Loop *L, ScalarEvolution &SE,
                              const DataLayout &DL) {
  BasicBlock *Preheader = L->getLoopPreheader();
  BasicBlock *Latch = L->getLoopLatch();
  BasicBlock *Header = L->getHeader();
  if (!Preheader || !Latch || pred_size(Header) != 2)
    return false;

  // An even, loop-invariant number of bytes (a step or a distance).
  auto EvenInvariant = [&](const SCEV *S) {
    return !isa<SCEVCouldNotCompute>(S) && SE.isLoopInvariant(S, L) &&
           SE.getMinTrailingZeros(S) >= 1;
  };
  // At most one loop-invariant distance, which lives in N: X:(Rn+N), for
  // accesses of one size (N counts words for words, longs for longs).
  const SCEV *Dist = nullptr;
  bool DistLong = false;

  SmallVector<Group, 4> Groups;
  for (BasicBlock *BB : L->blocks()) {
    for (Instruction &I : *BB) {
      Value *Ptr = pointerOperand(&I);
      if (!Ptr || Ptr->getType()->getPointerAddressSpace() != 0 ||
          !isWordAccess(&I, DL))
        continue;
      auto *AR = dyn_cast<SCEVAddRecExpr>(SE.getSCEV(Ptr));
      if (!AR || AR->getLoop() != L || !AR->isAffine())
        continue;
      const SCEV *StepS = AR->getStepRecurrence(SE);
      int64_t Step = 0;
      if (auto *StepC = dyn_cast<SCEVConstant>(StepS)) {
        Step = StepC->getAPInt().getSExtValue();
        if (Step == 0 || (Step & 1) || Step > 0x7FFE || Step < -0x7FFE)
          continue;
      } else if (!UseVarStep || !EvenInvariant(StepS)) {
        continue;
      }
      const SCEV *Start = AR->getStart();
      if (!SE.isLoopInvariant(Start, L))
        continue;
      bool IsLong = DL.getTypeStoreSize(isa<LoadInst>(&I)
                                            ? I.getType()
                                            : cast<StoreInst>(&I)->getValueOperand()->getType()) == 4;
      bool Placed = false;
      for (Group &G : Groups) {
        if (G.StepS != StepS)
          continue;
        const SCEV *Diff = SE.getMinusSCEV(Start, G.Start);
        if (isa<SCEVCouldNotCompute>(Diff))
          continue;
        if (auto *D = dyn_cast<SCEVConstant>(Diff)) {
          int64_t Off = D->getAPInt().getSExtValue();
          if ((Off & 1) || Off > 0x7FFE || Off < -0x7FFE)
            continue;
          // A long's word offset from the group's base must be even: the
          // base may be an odd word (a word access started the group).
          if (IsLong && (Off & 3))
            continue;
          G.Accesses.push_back({&I, Off, nullptr});
          Placed = true;
          break;
        }
        // A loop-invariant distance (e.g. the two halves of an FFT
        // butterfly, a[k] and a[k + len/2]): X:(Rn+N). Longs need the final
        // word address even, which their alignment gives.
        if (!UseDist || !EvenInvariant(Diff) || (Dist && (Diff != Dist || IsLong != DistLong)))
          continue;
        if (IsLong && SE.getMinTrailingZeros(Diff) < 2)
          continue;
        Dist = Diff;
        DistLong = IsLong;
        G.Accesses.push_back({&I, 0, Diff});
        Placed = true;
        break;
      }
      if (!Placed) {
        Groups.push_back({Start, StepS, Step, {}});
        Groups.back().Accesses.push_back({&I, 0, nullptr});
      }
    }
  }

  // Each group adds a live induction variable while the loop's own counter
  // usually stays: beyond the free address registers (R0..R3) that costs
  // more in spills than the addressing saves. Measured on a radix-2 FFT
  // with four streams: converting all four, or the busiest three, was
  // slower (228 cycles per butterfly) than none (181); with the butterfly's
  // second halves at a distance in N, its three groups fit.
  if (Groups.size() > 3)
    return false;

  bool Changed = false;
  SCEVExpander Expander(SE, "dsc.wa");
  Instruction *PreTerm = Preheader->getTerminator();
  Type *PtrTy = PointerType::get(Header->getContext(), 0);
  Type *I32 = Type::getInt32Ty(Header->getContext());
  // Byte count -> word (or long) count, computed in the preheader.
  auto Words = [&](const SCEV *Bytes, const Twine &Name, unsigned Shift = 1) -> Value * {
    Value *V = Expander.expandCodeFor(Bytes, I32, PreTerm);
    IRBuilder<> B(PreTerm);
    return B.CreateAShr(V, Shift, Name, /*isExact=*/true);
  };
  Value *DistW = nullptr;
  for (Group &G : Groups) {
    if (!Expander.isSafeToExpand(G.Start) ||
        (!G.Step && !Expander.isSafeToExpand(G.StepS)))
      continue;
    bool NeedDist = false;
    for (Access &A : G.Accesses)
      NeedDist |= A.Dist != nullptr;
    if (NeedDist && !DistW) {
      if (!Expander.isSafeToExpand(Dist))
        continue;
      // Longs: n longs, written as n << 1 words for SelectAddrLN.
      DistW = Words(Dist, "dsc.d", DistLong ? 2 : 1);
    }
    Value *StartP = Expander.expandCodeFor(G.Start, PtrTy, PreTerm);
    IRBuilder<> B(PreTerm);
    // Accesses are on even addresses, so the start is even.
    Value *W0 = B.CreateLShr(B.CreatePtrToInt(StartP, I32), 1, "dsc.w0",
                             /*isExact=*/true);
    Value *Inc = G.Step ? ConstantInt::getSigned(I32, G.Step / 2)
                        : Words(G.StepS, "dsc.s");

    B.SetInsertPoint(Header, Header->getFirstInsertionPt());
    PHINode *W = B.CreatePHI(I32, 2, "dsc.w");
    B.SetInsertPoint(Latch->getTerminator());
    Value *WNext = B.CreateAdd(W, Inc, "dsc.wn");
    for (BasicBlock *Pred : predecessors(Header))
      W->addIncoming(Pred == Preheader ? W0 : WNext, Pred);

    for (Access &A : G.Accesses) {
      B.SetInsertPoint(A.I);
      Value *Base = !A.Dist ? W
                    : B.CreateAdd(W, DistLong ? B.CreateShl(DistW, 1, "dsc.d2") : DistW,
                                  "dsc.wd");
      Value *Addr = B.CreateIntToPtr(B.CreateShl(Base, 1, "dsc.b"), PtrTy);
      if (A.Off)
        Addr = B.CreatePtrAdd(Addr, ConstantInt::getSigned(I32, A.Off));
      unsigned OpNo = isa<LoadInst>(A.I) ? 0 : 1;
      Value *Old = A.I->getOperand(OpNo);
      A.I->setOperand(OpNo, Addr);
      RecursivelyDeleteTriviallyDeadInstructions(Old);
    }
    Changed = true;
  }
  if (Changed) {
    // Old induction variables that only fed the rewritten addresses.
    SmallVector<PHINode *, 4> Phis;
    for (PHINode &P : Header->phis())
      Phis.push_back(&P);
    for (PHINode *P : Phis)
      RecursivelyDeleteDeadPHINode(P);
  }
  return Changed;
}

// Instruction selection forms IMPY.L / IMAC.L from mul (sext i16), (sext i16)
// within one block. When LICM has hoisted a sign extension out of a loop
// (row values of a matrix product, filter coefficients), give each block
// that multiplies with it its own copy: the 16-bit value then stays live
// instead of a 32-bit one, and the multiply can be selected as a MAC.
static bool sinkSExtsToMuls(Function &F) {
  bool Changed = false;
  for (BasicBlock &BB : F) {
    for (Instruction &I : llvm::make_early_inc_range(BB)) {
      auto *SE = dyn_cast<SExtInst>(&I);
      if (!SE || !SE->getSrcTy()->isIntegerTy(16) || !SE->getType()->isIntegerTy(32))
        continue;
      for (Use &U : llvm::make_early_inc_range(SE->uses())) {
        auto *M = dyn_cast<BinaryOperator>(U.getUser());
        if (!M || M->getOpcode() != Instruction::Mul || M->getParent() == &BB)
          continue;
        Instruction *C = SE->clone();
        C->insertBefore(M->getIterator());
        U.set(C);
        Changed = true;
      }
      if (SE->use_empty())
        SE->eraseFromParent();
    }
  }
  return Changed;
}

// mul i64 (sext i32 x), C: when only the low k bits of the product are
// used, InstCombine may replace C by any value equal to it in those bits,
// e.g. -12000 by 0x3FFFFFFFD120 when the product is shifted right by 14 and
// truncated to 32 bits. Choose the one that fits in 32 bits again, so that
// type legalization sees two sign-extended halves (SMUL_LOHI -> IMPY64)
// instead of a full 64 x 64 multiply.
static bool narrowMulConstants(Function &F, DemandedBits &DB) {
  bool Changed = false;
  for (Instruction &I : instructions(F)) {
    auto *M = dyn_cast<BinaryOperator>(&I);
    if (!M || M->getOpcode() != Instruction::Mul || !M->getType()->isIntegerTy(64))
      continue;
    auto *C = dyn_cast<ConstantInt>(M->getOperand(1));
    auto *X = dyn_cast<SExtInst>(M->getOperand(0));
    if (!C || !X || X->getSrcTy()->getIntegerBitWidth() > 32 ||
        C->getValue().isSignedIntN(32))
      continue;
    unsigned K = DB.getDemandedBits(M).getActiveBits();
    if (K == 0 || K >= 64)
      continue;
    APInt N = C->getValue().trunc(K).sext(64);
    if (!N.isSignedIntN(32))
      continue;
    M->setOperand(1, ConstantInt::get(M->getType(), N));
    M->dropPoisonGeneratingFlags();
    Changed = true;
  }
  return Changed;
}

bool DSCWordAddr::runOnFunction(Function &F) {
  if (skipFunction(F))
    return false;
  bool Sunk = sinkSExtsToMuls(F);
  {
    DemandedBits DB(F, getAnalysis<AssumptionCacheTracker>().getAssumptionCache(F),
                    getAnalysis<DominatorTreeWrapperPass>().getDomTree());
    Sunk |= narrowMulConstants(F, DB);
  }
  auto &LI = getAnalysis<LoopInfoWrapperPass>().getLoopInfo();
  auto &SE = getAnalysis<ScalarEvolutionWrapperPass>().getSE();
  const DataLayout &DL = F.getDataLayout();
  bool Changed = false;
  for (Loop *L : LI.getLoopsInPreorder()) {
    if (processLoop(L, SE, DL)) {
      Changed = true;
      SE.forgetLoop(L);
    }
  }
  return Changed || Sunk;
}
