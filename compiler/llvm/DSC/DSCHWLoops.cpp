//===-- DSCHWLoops.cpp - Hardware DO loops for DSC -------------------------===//
//
// Part of the LLVM Project, under the Apache License v2.0 with LLVM Exceptions.
// See https://llvm.org/LICENSE.txt for license information.
// SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
//
//===----------------------------------------------------------------------===//
//
// Innermost loops without calls become hardware DO loops: the counter's add,
// compare and branch (5 words per iteration) go away. With
// -dsc-hwloop-multiblock (off: see MultiBlock) a loop of several blocks
// qualifies when its latch is its only exit.
//
// DSCHWLoops (machine SSA, after DSCAGUOpt) recognises a counter
//   iv = PHI [init, preheader], [next, loop];  next = iv + step
//   CMP next (or iv), K / bound;  loop back while not equal
// with a trip count it can compute in the preheader: constant, or a
// sign-extended 16-bit bound n with init 0 and step 2^k (bound n << k). It
// puts DOSETUP count at the end of the preheader and ends the loop with
// DOEND; the counter goes if nothing else uses it.
//
// DSCHWLoopsFinal (before emission, after block placement) emits
// DO count,END right before the loop block: at the end of the preheader if
// that falls through into the loop, else in a new block in front of it. The
// instruction after the body becomes the end label (the exit block, or a
// new block that branches to it). DO loads LC itself, so no interrupt can
// come between loading the count and starting the loop.
//
// A loop of several blocks gets a DOTOP marker in its header (so that no
// tail duplication makes a second entry); DSCHWLoopsFinal then lays its
// blocks out header first, latch last, and keeps at least two instructions
// in the latch, the end of the body (no branch at LA or LA - 1, manual
// BRA/BRAD restrictions; inner branches go to the latch or forward).
//
// Only innermost loops without calls: DO loops nest two deep in hardware,
// so a function never has more than one active, and an interrupt handler
// built this way adds at most one more. Counts are limited to 1..32767.
//
//===----------------------------------------------------------------------===//

#include "DSC.h"
#include "DSCInstrInfo.h"
#include "DSCSubtarget.h"
#include "llvm/CodeGen/LivePhysRegs.h"
#include "llvm/CodeGen/MachineFunctionPass.h"
#include "llvm/CodeGen/MachineInstrBuilder.h"
#include "llvm/CodeGen/MachineLoopInfo.h"
#include "llvm/CodeGen/MachineRegisterInfo.h"
#include "llvm/InitializePasses.h"
#include "llvm/Support/CommandLine.h"

using namespace llvm;

#define DEBUG_TYPE "dsc-hw-loops"

// Off by default: on the MC56F83789, DO loops with taken branches inside
// lost iterations or hung, depending on where the branch landed and on
// addresses (docs/hardware-findings.md 14), though they run right on the
// simulator.
static cl::opt<bool> MultiBlock(
    "dsc-hwloop-multiblock", cl::Hidden, cl::init(false),
    cl::desc("DO loops of several blocks (branches inside the body)"));

namespace {
class DSCHWLoops : public MachineFunctionPass {
public:
  static char ID;
  DSCHWLoops() : MachineFunctionPass(ID) {}

  StringRef getPassName() const override { return "DSC hardware loops"; }

  void getAnalysisUsage(AnalysisUsage &AU) const override {
    AU.addRequired<MachineLoopInfoWrapperPass>();
    AU.addPreserved<MachineLoopInfoWrapperPass>();
    MachineFunctionPass::getAnalysisUsage(AU);
  }

  bool runOnMachineFunction(MachineFunction &MF) override;

private:
  MachineRegisterInfo *MRI = nullptr;
  const TargetInstrInfo *TII = nullptr;

  bool tryLoop(MachineLoop *L);
  void hintRepMac(MachineBasicBlock *MBB);
  bool constantOf(Register R, int64_t &Imm) const;
  bool stepOf(MachineInstr *Inc, Register &Src, int64_t &Step) const;
};

class DSCHWLoopsFinal : public MachineFunctionPass {
public:
  static char ID;
  DSCHWLoopsFinal() : MachineFunctionPass(ID) {}

  StringRef getPassName() const override {
    return "DSC hardware loops: emit DO";
  }

  bool runOnMachineFunction(MachineFunction &MF) override;
};
} // namespace

char DSCHWLoops::ID = 0;
char DSCHWLoopsFinal::ID = 0;

INITIALIZE_PASS_BEGIN(DSCHWLoops, DEBUG_TYPE, "DSC hardware loops", false,
                      false)
INITIALIZE_PASS_DEPENDENCY(MachineLoopInfoWrapperPass)
INITIALIZE_PASS_END(DSCHWLoops, DEBUG_TYPE, "DSC hardware loops", false, false)
INITIALIZE_PASS(DSCHWLoopsFinal, "dsc-hw-loops-final",
                "DSC hardware loops: emit DO", false, false)

FunctionPass *llvm::createDSCHWLoopsPass() { return new DSCHWLoops(); }
FunctionPass *llvm::createDSCHWLoopsFinalPass() { return new DSCHWLoopsFinal(); }

bool DSCHWLoops::constantOf(Register R, int64_t &Imm) const {
  if (!R.isVirtual())
    return false;
  MachineInstr *Def = MRI->getVRegDef(R);
  if (!Def || Def->getOpcode() != DSC::MOV32ri || !Def->getOperand(1).isImm())
    return false;
  Imm = Def->getOperand(1).getImm();
  return true;
}

// Inc = Src + Step?
bool DSCHWLoops::stepOf(MachineInstr *Inc, Register &Src, int64_t &Step) const {
  switch (Inc->getOpcode()) {
  case DSC::INC32:
    Src = Inc->getOperand(1).getReg();
    Step = 1;
    return true;
  case DSC::DEC32:
    Src = Inc->getOperand(1).getReg();
    Step = -1;
    return true;
  case DSC::ADD32ri:
    Src = Inc->getOperand(1).getReg();
    Step = Inc->getOperand(2).getImm();
    return true;
  case DSC::ADD32rr: {
    Register A = Inc->getOperand(1).getReg(), B = Inc->getOperand(2).getReg();
    if (constantOf(B, Step)) {
      Src = A;
      return true;
    }
    if (constantOf(A, Step)) {
      Src = B;
      return true;
    }
    return false;
  }
  default:
    return false;
  }
}

// A body that DSCHWLoopsFinal can turn into REP + dual-read MAC (two
// post-increment loads and an IMAC.L) needs its pointers in R0/R1/R4 and
// R3 and the sum in A or B: ask the register allocator for those.
void DSCHWLoops::hintRepMac(MachineBasicBlock *MBB) {
  SmallVector<MachineInstr *, 4> Body;
  for (MachineInstr &MI : *MBB)
    if (!MI.isMetaInstruction() && !MI.isTerminator() && !MI.isPHI())
      Body.push_back(&MI);
  auto Hint = [&](const MachineOperand &MO, MCRegister R) {
    if (MO.isReg() && MO.getReg().isVirtual())
      MRI->setSimpleHint(MO.getReg(), R);
  };
  // Strided form (tryRepMac): the stepped pointer in R0 (X:(R0)+N), the
  // post-incremented one in R3.
  if (Body.size() == 4) {
    MachineInstr *P = nullptr, *S = nullptr, *M = nullptr, *A = nullptr;
    for (MachineInstr *MI : Body)
      switch (MI->getOpcode()) {
      case DSC::LD16pi: P = MI; break;
      case DSC::LD16ri: S = MI; break;
      case DSC::IMACL: M = MI; break;
      case DSC::ADDAri: A = MI; break;
      default: return;
      }
    if (!P || !S || !M || !A)
      return;
    Hint(S->getOperand(1), DSC::R0);
    Hint(A->getOperand(0), DSC::R0);
    Hint(A->getOperand(1), DSC::R0);
    Hint(P->getOperand(1), DSC::R3);
    Hint(P->getOperand(2), DSC::R3);
    Hint(M->getOperand(0), DSC::A10);
    Hint(M->getOperand(1), DSC::A10);
    return;
  }
  if (Body.size() != 3 || Body[0]->getOpcode() != DSC::LD16pi ||
      Body[1]->getOpcode() != DSC::LD16pi || Body[2]->getOpcode() != DSC::IMACL)
    return;
  Hint(Body[0]->getOperand(1), DSC::R0);
  Hint(Body[0]->getOperand(2), DSC::R0);
  Hint(Body[1]->getOperand(1), DSC::R3);
  Hint(Body[1]->getOperand(2), DSC::R3);
  Hint(Body[2]->getOperand(0), DSC::A10);
  Hint(Body[2]->getOperand(1), DSC::A10);
}

bool DSCHWLoops::tryLoop(MachineLoop *L) {
  // H: the header (the counter's PHI); MBB: the latch (its test).
  MachineBasicBlock *H = L->getHeader();
  MachineBasicBlock *MBB = L->getLoopLatch();
  MachineBasicBlock *P = L->getLoopPreheader();
  if (!MBB || !P || P == H)
    return false;
  bool Multi = L->getNumBlocks() != 1;
  if (Multi && (!MultiBlock || L->getNumBlocks() > 8 || L->getExitingBlock() != MBB))
    return false;
  for (MachineBasicBlock *B : L->blocks())
    for (MachineInstr &MI : *B)
      if (MI.isCall() || MI.isInlineAsm() || MI.getOpcode() == DSC::DOSETUP ||
          MI.getOpcode() == DSC::DOr || MI.getOpcode() == DSC::DOEND ||
          MI.getOpcode() == DSC::DOTOP)
        return false;

  // Loop back while the compare says "not equal".
  MachineBasicBlock *TBB = nullptr, *FBB = nullptr;
  SmallVector<MachineOperand, 1> Cond;
  if (TII->analyzeBranch(*MBB, TBB, FBB, Cond, false) || Cond.empty())
    return false;
  MachineBasicBlock *False = FBB;
  if (!False) {
    auto Next = std::next(MBB->getIterator());
    if (Next == MBB->getParent()->end())
      return false;
    False = &*Next;
  }
  MachineBasicBlock *Exit;
  int64_t CC = Cond[0].getImm();
  if (TBB == H && False != H) {
    Exit = False;
  } else if (False == H && TBB != H) {
    Exit = TBB;
    TII->reverseBranchCondition(Cond);
    CC = Cond[0].getImm();
  } else {
    return false;
  }
  if ((CC != DSCCC::COND_NE && CC != DSCCC::COND_CC && CC != DSCCC::COND_HI) ||
      Exit->isLiveIn(DSC::SR))
    return false;

  MachineInstr *Cmp = nullptr;
  for (auto I = MBB->getFirstTerminator(); I != MBB->begin();) {
    --I;
    if (I->definesRegister(DSC::SR, nullptr)) {
      Cmp = &*I;
      break;
    }
  }
  if (!Cmp)
    return false;
  int64_t K = 0;
  Register Bound;
  switch (Cmp->getOpcode()) {
  case DSC::CMP32ri:
    if (!Cmp->getOperand(1).isImm())
      return false;
    K = Cmp->getOperand(1).getImm();
    break;
  case DSC::TST32:
    break;
  case DSC::CMP32rr:
    Bound = Cmp->getOperand(1).getReg();
    if (!Bound.isVirtual() || L->contains(MRI->getVRegDef(Bound)->getParent()))
      return false;
    break;
  default:
    return false;
  }

  // The counter: compared before or after its increment.
  Register V = Cmp->getOperand(0).getReg();
  if (!V.isVirtual())
    return false;
  MachineInstr *VDef = MRI->getVRegDef(V);
  MachineInstr *Phi, *Inc;
  bool OnNext;
  Register Src;
  int64_t Step;
  // The increment runs every iteration: in the header or the latch.
  auto EveryIter = [&](MachineInstr *MI) {
    return MI->getParent() == MBB || MI->getParent() == H;
  };
  if (VDef->isPHI() && VDef->getParent() == H) {
    Phi = VDef;
    OnNext = false;
    Register NextR;
    for (unsigned I = 1; I < Phi->getNumOperands(); I += 2)
      if (Phi->getOperand(I + 1).getMBB() == MBB)
        NextR = Phi->getOperand(I).getReg();
    if (!NextR.isVirtual())
      return false;
    Inc = MRI->getVRegDef(NextR);
    if (!Inc || !EveryIter(Inc) || !stepOf(Inc, Src, Step) || Src != V)
      return false;
  } else {
    Inc = VDef;
    OnNext = true;
    if (!EveryIter(Inc) || !stepOf(Inc, Src, Step) || !Src.isVirtual())
      return false;
    Phi = MRI->getVRegDef(Src);
    if (!Phi || !Phi->isPHI() || Phi->getParent() != H)
      return false;
  }
  if (Step == 0)
    return false;
  Register InitR, LoopR;
  for (unsigned I = 1; I < Phi->getNumOperands(); I += 2) {
    if (Phi->getOperand(I + 1).getMBB() == P)
      InitR = Phi->getOperand(I).getReg();
    else if (Phi->getOperand(I + 1).getMBB() == MBB)
      LoopR = Phi->getOperand(I).getReg();
  }
  if (LoopR != Inc->getOperand(0).getReg())
    return false;
  int64_t Init = 0;
  auto ThroughCopies = [&](Register R) -> MachineInstr * {
    MachineInstr *D = R.isVirtual() ? MRI->getVRegDef(R) : nullptr;
    while (D && D->isCopy() && D->getOperand(1).getReg().isVirtual())
      D = MRI->getVRegDef(D->getOperand(1).getReg());
    return D;
  };
  // Unsigned "counter >= KK after each decrement" (HI K is >= K + 1): the
  // loop of a `for (j = m - 1; j > 0; j--)` that loop strength reduction
  // gives. From a start x it runs x - KK + 1 times when x >= KK, once
  // otherwise (a rotated loop's body runs before the first test).
  int64_t KK = CC == DSCCC::COND_HI ? K + 1 : K;
  if (CC != DSCCC::COND_NE && (Bound || Step != -1 || !OnNext || KK < 1 || KK > 1024))
    return false;
  // A down-counter from n (a 16-bit value, sign- or zero-extended), tested
  // for zero after each decrement: the count is n itself (the loop is only
  // entered with n >= 1, as rotated loops are guarded). Tested unsigned
  // >= KK from x = n + c, c <= KK - 1: the count is max(x - KK + 1, 1) <= n,
  // computed in the preheader.
  Register DownCount;
  bool Clamped = false, LowStart = false;
  if (!constantOf(InitR, Init)) {
    MachineInstr *IDef = ThroughCopies(InitR);
    if (CC == DSCCC::COND_NE) {
      if (Bound || K != 0 || Step != -1 || !OnNext || !IDef)
        return false;
      // From n - c (c = 1 .. 1024, `for (i = c; i < n; i++)`): the count
      // is n - c, at most n, the low word of the start.
      if (IDef->getOpcode() == DSC::DEC32 ||
          (IDef->getOpcode() == DSC::ADD32ri && IDef->getOperand(2).isImm() &&
           IDef->getOperand(2).getImm() < 0 && IDef->getOperand(2).getImm() >= -1024)) {
        MachineInstr *E = ThroughCopies(IDef->getOperand(1).getReg());
        if (!E || (E->getOpcode() != DSC::SEXT16 && E->getOpcode() != DSC::ZEXT16))
          return false;
        LowStart = true;
      } else if (IDef->getOpcode() == DSC::SEXT16 || IDef->getOpcode() == DSC::ZEXT16) {
        DownCount = IDef->getOperand(1).getReg();
        if (!DownCount.isVirtual())
          return false;
      } else {
        return false;
      }
    } else {
      int64_t C = 0;
      MachineInstr *E = IDef;
      if (E && (E->getOpcode() == DSC::INC32 || E->getOpcode() == DSC::DEC32 ||
                (E->getOpcode() == DSC::ADD32ri && E->getOperand(2).isImm()))) {
        C = E->getOpcode() == DSC::INC32 ? 1
            : E->getOpcode() == DSC::DEC32 ? -1
                                            : E->getOperand(2).getImm();
        E = ThroughCopies(E->getOperand(1).getReg());
      }
      if (!E || (E->getOpcode() != DSC::SEXT16 && E->getOpcode() != DSC::ZEXT16) ||
          C > KK - 1)
        return false;
      // the clamp's compare must not meet a conditional branch out of P
      for (MachineInstr &T : P->terminators())
        if (T.readsRegister(DSC::SR, nullptr))
          return false;
      Clamped = true;
    }
  } else if (CC != DSCCC::COND_NE) {
    // a constant start: the count Init - KK + 1, as a test for KK - 1
    K = KK - 1;
  }

  DebugLoc DL = Cmp->getDebugLoc();
  Register Count;
  if (DownCount) {
    Count = DownCount;
    MRI->constrainRegClass(Count, &DSC::DR16RegClass);
  } else if (LowStart) {
    Count = MRI->createVirtualRegister(&DSC::DR16RegClass);
    BuildMI(*P, P->getFirstTerminator(), DL, TII->get(DSC::TRUNC32), Count).addReg(InitR);
  } else if (Clamped) {
    auto At = P->getFirstTerminator();
    Register X = InitR;
    if (KK != 1) {
      X = MRI->createVirtualRegister(&DSC::ACCRegClass);
      BuildMI(*P, At, DL, TII->get(DSC::ADD32ri), X).addReg(InitR).addImm(1 - KK);
    }
    Register One = MRI->createVirtualRegister(&DSC::ACCRegClass);
    BuildMI(*P, At, DL, TII->get(DSC::MOV32ri), One).addImm(1);
    BuildMI(*P, At, DL, TII->get(DSC::CMP32ri)).addReg(X).addImm(1);
    Register Cl = MRI->createVirtualRegister(&DSC::ACCABRegClass);
    BuildMI(*P, At, DL, TII->get(DSC::SEL32P), Cl)
        .addReg(One)
        .addReg(X)
        .addImm(DSCCC::COND_LT);
    Count = MRI->createVirtualRegister(&DSC::DR16RegClass);
    BuildMI(*P, At, DL, TII->get(DSC::TRUNC32), Count).addReg(Cl);
  } else if (!Bound) {
    if ((K - Init) % Step)
      return false;
    int64_t N = (K - Init) / Step + (OnNext ? 0 : 1);
    if (N < 1 || N > 32767)
      return false;
    Count = MRI->createVirtualRegister(&DSC::DR16RegClass);
    BuildMI(*P, P->getFirstTerminator(), DL, TII->get(DSC::MOV16ri), Count).addImm(N);
  } else {
    // Bound = sext(n) << k with step 2^k from 0: the count is n.
    if (Init != 0 || !OnNext || Step < 0 || (Step & (Step - 1)))
      return false;
    unsigned Shift = Log2_64(Step);
    MachineInstr *BDef = MRI->getVRegDef(Bound);
    if (Shift) {
      if (BDef->getOpcode() != DSC::SHL32ri || BDef->getOperand(2).getImm() != Shift)
        return false;
      BDef = MRI->getVRegDef(BDef->getOperand(1).getReg());
      if (!BDef)
        return false;
    }
    if (BDef->getOpcode() != DSC::SEXT16)
      return false;
    Count = BDef->getOperand(1).getReg();
    if (!Count.isVirtual())
      return false;
    MRI->constrainRegClass(Count, &DSC::DR16RegClass);
  }

  BuildMI(*P, P->getFirstTerminator(), DL, TII->get(DSC::DOSETUP)).addReg(Count);
  if (Multi)
    BuildMI(*H, H->getFirstNonPHI(), DL, TII->get(DSC::DOTOP));
  else
    hintRepMac(MBB);
  Cmp->eraseFromParent();
  TII->removeBranch(*MBB);
  BuildMI(MBB, DL, TII->get(DSC::DOEND)).addMBB(H);
  BuildMI(MBB, DL, TII->get(DSC::BRA)).addMBB(Exit);

  // The counter, if nothing else uses it.
  Register IVR = Phi->getOperand(0).getReg(), NextR = Inc->getOperand(0).getReg();
  auto OnlyUse = [&](Register R, MachineInstr *U) {
    for (MachineInstr &MI : MRI->use_nodbg_instructions(R))
      if (&MI != U)
        return false;
    return true;
  };
  if (OnlyUse(IVR, Inc) && OnlyUse(NextR, Phi)) {
    Phi->eraseFromParent();
    Inc->eraseFromParent();
  }
  return true;
}

bool DSCHWLoops::runOnMachineFunction(MachineFunction &MF) {
  if (skipFunction(MF.getFunction()))
    return false;
  MRI = &MF.getRegInfo();
  TII = MF.getSubtarget().getInstrInfo();
  auto &MLI = getAnalysis<MachineLoopInfoWrapperPass>().getLI();
  // Branch-free selects (SEL32P / SEL16P): hint Tcc's registers so that the
  // post-RA expansion is one instruction (DSCInstrInfo::expandSelect).
  for (MachineBasicBlock &MBB : MF)
    for (MachineInstr &MI : MBB) {
      if (MI.getOpcode() != DSC::SEL32P && MI.getOpcode() != DSC::SEL16P)
        continue;
      bool Wide = MI.getOpcode() == DSC::SEL32P;
      for (unsigned K : {0u, 2u})
        if (MI.getOperand(K).getReg().isVirtual())
          MRI->setSimpleHint(MI.getOperand(K).getReg(), Wide ? DSC::A10 : DSC::A1);
      if (MI.getOperand(1).getReg().isVirtual())
        MRI->setSimpleHint(MI.getOperand(1).getReg(), Wide ? DSC::B10 : DSC::X0);
    }
  SmallVector<MachineLoop *, 8> Work(MLI.begin(), MLI.end());
  bool Changed = false;
  while (!Work.empty()) {
    MachineLoop *L = Work.pop_back_val();
    if (!L->isInnermost()) {
      Work.append(L->begin(), L->end());
      continue;
    }
    Changed |= tryLoop(L);
  }
  return Changed;
}

// A body of two word loads and an IMAC.L of the two values: replace the
// loop with REP and a dual-read fractional MAC. Either both loads post-
// increment by one, or one does and the other is a load at offset 0 from a
// pointer that an ADDA #K then steps (a strided operand, e.g. a matrix
// column): that one becomes the first read, X:(Rn)+N with N = K.
static bool tryRepMac(MachineBasicBlock &MBB, MachineBasicBlock *Exit,
                      Register Count, const TargetInstrInfo *TII,
                      const TargetRegisterInfo *TRI) {
  SmallVector<MachineInstr *, 4> Body;
  for (MachineInstr &MI : MBB)
    if (!MI.isMetaInstruction())
      Body.push_back(&MI);
  MachineInstr *L1 = nullptr, *L2 = nullptr, *M = nullptr, *Step = nullptr;
  int64_t K = 0;
  if (Body.size() == 3 && Body[0]->getOpcode() == DSC::LD16pi &&
      Body[1]->getOpcode() == DSC::LD16pi && Body[2]->getOpcode() == DSC::IMACL) {
    L1 = Body[0];
    L2 = Body[1];
    M = Body[2];
  } else if (Body.size() == 4) {
    MachineInstr *S = nullptr;
    for (MachineInstr *MI : Body) {
      switch (MI->getOpcode()) {
      case DSC::LD16pi: L2 = L2 ? nullptr : MI; break;
      case DSC::LD16ri: S = MI; break;
      case DSC::IMACL: M = MI; break;
      case DSC::ADDAri: Step = MI; break;
      default: return false;
      }
    }
    if (!L2 || !S || !M || !Step || !S->getOperand(2).isImm() ||
        S->getOperand(2).getImm() != 0 || !Step->getOperand(2).isImm())
      return false;
    Register Rc = S->getOperand(1).getReg();
    K = Step->getOperand(2).getImm();
    if (Step->getOperand(0).getReg() != Rc || Step->getOperand(1).getReg() != Rc ||
        K == 0 || !isInt<16>(K))
      return false;
    // The load must use the pointer before the step.
    bool SeenS = false;
    for (MachineInstr *MI : Body) {
      SeenS |= MI == S;
      if (MI == Step && !SeenS)
        return false;
    }
    L1 = S;
  } else {
    return false;
  }
  bool Strided = Step != nullptr;
  Register Acc = M->getOperand(0).getReg();
  if (Acc != DSC::A10 && Acc != DSC::B10)
    return false;
  Register D1 = L1->getOperand(0).getReg(),
           R1 = L1->getOperand(Strided ? 1 : 2).getReg();
  Register D2 = L2->getOperand(0).getReg(), R2 = L2->getOperand(2).getReg();
  Register Ma = M->getOperand(2).getReg(), Mb = M->getOperand(3).getReg();
  if (D1 == D2 || R1 == R2 || !((Ma == D1 && Mb == D2) || (Ma == D2 && Mb == D1)))
    return false;
  if (TRI->regsOverlap(Count, Acc))
    return false;

  LivePhysRegs LiveOut(*TRI);
  LiveOut.addLiveIns(*Exit);
  auto Free = [&](Register R) {
    return !LiveOut.contains(R) && R != R1 && R != R2 && !TRI->regsOverlap(R, Count);
  };
  if (LiveOut.contains(D1) || LiveOut.contains(D2))
    return false; // the last loaded values are used after the loop
  auto IsFirst = [](Register R) { return R == DSC::R0 || R == DSC::R1 || R == DSC::R4; };

  // First read through R0/R1/R4, second through R3; rename if needed. A
  // strided stream must be the first; it steps by N, which must be free or
  // be that stream's own pointer (moved to the first-read register).
  Register RF = R1, RS = R2;
  if (!Strided && !(IsFirst(RF) && RS == DSC::R3) && IsFirst(R2) && R1 == DSC::R3)
    std::swap(RF, RS);
  if (Strided && RF != DSC::N &&
      (LiveOut.contains(DSC::N) || RS == DSC::N || TRI->regsOverlap(DSC::N, Count)))
    return false;
  Register NewF = RF, NewS = RS;
  // R3 may be borrowed too (parked like R0/R1 below) when it holds a value
  // needed after the loop.
  Register BorrowS;
  if (NewS != DSC::R3) {
    if (RF == DSC::R3)
      return false;
    if (!Free(DSC::R3))
      BorrowS = DSC::R3;
    NewS = DSC::R3;
  }
  // Borrowed: R0 or R1 holds a value needed after the loop; park it in a
  // free accumulator meanwhile.
  Register Borrowed, Park;
  if (!IsFirst(NewF)) {
    if (Free(DSC::R0) && NewS != DSC::R0) {
      NewF = DSC::R0;
    } else if (Free(DSC::R1) && NewS != DSC::R1) {
      NewF = DSC::R1;
    } else {
      for (Register R : {DSC::R0, DSC::R1})
        if (R != NewS && R != R1 && R != R2 && !TRI->regsOverlap(R, Count)) {
          Borrowed = R;
          break;
        }
      if (!Borrowed)
        return false;
      NewF = Borrowed; // parked in Park, or on the stack if no accumulator is free
    }
  }
  // Parking places: free accumulators, else the stack.
  auto FindPark = [&](Register Other) {
    for (Register T : {DSC::C10, DSC::D10, DSC::B10, DSC::A10})
      if (!LiveOut.contains(T) && !TRI->regsOverlap(T, Acc) &&
          !TRI->regsOverlap(T, Count) && !TRI->regsOverlap(T, D1) &&
          !TRI->regsOverlap(T, D2) && T != Other)
        return T;
    return Register();
  };
  if (Borrowed)
    Park = FindPark(Register());
  Register ParkS = BorrowS ? FindPark(Park) : Register();
  // Data registers: Yf (Y0 or Y1) for the first stream, X0 for the second.
  auto FreeData = [&](Register R) {
    return !LiveOut.contains(R) && !TRI->regsOverlap(R, Count);
  };
  if (!FreeData(DSC::X0))
    return false;
  // With R4 as the first pointer, the dual read only encodes Y0 (table A-15).
  Register YF;
  if (FreeData(DSC::Y0))
    YF = DSC::Y0;
  else if (FreeData(DSC::Y1) && NewF != DSC::R4)
    YF = DSC::Y1;
  else
    return false;

  DebugLoc DL = M->getDebugLoc();
  for (MachineInstr *MI : Body)
    MI->eraseFromParent();
  MachineBasicBlock::iterator I = MBB.end();
  auto B = [&](unsigned Opc) { return BuildMI(MBB, I, DL, TII->get(Opc)); };
  B(DSC::DECW).addDef(Count).addReg(Count);
  // Borrowed registers without a free accumulator go to the stack: X:(SP)
  // and X:(SP-2) after ADDA #2*n,SP (SP is odd, a long through X:(SP-k) is
  // addressed by its upper word); interrupts push above SP.
  SmallVector<Register, 2> Stacked;
  if (Borrowed && !Park)
    Stacked.push_back(Borrowed);
  if (BorrowS && !ParkS)
    Stacked.push_back(BorrowS);
  if (Borrowed && Park)
    B(DSC::MOVAL).addDef(Park).addReg(Borrowed);
  if (BorrowS && ParkS)
    B(DSC::MOVAL).addDef(ParkS).addReg(BorrowS);
  if (!Stacked.empty()) {
    B(DSC::ADDSPi).addImm(2 * Stacked.size());
    for (unsigned I2 = 0; I2 < Stacked.size(); ++I2)
      B(DSC::STAfi).addReg(Stacked[I2]).addReg(DSC::SP).addImm(2 * I2);
  }
  if (NewF != RF)
    B(DSC::TFRA).addDef(NewF).addReg(RF);
  if (NewS != RS)
    B(DSC::TFRA).addDef(NewS).addReg(RS);
  if (Strided)
    B(DSC::MOVAri).addDef(DSC::N).addImm(K);
  B(DSC::ASL36).addDef(Acc).addReg(Acc);
  B(Strided ? DSC::LD16piN : DSC::LD16pi).addDef(YF).addDef(NewF).addReg(NewF);
  B(DSC::LD16pi).addDef(DSC::X0).addDef(NewS).addReg(NewS);
  B(DSC::REPr).addReg(Count);
  B(Strided ? DSC::MACDRN : DSC::MACDR)
      .addDef(Acc).addDef(YF).addDef(DSC::X0).addDef(NewF).addDef(NewS)
      .addReg(Acc).addReg(YF).addReg(DSC::X0).addReg(NewF).addReg(NewS);
  B(DSC::MACF).addDef(Acc).addReg(Acc).addReg(YF).addReg(DSC::X0);
  B(DSC::ASR36).addDef(Acc).addReg(Acc);
  if (LiveOut.contains(Count)) // the count is used again (an outer loop)
    B(DSC::INCW).addDef(Count).addReg(Count);
  if (NewF != RF && LiveOut.contains(RF))
    B(DSC::TFRA).addDef(RF).addReg(NewF);
  if (NewS != RS && LiveOut.contains(RS))
    B(DSC::TFRA).addDef(RS).addReg(NewS);
  if (Borrowed && Park)
    B(DSC::MOVLA).addDef(Borrowed).addReg(Park);
  if (BorrowS && ParkS)
    B(DSC::MOVLA).addDef(BorrowS).addReg(ParkS);
  if (!Stacked.empty()) {
    for (unsigned I2 = 0; I2 < Stacked.size(); ++I2)
      B(DSC::LDAfi).addDef(Stacked[I2]).addReg(DSC::SP).addImm(2 * I2);
    B(DSC::SUBSPi).addImm(2 * Stacked.size());
  }
  MBB.removeSuccessor(&MBB);
  if (!MBB.isLayoutSuccessor(Exit))
    B(DSC::BRA).addMBB(Exit);
  return true;
}

// A loop of several blocks (header H, latch MBB): check that it is a
// single-entry region left only from the latch, and lay it out from H, in
// the current order, to MBB, fixing up the branches of the blocks whose
// layout successor changed.
static void layOutBody(MachineFunction &MF, MachineBasicBlock *H,
                       MachineBasicBlock &MBB, MachineBasicBlock *Exit,
                       const TargetInstrInfo *TII) {
  SmallPtrSet<MachineBasicBlock *, 8> Body{H, &MBB};
  SmallVector<MachineBasicBlock *, 8> Work{&MBB};
  while (!Work.empty()) {
    MachineBasicBlock *B = Work.pop_back_val();
    if (B == H)
      continue;
    for (MachineBasicBlock *Pr : B->predecessors())
      if (Body.insert(Pr).second)
        Work.push_back(Pr);
  }
  for (MachineBasicBlock *B : Body) {
    for (MachineBasicBlock *S : B->successors())
      if (B == &MBB ? S != H && S != Exit : !Body.count(S) || S == H)
        report_fatal_error("DSC hardware loop: a branch out of the body or to its top");
    if (B != H)
      for (MachineBasicBlock *Pr : B->predecessors())
        if (!Body.count(Pr))
          report_fatal_error("DSC hardware loop: a second entry");
  }
  DenseMap<MachineBasicBlock *, MachineBasicBlock *> OldNext;
  for (MachineBasicBlock &B : MF) {
    auto N = std::next(B.getIterator());
    OldNext[&B] = N == MF.end() ? nullptr : &*N;
  }
  SmallVector<MachineBasicBlock *, 8> Order{H};
  for (MachineBasicBlock &B : MF)
    if (Body.count(&B) && &B != H && &B != &MBB)
      Order.push_back(&B);
  Order.push_back(&MBB);
  for (unsigned I = 1; I < Order.size(); ++I)
    Order[I]->moveAfter(Order[I - 1]);
  for (MachineBasicBlock &B : MF) {
    auto N = std::next(B.getIterator());
    MachineBasicBlock *New = N == MF.end() ? nullptr : &*N;
    if (&B == &MBB || New == OldNext[&B])
      continue;
    MachineBasicBlock *TBB = nullptr, *FBB = nullptr;
    SmallVector<MachineOperand, 2> Cond;
    if (TII->analyzeBranch(B, TBB, FBB, Cond))
      continue; // another loop's end: its exit branch is explicit
    B.updateTerminator(OldNext[&B]);
  }
}

bool DSCHWLoopsFinal::runOnMachineFunction(MachineFunction &MF) {
  const TargetInstrInfo *TII = MF.getSubtarget().getInstrInfo();
  bool Changed = false;
  SmallVector<MachineBasicBlock *, 4> Latches;
  for (MachineBasicBlock &MBB : MF) {
    auto T = MBB.getFirstTerminator();
    if (T != MBB.end() && T->getOpcode() == DSC::DOEND)
      Latches.push_back(&MBB);
  }
  for (MachineBasicBlock *LB : Latches) {
    MachineBasicBlock &MBB = *LB;
    auto T = MBB.getFirstTerminator();
    DebugLoc DL = T->getDebugLoc();
    MachineBasicBlock *H = T->getOperand(0).getMBB();
    bool Multi = H != &MBB;
    MachineBasicBlock *Exit = nullptr;
    for (MachineBasicBlock *S : MBB.successors())
      if (S != H)
        Exit = S;
    // The block that enters the loop, ending in DOSETUP.
    MachineBasicBlock *Pre = nullptr;
    for (MachineBasicBlock *Pr : H->predecessors())
      if (Pr != &MBB) {
        if (Pre)
          report_fatal_error("DSC hardware loop with two entries");
        Pre = Pr;
      }
    if (!Exit || !Pre)
      report_fatal_error("DSC hardware loop without entry or exit");
    // DOSETUP is the first terminator of the entry block (only branches
    // follow it), so the count register still holds the count there.
    MachineInstr *Setup = nullptr;
    for (MachineInstr &MI : Pre->terminators())
      if (MI.getOpcode() == DSC::DOSETUP)
        Setup = &MI;
    if (!Setup)
      report_fatal_error("DSC hardware loop: no DOSETUP in the entry block");
    Register Count = Setup->getOperand(0).getReg();
    Setup->eraseFromParent();
    while (MBB.getFirstTerminator() != MBB.end())
      MBB.getFirstTerminator()->eraseFromParent();
    if (!Multi && tryRepMac(MBB, Exit, Count, TII, MF.getSubtarget().getRegisterInfo())) {
      Changed = true;
      continue;
    }

    unsigned N = 0;
    for (MachineInstr &MI : MBB)
      if (!MI.isMetaInstruction())
        ++N;
    if (Multi) {
      for (MachineInstr &MI : llvm::make_early_inc_range(*H))
        if (MI.getOpcode() == DSC::DOTOP)
          MI.eraseFromParent();
      layOutBody(MF, H, MBB, Exit, TII);
    }
    // DO needs a body of at least two words; a body of several blocks ends
    // in at least two instructions of the latch (no branch at LA, LA - 1).
    while (N++ < 2)
      BuildMI(MBB, MBB.end(), DL, TII->get(DSC::NOP));
    auto PT = Pre->getFirstTerminator();

    // End label: the instruction after the body.
    MachineBasicBlock *End;
    auto Next = std::next(MBB.getIterator());
    if (Next != MF.end() && &*Next == Exit) {
      End = Exit;
    } else {
      End = MF.CreateMachineBasicBlock(MBB.getBasicBlock());
      MF.insert(Next, End);
      BuildMI(End, DL, TII->get(DSC::BRA)).addMBB(Exit);
      End->addSuccessor(Exit);
      MBB.replaceSuccessor(Exit, End);
    }
    End->setLabelMustBeEmitted();

    // DO right before the body: at the end of the entry if it falls (or
    // only branches) into the loop, else in a block of its own.
    bool FallsIn = Pre->isLayoutSuccessor(H) &&
                   (PT == Pre->end() ||
                    (PT->getOpcode() == DSC::BRA && std::next(PT) == Pre->end()));
    MachineBasicBlock *DoBB = Pre;
    if (FallsIn) {
      if (PT != Pre->end())
        PT->eraseFromParent();
    } else {
      DoBB = MF.CreateMachineBasicBlock(H->getBasicBlock());
      MF.insert(H->getIterator(), DoBB);
      for (MachineInstr &BT : Pre->terminators())
        for (MachineOperand &MO : BT.operands())
          if (MO.isMBB() && MO.getMBB() == H)
            MO.setMBB(DoBB);
      Pre->replaceSuccessor(H, DoBB);
      DoBB->addSuccessor(H);
      DoBB->addLiveIn(Count);
    }
    BuildMI(*DoBB, DoBB->end(), DL, TII->get(DSC::DOr)).addReg(Count).addMBB(End);
    Changed = true;
  }
  return Changed;
}
