//===-- DSCSelectBranch.cpp - Float selects as one branch on the EF -------===//
//
// Part of the LLVM Project, under the Apache License v2.0 with LLVM Exceptions.
// See https://llvm.org/LICENSE.txt for license information.
// SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
//
//===----------------------------------------------------------------------===//
//
// On the 56800EF a float select is a branch over an FSFLD (SelectF32), and
// an integer select a Tcc that wants its values in A and B (saving them
// when they hold other values), each select with its own copy of the
// compare. A run of selects on one condition that contains a float select,
// as SimplifyCFG makes of `if (x[i] > m) { m = x[i]; k = i; }`, becomes
// one branch here instead: one compare, one branch, PHIs (what
// CodeGenPrepare does for targets with expensive selects, which it only
// does when the compare has one use).
//
//===----------------------------------------------------------------------===//
#include "DSC.h"
#include "DSCSubtarget.h"
#include "DSCTargetMachine.h"
#include "llvm/ADT/SmallPtrSet.h"
#include "llvm/CodeGen/TargetPassConfig.h"
#include "llvm/IR/IRBuilder.h"
#include "llvm/IR/Instructions.h"
#include "llvm/InitializePasses.h"
#include "llvm/Pass.h"

using namespace llvm;

#define DEBUG_TYPE "dsc-select-branch"

namespace {
class DSCSelectBranch : public FunctionPass {
public:
  static char ID;
  DSCSelectBranch() : FunctionPass(ID) {}
  StringRef getPassName() const override {
    return "DSC float selects as one branch";
  }
  void getAnalysisUsage(AnalysisUsage &AU) const override {
    AU.addRequired<TargetPassConfig>();
  }
  bool runOnFunction(Function &F) override;
};
} // namespace

char DSCSelectBranch::ID = 0;

INITIALIZE_PASS_BEGIN(DSCSelectBranch, DEBUG_TYPE, "DSC float selects as one branch",
                      false, false)
INITIALIZE_PASS_DEPENDENCY(TargetPassConfig)
INITIALIZE_PASS_END(DSCSelectBranch, DEBUG_TYPE, "DSC float selects as one branch",
                    false, false)

FunctionPass *llvm::createDSCSelectBranchPass() { return new DSCSelectBranch(); }

bool DSCSelectBranch::runOnFunction(Function &F) {
  if (skipFunction(F))
    return false;
  auto &TM = getAnalysis<TargetPassConfig>().getTM<DSCTargetMachine>();
  if (!TM.getSubtargetImpl(F)->hasEFPU())
    return false;

  // Runs of consecutive selects on one i1 condition, at least two, one of
  // them float.
  SmallVector<SmallVector<SelectInst *, 4>, 4> Runs;
  for (BasicBlock &BB : F)
    for (auto It = BB.begin(); It != BB.end(); ++It) {
      auto *SI = dyn_cast<SelectInst>(&*It);
      if (!SI || !SI->getCondition()->getType()->isIntegerTy(1))
        continue;
      SmallVector<SelectInst *, 4> Run{SI};
      auto Next = std::next(It);
      for (; Next != BB.end(); ++Next) {
        auto *S = dyn_cast<SelectInst>(&*Next);
        if (!S || S->getCondition() != SI->getCondition())
          break;
        Run.push_back(S);
      }
      It = std::prev(Next);
      if (Run.size() >= 2 &&
          any_of(Run, [](SelectInst *S) { return S->getType()->isFloatTy(); }))
        Runs.push_back(Run);
    }

  LLVMContext &Ctx = F.getContext();
  for (auto &Run : Runs) {
    SelectInst *Last = Run.back();
    BasicBlock *BB = Last->getParent();
    Value *Cond = Run.front()->getCondition();
    // The values each select takes on either side, through earlier selects
    // of the run that feed it (they are PHIs below the branch afterwards).
    SmallPtrSet<SelectInst *, 4> InRun(Run.begin(), Run.end());
    auto Side = [&](SelectInst *S, bool True) -> Value * {
      Value *V = True ? S->getTrueValue() : S->getFalseValue();
      while (auto *P = dyn_cast<SelectInst>(V)) {
        if (!InRun.count(P))
          break;
        V = True ? P->getTrueValue() : P->getFalseValue();
      }
      return V;
    };
    SmallVector<std::pair<Value *, Value *>, 4> Vals;
    for (SelectInst *S : Run)
      Vals.push_back({Side(S, true), Side(S, false)});

    BasicBlock *End = BB->splitBasicBlock(std::next(Last->getIterator()),
                                          BB->getName() + ".sel.end");
    BasicBlock *True = BasicBlock::Create(Ctx, BB->getName() + ".sel.true", &F, End);
    BranchInst::Create(End, True);
    BB->getTerminator()->eraseFromParent();
    IRBuilder<> B(BB);
    // A select on a poison condition is poison; a branch on it would be
    // undefined behaviour. Freeze the compare's operands rather than its
    // result (a frozen i1 is computed into a register and tested again; a
    // compare of frozen values, without fast-math flags, can't be poison).
    Value *FC;
    if (auto *C = dyn_cast<CmpInst>(Cond)) {
      Value *L = B.CreateFreeze(C->getOperand(0)), *R = B.CreateFreeze(C->getOperand(1));
      FC = C->isFPPredicate() ? B.CreateFCmp(C->getPredicate(), L, R)
                              : B.CreateICmp(C->getPredicate(), L, R);
    } else {
      FC = B.CreateFreeze(Cond, Cond->getName() + ".fr");
    }
    B.CreateCondBr(FC, True, End);
    for (unsigned K = 0; K < Run.size(); ++K) {
      SelectInst *S = Run[K];
      PHINode *P = PHINode::Create(S->getType(), 2, S->getName(), End->begin());
      P->addIncoming(Vals[K].first, True);
      P->addIncoming(Vals[K].second, BB);
      P->setDebugLoc(S->getDebugLoc());
      S->replaceAllUsesWith(P);
    }
    for (SelectInst *S : reverse(Run))
      S->eraseFromParent();
    if (auto *C = dyn_cast<Instruction>(Cond))
      if (C->use_empty())
        C->eraseFromParent();
  }
  return !Runs.empty();
}
