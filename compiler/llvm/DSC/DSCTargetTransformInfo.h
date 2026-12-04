//===-- DSCTargetTransformInfo.h - DSC specific TTI -------------*- C++ -*-===//
//
// Part of the LLVM Project, under the Apache License v2.0 with LLVM Exceptions.
// See https://llvm.org/LICENSE.txt for license information.
// SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
//
//===----------------------------------------------------------------------===//
//
// Cost hooks for the IR optimizers. Full unrolling is capped at the -O2
// threshold for every level: with four accumulators, an unrolled multiply-
// accumulate loop (matmul8 at -O3) hoists and spills its operands, while the
// rolled loop becomes REP + MAC or DO. A multiply-accumulate loop of 16 or
// more iterations is not fully unrolled at all: rolled, it becomes one REP
// over a dual-read MAC (about one cycle per product); neither are the loops
// around it. (At 8 iterations, matmul8 measured 5.56 cycles per MAC
// unrolled and 6.53 as REP, whose setup includes parking R0/R3.)
//
//===----------------------------------------------------------------------===//

#ifndef LLVM_LIB_TARGET_DSC_DSCTARGETTRANSFORMINFO_H
#define LLVM_LIB_TARGET_DSC_DSCTARGETTRANSFORMINFO_H

#include "DSCSubtarget.h"
#include "DSCTargetMachine.h"
#include "llvm/Analysis/TargetTransformInfo.h"
#include "llvm/Analysis/LoopInfo.h"
#include "llvm/Analysis/ScalarEvolution.h"
#include "llvm/CodeGen/BasicTTIImpl.h"
#include "llvm/IR/PatternMatch.h"

namespace llvm {
class DSCTTIImpl final : public BasicTTIImplBase<DSCTTIImpl> {
  typedef BasicTTIImplBase<DSCTTIImpl> BaseT;
  typedef TargetTransformInfo TTI;
  friend BaseT;

  const DSCSubtarget *ST;
  const DSCTargetLowering *TLI;

  const DSCSubtarget *getST() const { return ST; }
  const DSCTargetLowering *getTLI() const { return TLI; }

public:
  explicit DSCTTIImpl(const DSCTargetMachine *TM, const Function &F)
      : BaseT(TM, F.getDataLayout()), ST(TM->getSubtargetImpl(F)),
        TLI(ST->getTargetLowering()) {}

  // Fewest instructions first (as SystemZ): a register more is cheaper than
  // an address add in every iteration.
  bool isLSRCostLess(const TTI::LSRCost &C1,
                     const TTI::LSRCost &C2) const override {
    return std::tie(C1.Insns, C1.NumRegs, C1.AddRecCost, C1.NumIVMuls,
                    C1.NumBaseAdds, C1.ScaleCost, C1.SetupCost) <
           std::tie(C2.Insns, C2.NumRegs, C2.AddRecCost, C2.NumIVMuls,
                    C2.NumBaseAdds, C2.ScaleCost, C2.SetupCost);
  }

  void getUnrollingPreferences(Loop *L, ScalarEvolution &SE,
                               TTI::UnrollingPreferences &UP,
                               OptimizationRemarkEmitter *ORE) const override {
    BaseT::getUnrollingPreferences(L, SE, UP, ORE);
    UP.Threshold = std::min(UP.Threshold, 150u);
    UP.Partial = UP.Runtime = false;
    // Nor the loops around one: unrolled, they keep a pointer per copy live
    // and the REP's registers are gone.
    SmallVector<const Loop *, 4> Work{L};
    while (!Work.empty()) {
      const Loop *X = Work.pop_back_val();
      if (X->isInnermost()) {
        if (X->getNumBlocks() == 1 && SE.getSmallConstantTripCount(X) >= 16 &&
            isMacReduction(X)) {
          UP.Threshold = 0;
          return;
        }
      } else {
        Work.append(X->begin(), X->end());
      }
    }
  }

private:
  // sum += (i32)(i16 load) * (i32)(i16 load), the sum carried by a PHI.
  static bool isMacReduction(const Loop *L) {
    using namespace PatternMatch;
    for (const PHINode &P : L->getHeader()->phis()) {
      if (!P.getType()->isIntegerTy(32))
        continue;
      for (const Value *In : P.incoming_values()) {
        const Value *A, *B;
        if (match(In, m_c_Add(m_Specific(&P),
                              m_Mul(m_SExt(m_Load(m_Value(A))),
                                    m_SExt(m_Load(m_Value(B)))))))
          return true;
      }
    }
    return false;
  }
};
} // namespace llvm

#endif
