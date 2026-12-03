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
// rolled loop becomes REP + MAC or DO.
//
//===----------------------------------------------------------------------===//

#ifndef LLVM_LIB_TARGET_DSC_DSCTARGETTRANSFORMINFO_H
#define LLVM_LIB_TARGET_DSC_DSCTARGETTRANSFORMINFO_H

#include "DSCSubtarget.h"
#include "DSCTargetMachine.h"
#include "llvm/Analysis/TargetTransformInfo.h"
#include "llvm/CodeGen/BasicTTIImpl.h"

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

  void getUnrollingPreferences(Loop *L, ScalarEvolution &SE,
                               TTI::UnrollingPreferences &UP,
                               OptimizationRemarkEmitter *ORE) const override {
    BaseT::getUnrollingPreferences(L, SE, UP, ORE);
    UP.Threshold = std::min(UP.Threshold, 150u);
    UP.Partial = UP.Runtime = false;
  }
};
} // namespace llvm

#endif
