//===-- DSC.h - Top-level interface for the DSC backend ---------*- C++ -*-===//
//
// Part of the LLVM Project, under the Apache License v2.0 with LLVM Exceptions.
// See https://llvm.org/LICENSE.txt for license information.
// SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
//
//===----------------------------------------------------------------------===//
//
// Entry points of the NXP DSP56800E/EX (digital signal controller) backend.
//
//===----------------------------------------------------------------------===//

#ifndef LLVM_LIB_TARGET_DSC_DSC_H
#define LLVM_LIB_TARGET_DSC_DSC_H

#include "MCTargetDesc/DSCMCTargetDesc.h"
#include "llvm/Target/TargetMachine.h"

namespace DSCCC {
// Branch conditions, after "CMP rhs,lhs" (lhs - rhs).
enum CondCodes {
  COND_CC, // unsigned >=
  COND_CS, // unsigned <
  COND_NE,
  COND_EQ,
  COND_GE,
  COND_LT,
  COND_GT,
  COND_LE,
  COND_HI, // unsigned >
  COND_LS, // unsigned <=
  COND_INVALID
};
} // namespace DSCCC

namespace DSCII {
// Target flags on global address operands.
enum TOF {
  MO_NO_FLAG = 0,
  MO_BYTE = 1, // byte address of a data object: printed sym*2+offset
};
} // namespace DSCII

namespace llvm {
class DSCTargetMachine;
class FunctionPass;
class PassRegistry;

FunctionPass *createDSCISelDag(DSCTargetMachine &TM, CodeGenOptLevel OptLevel);
FunctionPass *createDSCWordAddrPass();
FunctionPass *createDSCSelectBranchPass();
FunctionPass *createDSCAGUOptPass();
FunctionPass *createDSCHWLoopsPass();
FunctionPass *createDSCHWLoopsFinalPass();
FunctionPass *createDSCPeepholePass();

void initializeDSCAsmPrinterPass(PassRegistry &);
void initializeDSCDAGToDAGISelLegacyPass(PassRegistry &);
void initializeDSCWordAddrPass(PassRegistry &);
void initializeDSCSelectBranchPass(PassRegistry &);
void initializeDSCAGUOptPass(PassRegistry &);
void initializeDSCHWLoopsPass(PassRegistry &);
void initializeDSCHWLoopsFinalPass(PassRegistry &);
void initializeDSCPeepholePass(PassRegistry &);
} // namespace llvm

#endif
