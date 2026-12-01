//===-- DSCTargetInfo.cpp - DSC Target Implementation ---------------------===//
//
// Part of the LLVM Project, under the Apache License v2.0 with LLVM Exceptions.
// See https://llvm.org/LICENSE.txt for license information.
// SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
//
//===----------------------------------------------------------------------===//

#include "TargetInfo/DSCTargetInfo.h"
#include "llvm/MC/TargetRegistry.h"
#include "llvm/Support/Compiler.h"

using namespace llvm;

Target &llvm::getTheDSCTarget() {
  static Target TheDSCTarget;
  return TheDSCTarget;
}

extern "C" LLVM_ABI LLVM_EXTERNAL_VISIBILITY void LLVMInitializeDSCTargetInfo() {
  RegisterTarget<Triple::dsc> X(getTheDSCTarget(), "dsc",
                                "NXP DSP56800E/EX [experimental]", "DSC");
}
