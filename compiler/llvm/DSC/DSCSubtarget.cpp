//===-- DSCSubtarget.cpp - DSC Subtarget Information ----------------------===//
//
// Part of the LLVM Project, under the Apache License v2.0 with LLVM Exceptions.
// See https://llvm.org/LICENSE.txt for license information.
// SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
//
//===----------------------------------------------------------------------===//

#include "DSCSubtarget.h"
#include "DSCSelectionDAGInfo.h"
#include "llvm/MC/TargetRegistry.h"

using namespace llvm;

#define DEBUG_TYPE "dsc-subtarget"

#define GET_SUBTARGETINFO_TARGET_DESC
#define GET_SUBTARGETINFO_CTOR
#include "DSCGenSubtargetInfo.inc"

static StringRef cpuOrDefault(StringRef CPU) {
  return CPU.empty() ? "generic" : CPU;
}

DSCSubtarget::DSCSubtarget(const Triple &TT, const std::string &CPU,
                           const std::string &FS, const TargetMachine &TM)
    : DSCGenSubtargetInfo(TT, cpuOrDefault(CPU), cpuOrDefault(CPU), FS),
      InstrInfo(*this), FrameLowering(*this), TLInfo(TM, *this),
      TSInfo(std::make_unique<DSCSelectionDAGInfo>()) {
  ParseSubtargetFeatures(cpuOrDefault(CPU), cpuOrDefault(CPU), FS);
}

DSCSubtarget::~DSCSubtarget() = default;
