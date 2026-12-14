//===-- DSCSubtarget.h - Define Subtarget for the DSC -----------*- C++ -*-===//
//
// Part of the LLVM Project, under the Apache License v2.0 with LLVM Exceptions.
// See https://llvm.org/LICENSE.txt for license information.
// SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
//
//===----------------------------------------------------------------------===//

#ifndef LLVM_LIB_TARGET_DSC_DSCSUBTARGET_H
#define LLVM_LIB_TARGET_DSC_DSCSUBTARGET_H

#include "DSCFrameLowering.h"
#include "DSCISelLowering.h"
#include "DSCInstrInfo.h"
#include "DSCRegisterInfo.h"
#include "llvm/CodeGen/SelectionDAGTargetInfo.h"
#include "llvm/CodeGen/TargetSubtargetInfo.h"
#include <memory>
#include <string>

#define GET_SUBTARGETINFO_HEADER
#include "DSCGenSubtargetInfo.inc"

namespace llvm {

class DSCSubtarget : public DSCGenSubtargetInfo {
  bool HasEFPU = false;
  DSCInstrInfo InstrInfo;
  DSCFrameLowering FrameLowering;
  DSCTargetLowering TLInfo;
  std::unique_ptr<const SelectionDAGTargetInfo> TSInfo;

public:
  DSCSubtarget(const Triple &TT, const std::string &CPU, const std::string &FS,
               const TargetMachine &TM);
  ~DSCSubtarget() override;

  void ParseSubtargetFeatures(StringRef CPU, StringRef TuneCPU, StringRef FS);

  bool hasEFPU() const { return HasEFPU; }

  // Features first: the lowering looks at them when it is constructed.
  DSCSubtarget &initializeSubtargetDependencies(StringRef CPU, StringRef FS) {
    ParseSubtargetFeatures(CPU, CPU, FS);
    return *this;
  }

  const DSCFrameLowering *getFrameLowering() const override {
    return &FrameLowering;
  }
  const DSCInstrInfo *getInstrInfo() const override { return &InstrInfo; }
  const DSCRegisterInfo *getRegisterInfo() const override {
    return &InstrInfo.getRegisterInfo();
  }
  const DSCTargetLowering *getTargetLowering() const override {
    return &TLInfo;
  }
  const SelectionDAGTargetInfo *getSelectionDAGInfo() const override {
    return TSInfo.get();
  }
};

} // end namespace llvm

#endif
