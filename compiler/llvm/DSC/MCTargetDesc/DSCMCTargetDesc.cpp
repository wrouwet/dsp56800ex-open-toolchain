//===-- DSCMCTargetDesc.cpp - DSC Target Descriptions ---------------------===//
//
// Part of the LLVM Project, under the Apache License v2.0 with LLVM Exceptions.
// See https://llvm.org/LICENSE.txt for license information.
// SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
//
//===----------------------------------------------------------------------===//

#include "DSCMCTargetDesc.h"
#include "DSCInstPrinter.h"
#include "DSCMCAsmInfo.h"
#include "TargetInfo/DSCTargetInfo.h"
#include "llvm/MC/MCInstrInfo.h"
#include "llvm/MC/MCRegisterInfo.h"
#include "llvm/MC/MCSubtargetInfo.h"
#include "llvm/MC/TargetRegistry.h"
#include "llvm/Support/Compiler.h"

using namespace llvm;

#define GET_INSTRINFO_MC_DESC
#include "DSCGenInstrInfo.inc"

#define GET_SUBTARGETINFO_MC_DESC
#include "DSCGenSubtargetInfo.inc"

#define GET_REGINFO_MC_DESC
#include "DSCGenRegisterInfo.inc"

static MCInstrInfo *createDSCMCInstrInfo() {
  MCInstrInfo *X = new MCInstrInfo();
  InitDSCMCInstrInfo(X);
  return X;
}

static MCRegisterInfo *createDSCMCRegisterInfo(const Triple &TT) {
  MCRegisterInfo *X = new MCRegisterInfo();
  InitDSCMCRegisterInfo(X, DSC::PC);
  return X;
}

static MCAsmInfo *createDSCMCAsmInfo(const MCRegisterInfo &MRI,
                                     const Triple &TT,
                                     const MCTargetOptions &Options) {
  return new DSCMCAsmInfo(TT, Options);
}

static MCSubtargetInfo *createDSCMCSubtargetInfo(const Triple &TT,
                                                 StringRef CPU, StringRef FS) {
  if (CPU.empty())
    CPU = "generic";
  return createDSCMCSubtargetInfoImpl(TT, CPU, /*TuneCPU*/ CPU, FS);
}

static MCInstPrinter *createDSCMCInstPrinter(const Triple &T,
                                             unsigned SyntaxVariant,
                                             const MCAsmInfo &MAI,
                                             const MCInstrInfo &MII,
                                             const MCRegisterInfo &MRI) {
  if (SyntaxVariant == 0)
    return new DSCInstPrinter(MAI, MII, MRI);
  return nullptr;
}

extern "C" LLVM_ABI LLVM_EXTERNAL_VISIBILITY void LLVMInitializeDSCTargetMC() {
  Target &T = getTheDSCTarget();
  TargetRegistry::RegisterMCAsmInfo(T, createDSCMCAsmInfo);
  TargetRegistry::RegisterMCInstrInfo(T, createDSCMCInstrInfo);
  TargetRegistry::RegisterMCRegInfo(T, createDSCMCRegisterInfo);
  TargetRegistry::RegisterMCSubtargetInfo(T, createDSCMCSubtargetInfo);
  TargetRegistry::RegisterMCInstPrinter(T, createDSCMCInstPrinter);
}
