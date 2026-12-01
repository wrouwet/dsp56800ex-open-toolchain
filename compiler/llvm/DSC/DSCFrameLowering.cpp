//===-- DSCFrameLowering.cpp - DSC Frame Information ----------------------===//
//
// Part of the LLVM Project, under the Apache License v2.0 with LLVM Exceptions.
// See https://llvm.org/LICENSE.txt for license information.
// SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
//
//===----------------------------------------------------------------------===//

#include "DSCFrameLowering.h"
#include "DSC.h"
#include "DSCInstrInfo.h"
#include "DSCSubtarget.h"
#include "llvm/CodeGen/MachineFrameInfo.h"
#include "llvm/CodeGen/MachineFunction.h"
#include "llvm/CodeGen/MachineInstrBuilder.h"

using namespace llvm;

DSCFrameLowering::DSCFrameLowering(const DSCSubtarget &STI)
    : TargetFrameLowering(TargetFrameLowering::StackGrowsUp, Align(4), 0),
      STI(STI) {}

void DSCFrameLowering::emitPrologue(MachineFunction &MF,
                                    MachineBasicBlock &MBB) const {
  MachineFrameInfo &MFI = MF.getFrameInfo();
  const DSCInstrInfo &TII = *STI.getInstrInfo();
  // Keep the frame an even number of words so SP stays odd.
  uint64_t Bytes = alignTo(MFI.getStackSize(), 4);
  MFI.setStackSize(Bytes);
  int64_t Words = Bytes / 2;
  if (!Words)
    return;

  MachineBasicBlock::iterator MBBI = MBB.begin();
  DebugLoc DL = MBBI != MBB.end() ? MBBI->getDebugLoc() : DebugLoc();
  if (Words <= 15)
    BuildMI(MBB, MBBI, DL, TII.get(DSC::ADDSPi))
        .addImm(Words)
        .setMIFlag(MachineInstr::FrameSetup);
  else
    BuildMI(MBB, MBBI, DL, TII.get(DSC::ADDAri), DSC::SP)
        .addReg(DSC::SP)
        .addImm(Words)
        .setMIFlag(MachineInstr::FrameSetup);
}

// For debug info (DW_OP_fbreg with SP as the frame base): the object's byte
// address is 2*SP + offset once the prologue has run. Must agree with
// DSCRegisterInfo::eliminateFrameIndex, which puts the object at word
// SP - (Words - 1 - Byte/2).
StackOffset DSCFrameLowering::getFrameIndexReference(const MachineFunction &MF,
                                                     int FI,
                                                     Register &FrameReg) const {
  const MachineFrameInfo &MFI = MF.getFrameInfo();
  FrameReg = DSC::SP;
  return StackOffset::getFixed(MFI.getObjectOffset(FI) -
                               (int64_t)MFI.getStackSize() + 2);
}

void DSCFrameLowering::emitEpilogue(MachineFunction &MF,
                                    MachineBasicBlock &MBB) const {
  const MachineFrameInfo &MFI = MF.getFrameInfo();
  const DSCInstrInfo &TII = *STI.getInstrInfo();
  int64_t Words = MFI.getStackSize() / 2;
  if (!Words)
    return;

  MachineBasicBlock::iterator MBBI = MBB.getFirstTerminator();
  DebugLoc DL = MBBI != MBB.end() ? MBBI->getDebugLoc() : DebugLoc();
  if (Words <= 64)
    BuildMI(MBB, MBBI, DL, TII.get(DSC::SUBSPi))
        .addImm(Words)
        .setMIFlag(MachineInstr::FrameDestroy);
  else
    BuildMI(MBB, MBBI, DL, TII.get(DSC::ADDAri), DSC::SP)
        .addReg(DSC::SP)
        .addImm(-Words)
        .setMIFlag(MachineInstr::FrameDestroy);
}

MachineBasicBlock::iterator DSCFrameLowering::eliminateCallFramePseudoInstr(
    MachineFunction &MF, MachineBasicBlock &MBB,
    MachineBasicBlock::iterator I) const {
  // Outgoing arguments live in the reserved frame; nothing to adjust.
  return MBB.erase(I);
}

void DSCFrameLowering::processFunctionBeforeFrameFinalized(
    MachineFunction &MF, RegScavenger *RS) const {
  // Frame slots are addressed in words, so give every object its own word.
  MachineFrameInfo &MFI = MF.getFrameInfo();
  for (int FI = MFI.getObjectIndexBegin(), E = MFI.getObjectIndexEnd(); FI < E;
       ++FI)
    if (!MFI.isDeadObjectIndex(FI) && MFI.getObjectAlign(FI) < Align(2))
      MFI.setObjectAlignment(FI, Align(2));
}
