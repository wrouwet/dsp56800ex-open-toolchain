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
#include "llvm/CodeGen/TargetRegisterInfo.h"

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

  if (hasFP(MF)) {
    // After the callee-saved spills (SP-relative, they save R5): R5 = SP+1,
    // even, because long accesses through X:(R5+d) need even addresses.
    while (MBBI != MBB.end() && MBBI->getFlag(MachineInstr::FrameSetup))
      ++MBBI;
    BuildMI(MBB, MBBI, DL, TII.get(DSC::ADDAri), DSC::R5)
        .addReg(DSC::SP)
        .addImm(1)
        .setMIFlag(MachineInstr::FrameSetup);
  }
}

bool DSCFrameLowering::hasFPImpl(const MachineFunction &MF) const {
  return MF.getFrameInfo().hasVarSizedObjects();
}

void DSCFrameLowering::determineCalleeSaves(MachineFunction &MF,
                                            BitVector &SavedRegs,
                                            RegScavenger *RS) const {
  TargetFrameLowering::determineCalleeSaves(MF, SavedRegs, RS);
  if (hasFP(MF))
    SavedRegs.set(DSC::R5);
  // An interrupt handler's FPCSR goes through A10 (FSSST / FSSLD).
  if (SavedRegs.test(DSC::FPCSR))
    SavedRegs.set(DSC::A10);
}

// Callee-saved spills and reloads are flagged, so eliminateFrameIndex
// addresses them through SP even when the function has a frame pointer
// (R5 isn't set yet / already restored there).
bool DSCFrameLowering::spillCalleeSavedRegisters(
    MachineBasicBlock &MBB, MachineBasicBlock::iterator MI,
    ArrayRef<CalleeSavedInfo> CSI, const TargetRegisterInfo *TRI) const {
  const TargetInstrInfo &TII = *STI.getInstrInfo();
  DebugLoc DL;
  for (const CalleeSavedInfo &CS : CSI) {
    MCRegister Reg = CS.getReg();
    if (Reg == DSC::FPCSR) {
      // A10 is already saved (it comes first in CSR_DSC_Interrupt_EF).
      BuildMI(MBB, MI, DL, TII.get(DSC::FSSST), DSC::A10)
          .setMIFlag(MachineInstr::FrameSetup);
      TII.storeRegToStackSlot(MBB, MI, DSC::A10, true, CS.getFrameIdx(),
                              &DSC::ACCYRegClass, Register(),
                              MachineInstr::FrameSetup);
      continue;
    }
    MBB.addLiveIn(Reg);
    TII.storeRegToStackSlot(MBB, MI, Reg, true, CS.getFrameIdx(),
                            TRI->getMinimalPhysRegClass(Reg), Register(),
                            MachineInstr::FrameSetup);
  }
  return true;
}

bool DSCFrameLowering::restoreCalleeSavedRegisters(
    MachineBasicBlock &MBB, MachineBasicBlock::iterator MI,
    MutableArrayRef<CalleeSavedInfo> CSI, const TargetRegisterInfo *TRI) const {
  const TargetInstrInfo &TII = *STI.getInstrInfo();
  DebugLoc DL;
  // The FPCSR first, through A10, before A10 gets its own value back.
  for (const CalleeSavedInfo &CS : CSI)
    if (CS.getReg() == DSC::FPCSR) {
      TII.loadRegFromStackSlot(MBB, MI, DSC::A10, CS.getFrameIdx(),
                               &DSC::ACCYRegClass, Register(), 0,
                               MachineInstr::FrameDestroy);
      BuildMI(MBB, MI, DL, TII.get(DSC::FSSLD))
          .addReg(DSC::A10, RegState::Kill)
          .setMIFlag(MachineInstr::FrameDestroy);
    }
  for (const CalleeSavedInfo &CS : CSI) {
    MCRegister Reg = CS.getReg();
    if (Reg == DSC::FPCSR)
      continue;
    TII.loadRegFromStackSlot(MBB, MI, Reg, CS.getFrameIdx(),
                             TRI->getMinimalPhysRegClass(Reg), Register(), 0,
                             MachineInstr::FrameDestroy);
  }
  return true;
}

// For debug info (DW_OP_fbreg with SP, or R5 with a frame pointer, as the
// frame base): the object's byte address is 2*SP + offset (2*R5 + offset)
// once the prologue has run. Must agree with
// DSCRegisterInfo::eliminateFrameIndex, which puts the object at word
// SP - (Words - 1 - Byte/2).
StackOffset DSCFrameLowering::getFrameIndexReference(const MachineFunction &MF,
                                                     int FI,
                                                     Register &FrameReg) const {
  const MachineFrameInfo &MFI = MF.getFrameInfo();
  if (hasFP(MF)) {
    // Frame pointer R5 = SP + 1: byte address 2*R5 + offset.
    FrameReg = DSC::R5;
    return StackOffset::getFixed(MFI.getObjectOffset(FI) -
                                 (int64_t)MFI.getStackSize());
  }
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
  if (hasFP(MF)) {
    // Drop dynamic allocations before the (SP-relative) callee-saved
    // reloads, which restore R5: SP = R5 - 1.
    MachineBasicBlock::iterator I = MBBI;
    while (I != MBB.begin() && std::prev(I)->getFlag(MachineInstr::FrameDestroy))
      --I;
    BuildMI(MBB, I, DL, TII.get(DSC::ADDAri), DSC::SP)
        .addReg(DSC::R5)
        .addImm(-1)
        .setMIFlag(MachineInstr::FrameDestroy);
  }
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
