//===-- DSCRegisterInfo.cpp - DSC Register Information --------------------===//
//
// Part of the LLVM Project, under the Apache License v2.0 with LLVM Exceptions.
// See https://llvm.org/LICENSE.txt for license information.
// SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
//
//===----------------------------------------------------------------------===//
//
// Stack frames grow upward. JSR pushes the return PC and SR, leaving SP on
// the last pushed word, and the prologue adds the frame size N (in words,
// kept even so SP stays odd). A frame object at byte offset b from the frame
// base therefore sits at word X:(SP - (N - 1 - b/2)). Long words are
// addressed by their upper word through SP, one word further up.
//
//===----------------------------------------------------------------------===//

#include "DSCRegisterInfo.h"
#include "llvm/CodeGen/TargetFrameLowering.h"
#include "llvm/CodeGen/TargetSubtargetInfo.h"
#include "DSC.h"
#include "DSCInstrInfo.h"
#include "DSCSubtarget.h"
#include "llvm/ADT/BitVector.h"
#include "llvm/CodeGen/MachineFrameInfo.h"
#include "llvm/CodeGen/MachineFunction.h"
#include "llvm/CodeGen/MachineInstrBuilder.h"
#include "llvm/Support/ErrorHandling.h"

using namespace llvm;

#define GET_REGINFO_TARGET_DESC
#include "DSCGenRegisterInfo.inc"

DSCRegisterInfo::DSCRegisterInfo() : DSCGenRegisterInfo(DSC::PC) {}

const MCPhysReg *
DSCRegisterInfo::getCalleeSavedRegs(const MachineFunction *MF) const {
  if (MF->getFunction().hasFnAttribute("interrupt"))
    return MF->getSubtarget<DSCSubtarget>().hasEFPU()
               ? CSR_DSC_Interrupt_EF_SaveList
               : CSR_DSC_Interrupt_SaveList;
  return CSR_DSC_SaveList;
}

const uint32_t *DSCRegisterInfo::getCallPreservedMask(const MachineFunction &MF,
                                                      CallingConv::ID CC) const {
  return CSR_DSC_RegMask;
}

BitVector DSCRegisterInfo::getReservedRegs(const MachineFunction &MF) const {
  BitVector Reserved(getNumRegs());
  Reserved.set(DSC::SP);
  Reserved.set(DSC::SR);
  Reserved.set(DSC::FPCSR);
  Reserved.set(DSC::PC);
  if (MF.getSubtarget().getFrameLowering()->hasFP(MF))
    Reserved.set(DSC::R5);                      // frame pointer
  return Reserved;
}

const TargetRegisterClass *
DSCRegisterInfo::getPointerRegClass(unsigned Kind) const {
  return &DSC::AGURegClass;
}

bool DSCRegisterInfo::eliminateFrameIndex(MachineBasicBlock::iterator II,
                                          int SPAdj, unsigned FIOperandNum,
                                          RegScavenger *RS) const {
  assert(SPAdj == 0 && "Unexpected SP adjustment");
  MachineInstr &MI = *II;
  MachineBasicBlock &MBB = *MI.getParent();
  MachineFunction &MF = *MBB.getParent();
  const MachineFrameInfo &MFI = MF.getFrameInfo();
  const TargetInstrInfo &TII = *MF.getSubtarget().getInstrInfo();
  DebugLoc DL = MI.getDebugLoc();

  // With a frame pointer (dynamic allocations) the frame is addressed
  // through R5, which equals SP after the prologue, except in the
  // callee-saved spills and reloads (flagged), which run while R5 is not
  // yet / no longer the frame pointer.
  Register Base = DSC::SP;
  if (MF.getSubtarget().getFrameLowering()->hasFP(MF) &&
      !MI.getFlag(MachineInstr::FrameSetup) &&
      !MI.getFlag(MachineInstr::FrameDestroy))
    Base = DSC::R5;

  int FI = MI.getOperand(FIOperandNum).getIndex();
  int64_t Byte = MFI.getObjectOffset(FI) + MI.getOperand(FIOperandNum + 1).getImm();
  int64_t Words = MFI.getStackSize() / 2;
  int64_t K = Words - 1 - Byte / 2;

  if (MI.getOpcode() == DSC::FRMADDR) {
    Register Dst = MI.getOperand(0).getReg();
    if (K == 0)
      BuildMI(MBB, II, DL, TII.get(DSC::TFRA), Dst).addReg(Base);
    else
      BuildMI(MBB, II, DL, TII.get(DSC::ADDAri), Dst)
          .addReg(Base)
          .addImm(-K);
    BuildMI(MBB, II, DL, TII.get(DSC::ASLA), Dst).addReg(Dst);
    if (Byte & 1)
      BuildMI(MBB, II, DL, TII.get(DSC::ADDAri), Dst).addReg(Dst).addImm(1);
    MI.eraseFromParent();
    return true;
  }

  if (Base == DSC::R5) {
    // R5 = SP + 1 (even): the object's first word is at R5 - (K + 1).
    // X:(Rn+d) long accesses scale d by 2 and need an even address (an odd
    // one raises a misaligned-access exception), so longs are addressed by
    // their low word here, unlike X:(SP-k).
    K += 1;
    assert(!(MI.getDesc().TSFlags & 1) || ((Byte & 3) == 0 && (K & 1) == 0));
  } else if (MI.getDesc().TSFlags & 1) { // LongFrame
    assert((Byte & 3) == 0 && "misaligned long on the stack");
    K -= 1;
  } else {
    assert((Byte & 1) == 0 && "byte access through a word frame slot");
  }
  if (K < 0)
    report_fatal_error("DSC: frame object above SP");

  MI.getOperand(FIOperandNum).ChangeToRegister(Base, false);
  MI.getOperand(FIOperandNum + 1).ChangeToImmediate(K);
  return false;
}

Register DSCRegisterInfo::getFrameRegister(const MachineFunction &MF) const {
  return MF.getSubtarget().getFrameLowering()->hasFP(MF) ? DSC::R5 : DSC::SP;
}

// Joining a copy between two classes of several registers whose
// intersection is a single register (ACCAB and ACCAC give A10) pins the
// joined value to that register for its whole life. With a few such
// values, or a call that needs A10 for its arguments, allocation then
// fails ("ran out of registers"; the operand classes of IMPYUU16 and
// ZEXT16/TRUNC32 do this). Keep such copies: the register allocator can
// still put both ends in the same register when that works.
bool DSCRegisterInfo::shouldCoalesce(MachineInstr *MI,
                                     const TargetRegisterClass *SrcRC,
                                     unsigned SubReg,
                                     const TargetRegisterClass *DstRC,
                                     unsigned DstSubReg,
                                     const TargetRegisterClass *NewRC,
                                     LiveIntervals &LIS) const {
  return !(NewRC->getNumRegs() == 1 && SrcRC->getNumRegs() > 1 &&
           DstRC->getNumRegs() > 1);
}
