//===-- DSCInstrInfo.cpp - DSC Instruction Information --------------------===//
//
// Part of the LLVM Project, under the Apache License v2.0 with LLVM Exceptions.
// See https://llvm.org/LICENSE.txt for license information.
// SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
//
//===----------------------------------------------------------------------===//

#include "DSCInstrInfo.h"
#include "DSC.h"
#include "DSCSubtarget.h"
#include "llvm/CodeGen/MachineFrameInfo.h"
#include "llvm/CodeGen/MachineInstrBuilder.h"
#include "llvm/Support/ErrorHandling.h"

using namespace llvm;

#define GET_INSTRINFO_CTOR_DTOR
#include "DSCGenInstrInfo.inc"

DSCInstrInfo::DSCInstrInfo(const DSCSubtarget &STI)
    : DSCGenInstrInfo(STI, RI, DSC::ADJCALLSTACKDOWN, DSC::ADJCALLSTACKUP),
      RI() {}

void DSCInstrInfo::copyPhysReg(MachineBasicBlock &MBB,
                               MachineBasicBlock::iterator I,
                               const DebugLoc &DL, Register DestReg,
                               Register SrcReg, bool KillSrc,
                               bool RenamableDest, bool RenamableSrc) const {
  unsigned Opc;
  if (DSC::DR16RegClass.contains(DestReg, SrcReg))
    Opc = DSC::MOV16rr;
  else if (DSC::ACCRegClass.contains(DestReg, SrcReg))
    Opc = DSC::MOV32rr;
  else if (DSC::AGUSPRegClass.contains(DestReg) &&
           DSC::AGUSPRegClass.contains(SrcReg))
    Opc = DSC::TFRA;
  else if (DSC::AGURegClass.contains(DestReg) &&
           DSC::ACCRegClass.contains(SrcReg))
    Opc = DSC::MOVLA;
  else if (DSC::ACCRegClass.contains(DestReg) &&
           DSC::AGURegClass.contains(SrcReg))
    Opc = DSC::MOVAL;
  else
    llvm_unreachable("Impossible reg-to-reg copy");

  BuildMI(MBB, I, DL, get(Opc), DestReg)
      .addReg(SrcReg, getKillRegState(KillSrc));
}

static unsigned spillOpcode(const TargetRegisterClass *RC, bool Store) {
  if (DSC::DR16RegClass.hasSubClassEq(RC))
    return Store ? DSC::ST16fi : DSC::LD16fi;
  if (DSC::ACCRegClass.hasSubClassEq(RC))
    return Store ? DSC::ST32fi : DSC::LD32fi;
  if (DSC::AGURegClass.hasSubClassEq(RC))
    return Store ? DSC::STAfi : DSC::LDAfi;
  llvm_unreachable("Cannot spill this register class");
}

void DSCInstrInfo::storeRegToStackSlot(
    MachineBasicBlock &MBB, MachineBasicBlock::iterator MI, Register SrcReg,
    bool isKill, int FrameIdx, const TargetRegisterClass *RC, Register VReg,
    MachineInstr::MIFlag Flags) const {
  DebugLoc DL;
  if (MI != MBB.end())
    DL = MI->getDebugLoc();
  MachineFunction &MF = *MBB.getParent();
  MachineFrameInfo &MFI = MF.getFrameInfo();
  MachineMemOperand *MMO = MF.getMachineMemOperand(
      MachinePointerInfo::getFixedStack(MF, FrameIdx),
      MachineMemOperand::MOStore, MFI.getObjectSize(FrameIdx),
      MFI.getObjectAlign(FrameIdx));
  BuildMI(MBB, MI, DL, get(spillOpcode(RC, true)))
      .addReg(SrcReg, getKillRegState(isKill))
      .addFrameIndex(FrameIdx)
      .addImm(0)
      .addMemOperand(MMO)
      .setMIFlag(Flags);
}

void DSCInstrInfo::loadRegFromStackSlot(
    MachineBasicBlock &MBB, MachineBasicBlock::iterator MI, Register DestReg,
    int FrameIdx, const TargetRegisterClass *RC, Register VReg,
    unsigned SubReg, MachineInstr::MIFlag Flags) const {
  DebugLoc DL;
  if (MI != MBB.end())
    DL = MI->getDebugLoc();
  MachineFunction &MF = *MBB.getParent();
  MachineFrameInfo &MFI = MF.getFrameInfo();
  MachineMemOperand *MMO = MF.getMachineMemOperand(
      MachinePointerInfo::getFixedStack(MF, FrameIdx),
      MachineMemOperand::MOLoad, MFI.getObjectSize(FrameIdx),
      MFI.getObjectAlign(FrameIdx));
  BuildMI(MBB, MI, DL, get(spillOpcode(RC, false)), DestReg)
      .addFrameIndex(FrameIdx)
      .addImm(0)
      .addMemOperand(MMO)
      .setMIFlag(Flags);
}

bool DSCInstrInfo::reverseBranchCondition(
    SmallVectorImpl<MachineOperand> &Cond) const {
  assert(Cond.size() == 1 && "Invalid branch condition!");
  static const DSCCC::CondCodes Opposite[] = {
      DSCCC::COND_CS, DSCCC::COND_CC, DSCCC::COND_EQ, DSCCC::COND_NE,
      DSCCC::COND_LT, DSCCC::COND_GE, DSCCC::COND_LE, DSCCC::COND_GT,
      DSCCC::COND_LS, DSCCC::COND_HI};
  int64_t CC = Cond[0].getImm();
  assert(CC >= 0 && CC < DSCCC::COND_INVALID && "Invalid branch condition!");
  Cond[0].setImm(Opposite[CC]);
  return false;
}

bool DSCInstrInfo::analyzeBranch(MachineBasicBlock &MBB,
                                 MachineBasicBlock *&TBB,
                                 MachineBasicBlock *&FBB,
                                 SmallVectorImpl<MachineOperand> &Cond,
                                 bool AllowModify) const {
  MachineBasicBlock::iterator I = MBB.end();
  while (I != MBB.begin()) {
    --I;
    if (I->isDebugInstr())
      continue;
    if (!isUnpredicatedTerminator(*I))
      break;
    if (!I->isBranch())
      return true;

    if (I->getOpcode() == DSC::BRA) {
      if (!AllowModify) {
        TBB = I->getOperand(0).getMBB();
        continue;
      }
      MBB.erase(std::next(I), MBB.end());
      Cond.clear();
      FBB = nullptr;
      if (MBB.isLayoutSuccessor(I->getOperand(0).getMBB())) {
        TBB = nullptr;
        I->eraseFromParent();
        I = MBB.end();
        continue;
      }
      TBB = I->getOperand(0).getMBB();
      continue;
    }

    if (I->getOpcode() != DSC::Bcc)
      return true;
    int64_t CC = I->getOperand(1).getImm();
    if (Cond.empty()) {
      FBB = TBB;
      TBB = I->getOperand(0).getMBB();
      Cond.push_back(MachineOperand::CreateImm(CC));
      continue;
    }
    if (TBB != I->getOperand(0).getMBB() || Cond[0].getImm() != CC)
      return true;
  }
  return false;
}

unsigned DSCInstrInfo::removeBranch(MachineBasicBlock &MBB,
                                    int *BytesRemoved) const {
  assert(!BytesRemoved && "code size not handled");
  MachineBasicBlock::iterator I = MBB.end();
  unsigned Count = 0;
  while (I != MBB.begin()) {
    --I;
    if (I->isDebugInstr())
      continue;
    if (I->getOpcode() != DSC::BRA && I->getOpcode() != DSC::Bcc)
      break;
    I->eraseFromParent();
    I = MBB.end();
    ++Count;
  }
  return Count;
}

unsigned DSCInstrInfo::insertBranch(MachineBasicBlock &MBB,
                                    MachineBasicBlock *TBB,
                                    MachineBasicBlock *FBB,
                                    ArrayRef<MachineOperand> Cond,
                                    const DebugLoc &DL, int *BytesAdded) const {
  assert(TBB && "insertBranch must not be told to insert a fallthrough");
  assert(!BytesAdded && "code size not handled");
  if (Cond.empty()) {
    assert(!FBB && "Unconditional branch with multiple successors!");
    BuildMI(&MBB, DL, get(DSC::BRA)).addMBB(TBB);
    return 1;
  }
  BuildMI(&MBB, DL, get(DSC::Bcc)).addMBB(TBB).addImm(Cond[0].getImm());
  if (!FBB)
    return 1;
  BuildMI(&MBB, DL, get(DSC::BRA)).addMBB(FBB);
  return 2;
}
