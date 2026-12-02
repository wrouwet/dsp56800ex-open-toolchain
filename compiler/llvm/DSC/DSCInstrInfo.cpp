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

// Encodable source pairs of IMPY.W (instruction tables, checked with dsc-as).
static bool impyWPair(Register A, Register B) {
  static const std::pair<unsigned, unsigned> Pairs[] = {
      {DSC::A1, DSC::Y0}, {DSC::B1, DSC::Y1}, {DSC::C1, DSC::Y0}, {DSC::C1, DSC::Y1},
      {DSC::X0, DSC::Y0}, {DSC::X0, DSC::Y1}, {DSC::Y0, DSC::A1}, {DSC::Y0, DSC::C1},
      {DSC::Y0, DSC::X0}, {DSC::Y0, DSC::Y0}, {DSC::Y0, DSC::Y1}, {DSC::Y1, DSC::B1},
      {DSC::Y1, DSC::C1}, {DSC::Y1, DSC::X0}, {DSC::Y1, DSC::Y0}};
  for (auto &P : Pairs)
    if (P.first == A.id() && P.second == B.id())
      return true;
  return false;
}

// MUL16P D = A * B with any data registers: use an encodable IMPY.W form,
// with D as scratch where that works, else save Y0 and X0 on the stack and
// multiply Y0 * X0 (rare).
bool DSCInstrInfo::expandPostRAPseudo(MachineInstr &MI) const {
  if (MI.getOpcode() != DSC::MUL16P)
    return false;
  MachineBasicBlock &MBB = *MI.getParent();
  DebugLoc DL = MI.getDebugLoc();
  Register D = MI.getOperand(0).getReg();
  Register A = MI.getOperand(1).getReg();
  Register B = MI.getOperand(2).getReg();
  auto Copy = [&](Register Dst, Register Src) {
    if (Dst != Src)
      copyPhysReg(MBB, MI, DL, Dst, Src, false);
  };
  auto Impy = [&](Register P, Register Q) {
    BuildMI(MBB, MI, DL, get(DSC::IMPYW), D).addReg(P).addReg(Q);
  };
  bool DFree = D != A && D != B;
  if (impyWPair(A, B)) {
    Impy(A, B);
  } else if (impyWPair(B, A)) {
    Impy(B, A);
  } else if (DFree && impyWPair(D, B)) {
    Copy(D, A);
    Impy(D, B);
  } else if (DFree && impyWPair(D, A)) {
    Copy(D, B);
    Impy(D, A);
  } else {
    // Save Y0 (X:(SP)) and X0 (X:(SP-1)), multiply in Y0 * X0, restore.
    BuildMI(MBB, MI, DL, get(DSC::ADDSPi)).addImm(2);
    BuildMI(MBB, MI, DL, get(DSC::ST16fi)).addReg(DSC::Y0).addReg(DSC::SP).addImm(0);
    BuildMI(MBB, MI, DL, get(DSC::ST16fi)).addReg(DSC::X0).addReg(DSC::SP).addImm(1);
    Copy(DSC::Y0, A);                   // A may be X0: still intact here
    if (B == DSC::Y0)                   // Y0 may be overwritten: reload it
      BuildMI(MBB, MI, DL, get(DSC::LD16fi), DSC::X0).addReg(DSC::SP).addImm(0);
    else
      Copy(DSC::X0, B);
    Impy(DSC::Y0, DSC::X0);
    if (D != DSC::Y0)
      BuildMI(MBB, MI, DL, get(DSC::LD16fi), DSC::Y0).addReg(DSC::SP).addImm(0);
    if (D != DSC::X0)
      BuildMI(MBB, MI, DL, get(DSC::LD16fi), DSC::X0).addReg(DSC::SP).addImm(1);
    BuildMI(MBB, MI, DL, get(DSC::SUBSPi)).addImm(2);
  }
  MBB.erase(MI);
  return true;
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
