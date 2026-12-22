//===-- DSCInstrInfo.cpp - DSC Instruction Information --------------------===//
//
// Part of the LLVM Project, under the Apache License v2.0 with LLVM Exceptions.
// See https://llvm.org/LICENSE.txt for license information.
// SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
//
//===----------------------------------------------------------------------===//

#include "DSCInstrInfo.h"
#include "llvm/CodeGen/LivePhysRegs.h"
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
  else if (DSC::ACCYRegClass.contains(DestReg, SrcReg))
    Opc = DSC::MOV32yy;
  else if (DSC::AGUSPRegClass.contains(DestReg) &&
           DSC::AGUSPRegClass.contains(SrcReg))
    Opc = DSC::TFRA;
  else if (DSC::AGURegClass.contains(DestReg) &&
           DSC::ACCRegClass.contains(SrcReg))
    Opc = DSC::MOVLA;
  else if (DSC::ACCRegClass.contains(DestReg) &&
           DSC::AGURegClass.contains(SrcReg))
    Opc = DSC::MOVAL;
  else if (DSC::FPRRegClass.contains(DestReg, SrcReg))
    Opc = DSC::FMOV;
  else if (DSC::FPRRegClass.contains(DestReg) &&
           DSC::ACCYRegClass.contains(SrcReg))
    Opc = DSC::FPLD;
  else if (DSC::ACCYRegClass.contains(DestReg) &&
           DSC::FPRRegClass.contains(SrcReg))
    Opc = DSC::FPST;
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
static bool impy32Pair(Register A, Register B) {
  // A, B, C in any pair except B*B; D never.
  auto Ok = [](Register R) {
    return R == DSC::A10 || R == DSC::B10 || R == DSC::C10;
  };
  return Ok(A) && Ok(B) && !(A == DSC::B10 && B == DSC::B10);
}

// MUL32P D = A * B: IMPY32 reads A, B, C (not B*B) and writes A, B, C. The
// pseudo's operands are in A, B, C (ACCABC), so register allocation does
// the copies; for B*B use D as scratch where that works, else save A and B
// on the stack and multiply A * B.
// MUL64SP / MUL64UP (Lo, D) = A * B: the same with IMPY64 / IMPY64UU, which
// write the upper half like IMPY32 and the lower half to Y, copied to Lo.
static void expandMul32(const DSCInstrInfo &TII, MachineInstr &MI,
                        unsigned Opc = DSC::IMPY32) {
  MachineBasicBlock &MBB = *MI.getParent();
  DebugLoc DL = MI.getDebugLoc();
  // IMPY64 / IMPY64UU define (lo, hi); IMPY32, MPY32 and MPY64 (high half
  // only) define one result.
  unsigned First = Opc == DSC::IMPY64 || Opc == DSC::IMPY64UU ? 1 : 0;
  Register Lo = First && !MI.getOperand(0).isDead() ? MI.getOperand(0).getReg()
                                                     : Register();
  Register D = MI.getOperand(First).getReg();
  Register A = MI.getOperand(First + 1).getReg();
  Register B = MI.getOperand(First + 2).getReg();
  bool AKill = MI.getOperand(First + 1).isKill();
  bool BKill = MI.getOperand(First + 2).isKill();
  auto Copy = [&](Register Dst, Register Src) {
    if (Dst != Src)
      TII.copyPhysReg(MBB, MI, DL, Dst, Src, false);
  };
  auto Impy = [&](Register Dst, Register P, Register Q) {
    BuildMI(MBB, MI, DL, TII.get(Opc), Dst).addReg(P).addReg(Q);
  };
  auto CopyLo = [&]() {
    if (Lo)
      BuildMI(MBB, MI, DL, TII.get(DSC::TFRYL), Lo);
  };
  bool DOk = D != DSC::D10;
  bool DFree = D != A && D != B;
  if (DOk && impy32Pair(A, B)) {
    Impy(D, A, B);
    CopyLo();
    return;
  }
  if (DOk && DFree && impy32Pair(D, B)) {
    Copy(D, A);
    Impy(D, D, B);
    CopyLo();
    return;
  }
  if (DOk && DFree && impy32Pair(D, A)) {
    Copy(D, B);
    Impy(D, D, A);
    CopyLo();
    return;
  }
  // Result to D (not writable by IMPY32): into an operand register that
  // dies here, then copied.
  if (!DOk && impy32Pair(A, B)) {
    if (AKill) {
      Impy(A, A, B);
      Copy(D, A);
      CopyLo();
      return;
    }
    if (BKill) {
      Impy(B, A, B);
      Copy(D, B);
      CopyLo();
      return;
    }
  }
  // Save A (X:(SP-1..SP)) and B (X:(SP-3..SP-2)): a long through X:(SP-k)
  // with SP odd is addressed by its upper word.
  BuildMI(MBB, MI, DL, TII.get(DSC::ADDSPi)).addImm(4);
  BuildMI(MBB, MI, DL, TII.get(DSC::ST32fi)).addReg(DSC::A10).addReg(DSC::SP).addImm(0);
  BuildMI(MBB, MI, DL, TII.get(DSC::ST32fi)).addReg(DSC::B10).addReg(DSC::SP).addImm(2);
  auto Load = [&](Register Dst, Register Src) {   // Src's value before the saves
    if (Src == DSC::A10)
      BuildMI(MBB, MI, DL, TII.get(DSC::LD32fi), Dst).addReg(DSC::SP).addImm(0);
    else if (Src == DSC::B10)
      BuildMI(MBB, MI, DL, TII.get(DSC::LD32fi), Dst).addReg(DSC::SP).addImm(2);
    else
      Copy(Dst, Src);
  };
  if (A != DSC::A10)
    Load(DSC::A10, A);
  if (B != DSC::B10)
    Load(DSC::B10, B);
  Impy(DSC::A10, DSC::A10, DSC::B10);
  Copy(D, DSC::A10);
  CopyLo();
  if (D != DSC::B10 && Lo != DSC::B10)
    BuildMI(MBB, MI, DL, TII.get(DSC::LD32fi), DSC::B10).addReg(DSC::SP).addImm(2);
  if (D != DSC::A10 && Lo != DSC::A10)
    BuildMI(MBB, MI, DL, TII.get(DSC::LD32fi), DSC::A10).addReg(DSC::SP).addImm(0);
  BuildMI(MBB, MI, DL, TII.get(DSC::SUBSPi)).addImm(4);
}

// SEL32P / SEL16P: D (holding the false value) = cond ? T : D, without a
// branch. Tcc moves A <-> B, or X0/Y0/Y1 into A1/B1; other registers go
// through A and B, which are saved on the stack around it if they hold live
// values. None of the moves change the condition codes Tcc tests.
void DSCInstrInfo::expandSelect(MachineInstr &MI) const {
  MachineBasicBlock &MBB = *MI.getParent();
  MachineFunction &MF = *MBB.getParent();
  const TargetRegisterInfo *TRI = MF.getSubtarget().getRegisterInfo();
  const MachineRegisterInfo &MRI = MF.getRegInfo();
  DebugLoc DL = MI.getDebugLoc();
  bool Wide = MI.getOpcode() == DSC::SEL32P;
  Register D = MI.getOperand(0).getReg(), T = MI.getOperand(1).getReg();
  int64_t CC = MI.getOperand(3).getImm();
  auto Erase = [&]() { MBB.erase(MI); };
  if (D == T)
    return Erase();
  // Tcc's own registers: the accumulator (A10/B10) for a value in it.
  auto AccOf = [](Register R) -> Register {
    if (R == DSC::A10 || R == DSC::A1)
      return DSC::A10;
    if (R == DSC::B10 || R == DSC::B1)
      return DSC::B10;
    return Register();
  };
  bool TIsDD = !Wide && (T == DSC::X0 || T == DSC::Y0 || T == DSC::Y1);
  Register DA = AccOf(D), TA = AccOf(T);
  if (DA && (TA || TIsDD) && DA != TA) {
    if (TIsDD)
      BuildMI(MBB, MI, DL, get(DSC::TCC16), D).addReg(T).addReg(D).addImm(CC);
    else
      BuildMI(MBB, MI, DL, get(DSC::TCC32), DA).addReg(TA).addReg(DA).addImm(CC);
    return Erase();
  }
  // Through A and B. Live after the select: what must survive the detour.
  LivePhysRegs Live(*TRI);
  Live.addLiveOuts(MBB);
  for (auto I = MBB.rbegin(); &*I != &MI; ++I)
    Live.stepBackward(*I);
  // The scratch accumulators: SD takes the false value, ST the true one
  // (none for a 16-bit true value in X0, Y0 or Y1: Tcc DD,F). A free one
  // first (no save around the select).
  auto Free = [&](Register R) { return R != TA && Live.available(MRI, R); };
  Register SD = DA ? DA
                : TA ? (TA == DSC::A10 ? DSC::B10 : DSC::A10)
                : Free(DSC::A10) || !Free(DSC::B10) ? DSC::A10 : DSC::B10;
  Register ST = TIsDD ? Register()
                : TA && TA != SD ? TA : (SD == DSC::A10 ? DSC::B10 : DSC::A10);
  SmallVector<Register, 2> Saved;
  for (Register S : {SD, ST})
    if (S && S != DA && S != TA && !Live.available(MRI, S))
      Saved.push_back(S);
  if (!Saved.empty()) {
    BuildMI(MBB, MI, DL, get(DSC::ADDSPi)).addImm(2 * Saved.size());
    for (unsigned K = 0; K < Saved.size(); ++K)
      BuildMI(MBB, MI, DL, get(DSC::ST32fi)).addReg(Saved[K]).addReg(DSC::SP).addImm(2 * K);
  }
  auto Move = [&](Register Dst, Register Src) {    // into a scratch accumulator
    if (AccOf(Src) == Dst)
      return;
    if (Wide)
      copyPhysReg(MBB, MI, DL, Dst, Src, false);
    else
      copyPhysReg(MBB, MI, DL, Dst == DSC::A10 ? DSC::A1 : DSC::B1, Src, false);
  };
  if (TIsDD) {
    Move(SD, D);
    Register SD16 = SD == DSC::A10 ? DSC::A1 : DSC::B1;
    BuildMI(MBB, MI, DL, get(DSC::TCC16), SD16).addReg(T).addReg(SD16).addImm(CC);
  } else {
    Move(ST, T);
    Move(SD, D);
    BuildMI(MBB, MI, DL, get(DSC::TCC32), SD).addReg(ST).addReg(SD).addImm(CC);
  }
  if (AccOf(D) != SD)
    copyPhysReg(MBB, MI, DL, D, Wide ? SD : (SD == DSC::A10 ? DSC::A1 : DSC::B1), false);
  if (!Saved.empty()) {
    for (unsigned K = 0; K < Saved.size(); ++K)
      BuildMI(MBB, MI, DL, get(DSC::LD32fi), Saved[K]).addReg(DSC::SP).addImm(2 * K);
    BuildMI(MBB, MI, DL, get(DSC::SUBSPi)).addImm(2 * Saved.size());
  }
  Erase();
}

bool DSCInstrInfo::expandPostRAPseudo(MachineInstr &MI) const {
  switch (MI.getOpcode()) {
  case DSC::SADDSAT16P:
  case DSC::SSUBSAT16P:
  case DSC::SAT16P: {
    MachineBasicBlock &MBB = *MI.getParent();
    DebugLoc DL = MI.getDebugLoc();
    Register D = MI.getOperand(0).getReg(), T = MI.getOperand(1).getReg();
    if (MI.getOpcode() == DSC::SAT16P) {
      BuildMI(MBB, MI, DL, get(DSC::SXTL), T).addReg(T);
      BuildMI(MBB, MI, DL, get(DSC::ASL16ACC), T).addReg(T);
    } else {
      BuildMI(MBB, MI, DL, get(DSC::MOVW2ACC), T).addReg(MI.getOperand(2).getReg());
      BuildMI(MBB, MI, DL,
              get(MI.getOpcode() == DSC::SADDSAT16P ? DSC::ADDW2ACC : DSC::SUBW2ACC), T)
          .addReg(T)
          .addReg(MI.getOperand(3).getReg());
    }
    BuildMI(MBB, MI, DL, get(DSC::SATW), D).addReg(T);
    MI.eraseFromParent();
    return true;
  }
  case DSC::MPYQP:
  case DSC::MPYRQP: {
    // A Q15 product into A1..D1: MPY / MPYR into the whole accumulator
    // (A1 overlaps A10, so nothing else lives there; printFullReg prints
    // A1 as "A").
    Register D = MI.getOperand(0).getReg();
    BuildMI(*MI.getParent(), MI, MI.getDebugLoc(),
            get(MI.getOpcode() == DSC::MPYQP ? DSC::MPY16 : DSC::MPYR16), D)
        .addReg(MI.getOperand(1).getReg())
        .addReg(MI.getOperand(2).getReg());
    MI.eraseFromParent();
    return true;
  }
  case DSC::ADDCP:
  case DSC::SUBCP: {
    // d (= a) +/- b, carry/borrow out of bit 31 (see DSCInstrInfo.td).
    MachineBasicBlock &MBB = *MI.getParent();
    DebugLoc DL = MI.getDebugLoc();
    Register D = MI.getOperand(0).getReg(), B = MI.getOperand(2).getReg();
    BuildMI(MBB, MI, DL, get(DSC::SXTL), D).addReg(D);
    if (B != D)
      BuildMI(MBB, MI, DL, get(DSC::SXTL), B).addReg(B);
    BuildMI(MBB, MI, DL,
            get(MI.getOpcode() == DSC::ADDCP ? DSC::ADD32rr : DSC::SUB32rr), D)
        .addReg(D)
        .addReg(B);
    MBB.erase(MI);
    return true;
  }
  case DSC::ADDEP:
  case DSC::SUBEP: {
    // d (= a, sign-extended by the selection pattern) +/- b (in Y) +/-
    // carry; the carry out stays right for a following ADDE / SUBE.
    MachineBasicBlock &MBB = *MI.getParent();
    DebugLoc DL = MI.getDebugLoc();
    Register D = MI.getOperand(0).getReg(), B = MI.getOperand(2).getReg();
    BuildMI(MBB, MI, DL, get(DSC::TFRLY)).addReg(B);
    BuildMI(MBB, MI, DL, get(MI.getOpcode() == DSC::ADDEP ? DSC::ADCY : DSC::SBCY), D)
        .addReg(D);
    MBB.erase(MI);
    return true;
  }
  default:
    break;
  }
  switch (MI.getOpcode()) {
  case DSC::MUL32P:
  case DSC::MUL64SP:
  case DSC::MUL64UP:
  case DSC::MPY32P:
  case DSC::MPY64HP:
    expandMul32(*this, MI,
                MI.getOpcode() == DSC::MUL32P    ? DSC::IMPY32
                : MI.getOpcode() == DSC::MUL64SP ? DSC::IMPY64
                : MI.getOpcode() == DSC::MUL64UP ? DSC::IMPY64UU
                : MI.getOpcode() == DSC::MPY32P  ? DSC::MPY32
                                                 : DSC::MPY64);
    MI.getParent()->erase(MI);
    return true;
  case DSC::SEL32P:
  case DSC::SEL16P:
    expandSelect(MI);
    return true;
  case DSC::MAC32P:
  case DSC::IMAC32P: {
    // D (= acc) += round(2ab) (MAC32) or the low half of ab (IMAC32).
    // Sources in A, B, C; only B * B doesn't encode: then the product's
    // operand goes to A (or C, if D is A), saved on the stack around it.
    unsigned Opc = MI.getOpcode() == DSC::MAC32P ? DSC::MAC32 : DSC::IMAC32;
    MachineBasicBlock &MBB = *MI.getParent();
    DebugLoc DL = MI.getDebugLoc();
    Register D = MI.getOperand(0).getReg(), A = MI.getOperand(2).getReg(),
             B = MI.getOperand(3).getReg();
    if (impy32Pair(A, B)) {
      BuildMI(MBB, MI, DL, get(Opc), D).addReg(D).addReg(A).addReg(B);
    } else {
      Register T = D == DSC::A10 ? DSC::C10 : DSC::A10;
      BuildMI(MBB, MI, DL, get(DSC::ADDSPi)).addImm(2);
      BuildMI(MBB, MI, DL, get(DSC::ST32fi)).addReg(T).addReg(DSC::SP).addImm(0);
      copyPhysReg(MBB, MI, DL, T, A, false);
      BuildMI(MBB, MI, DL, get(Opc), D).addReg(D).addReg(T).addReg(T);
      BuildMI(MBB, MI, DL, get(DSC::LD32fi), T).addReg(DSC::SP).addImm(0);
      BuildMI(MBB, MI, DL, get(DSC::SUBSPi)).addImm(2);
    }
    MBB.erase(MI);
    return true;
  }
  default:
    break;
  }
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
  if (DSC::ACCYRegClass.hasSubClassEq(RC))
    return Store ? DSC::ST32fi : DSC::LD32fi;     // move.l Y,X:(SP-k) works too
  if (DSC::FPRRegClass.hasSubClassEq(RC))
    return Store ? DSC::STFfi : DSC::LDFfi;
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
  // A hardware loop end (DSCHWLoops) and its exit branch stay as they are.
  for (MachineInstr &T : MBB.terminators())
    if (T.getOpcode() == DSC::DOEND)
      return true;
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
