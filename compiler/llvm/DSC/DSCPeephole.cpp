//===-- DSCPeephole.cpp - Late peephole optimizations for DSC -------------===//
//
// Part of the LLVM Project, under the Apache License v2.0 with LLVM Exceptions.
// See https://llvm.org/LICENSE.txt for license information.
// SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
//
//===----------------------------------------------------------------------===//
//
// Redundant SXT.L: 64-bit adds sign-extend their 32-bit halves (bits 35..32
// of the accumulator = bit 31) so that the carry out of bit 35 is the carry
// out of bit 31. Many values already are: long loads and immediates, TFR from
// Y, IMPY32 / MPY32 / IMPY64 / MPY64 results (core manual: "sign extended ...
// into the extension portion"). Within a block, track which accumulators are
// known sign-extended and drop SXT.L R,R on them when nothing reads the
// flags it would set. Runs after the post-RA pseudo expansion and before
// hardware loops are laid out (DSCHWLoopsFinal pads DO bodies).
//
//===----------------------------------------------------------------------===//

#include "DSC.h"
#include "DSCInstrInfo.h"
#include "DSCSubtarget.h"
#include "llvm/ADT/SmallSet.h"
#include "llvm/CodeGen/MachineFunctionPass.h"
#include "llvm/CodeGen/MachineInstrBuilder.h"
#include "llvm/CodeGen/TargetRegisterInfo.h"
#include "llvm/InitializePasses.h"

using namespace llvm;

#define DEBUG_TYPE "dsc-peephole"

namespace {
class DSCPeephole : public MachineFunctionPass {
public:
  static char ID;
  DSCPeephole() : MachineFunctionPass(ID) {}
  StringRef getPassName() const override { return "DSC late peephole"; }
  bool runOnMachineFunction(MachineFunction &MF) override;
};
} // namespace

char DSCPeephole::ID = 0;
INITIALIZE_PASS(DSCPeephole, DEBUG_TYPE, "DSC late peephole", false, false)
FunctionPass *llvm::createDSCPeepholePass() { return new DSCPeephole(); }

static const MCPhysReg Accs[] = {DSC::A10, DSC::B10, DSC::C10, DSC::D10};

// Does this instruction leave its (accumulator) destination sign-extended
// from bit 31?
static bool normalizes(unsigned Opc) {
  switch (Opc) {
  case DSC::LD32fi:
  case DSC::LD32ri:
  case DSC::LD32rn:
  case DSC::LD32pi:
  case DSC::LD32abs:
  case DSC::MOV32ri:
  case DSC::TFRYL:
  case DSC::SXTL:
  case DSC::IMPY32:
  case DSC::IMPY64:                     // not IMPY64UU: its high half is
  case DSC::MPY32:                      // unsigned (t_double caught that)
  case DSC::MPY64:
    return true;
  default:
    return false;
  }
}

// Nothing after I in the block reads SR before something overwrites it.
static bool flagsDead(MachineBasicBlock::iterator I, MachineBasicBlock &MBB,
                      const TargetRegisterInfo *TRI) {
  for (auto J = std::next(I); J != MBB.end(); ++J) {
    if (J->readsRegister(DSC::SR, TRI))
      return false;
    if (J->modifiesRegister(DSC::SR, TRI))
      return true;
  }
  return false;                         // may be live out
}

bool DSCPeephole::runOnMachineFunction(MachineFunction &MF) {
  if (skipFunction(MF.getFunction()))
    return false;
  const TargetRegisterInfo *TRI = MF.getSubtarget().getRegisterInfo();
  bool Changed = false;
  for (MachineBasicBlock &MBB : MF) {
    SmallSet<unsigned, 4> Norm;         // accumulators known sign-extended
    for (auto I = MBB.begin(); I != MBB.end();) {
      MachineInstr &MI = *I;
      if (MI.getOpcode() == DSC::SXTL && MI.getOperand(0).getReg() == MI.getOperand(1).getReg() &&
          Norm.count(MI.getOperand(0).getReg()) && flagsDead(I, MBB, TRI)) {
        I = MBB.erase(I);
        Changed = true;
        continue;
      }
      if (MI.isCall() || MI.isInlineAsm()) {
        Norm.clear();
        ++I;
        continue;
      }
      for (MCPhysReg R : Accs) {
        if (!MI.modifiesRegister(R, TRI))
          continue;
        bool Whole = MI.getNumOperands() > 0 && MI.getOperand(0).isReg() &&
                     MI.getOperand(0).isDef() && MI.getOperand(0).getReg() == R;
        bool N = false;
        if (Whole && normalizes(MI.getOpcode()))
          N = true;
        else if (Whole && MI.getOpcode() == DSC::MOV32rr)
          N = Norm.count(MI.getOperand(1).getReg());
        if (N)
          Norm.insert(R);
        else
          Norm.erase(R);
      }
      ++I;
    }
  }
  return Changed;
}
