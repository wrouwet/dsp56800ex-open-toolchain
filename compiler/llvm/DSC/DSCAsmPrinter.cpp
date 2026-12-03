//===-- DSCAsmPrinter.cpp - DSC LLVM assembly writer ----------------------===//
//
// Part of the LLVM Project, under the Apache License v2.0 with LLVM Exceptions.
// See https://llvm.org/LICENSE.txt for license information.
// SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
//
//===----------------------------------------------------------------------===//
//
// Prints assembly for tools/dsc-as.
//
//===----------------------------------------------------------------------===//

#include "DSC.h"
#include "DSCMCInstLower.h"
#include "MCTargetDesc/DSCInstPrinter.h"
#include "DSCTargetMachine.h"
#include "TargetInfo/DSCTargetInfo.h"
#include "llvm/CodeGen/AsmPrinter.h"
#include "llvm/CodeGen/MachineInstr.h"
#include "llvm/IR/GlobalValue.h"
#include "llvm/MC/MCExpr.h"
#include "llvm/MC/MCInst.h"
#include "llvm/MC/MCStreamer.h"
#include "llvm/MC/TargetRegistry.h"
#include "llvm/Support/Compiler.h"

using namespace llvm;

#define DEBUG_TYPE "asm-printer"

namespace {
class DSCAsmPrinter : public AsmPrinter {
public:
  DSCAsmPrinter(TargetMachine &TM, std::unique_ptr<MCStreamer> Streamer)
      : AsmPrinter(TM, std::move(Streamer), ID) {}

  StringRef getPassName() const override { return "DSC Assembly Printer"; }

  void emitInstruction(const MachineInstr *MI) override;
  bool PrintAsmOperand(const MachineInstr *MI, unsigned OpNo,
                       const char *ExtraCode, raw_ostream &O) override;
  const MCExpr *lowerConstant(const Constant *CV, const Constant *BaseCV,
                              uint64_t Offset) override;

  static char ID;
};
} // end anonymous namespace

// Inline asm operands: registers by name, accumulators by their full name
// (A, as ALU instructions take them; %L0 gives A10 for MOVE.L), immediates
// as #n.
bool DSCAsmPrinter::PrintAsmOperand(const MachineInstr *MI, unsigned OpNo,
                                    const char *ExtraCode, raw_ostream &O) {
  const MachineOperand &MO = MI->getOperand(OpNo);
  bool Long = ExtraCode && ExtraCode[0] == 'L';
  if (ExtraCode && ExtraCode[0] && !Long)
    return AsmPrinter::PrintAsmOperand(MI, OpNo, ExtraCode, O);
  switch (MO.getType()) {
  case MachineOperand::MO_Register: {
    Register R = MO.getReg();
    const char *Full = nullptr;
    switch (R.id()) {
    case DSC::A10: Full = "A"; break;
    case DSC::B10: Full = "B"; break;
    case DSC::C10: Full = "C"; break;
    case DSC::D10: Full = "D"; break;
    }
    if (Full && !Long) {
      O << Full;
    } else {
      O << DSCInstPrinter::getRegisterName(R);
    }
    return false;
  }
  case MachineOperand::MO_Immediate:
    O << '#' << MO.getImm();
    return false;
  default:
    return true;
  }
}

void DSCAsmPrinter::emitInstruction(const MachineInstr *MI) {
  DSCMCInstLower Lower(OutContext, *this);
  MCInst Inst;
  Lower.lower(MI, Inst);
  // ADDA #k,Rn,Rn with 0 <= k <= 15 has a one-word form.
  if (Inst.getOpcode() == DSC::ADDAri && Inst.getOperand(0).isReg() &&
      Inst.getOperand(1).isReg() &&
      Inst.getOperand(0).getReg() == Inst.getOperand(1).getReg() &&
      DSC::AGURegClass.contains(Inst.getOperand(0).getReg()) &&
      Inst.getOperand(2).isImm() && Inst.getOperand(2).getImm() >= 0 &&
      Inst.getOperand(2).getImm() <= 15)
    Inst.setOpcode(DSC::ADDAshort);
  EmitToStreamer(*OutStreamer, Inst);
}

// Data pointers in initializers are byte addresses, like in code.
const MCExpr *DSCAsmPrinter::lowerConstant(const Constant *CV,
                                           const Constant *BaseCV,
                                           uint64_t Offset) {
  const MCExpr *E = AsmPrinter::lowerConstant(CV, BaseCV, Offset);
  if (auto *GV = dyn_cast<GlobalValue>(CV))
    if (!GV->getValueType()->isFunctionTy())
      return MCSpecifierExpr::create(E, DSCII::MO_BYTE, OutContext);
  return E;
}

char DSCAsmPrinter::ID = 0;

INITIALIZE_PASS(DSCAsmPrinter, "dsc-asm-printer", "DSC Assembly Printer",
                false, false)

extern "C" LLVM_ABI LLVM_EXTERNAL_VISIBILITY void
LLVMInitializeDSCAsmPrinter() {
  RegisterAsmPrinter<DSCAsmPrinter> X(getTheDSCTarget());
}
