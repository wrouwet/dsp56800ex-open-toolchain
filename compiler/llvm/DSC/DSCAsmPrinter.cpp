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
  const MCExpr *lowerConstant(const Constant *CV, const Constant *BaseCV,
                              uint64_t Offset) override;

  static char ID;
};
} // end anonymous namespace

void DSCAsmPrinter::emitInstruction(const MachineInstr *MI) {
  DSCMCInstLower Lower(OutContext, *this);
  MCInst Inst;
  Lower.lower(MI, Inst);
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
