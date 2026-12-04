//===-- DSCInstPrinter.cpp - Convert DSC MCInst to assembly syntax --------===//
//
// Part of the LLVM Project, under the Apache License v2.0 with LLVM Exceptions.
// See https://llvm.org/LICENSE.txt for license information.
// SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
//
//===----------------------------------------------------------------------===//

#include "DSCInstPrinter.h"
#include "DSC.h"
#include "llvm/MC/MCAsmInfo.h"
#include "llvm/MC/MCExpr.h"
#include "llvm/MC/MCInst.h"
#include "llvm/Support/ErrorHandling.h"
#include "llvm/Support/Format.h"
#include "llvm/Support/raw_ostream.h"

using namespace llvm;

#define DEBUG_TYPE "asm-printer"

#include "DSCGenAsmWriter.inc"

void DSCInstPrinter::printRegName(raw_ostream &O, MCRegister Reg) {
  O << getRegisterName(Reg);
}

void DSCInstPrinter::printInst(const MCInst *MI, uint64_t Address,
                               StringRef Annot, const MCSubtargetInfo &STI,
                               raw_ostream &O) {
  printInstruction(MI, Address, O);
  printAnnotation(O, Annot);
}

void DSCInstPrinter::printOperand(const MCInst *MI, unsigned OpNo,
                                  raw_ostream &O, const char *Modifier) {
  const MCOperand &Op = MI->getOperand(OpNo);
  if (Op.isReg()) {
    O << getRegisterName(Op.getReg());
  } else if (Op.isImm()) {
    O << Op.getImm();
  } else {
    assert(Op.isExpr() && "unknown operand kind in printOperand");
    MAI.printExpr(O, *Op.getExpr());
  }
}

// Accumulators by their whole name, or by word with the lo/hi modifiers.
void DSCInstPrinter::printFullReg(const MCInst *MI, unsigned OpNo,
                                  raw_ostream &O, const char *Modifier) {
  MCRegister Reg = MI->getOperand(OpNo).getReg();
  const char *Acc = nullptr;
  switch (Reg.id()) {
  case DSC::A1:
  case DSC::A10:
    Acc = "A";
    break;
  case DSC::B1:
  case DSC::B10:
    Acc = "B";
    break;
  case DSC::C1:
  case DSC::C10:
    Acc = "C";
    break;
  case DSC::D1:
  case DSC::D10:
    Acc = "D";
    break;
  default:
    O << getRegisterName(Reg);
    return;
  }
  O << Acc;
  if (Modifier && StringRef(Modifier) == "lo")
    O << '0';
  else if (Modifier && StringRef(Modifier) == "hi")
    O << '1';
}

void DSCInstPrinter::printImmOperand(const MCInst *MI, unsigned OpNo,
                                     raw_ostream &O) {
  O << '#';
  printOperand(MI, OpNo, O);
}

void DSCInstPrinter::printMaskOperand(const MCInst *MI, unsigned OpNo,
                                      raw_ostream &O) {
  O << "#$" << format("%04x", MI->getOperand(OpNo).getImm() & 0xffff);
}

void DSCInstPrinter::printCCOperand(const MCInst *MI, unsigned OpNo,
                                    raw_ostream &O) {
  static const char *const Names[] = {"cc", "cs", "ne", "eq", "ge",
                                      "lt", "gt", "le", "hi", "ls"};
  int64_t CC = MI->getOperand(OpNo).getImm();
  assert(CC >= 0 && CC < DSCCC::COND_INVALID && "Unsupported CC code");
  O << Names[CC];
}

void DSCInstPrinter::printMemSP(const MCInst *MI, unsigned OpNo,
                                raw_ostream &O) {
  int64_t K = MI->getOperand(OpNo + 1).getImm();
  O << "X:(" << getRegisterName(MI->getOperand(OpNo).getReg());
  if (K)
    O << '-' << K;
  O << ')';
}

void DSCInstPrinter::printSPOff(const MCInst *MI, unsigned OpNo,
                                raw_ostream &O) {
  int64_t K = MI->getOperand(OpNo).getImm();
  O << "X:(SP";
  if (K)
    O << '-' << K;
  O << ')';
}

void DSCInstPrinter::printMemRI(const MCInst *MI, unsigned OpNo,
                                raw_ostream &O) {
  int64_t D = MI->getOperand(OpNo + 1).getImm();
  O << "X:(" << getRegisterName(MI->getOperand(OpNo).getReg());
  if (D > 0)
    O << '+' << D;
  else if (D < 0)
    O << D;
  O << ')';
}

void DSCInstPrinter::printAccOfHalf(const MCInst *MI, unsigned OpNo,
                                    raw_ostream &O) {
  O << (MI->getOperand(OpNo).getReg() == DSC::B1 ? "B" : "A");
}

void DSCInstPrinter::printMemRN(const MCInst *MI, unsigned OpNo,
                                raw_ostream &O) {
  O << "X:(" << getRegisterName(MI->getOperand(OpNo).getReg()) << "+"
    << getRegisterName(MI->getOperand(OpNo + 1).getReg()) << ')';
}

void DSCInstPrinter::printMemAbs(const MCInst *MI, unsigned OpNo,
                                 raw_ostream &O) {
  const MCOperand &Op = MI->getOperand(OpNo);
  O << "X:";
  if (Op.isImm())
    O << '$' << format("%x", Op.getImm());
  else
    MAI.printExpr(O, *Op.getExpr());
}
