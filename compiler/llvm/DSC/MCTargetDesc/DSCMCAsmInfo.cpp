//===-- DSCMCAsmInfo.cpp - DSC asm properties -----------------------------===//
//
// Part of the LLVM Project, under the Apache License v2.0 with LLVM Exceptions.
// See https://llvm.org/LICENSE.txt for license information.
// SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
//
//===----------------------------------------------------------------------===//

#include "DSCMCAsmInfo.h"
#include "llvm/MC/MCExpr.h"
#include "llvm/Support/Casting.h"
#include "llvm/Support/raw_ostream.h"

using namespace llvm;

void DSCMCAsmInfo::anchor() {}

DSCMCAsmInfo::DSCMCAsmInfo(const Triple &TT, const MCTargetOptions &Options)
    : MCAsmInfoELF(Options) {
  // Syntax understood by tools/dsc-as.
  CodePointerSize = 4;
  CalleeSaveStackSlotSize = 4;
  CommentString = ";";
  SeparatorString = "{";
  AlignmentIsInBytes = false;
  HasDotTypeDotSizeDirective = false;
  HasSingleParameterDotFile = false;
  HasFunctionAlignment = false;
  AsciiDirective = nullptr;
  AscizDirective = nullptr;
  UsesELFSectionDirectiveForBSS = true;
  SupportsDebugInformation = true;   // DWARF as text; dsc-as collects it
  ExceptionsType = ExceptionHandling::DwarfCFI; // as Triple::dsc says
  // Output is always text for dsc-as: pass inline asm through verbatim.
  UseIntegratedAssembler = false;
}

// Data symbols are word addresses in dsc-as; a byte address is sym*2.
void DSCMCAsmInfo::printSpecifierExpr(raw_ostream &OS,
                                      const MCSpecifierExpr &Expr) const {
  const MCExpr *Sub = Expr.getSubExpr();
  int64_t Off = 0;
  if (auto *Bin = dyn_cast<MCBinaryExpr>(Sub)) {
    auto *C = dyn_cast<MCConstantExpr>(Bin->getRHS());
    assert(Bin->getOpcode() == MCBinaryExpr::Add && C && "unexpected expr");
    Off = C->getValue();
    Sub = Bin->getLHS();
  }
  printExpr(OS, *Sub);
  OS << "*2";
  if (Off > 0)
    OS << '+' << Off;
  else if (Off < 0)
    OS << Off;
}
