//===--- DSC.cpp - Implement NXP DSP56800E/EX target feature support ------===//
//
// Part of the LLVM Project, under the Apache License v2.0 with LLVM Exceptions.
// See https://llvm.org/LICENSE.txt for license information.
// SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
//
//===----------------------------------------------------------------------===//

#include "DSC.h"
#include "clang/Basic/MacroBuilder.h"

using namespace clang;
using namespace clang::targets;

static const char *const GCCRegNames[] = {
    "x0", "y0", "y1", "y",  "a",  "b",  "c",  "d", "a1", "b1",
    "c1", "d1", "r0", "r1", "r2", "r3", "r4", "r5", "n", "sp",
    "f0", "f1", "f2", "f3", "f4", "f5", "f6", "f7", "fpcsr"};   // EFPU (56800EF)

ArrayRef<const char *> DSCTargetInfo::getGCCRegNames() const {
  return llvm::ArrayRef(GCCRegNames);
}

void DSCTargetInfo::getTargetDefines(const LangOptions &Opts,
                                     MacroBuilder &Builder) const {
  Builder.defineMacro("__DSC__");
  Builder.defineMacro("__DSP56800EX__");
  if (CPU == "56800ef")
    Builder.defineMacro("__DSP56800EF__");
}
