//===--- DSC.h - Declare NXP DSP56800E/EX target feature support -*- C++ -*-===//
//
// Part of the LLVM Project, under the Apache License v2.0 with LLVM Exceptions.
// See https://llvm.org/LICENSE.txt for license information.
// SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
//
//===----------------------------------------------------------------------===//
//
// C data model (large data model):
// 16-bit int, 32-bit long aligned to 4 bytes, 4-byte pointers. Pointers hold
// byte addresses (see docs/compiler-notes.md in mc56f83000-evk-linux).
//
//===----------------------------------------------------------------------===//

#ifndef LLVM_CLANG_LIB_BASIC_TARGETS_DSC_H
#define LLVM_CLANG_LIB_BASIC_TARGETS_DSC_H

#include "clang/Basic/TargetInfo.h"
#include "clang/Basic/TargetOptions.h"
#include "llvm/Support/Compiler.h"
#include "llvm/TargetParser/Triple.h"

namespace clang {
namespace targets {

class LLVM_LIBRARY_VISIBILITY DSCTargetInfo : public TargetInfo {
  // 56800ex (default) or 56800ef: the DSP56800EF core adds the EFPU, and
  // -mcpu=56800ef makes float arithmetic use it.
  std::string CPU;

public:
  DSCTargetInfo(const llvm::Triple &Triple, const TargetOptions &)
      : TargetInfo(Triple) {
    TLSSupported = false;
    IntWidth = IntAlign = 16;
    LongWidth = LongAlign = 32;
    LongLongWidth = 64;
    LongLongAlign = 32;
    FloatWidth = FloatAlign = 32;
    // _Float16 (and __fp16): stored as 16-bit IEEE half, arithmetic in
    // float; the conversions are FSCFH / FSCTH on the EF, compiler-rt's
    // __extendhfsf2 / __truncsfhf2 elsewhere.
    HasFloat16 = true;
    DoubleWidth = LongDoubleWidth = 64;
    DoubleAlign = LongDoubleAlign = 32;
    PointerWidth = PointerAlign = 32;
    SuitableAlign = 32;
    // Data labels are word addresses, so every global starts on a word.
    MinGlobalAlign = 16;
    SizeType = UnsignedLong;
    PtrDiffType = SignedLong;
    IntPtrType = SignedLong;
    IntMaxType = SignedLongLong;
    SigAtomicType = SignedInt;
    // Atomics up to 32 bits keep their natural layout; the backend turns
    // them into __atomic_* calls (runtime/atomic.c masks interrupts).
    MaxAtomicPromoteWidth = MaxAtomicInlineWidth = 32;
    resetDataLayout();
  }

  void getTargetDefines(const LangOptions &Opts,
                        MacroBuilder &Builder) const override;

  llvm::SmallVector<Builtin::InfosShard> getTargetBuiltins() const override {
    return {};
  }

  bool hasFeature(StringRef Feature) const override {
    return Feature == "dsc" || (Feature == "efpu" && CPU == "56800ef");
  }

  bool isValidCPUName(StringRef Name) const override {
    return Name == "56800ex" || Name == "56800ef" || Name == "generic" ||
           Name == "mc56f83789";
  }

  void fillValidCPUList(SmallVectorImpl<StringRef> &Values) const override {
    Values.append({"56800ex", "56800ef"});
  }

  bool setCPU(StringRef Name) override {
    if (!isValidCPUName(Name))
      return false;
    CPU = Name.str();
    return true;
  }

  ArrayRef<const char *> getGCCRegNames() const override;

  ArrayRef<TargetInfo::GCCRegAlias> getGCCRegAliases() const override {
    return {};
  }

  bool validateAsmConstraint(const char *&Name,
                             TargetInfo::ConstraintInfo &Info) const override {
    switch (*Name) {
    case 'a':                           // address register R0-R5, N
    case 'b':                           // A or B (parallel-move MAC forms)
    case 'y':                           // the 32-bit Y
    case 'q':                           // R0-R3 (parallel-move addressing)
    case 'f':                           // F0-F7 (56800EF floating point)
      Info.setAllowsRegister();
      return true;
    }
    return false;
  }

  std::string_view getClobbers() const override { return ""; }

  BuiltinVaListKind getBuiltinVaListKind() const override {
    return TargetInfo::VoidPtrBuiltinVaList;
  }
};

} // namespace targets
} // namespace clang
#endif // LLVM_CLANG_LIB_BASIC_TARGETS_DSC_H
