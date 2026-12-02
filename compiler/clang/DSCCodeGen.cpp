//===- DSC.cpp - DSC (DSP56800E/EX) target code generation -----------------===//
//
// Part of the LLVM Project, under the Apache License v2.0 with LLVM Exceptions.
// See https://llvm.org/LICENSE.txt for license information.
// SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
//
//===----------------------------------------------------------------------===//

#include "ABIInfoImpl.h"
#include "TargetInfo.h"

using namespace clang;
using namespace clang::CodeGen;

namespace {
class DSCTargetCodeGenInfo : public TargetCodeGenInfo {
public:
  DSCTargetCodeGenInfo(CodeGenTypes &CGT)
      : TargetCodeGenInfo(std::make_unique<DefaultABIInfo>(CGT)) {}

  // __attribute__((interrupt)): the backend saves every register the
  // function uses and returns with RTI.
  void setTargetAttributes(const Decl *D, llvm::GlobalValue *GV,
                           CodeGen::CodeGenModule &CGM) const override {
    if (GV->isDeclaration())
      return;
    const auto *FD = dyn_cast_or_null<FunctionDecl>(D);
    if (FD && FD->getAttr<DSCInterruptAttr>())
      cast<llvm::Function>(GV)->addFnAttr("interrupt");
  }
};
} // namespace

std::unique_ptr<TargetCodeGenInfo>
CodeGen::createDSCTargetCodeGenInfo(CodeGenModule &CGM) {
  return std::make_unique<DSCTargetCodeGenInfo>(CGM.getTypes());
}
