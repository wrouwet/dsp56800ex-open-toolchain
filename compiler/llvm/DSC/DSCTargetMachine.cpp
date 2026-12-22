//===-- DSCTargetMachine.cpp - Define TargetMachine for DSC ---------------===//
//
// Part of the LLVM Project, under the Apache License v2.0 with LLVM Exceptions.
// See https://llvm.org/LICENSE.txt for license information.
// SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
//
//===----------------------------------------------------------------------===//

#include "DSCTargetMachine.h"
#include "DSC.h"
#include "DSCTargetTransformInfo.h"
#include "TargetInfo/DSCTargetInfo.h"
#include "llvm/CodeGen/Passes.h"
#include "llvm/CodeGen/TargetLoweringObjectFileImpl.h"
#include "llvm/CodeGen/TargetPassConfig.h"
#include "llvm/MC/TargetRegistry.h"
#include "llvm/Support/Compiler.h"
#include <optional>
using namespace llvm;

extern "C" LLVM_ABI LLVM_EXTERNAL_VISIBILITY void LLVMInitializeDSCTarget() {
  RegisterTargetMachine<DSCTargetMachine> X(getTheDSCTarget());
  PassRegistry &PR = *PassRegistry::getPassRegistry();
  initializeDSCAsmPrinterPass(PR);
  initializeDSCDAGToDAGISelLegacyPass(PR);
  initializeDSCWordAddrPass(PR);
  initializeDSCSelectBranchPass(PR);
  initializeDSCAGUOptPass(PR);
  initializeDSCHWLoopsPass(PR);
  initializeDSCHWLoopsFinalPass(PR);
  initializeDSCPeepholePass(PR);
}

DSCTargetMachine::DSCTargetMachine(const Target &T, const Triple &TT,
                                   StringRef CPU, StringRef FS,
                                   const TargetOptions &Options,
                                   std::optional<Reloc::Model> RM,
                                   std::optional<CodeModel::Model> CM,
                                   CodeGenOptLevel OL, bool JIT)
    : CodeGenTargetMachineImpl(T, TT.computeDataLayout(), TT, CPU, FS, Options,
                               RM.value_or(Reloc::Static),
                               getEffectiveCodeModel(CM, CodeModel::Small), OL),
      TLOF(std::make_unique<TargetLoweringObjectFileELF>()),
      Subtarget(TT, std::string(CPU), std::string(FS), *this) {
  initAsmInfo();
}

DSCTargetMachine::~DSCTargetMachine() = default;

namespace {
class DSCPassConfig : public TargetPassConfig {
public:
  DSCPassConfig(DSCTargetMachine &TM, PassManagerBase &PM)
      : TargetPassConfig(TM, PM) {}

  DSCTargetMachine &getDSCTargetMachine() const {
    return getTM<DSCTargetMachine>();
  }

  void addIRPasses() override;
  bool addInstSelector() override;
  bool addILPOpts() override;
  void addPreEmitPass() override;
};
} // namespace

TargetTransformInfo
DSCTargetMachine::getTargetTransformInfo(const Function &F) const {
  return TargetTransformInfo(std::make_unique<DSCTTIImpl>(this, F));
}

TargetPassConfig *DSCTargetMachine::createPassConfig(PassManagerBase &PM) {
  return new DSCPassConfig(*this, PM);
}

void DSCPassConfig::addIRPasses() {
  addPass(createAtomicExpandLegacyPass());
  TargetPassConfig::addIRPasses();
  // After loop strength reduction (in TargetPassConfig::addIRPasses).
  if (getOptLevel() != CodeGenOptLevel::None) {
    addPass(createDSCWordAddrPass());
    addPass(createDSCSelectBranchPass());
  }
}

// Machine SSA optimisation, before MachineLICM and MachineCSE.
bool DSCPassConfig::addILPOpts() {
  addPass(createDSCAGUOptPass());
  addPass(createDSCHWLoopsPass());
  return true;
}

// After block placement: hardware loops get their DO and end label.
void DSCPassConfig::addPreEmitPass() {
  // The peephole may remove instructions: before DO bodies are laid out.
  addPass(createDSCPeepholePass());
  addPass(createDSCHWLoopsFinalPass());
}

bool DSCPassConfig::addInstSelector() {
  addPass(createDSCISelDag(getDSCTargetMachine(), getOptLevel()));
  return false;
}
