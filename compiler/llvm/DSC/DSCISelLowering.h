//===-- DSCISelLowering.h - DSC DAG Lowering Interface ----------*- C++ -*-===//
//
// Part of the LLVM Project, under the Apache License v2.0 with LLVM Exceptions.
// See https://llvm.org/LICENSE.txt for license information.
// SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
//
//===----------------------------------------------------------------------===//

#ifndef LLVM_LIB_TARGET_DSC_DSCISELLOWERING_H
#define LLVM_LIB_TARGET_DSC_DSCISELLOWERING_H

#include "DSC.h"
#include "DSCSelectionDAGInfo.h"
#include "llvm/CodeGen/SelectionDAG.h"
#include "llvm/CodeGen/TargetLowering.h"

namespace llvm {

class DSCSubtarget;

class DSCTargetLowering : public TargetLowering {
  mutable int VarArgsFrameIndex = 0;

public:
  explicit DSCTargetLowering(const TargetMachine &TM, const DSCSubtarget &STI);

  MVT getScalarShiftAmountTy(const DataLayout &, EVT) const override {
    return MVT::i16;
  }
  // X:(Rn+offset) and X:abs, but not Rn+Rm: loop strength reduction then
  // keeps a pointer per access stream (X:(Rn)+) instead of one shared index
  // added to each base every iteration.
  bool isLegalAddressingMode(const DataLayout &DL, const AddrMode &AM, Type *Ty,
                             unsigned AS,
                             Instruction *I = nullptr) const override {
    if (AM.Scale == 0)
      return !(AM.BaseGV && AM.HasBaseReg);
    return AM.Scale == 1 && !AM.HasBaseReg && !AM.BaseGV;
  }
  // compiler-rt's soft-float compares (__lesf2 ...) return a 32-bit
  // CMP_RESULT (si_int), in A.
  MVT::SimpleValueType getCmpLibcallReturnType() const override {
    return MVT::i32;
  }
  // int is 16 bits: extended (signext/zeroext) returns stay 16 bits wide
  // and come back in Y0, not widened to 32 bits (the default).
  EVT getTypeForExtReturn(LLVMContext &Context, EVT VT,
                          ISD::NodeType ExtendKind) const override {
    return VT.bitsLT(MVT::i16) ? MVT::i16 : VT;
  }

  SDValue LowerOperation(SDValue Op, SelectionDAG &DAG) const override;
  bool isFPImmLegal(const APFloat &Imm, EVT VT,
                    bool ForCodeSize) const override;
  // No constant pool: a select between two float constants stays a select
  // (the constants are immediate bit patterns, not a table load).
  bool reduceSelectOfFPConstantLoads(EVT CmpOpVT) const override { return false; }
  SDValue PerformDAGCombine(SDNode *N, DAGCombinerInfo &DCI) const override;

  MachineBasicBlock *
  EmitInstrWithCustomInserter(MachineInstr &MI,
                              MachineBasicBlock *BB) const override;

private:
  SDValue LowerGlobalAddress(SDValue Op, SelectionDAG &DAG) const;
  SDValue LowerExternalSymbol(SDValue Op, SelectionDAG &DAG) const;
  SDValue LowerBR_CC(SDValue Op, SelectionDAG &DAG) const;
  SDValue LowerSELECT_CC(SDValue Op, SelectionDAG &DAG) const;
  ConstraintType getConstraintType(StringRef Constraint) const override;
  std::pair<unsigned, const TargetRegisterClass *>
  getRegForInlineAsmConstraint(const TargetRegisterInfo *TRI,
                               StringRef Constraint, MVT VT) const override;

  SDValue LowerVASTART(SDValue Op, SelectionDAG &DAG) const;
  SDValue LowerDYNAMIC_STACKALLOC(SDValue Op, SelectionDAG &DAG) const;
  SDValue LowerVAARG(SDValue Op, SelectionDAG &DAG) const;

  SDValue LowerFormalArguments(SDValue Chain, CallingConv::ID CallConv,
                               bool IsVarArg,
                               const SmallVectorImpl<ISD::InputArg> &Ins,
                               const SDLoc &DL, SelectionDAG &DAG,
                               SmallVectorImpl<SDValue> &InVals) const override;
  SDValue LowerCall(TargetLowering::CallLoweringInfo &CLI,
                    SmallVectorImpl<SDValue> &InVals) const override;
  bool CanLowerReturn(CallingConv::ID CallConv, MachineFunction &MF,
                      bool IsVarArg,
                      const SmallVectorImpl<ISD::OutputArg> &Outs,
                      LLVMContext &Context, const Type *RetTy) const override;
  SDValue LowerReturn(SDValue Chain, CallingConv::ID CallConv, bool IsVarArg,
                      const SmallVectorImpl<ISD::OutputArg> &Outs,
                      const SmallVectorImpl<SDValue> &OutVals, const SDLoc &DL,
                      SelectionDAG &DAG) const override;
};

} // namespace llvm

#endif
