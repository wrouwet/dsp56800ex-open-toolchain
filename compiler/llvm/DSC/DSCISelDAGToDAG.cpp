//===-- DSCISelDAGToDAG.cpp - A dag to dag inst selector for DSC ----------===//
//
// Part of the LLVM Project, under the Apache License v2.0 with LLVM Exceptions.
// See https://llvm.org/LICENSE.txt for license information.
// SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
//
//===----------------------------------------------------------------------===//
//
// Addressing: IR pointers are byte addresses. Word and long accesses through
// a register shift the pointer right once (LSRA) and use a word offset;
// byte accesses (.BP instructions) use the byte address directly. Frame
// objects use X:(SP-k) and globals use absolute addresses.
//
//===----------------------------------------------------------------------===//

#include "DSC.h"
#include "DSCSelectionDAGInfo.h"
#include "DSCTargetMachine.h"
#include "llvm/CodeGen/SelectionDAG.h"
#include "llvm/CodeGen/SelectionDAGISel.h"

using namespace llvm;

#define DEBUG_TYPE "dsc-isel"
#define PASS_NAME "DSC DAG->DAG Pattern Instruction Selection"

namespace {
class DSCDAGToDAGISel : public SelectionDAGISel {
public:
  DSCDAGToDAGISel() = delete;
  DSCDAGToDAGISel(DSCTargetMachine &TM, CodeGenOptLevel OptLevel)
      : SelectionDAGISel(TM, OptLevel) {}

private:
#include "DSCGenDAGISel.inc"

  void Select(SDNode *N) override;

  bool splitOffset(SDValue Addr, SDValue &Base, int64_t &Off);
  bool SelectAddrFI(SDValue Addr, SDValue &Base, SDValue &Off);
  bool SelectAddrW(SDValue Addr, SDValue &Base, SDValue &Off);
  bool SelectAddrB(SDValue Addr, SDValue &Base, SDValue &Off);
  bool selectAbs(SDValue Addr, SDValue &Out, bool Word);
  bool SelectAbsW(SDValue Addr, SDValue &Out) { return selectAbs(Addr, Out, true); }
  bool SelectAbsB(SDValue Addr, SDValue &Out) { return selectAbs(Addr, Out, false); }
};

class DSCDAGToDAGISelLegacy : public SelectionDAGISelLegacy {
public:
  static char ID;
  DSCDAGToDAGISelLegacy(DSCTargetMachine &TM, CodeGenOptLevel OptLevel)
      : SelectionDAGISelLegacy(
            ID, std::make_unique<DSCDAGToDAGISel>(TM, OptLevel)) {}
};
} // end anonymous namespace

char DSCDAGToDAGISelLegacy::ID;

INITIALIZE_PASS(DSCDAGToDAGISelLegacy, DEBUG_TYPE, PASS_NAME, false, false)

FunctionPass *llvm::createDSCISelDag(DSCTargetMachine &TM,
                                     CodeGenOptLevel OptLevel) {
  return new DSCDAGToDAGISelLegacy(TM, OptLevel);
}

// Split Addr into Base + constant byte offset.
bool DSCDAGToDAGISel::splitOffset(SDValue Addr, SDValue &Base, int64_t &Off) {
  if (CurDAG->isBaseWithConstantOffset(Addr)) {
    Off = cast<ConstantSDNode>(Addr.getOperand(1))->getSExtValue();
    if (isInt<16>(Off)) {
      Base = Addr.getOperand(0);
      return true;
    }
  }
  Base = Addr;
  Off = 0;
  return false;
}

static bool isAbsolute(SDValue Base) {
  return Base.getOpcode() == DSCISD::Wrapper ||
         Base.getOpcode() == ISD::Constant;
}

bool DSCDAGToDAGISel::SelectAddrFI(SDValue Addr, SDValue &Base, SDValue &Off) {
  SDValue B;
  int64_t O;
  splitOffset(Addr, B, O);
  auto *FIN = dyn_cast<FrameIndexSDNode>(B);
  if (!FIN)
    return false;
  SDLoc DL(Addr);
  Base = CurDAG->getTargetFrameIndex(FIN->getIndex(), MVT::i32);
  Off = CurDAG->getSignedTargetConstant(O, DL, MVT::i32);
  return true;
}

bool DSCDAGToDAGISel::SelectAddrW(SDValue Addr, SDValue &Base, SDValue &Off) {
  SDValue B;
  int64_t O;
  if (splitOffset(Addr, B, O) && (O & 1)) {
    B = Addr;
    O = 0;
  }
  if (isa<FrameIndexSDNode>(B) || isAbsolute(B))
    return false;
  SDLoc DL(Addr);
  // (w << 1): w is already a word address (DSCWordAddr).
  if (B.getOpcode() == ISD::SHL && isa<ConstantSDNode>(B.getOperand(1)) &&
      B.getConstantOperandVal(1) == 1)
    Base = B.getOperand(0);
  else
    Base = SDValue(CurDAG->getMachineNode(DSC::LSRA, DL, MVT::i32, B), 0);
  Off = CurDAG->getSignedTargetConstant(O / 2, DL, MVT::i32);
  return true;
}

bool DSCDAGToDAGISel::SelectAddrB(SDValue Addr, SDValue &Base, SDValue &Off) {
  SDValue B;
  int64_t O;
  splitOffset(Addr, B, O);
  if (isAbsolute(B))
    return false;
  Base = B;
  Off = CurDAG->getSignedTargetConstant(O, SDLoc(Addr), MVT::i32);
  return true;
}

bool DSCDAGToDAGISel::selectAbs(SDValue Addr, SDValue &Out, bool Word) {
  SDValue B;
  int64_t O;
  splitOffset(Addr, B, O);
  SDLoc DL(Addr);
  if (auto *C = dyn_cast<ConstantSDNode>(B)) {
    int64_t A = C->getSExtValue() + O;
    if (Word && (A & 1))
      return false;
    Out = CurDAG->getSignedTargetConstant(Word ? A / 2 : A, DL, MVT::i32);
    return true;
  }
  if (B.getOpcode() != DSCISD::Wrapper)
    return false;
  auto *GA = dyn_cast<GlobalAddressSDNode>(B.getOperand(0));
  if (!GA || GA->getTargetFlags() != DSCII::MO_BYTE)
    return false;
  int64_t A = GA->getOffset() + O;
  if (Word && (A & 1))
    return false;
  Out = CurDAG->getTargetGlobalAddress(GA->getGlobal(), DL, MVT::i32,
                                       Word ? A / 2 : A,
                                       Word ? DSCII::MO_NO_FLAG
                                            : DSCII::MO_BYTE);
  return true;
}

void DSCDAGToDAGISel::Select(SDNode *Node) {
  if (Node->isMachineOpcode()) {
    Node->setNodeId(-1);
    return;
  }

  if (Node->getOpcode() == ISD::FrameIndex) {
    SDLoc DL(Node);
    int FI = cast<FrameIndexSDNode>(Node)->getIndex();
    CurDAG->SelectNodeTo(Node, DSC::FRMADDR, MVT::i32,
                         CurDAG->getTargetFrameIndex(FI, MVT::i32),
                         CurDAG->getTargetConstant(0, DL, MVT::i32));
    return;
  }

  SelectCode(Node);
}
