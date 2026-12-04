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
#include "llvm/Support/KnownBits.h"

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
  bool SelectAddrWN(SDValue Addr, SDValue &Base, SDValue &Idx);
  bool SelectAddrLN(SDValue Addr, SDValue &Base, SDValue &Idx);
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

// (w + d) << 1 with neither a constant: X:(Rn+N), w in Rn, d in N
// (DSCWordAddr: an access at a loop-invariant distance d from the word-address
// induction variable w).
static bool isAddrWN(SDValue Addr, SDValue &W, SDValue &D) {
  if (Addr.getOpcode() != ISD::SHL || !isa<ConstantSDNode>(Addr.getOperand(1)) ||
      Addr.getConstantOperandVal(1) != 1)
    return false;
  SDValue S = Addr.getOperand(0);
  if (S.getOpcode() != ISD::ADD || isa<ConstantSDNode>(S.getOperand(0)) ||
      isa<ConstantSDNode>(S.getOperand(1)))
    return false;
  W = S.getOperand(0);
  D = S.getOperand(1);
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

bool DSCDAGToDAGISel::SelectAddrWN(SDValue Addr, SDValue &Base, SDValue &Idx) {
  return isAddrWN(Addr, Base, Idx);
}

// Longs: (w + (n << 1)) << 1, X:(Rn+N) with n in N (the hardware doubles N).
bool DSCDAGToDAGISel::SelectAddrLN(SDValue Addr, SDValue &Base, SDValue &Idx) {
  SDValue W, D;
  if (!isAddrWN(Addr, W, D))
    return false;
  if (D.getOpcode() != ISD::SHL && W.getOpcode() == ISD::SHL)
    std::swap(W, D);
  if (D.getOpcode() != ISD::SHL || !isa<ConstantSDNode>(D.getOperand(1)) ||
      D.getConstantOperandVal(1) != 1)
    return false;
  Base = W;
  Idx = D.getOperand(0);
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

  // Saturation pseudos: a 16-bit result and the accumulator they use on
  // the way (DSCInstrInfo.td).
  unsigned SatOpc = 0;
  switch (Node->getOpcode()) {
  case ISD::SADDSAT: SatOpc = DSC::SADDSAT16P; break;
  case ISD::SSUBSAT: SatOpc = DSC::SSUBSAT16P; break;
  case DSCISD::SAT16: SatOpc = DSC::SAT16P; break;
  }
  if (SatOpc && Node->getValueType(0) == MVT::i16) {
    SmallVector<SDValue, 2> Ops(Node->op_begin(), Node->op_end());
    SDNode *M = CurDAG->getMachineNode(SatOpc, SDLoc(Node), MVT::i16, MVT::i32, Ops);
    ReplaceUses(SDValue(Node, 0), SDValue(M, 0));
    CurDAG->RemoveDeadNode(Node);
    return;
  }

  SelectCode(Node);
}
