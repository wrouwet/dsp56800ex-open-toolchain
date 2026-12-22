//===-- DSCISelLowering.cpp - DSC DAG Lowering Implementation -------------===//
//
// Part of the LLVM Project, under the Apache License v2.0 with LLVM Exceptions.
// See https://llvm.org/LICENSE.txt for license information.
// SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
//
//===----------------------------------------------------------------------===//

#include "DSCISelLowering.h"
#include "DSC.h"
#include "DSCSubtarget.h"
#include "llvm/CodeGen/CallingConvLower.h"
#include "llvm/CodeGen/MachineFrameInfo.h"
#include "llvm/CodeGen/MachineFunction.h"
#include "llvm/CodeGen/MachineInstrBuilder.h"
#include "llvm/CodeGen/MachineRegisterInfo.h"
#include "llvm/IR/CFG.h"
#include "llvm/IR/Function.h"
#include "llvm/Support/CommandLine.h"
#include "llvm/Support/ErrorHandling.h"

using namespace llvm;

#define DEBUG_TYPE "dsc-lower"

#define GET_CALLING_CONV_IMPL
#include "DSCGenCallingConv.inc"

DSCTargetLowering::DSCTargetLowering(const TargetMachine &TM,
                                     const DSCSubtarget &STI)
    : TargetLowering(TM, STI) {
  addRegisterClass(MVT::i16, &DSC::DR16RegClass);
  addRegisterClass(MVT::i32, &DSC::ACCRegClass);
  if (STI.hasEFPU())
    addRegisterClass(MVT::f32, &DSC::FPRRegClass);
  computeRegisterProperties(STI.getRegisterInfo());

  setStackPointerRegisterToSaveRestore(DSC::SP);
  // No atomic instructions: AtomicExpand turns every atomic operation into
  // a sized __atomic_* call (runtime/atomic.c, interrupts masked).
  setMaxAtomicSizeInBitsSupported(0);
  setOperationAction(ISD::ATOMIC_FENCE, MVT::Other, Custom);
  setBooleanContents(ZeroOrOneBooleanContent);
  setBooleanVectorContents(ZeroOrOneBooleanContent);

  for (MVT VT : {MVT::i16, MVT::i32})
    for (auto Ext : {ISD::EXTLOAD, ISD::SEXTLOAD, ISD::ZEXTLOAD})
      setLoadExtAction(Ext, VT, MVT::i1, Promote);
  for (auto Ext : {ISD::EXTLOAD, ISD::SEXTLOAD, ISD::ZEXTLOAD}) {
    setLoadExtAction(Ext, MVT::i32, MVT::i8, Expand);
    setLoadExtAction(Ext, MVT::i32, MVT::i16, Expand);
  }
  setTruncStoreAction(MVT::i32, MVT::i16, Expand);
  setTruncStoreAction(MVT::i32, MVT::i8, Expand);

  setOperationAction(ISD::GlobalAddress, MVT::i32, Custom);
  setOperationAction(ISD::ExternalSymbol, MVT::i32, Custom);
  setOperationAction(ISD::BlockAddress, MVT::i32, Custom);
  // Jump tables: .long code labels in .rodata; BR_JT expands to a load of
  // the entry and an indirect branch (JMP (N)).
  setOperationAction(ISD::JumpTable, MVT::i32, Custom);
  setOperationAction(ISD::BR_JT, MVT::Other, Expand);
  setOperationAction(ISD::BRCOND, MVT::Other, Expand);

  for (MVT VT : {MVT::i16, MVT::i32}) {
    setOperationAction(ISD::BR_CC, VT, Custom);
    setOperationAction(ISD::SELECT_CC, VT, Custom);
    setOperationAction(ISD::SETCC, VT, Expand);
    setOperationAction(ISD::SELECT, VT, Expand);

    setOperationAction(ISD::MUL, VT, Legal);    // IMPY.W / IMPY32
    setOperationAction(ISD::SDIV, VT, LibCall);
    setOperationAction(ISD::UDIV, VT, LibCall);
    setOperationAction(ISD::SREM, VT, LibCall);
    setOperationAction(ISD::UREM, VT, LibCall);
    for (auto Op : {ISD::MULHS, ISD::MULHU, ISD::SMUL_LOHI, ISD::UMUL_LOHI,
                    ISD::SDIVREM, ISD::UDIVREM, ISD::ROTL, ISD::ROTR,
                    ISD::CTPOP, ISD::CTLZ, ISD::CTTZ, ISD::BSWAP,
                    ISD::BITREVERSE, ISD::SHL_PARTS, ISD::SRA_PARTS,
                    ISD::SRL_PARTS})
      setOperationAction(Op, VT, Expand);
  }
  // IMPY64 / IMPY64UU (MULHS / MULHU i32 expand to these).
  setOperationAction(ISD::SMUL_LOHI, MVT::i32, Legal);
  setOperationAction(ISD::UMUL_LOHI, MVT::i32, Legal);
  // Q31 multiplies written in C (high half of a 64-bit product): MPY32,
  // MPY64, MAC32.
  setTargetDAGCombine(ISD::TRUNCATE);
  setTargetDAGCombine(ISD::ADD);
  setOperationAction(ISD::ABS, MVT::i32, Legal);
  // 16-bit saturating add / subtract: selected as SADDSAT16P / SSUBSAT16P.
  setOperationAction(ISD::SADDSAT, MVT::i16, Legal);
  setOperationAction(ISD::SSUBSAT, MVT::i16, Legal);
  // Leading zeros with CLB (ctlz, and cttz / ctlz defined at 0 from it).
  setOperationAction(ISD::CTLZ_ZERO_POISON, MVT::i16, Custom);
  setOperationAction(ISD::CTLZ_ZERO_POISON, MVT::i32, Custom);
  // 64-bit add / subtract with the carry flag (ADC / SBC).
  for (auto Op : {ISD::ADDC, ISD::ADDE, ISD::SUBC, ISD::SUBE})
    setOperationAction(Op, MVT::i32, Legal);
  // Keyed by the narrow type: i8 and i16 have patterns for both widths.
  setOperationAction(ISD::SIGN_EXTEND_INREG, MVT::i1, Expand);

  setOperationAction(ISD::DYNAMIC_STACKALLOC, MVT::i32, Custom);
  setOperationAction(ISD::STACKSAVE, MVT::Other, Custom);
  setOperationAction(ISD::STACKRESTORE, MVT::Other, Custom);
  setOperationAction(ISD::VASTART, MVT::Other, Custom);
  setOperationAction(ISD::VAARG, MVT::Other, Custom);
  setOperationAction(ISD::VAEND, MVT::Other, Expand);
  setOperationAction(ISD::VACOPY, MVT::Other, Expand);

  setMaxAtomicSizeInBitsSupported(0);

  if (STI.hasEFPU()) {
    // Loads and stores are legal: FSMLD.L / FSMST.L through a register or
    // the frame, the integer path for absolute and X:(Rn+N) addresses
    // (DSCInstrInfo.td).
    setOperationAction(ISD::ConstantFP, MVT::f32, Custom);
    setOperationAction(ISD::BR_CC, MVT::f32, Custom);
    setOperationAction(ISD::SELECT_CC, MVT::f32, Custom);
    setOperationAction(ISD::SETCC, MVT::f32, Expand);
    setOperationAction(ISD::SELECT, MVT::f32, Expand);
    for (auto CC : {ISD::SETO, ISD::SETUO})
      setCondCodeAction(CC, MVT::f32, Expand);
    // FSCFSI / FSCFUI / FSCTSIZ / FSCTUIZ work on 32 bits.
    for (auto Op : {ISD::SINT_TO_FP, ISD::UINT_TO_FP, ISD::FP_TO_SINT,
                    ISD::FP_TO_UINT})
      setOperationAction(Op, MVT::i16, Promote);
    setOperationAction(ISD::FMINNUM, MVT::f32, Legal);
    setOperationAction(ISD::FMAXNUM, MVT::f32, Legal);
    for (auto Op : {ISD::FREM, ISD::FPOW, ISD::FSIN, ISD::FCOS, ISD::FEXP,
                    ISD::FEXP2, ISD::FLOG, ISD::FLOG2, ISD::FLOG10, ISD::FMA,
                    ISD::FCEIL, ISD::FFLOOR, ISD::FTRUNC, ISD::FRINT,
                    ISD::FNEARBYINT, ISD::FROUND, ISD::FROUNDEVEN,
                    ISD::FSINCOS})
      setOperationAction(Op, MVT::f32, Expand);
    setOperationAction(ISD::FCOPYSIGN, MVT::f32, Expand);
    // Half precision (__fp16, _Float16 storage and conversions): FSCFH /
    // FSCTH; f16 loads and stores go through 16-bit integers.
    setOperationAction(ISD::FP16_TO_FP, MVT::f32, Custom);
    setOperationAction(ISD::FP_TO_FP16, MVT::f32, Custom);
    setLoadExtAction(ISD::EXTLOAD, MVT::f32, MVT::f16, Expand);
    setTruncStoreAction(MVT::f32, MVT::f16, Expand);
  }
}

bool DSCTargetLowering::isFPImmLegal(const APFloat &Imm, EVT VT,
                                     bool ForCodeSize) const {
  return false;
}

// (i32)(((i64)a * b) >> 31)            -> MULFR  (MPY64, high half)
// (i32)(((i64)a * b + 2^30) >> 31)     -> MULFRR (MPY32, rounded half up)
// with a and b known to fit in 32 signed bits. MPY64's high half is the high
// 32 bits of the fractional product 2ab (64-bit, wrapping), which are bits
// 31..62 of ab: exactly the truncated C result. MPY32 with OMR.R set (crt0)
// adds 2^31 to 2ab before taking them: the C idiom with + 2^30 (measured,
// tests/c/t_frac32.c, including -2^31 * -2^31).
// The same one size down: (i16)(((i32)a * b [+ 2^14]) >> 15) with a and b
// fitting in 16 signed bits -> MPYFR / MPYFRR (MPY / MPYR, high half).
// (i16) clamp(x, -32768, 32767) for an i32 x that fits in 20 signed bits
// (smin/smax in either order) -> SAT16 (SXT.L, ASL16, SAT).
static SDValue combineSat16(SDNode *N, SelectionDAG &DAG) {
  SDValue X = N->getOperand(0);
  if (X.getValueType() != MVT::i32)
    return SDValue();
  auto Clamp = [](SDValue V, unsigned Opc, int64_t K, SDValue &In) {
    if (V.getOpcode() != Opc)
      return false;
    auto *C = dyn_cast<ConstantSDNode>(V.getOperand(1));
    if (!C || C->getSExtValue() != K)
      return false;
    In = V.getOperand(0);
    return true;
  };
  SDValue Mid, In;
  if (!((Clamp(X, ISD::SMIN, 32767, Mid) && Clamp(Mid, ISD::SMAX, -32768, In)) ||
        (Clamp(X, ISD::SMAX, -32768, Mid) && Clamp(Mid, ISD::SMIN, 32767, In))))
    return SDValue();
  if (DAG.ComputeNumSignBits(In) < 13)
    return SDValue();
  return DAG.getNode(DSCISD::SAT16, SDLoc(N), MVT::i16, In);
}

// &global[x] for 16- and 32-bit elements: (G*2 + (x << k)) is
// ((G + (x << (k-1))) << 1), with G the global's word address. Loads and
// stores through it then take X:(Rn+N) (Rn = G, N = x) instead of forming
// the byte address and shifting it back (table lookups).
static cl::opt<bool> GlobalIndex("dsc-global-index", cl::init(true), cl::Hidden,
                                 cl::desc("Address global arrays as X:(Rn+N)"));

static SDValue combineGlobalIndex(SDNode *N, SelectionDAG &DAG) {
  if (!GlobalIndex || N->getValueType(0) != MVT::i32)
    return SDValue();
  for (unsigned i = 0; i < 2; ++i) {
    SDValue G = N->getOperand(i), S = N->getOperand(1 - i);
    if (G.getOpcode() != DSCISD::Wrapper || S.getOpcode() != ISD::SHL)
      continue;
    auto *GA = dyn_cast<GlobalAddressSDNode>(G.getOperand(0));
    auto *K = dyn_cast<ConstantSDNode>(S.getOperand(1));
    if (!GA || !K || GA->getTargetFlags() != DSCII::MO_BYTE || (GA->getOffset() & 1) ||
        K->getZExtValue() < 1 || K->getZExtValue() > 2)
      continue;
    SDLoc DL(N);
    SDValue W = DAG.getNode(DSCISD::Wrapper, DL, MVT::i32,
                            DAG.getTargetGlobalAddress(GA->getGlobal(), DL, MVT::i32,
                                                       GA->getOffset() / 2));
    SDValue X = S.getOperand(0);
    // A 16-bit index zero-extended (or any-extended: the high bits are
    // don't-care), possibly masked to 16 bits, goes straight to N (moveu.w).
    auto Ext16 = [](SDValue V) {
      return (V.getOpcode() == ISD::ZERO_EXTEND || V.getOpcode() == ISD::ANY_EXTEND) &&
             V.getOperand(0).getValueType() == MVT::i16;
    };
    if (Ext16(X)) {
      X = DAG.getNode(DSCISD::ZXTAGU, DL, MVT::i32, X.getOperand(0));
    } else if (X.getOpcode() == ISD::AND && isa<ConstantSDNode>(X.getOperand(1)) &&
               X.getConstantOperandVal(1) <= 0xFFFF && Ext16(X.getOperand(0))) {
      SDValue Y = DAG.getNode(ISD::AND, DL, MVT::i16, X.getOperand(0).getOperand(0),
                              DAG.getConstant(X.getConstantOperandVal(1), DL, MVT::i16));
      X = DAG.getNode(DSCISD::ZXTAGU, DL, MVT::i32, Y);
    }
    if (K->getZExtValue() == 2)
      X = DAG.getNode(ISD::SHL, DL, MVT::i32, X, DAG.getShiftAmountConstant(1, MVT::i32, DL));
    SDValue Sum = DAG.getNode(ISD::ADD, DL, MVT::i32, W, X);
    return DAG.getNode(ISD::SHL, DL, MVT::i32, Sum, DAG.getShiftAmountConstant(1, MVT::i32, DL));
  }
  return SDValue();
}

SDValue DSCTargetLowering::PerformDAGCombine(SDNode *N, DAGCombinerInfo &DCI) const {
  SelectionDAG &DAG = DCI.DAG;
  if (N->getOpcode() == ISD::ADD)
    return combineGlobalIndex(N, DAG);
  if (N->getOpcode() != ISD::TRUNCATE)
    return SDValue();
  if (N->getValueType(0) == MVT::i16)
    if (SDValue S = combineSat16(N, DAG))
      return S;
  bool Q15 = N->getValueType(0) == MVT::i16;
  if (!Q15 && N->getValueType(0) != MVT::i32)
    return SDValue();
  MVT Wide = Q15 ? MVT::i32 : MVT::i64;
  unsigned Bits = Q15 ? 16 : 32;
  SDValue Sh = N->getOperand(0);
  if (Sh.getValueType() != Wide ||
      (Sh.getOpcode() != ISD::SRA && Sh.getOpcode() != ISD::SRL))
    return SDValue();
  auto *Amt = dyn_cast<ConstantSDNode>(Sh.getOperand(1));
  if (!Amt || Amt->getZExtValue() != Bits - 1)
    return SDValue();
  SDValue X = Sh.getOperand(0);
  bool Round = false;
  if (X.getOpcode() == ISD::ADD) {
    SDValue P = X.getOperand(0), K = X.getOperand(1);
    if (isa<ConstantSDNode>(P))
      std::swap(P, K);
    auto *KC = dyn_cast<ConstantSDNode>(K);
    if (!KC || KC->getSExtValue() != (int64_t(1) << (Bits - 2)))
      return SDValue();
    X = P;
    Round = true;
  }
  if (X.getOpcode() != ISD::MUL)
    return SDValue();
  SDValue A = X.getOperand(0), B = X.getOperand(1);
  if (DAG.ComputeNumSignBits(A) <= Bits || DAG.ComputeNumSignBits(B) <= Bits)
    return SDValue();
  SDLoc DL(N);
  MVT Narrow = Q15 ? MVT::i16 : MVT::i32;
  A = DAG.getNode(ISD::TRUNCATE, DL, Narrow, A);
  B = DAG.getNode(ISD::TRUNCATE, DL, Narrow, B);
  unsigned Opc = Q15 ? (Round ? DSCISD::MPYFRR : DSCISD::MPYFR)
                     : (Round ? DSCISD::MULFRR : DSCISD::MULFR);
  return DAG.getNode(Opc, DL, Narrow, A, B);
}

// ctlz_zero_poison(x) = CLB(x >> 1): the logical shift makes the top bit zero
// and adds one leading zero, which cancels CLB's "minus one" (x = 1 gives
// CLB(0) = 31 for an accumulator). A 16-bit register holding 0 also gives
// 31 (tests/c/t_clb.c), so the 16-bit count is masked to 15.
static SDValue lowerCTLZ(SDValue Op, SelectionDAG &DAG) {
  SDLoc DL(Op);
  EVT VT = Op.getValueType();
  SDValue X = DAG.getNode(ISD::SRL, DL, VT, Op.getOperand(0),
                          DAG.getShiftAmountConstant(1, VT, DL));
  SDValue C = DAG.getNode(DSCISD::CLB, DL, MVT::i16, X);
  if (VT == MVT::i16)
    return DAG.getNode(ISD::AND, DL, VT, C, DAG.getConstant(15, DL, VT));
  return DAG.getNode(ISD::ZERO_EXTEND, DL, VT, C);
}

SDValue DSCTargetLowering::LowerOperation(SDValue Op, SelectionDAG &DAG) const {
  switch (Op.getOpcode()) {
  case ISD::CTLZ_ZERO_POISON:
    return lowerCTLZ(Op, DAG);
  case ISD::GlobalAddress:
    return LowerGlobalAddress(Op, DAG);
  case ISD::ExternalSymbol:
    return LowerExternalSymbol(Op, DAG);
  case ISD::JumpTable: {
    // The table is data in X memory: a byte address, like other data.
    auto *JT = cast<JumpTableSDNode>(Op);
    SDValue T = DAG.getTargetJumpTable(JT->getIndex(), MVT::i32, DSCII::MO_BYTE);
    return DAG.getNode(DSCISD::Wrapper, SDLoc(Op), MVT::i32, T);
  }
  case ISD::BlockAddress: {
    // Labels as values (computed goto): P word addresses.
    auto *BA = cast<BlockAddressSDNode>(Op);
    SDValue T = DAG.getTargetBlockAddress(BA->getBlockAddress(), MVT::i32,
                                          BA->getOffset());
    return DAG.getNode(DSCISD::Wrapper, SDLoc(Op), MVT::i32, T);
  }
  case ISD::ConstantFP: {
    // A float constant: its bit pattern loaded as an integer, then FSPLD.
    APInt Bits = cast<ConstantFPSDNode>(Op)->getValueAPF().bitcastToAPInt();
    SDLoc DL(Op);
    return DAG.getNode(ISD::BITCAST, DL, MVT::f32,
                       DAG.getConstant(Bits, DL, MVT::i32));
  }
  case ISD::FP16_TO_FP: {
    // The half's bits zero-extended into an F register, then FSCFH.
    SDLoc DL(Op);
    SDValue W = DAG.getZExtOrTrunc(Op.getOperand(0), DL, MVT::i32);
    return DAG.getNode(DSCISD::FCFH, DL, MVT::f32,
                       DAG.getNode(ISD::BITCAST, DL, MVT::f32, W));
  }
  case ISD::FP_TO_FP16: {
    // FSCTH leaves the half in the low 16 bits (the upper half cleared).
    SDLoc DL(Op);
    SDValue R = DAG.getNode(DSCISD::FCTH, DL, MVT::f32, Op.getOperand(0));
    return DAG.getZExtOrTrunc(DAG.getNode(ISD::BITCAST, DL, MVT::i32, R), DL,
                              Op.getValueType());
  }
  case ISD::BR_CC:
    return LowerBR_CC(Op, DAG);
  case ISD::SELECT_CC:
    return LowerSELECT_CC(Op, DAG);
  case ISD::VASTART:
    return LowerVASTART(Op, DAG);
  case ISD::DYNAMIC_STACKALLOC:
    return LowerDYNAMIC_STACKALLOC(Op, DAG);
  case ISD::ATOMIC_FENCE:
    // One core: a fence only has to stop the compiler moving memory accesses.
    return DAG.getNode(ISD::MEMBARRIER, SDLoc(Op), MVT::Other, Op.getOperand(0));
  case ISD::STACKSAVE: {
    SDLoc DL(Op);
    SDNode *N = DAG.getMachineNode(DSC::RDSP, DL, MVT::i32, MVT::Other,
                                   Op.getOperand(0));
    return DAG.getMergeValues({SDValue(N, 0), SDValue(N, 1)}, DL);
  }
  case ISD::STACKRESTORE:
    return SDValue(DAG.getMachineNode(DSC::WRSP, SDLoc(Op), MVT::Other,
                                      Op.getOperand(1), Op.getOperand(0)),
                   0);
  case ISD::VAARG:
    return LowerVAARG(Op, DAG);
  default:
    llvm_unreachable("unimplemented operation");
  }
}

SDValue DSCTargetLowering::LowerGlobalAddress(SDValue Op,
                                              SelectionDAG &DAG) const {
  auto *GA = cast<GlobalAddressSDNode>(Op);
  const GlobalValue *GV = GA->getGlobal();
  // Data pointers are byte addresses; code addresses are P-space words.
  unsigned Flag =
      GV->getValueType()->isFunctionTy() ? DSCII::MO_NO_FLAG : DSCII::MO_BYTE;
  SDLoc DL(Op);
  SDValue Result = DAG.getTargetGlobalAddress(GV, DL, MVT::i32,
                                              GA->getOffset(), Flag);
  return DAG.getNode(DSCISD::Wrapper, DL, MVT::i32, Result);
}

SDValue DSCTargetLowering::LowerExternalSymbol(SDValue Op,
                                               SelectionDAG &DAG) const {
  SDLoc DL(Op);
  const char *Sym = cast<ExternalSymbolSDNode>(Op)->getSymbol();
  SDValue Result = DAG.getTargetExternalSymbol(Sym, MVT::i32);
  return DAG.getNode(DSCISD::Wrapper, DL, MVT::i32, Result);
}

static DSCCC::CondCodes getDSCCondCode(ISD::CondCode CC) {
  switch (CC) {
  default:
    llvm_unreachable("Invalid integer condition!");
  case ISD::SETEQ:
    return DSCCC::COND_EQ;
  case ISD::SETNE:
    return DSCCC::COND_NE;
  case ISD::SETLT:
    return DSCCC::COND_LT;
  case ISD::SETLE:
    return DSCCC::COND_LE;
  case ISD::SETGT:
    return DSCCC::COND_GT;
  case ISD::SETGE:
    return DSCCC::COND_GE;
  case ISD::SETULT:
    return DSCCC::COND_CS;
  case ISD::SETULE:
    return DSCCC::COND_LS;
  case ISD::SETUGT:
    return DSCCC::COND_HI;
  case ISD::SETUGE:
    return DSCCC::COND_CC;
  }
}

// Emit a compare of LHS against RHS; returns the glue and sets TargetCC.
// HI and LS (unsigned > and <=) only work with OMR.CM set (manual A-57),
// which we leave clear like NXP's startup does: rewrite them into CC/CS.
// Float compares (EFPU): FSCMPEQ sets Z when equal, FSCMPGT clears Z when
// greater, FSCMPLT sets N when less (V cleared). Unordered and ordered
// predicates are the same: EFPU results are never NaN, and NaN patterns
// compare as numbers.
static SDValue emitFCMP(SDValue LHS, SDValue RHS, SDValue &TargetCC,
                        ISD::CondCode CC, const SDLoc &DL, SelectionDAG &DAG) {
  unsigned Opc;
  DSCCC::CondCodes Cond;
  switch (CC) {
  default:
    llvm_unreachable("unexpected float condition");
  case ISD::SETEQ: case ISD::SETOEQ: case ISD::SETUEQ:
    Opc = DSCISD::FCMPEQ, Cond = DSCCC::COND_EQ;
    break;
  case ISD::SETNE: case ISD::SETONE: case ISD::SETUNE:
    Opc = DSCISD::FCMPEQ, Cond = DSCCC::COND_NE;
    break;
  case ISD::SETGT: case ISD::SETOGT: case ISD::SETUGT:
    Opc = DSCISD::FCMPGT, Cond = DSCCC::COND_NE;
    break;
  case ISD::SETLE: case ISD::SETOLE: case ISD::SETULE:
    Opc = DSCISD::FCMPGT, Cond = DSCCC::COND_EQ;
    break;
  case ISD::SETLT: case ISD::SETOLT: case ISD::SETULT:
    Opc = DSCISD::FCMPLT, Cond = DSCCC::COND_LT;
    break;
  case ISD::SETGE: case ISD::SETOGE: case ISD::SETUGE:
    Opc = DSCISD::FCMPLT, Cond = DSCCC::COND_GE;
    break;
  }
  TargetCC = DAG.getConstant(Cond, DL, MVT::i16);
  return DAG.getNode(Opc, DL, MVT::Glue, LHS, RHS);
}

static SDValue emitCMP(SDValue LHS, SDValue RHS, SDValue &TargetCC,
                       ISD::CondCode CC, const SDLoc &DL, SelectionDAG &DAG) {
  if (LHS.getValueType() == MVT::f32)
    return emitFCMP(LHS, RHS, TargetCC, CC, DL, DAG);
  if (isa<ConstantSDNode>(LHS) && !isa<ConstantSDNode>(RHS)) {
    std::swap(LHS, RHS);
    CC = ISD::getSetCCSwappedOperands(CC);
  }
  if (CC == ISD::SETUGT || CC == ISD::SETULE) {
    auto *C = dyn_cast<ConstantSDNode>(RHS);
    if (C && !C->isAllOnes()) {
      // x > c  ==  x >= c+1;  x <= c  ==  x < c+1
      RHS = DAG.getConstant(C->getAPIntValue() + 1, DL, RHS.getValueType());
      CC = CC == ISD::SETUGT ? ISD::SETUGE : ISD::SETULT;
    } else {
      std::swap(LHS, RHS);
      CC = ISD::getSetCCSwappedOperands(CC); // UGT -> ULT, ULE -> UGE
    }
  }
  // (x & m) == 0 / != 0 and (x & m) == m / != m on 16 bits: BFTSTL /
  // BFTSTH set C when the masked bits are all clear / all set, with no copy
  // of x to mask (and on memory, no load).
  if ((CC == ISD::SETEQ || CC == ISD::SETNE) && LHS.getOpcode() == ISD::AND &&
      LHS.getValueType() == MVT::i16 && LHS.hasOneUse())
    if (auto *M = dyn_cast<ConstantSDNode>(LHS.getOperand(1)))
      if (auto *K = dyn_cast<ConstantSDNode>(RHS)) {
        unsigned Opc = 0;
        if (K->isZero())
          Opc = DSCISD::BFTSTL;
        else if (K->getZExtValue() == M->getZExtValue())
          Opc = DSCISD::BFTSTH;
        if (Opc && !M->isZero()) {
          TargetCC = DAG.getConstant(
              CC == ISD::SETEQ ? DSCCC::COND_CS : DSCCC::COND_CC, DL, MVT::i16);
          SDValue Mask = DAG.getTargetConstant(M->getZExtValue(), DL, MVT::i16);
          return DAG.getNode(Opc, DL, MVT::Glue, LHS.getOperand(0), Mask);
        }
      }
  TargetCC = DAG.getConstant(getDSCCondCode(CC), DL, MVT::i16);
  return DAG.getNode(DSCISD::CMP, DL, MVT::Glue, LHS, RHS);
}

SDValue DSCTargetLowering::LowerBR_CC(SDValue Op, SelectionDAG &DAG) const {
  SDValue Chain = Op.getOperand(0);
  ISD::CondCode CC = cast<CondCodeSDNode>(Op.getOperand(1))->get();
  SDValue LHS = Op.getOperand(2);
  SDValue RHS = Op.getOperand(3);
  SDValue Dest = Op.getOperand(4);
  SDLoc DL(Op);

  SDValue TargetCC;
  SDValue Glue = emitCMP(LHS, RHS, TargetCC, CC, DL, DAG);
  return DAG.getNode(DSCISD::BR_CC, DL, MVT::Other, Chain, Dest, TargetCC,
                     Glue);
}

// A float constant, before or after LowerOperation's ConstantFP (a
// bitcast of its bit pattern).
static bool getFPConst(SDValue V, APFloat &F) {
  if (auto *C = dyn_cast<ConstantFPSDNode>(V)) {
    F = C->getValueAPF();
    return true;
  }
  if (V.getOpcode() == ISD::BITCAST && V.getValueType() == MVT::f32)
    if (auto *C = dyn_cast<ConstantSDNode>(V.getOperand(0))) {
      F = APFloat(APFloat::IEEEsingle(), APInt(32, C->getZExtValue()));
      return true;
    }
  return false;
}

static bool isNonZeroFPConst(SDValue V) {
  APFloat F(0.0f);
  return getFPConst(V, F) && !F.isZero() && !F.isNaN();
}

// Clamps against constants as FSMAX / FSMIN instead of a compare and an
// integer select: x < c ? c : x is max(x, c), x > c ? c : x min(x, c)
// (and the forms with the other arm or operand order), and the nested
// x > c ? c : max(x, d) with d <= c is min(max(x, d), c) (likewise for
// max of a min). The same bits as the select: with c and d not +-0,
// equal values have equal bit patterns, so ties don't matter; EFPU
// arithmetic produces no NaNs (an x holding a NaN pattern gives c).
static SDValue lowerFPClamp(SDValue LHS, SDValue RHS, SDValue TrueV,
                            SDValue FalseV, ISD::CondCode CC, const SDLoc &DL,
                            SelectionDAG &DAG) {
  if (!isNonZeroFPConst(RHS)) {
    if (!isNonZeroFPConst(LHS))
      return SDValue();
    std::swap(LHS, RHS);                        // x OP c
    CC = ISD::getSetCCSwappedOperands(CC);
  }
  bool Less;
  switch (CC) {
  case ISD::SETOLT: case ISD::SETOLE: case ISD::SETULT: case ISD::SETULE:
  case ISD::SETLT: case ISD::SETLE:
    Less = true;
    break;
  case ISD::SETOGT: case ISD::SETOGE: case ISD::SETUGT: case ISD::SETUGE:
  case ISD::SETGT: case ISD::SETGE:
    Less = false;
    break;
  default:
    return SDValue();
  }
  // x < c ? c : x is the larger, x < c ? x : c the smaller.
  if (TrueV == RHS && FalseV == LHS)
    return DAG.getNode(Less ? ISD::FMAXNUM : ISD::FMINNUM, DL, MVT::f32, LHS,
                       RHS);
  if (TrueV == LHS && FalseV == RHS)
    return DAG.getNode(Less ? ISD::FMINNUM : ISD::FMAXNUM, DL, MVT::f32, LHS,
                       RHS);
  // x > c ? c : max(x, d), d <= c: min(max(x, d), c); x < c ? c : min(x, d),
  // d >= c: max(min(x, d), c).
  unsigned Inner = Less ? ISD::FMINNUM : ISD::FMAXNUM;
  // The legalizer reaches the outer select first: lower the inner one here
  // (getNode gives the same node when the legalizer gets to it).
  if (FalseV.getOpcode() == ISD::SELECT_CC && FalseV.getValueType() == MVT::f32 &&
      FalseV.getOperand(0).getValueType() == MVT::f32)
    if (SDValue M = lowerFPClamp(
            FalseV.getOperand(0), FalseV.getOperand(1), FalseV.getOperand(2),
            FalseV.getOperand(3),
            cast<CondCodeSDNode>(FalseV.getOperand(4))->get(), DL, DAG))
      FalseV = M;
  if (TrueV != RHS || FalseV.getOpcode() != Inner)
    return SDValue();
  SDValue D;
  if (FalseV.getOperand(0) == LHS)
    D = FalseV.getOperand(1);
  else if (FalseV.getOperand(1) == LHS)
    D = FalseV.getOperand(0);
  else
    return SDValue();
  APFloat C(0.0f), DV(0.0f);
  if (!isNonZeroFPConst(D) || !getFPConst(RHS, C) || !getFPConst(D, DV))
    return SDValue();
  APFloat::cmpResult R = DV.compare(C);
  if (R != APFloat::cmpEqual &&
      R != (Less ? APFloat::cmpGreaterThan : APFloat::cmpLessThan))
    return SDValue();
  return DAG.getNode(Less ? ISD::FMAXNUM : ISD::FMINNUM, DL, MVT::f32, FalseV,
                     RHS);
}

SDValue DSCTargetLowering::LowerSELECT_CC(SDValue Op,
                                          SelectionDAG &DAG) const {
  SDValue LHS = Op.getOperand(0);
  SDValue RHS = Op.getOperand(1);
  SDValue TrueV = Op.getOperand(2);
  SDValue FalseV = Op.getOperand(3);
  ISD::CondCode CC = cast<CondCodeSDNode>(Op.getOperand(4))->get();
  SDLoc DL(Op);
  if (Op.getValueType() == MVT::f32 && LHS.getValueType() == MVT::f32)
    if (SDValue M = lowerFPClamp(LHS, RHS, TrueV, FalseV, CC, DL, DAG))
      return M;

  SDValue TargetCC;
  SDValue Glue = emitCMP(LHS, RHS, TargetCC, CC, DL, DAG);
  return DAG.getNode(DSCISD::SELECT_CC, DL, Op.getValueType(), TrueV, FalseV,
                     TargetCC, Glue);
}

//===----------------------------------------------------------------------===//
// Calling convention
//===----------------------------------------------------------------------===//

static const TargetRegisterClass *regClassFor(const CCValAssign &VA) {
  if (VA.getLocVT() == MVT::i16)
    return &DSC::DR16RegClass;
  if (DSC::AGURegClass.contains(VA.getLocReg()))
    return &DSC::AGURegClass;
  return &DSC::ACCRegClass;
}

static SDValue extendForLoc(SDValue Arg, const CCValAssign &VA,
                            const SDLoc &DL, SelectionDAG &DAG) {
  switch (VA.getLocInfo()) {
  default:
    llvm_unreachable("Unknown loc info!");
  case CCValAssign::Full:
    return Arg;
  case CCValAssign::SExt:
    return DAG.getNode(ISD::SIGN_EXTEND, DL, VA.getLocVT(), Arg);
  case CCValAssign::ZExt:
    return DAG.getNode(ISD::ZERO_EXTEND, DL, VA.getLocVT(), Arg);
  case CCValAssign::AExt:
    return DAG.getNode(ISD::ANY_EXTEND, DL, VA.getLocVT(), Arg);
  case CCValAssign::BCvt:
    return DAG.getNode(ISD::BITCAST, DL, VA.getLocVT(), Arg);
  }
}

// The reverse of extendForLoc for a value that arrived in VA's location.
static SDValue fromLoc(SDValue Val, const CCValAssign &VA, const SDLoc &DL,
                       SelectionDAG &DAG) {
  if (VA.getLocInfo() == CCValAssign::BCvt)
    return DAG.getNode(ISD::BITCAST, DL, VA.getValVT(), Val);
  if (VA.getLocInfo() != CCValAssign::Full)
    return DAG.getNode(ISD::TRUNCATE, DL, VA.getValVT(), Val);
  return Val;
}

// Byte offset, relative to the frame base (SP at entry + 1 word), of a
// stack argument at calling-convention offset Off. The caller stores its
// arguments downward from its SP, so after JSR pushes PC and SR the first
// word is at SP_in-2 and an argument of Size bytes at Off ends there.
static int64_t stackArgOffset(int64_t Off, unsigned Size) {
  return -(4 + Off + Size);
}

SDValue DSCTargetLowering::LowerFormalArguments(
    SDValue Chain, CallingConv::ID CallConv, bool IsVarArg,
    const SmallVectorImpl<ISD::InputArg> &Ins, const SDLoc &DL,
    SelectionDAG &DAG, SmallVectorImpl<SDValue> &InVals) const {
  MachineFunction &MF = DAG.getMachineFunction();
  MachineRegisterInfo &RegInfo = MF.getRegInfo();
  SmallVector<CCValAssign, 16> ArgLocs;
  CCState CCInfo(CallConv, IsVarArg, MF, ArgLocs, *DAG.getContext());
  CCInfo.AnalyzeFormalArguments(Ins, IsVarArg ? CC_DSC_VarArg : CC_DSC);

  MachineFrameInfo &MFI = MF.getFrameInfo();
  for (const CCValAssign &VA : ArgLocs) {
    if (VA.isMemLoc()) {
      // Stack arguments sit below the return PC and SR, the first one at
      // SP_in-2, going down: see stackArgOffset.
      unsigned Size = VA.getLocVT().getStoreSize();
      int FI = MFI.CreateFixedObject(
          Size, stackArgOffset(VA.getLocMemOffset(), Size), true);
      SDValue Arg = DAG.getLoad(
          VA.getLocVT(), DL, Chain, DAG.getFrameIndex(FI, MVT::i32),
          MachinePointerInfo::getFixedStack(MF, FI));
      InVals.push_back(fromLoc(Arg, VA, DL, DAG));
      continue;
    }
    Register VReg = RegInfo.createVirtualRegister(regClassFor(VA));
    RegInfo.addLiveIn(VA.getLocReg(), VReg);
    SDValue Arg = DAG.getCopyFromReg(Chain, DL, VReg, VA.getLocVT());
    if (VA.getLocInfo() == CCValAssign::SExt)
      Arg = DAG.getNode(ISD::AssertSext, DL, VA.getLocVT(), Arg,
                        DAG.getValueType(VA.getValVT()));
    else if (VA.getLocInfo() == CCValAssign::ZExt)
      Arg = DAG.getNode(ISD::AssertZext, DL, VA.getLocVT(), Arg,
                        DAG.getValueType(VA.getValVT()));
    InVals.push_back(fromLoc(Arg, VA, DL, DAG));
  }
  if (IsVarArg) {
    // va_list points just above the first variadic argument; va_arg walks
    // down from there (see LowerVAARG).
    unsigned Off = CCInfo.getStackSize();
    VarArgsFrameIndex = MF.getFrameInfo().CreateFixedObject(
        1, stackArgOffset(Off, 0), true);
  }
  return Chain;
}

// Inline asm: "r" is Y0/Y1/X0 for 16-bit values and an accumulator for
// 32-bit ones; "a" is an address register (R0-R5, N). For the forms with a
// parallel move: "b" is A or B (A1/B1 for 16 bits), "y" the 32-bit Y,
// "q" R0-R3.
TargetLowering::ConstraintType
DSCTargetLowering::getConstraintType(StringRef Constraint) const {
  if (Constraint.size() == 1)
    switch (Constraint[0]) {
    case 'r':
    case 'a':
    case 'b':
    case 'y':
    case 'q':
    case 'f':
      return C_RegisterClass;
    default:
      break;
    }
  return TargetLowering::getConstraintType(Constraint);
}

std::pair<unsigned, const TargetRegisterClass *>
DSCTargetLowering::getRegForInlineAsmConstraint(const TargetRegisterInfo *TRI,
                                                StringRef Constraint,
                                                MVT VT) const {
  if (Constraint.size() == 1)
    switch (Constraint[0]) {
    case 'r':
      if (VT == MVT::i32)
        return std::make_pair(0U, &DSC::ACCRegClass);
      return std::make_pair(0U, &DSC::DRXYRegClass);
    case 'a':
      return std::make_pair(0U, &DSC::AGURegClass);
    case 'b':
      if (VT == MVT::i32)
        return std::make_pair(0U, &DSC::ACCABRegClass);
      return std::make_pair(0U, &DSC::DRAB1RegClass);
    case 'y':
      if (VT == MVT::i32)
        return std::make_pair(0U, &DSC::YRRegClass);
      break;
    case 'q':
      return std::make_pair(0U, &DSC::AGULORegClass);
    case 'f':
      if (VT == MVT::f32 && isTypeLegal(MVT::f32))      // the EFPU
        return std::make_pair(0U, &DSC::FPRRegClass);
      break;
    default:
      break;
    }
  // "{fpcsr}" (EFPU control/status): in no allocatable class, so the
  // generic lookup would drop the clobber.
  if (Constraint.equals_insensitive("{fpcsr}"))
    return std::make_pair(unsigned(DSC::FPCSR), &DSC::FPCSRCRegClass);
  // Clobbers and explicit registers "{a}".."{d}": the accumulators' register
  // names are A10..D10, which the generic lookup would not find (and would
  // silently drop the clobber).
  if (Constraint.size() == 3 && Constraint[0] == '{' && Constraint[2] == '}')
    switch (Constraint[1] | 0x20) {
    case 'a':
      return std::make_pair(unsigned(DSC::A10), &DSC::ACCRegClass);
    case 'b':
      return std::make_pair(unsigned(DSC::B10), &DSC::ACCRegClass);
    case 'c':
      return std::make_pair(unsigned(DSC::C10), &DSC::ACCRegClass);
    case 'd':
      return std::make_pair(unsigned(DSC::D10), &DSC::ACCRegClass);
    case 'y':
      return std::make_pair(unsigned(DSC::Y), &DSC::YRRegClass);
    default:
      break;
    }
  return TargetLowering::getRegForInlineAsmConstraint(TRI, Constraint, VT);
}

// The stack grows up and SP points at the last used word: the new block
// starts at word SP+1. Its size is rounded up to an even number of words
// so SP stays odd and longs stay aligned. Returns the C (byte) address.
SDValue DSCTargetLowering::LowerDYNAMIC_STACKALLOC(SDValue Op,
                                                   SelectionDAG &DAG) const {
  SDLoc DL(Op);
  SDValue Chain = Op.getOperand(0);
  SDValue Size = Op.getOperand(1);              // bytes
  // SP only moves to and from address registers (RDSP/WRSP are TFRA).
  SDNode *Rd = DAG.getMachineNode(DSC::RDSP, DL, MVT::i32, MVT::Other, Chain);
  SDValue SP(Rd, 0);
  Chain = SDValue(Rd, 1);
  SDValue Words = DAG.getNode(
      ISD::SHL, DL, MVT::i32,
      DAG.getNode(ISD::SRL, DL, MVT::i32,
                  DAG.getNode(ISD::ADD, DL, MVT::i32, Size,
                              DAG.getConstant(3, DL, MVT::i32)),
                  DAG.getConstant(2, DL, MVT::i32)),
      DAG.getConstant(1, DL, MVT::i32));
  SDValue NewSP = DAG.getNode(ISD::ADD, DL, MVT::i32, SP, Words);
  Chain = SDValue(DAG.getMachineNode(DSC::WRSP, DL, MVT::Other, NewSP, Chain), 0);
  SDValue Ptr = DAG.getNode(
      ISD::SHL, DL, MVT::i32,
      DAG.getNode(ISD::ADD, DL, MVT::i32, SP, DAG.getConstant(1, DL, MVT::i32)),
      DAG.getConstant(1, DL, MVT::i32));
  return DAG.getMergeValues({Ptr, Chain}, DL);
}

SDValue DSCTargetLowering::LowerVASTART(SDValue Op, SelectionDAG &DAG) const {
  SDLoc DL(Op);
  SDValue FI = DAG.getFrameIndex(VarArgsFrameIndex, MVT::i32);
  const Value *SV = cast<SrcValueSDNode>(Op.getOperand(2))->getValue();
  return DAG.getStore(Op.getOperand(0), DL, FI, Op.getOperand(1),
                      MachinePointerInfo(SV));
}

// Stack arguments are stored downward (stackArgOffset), so va_arg first
// aligns the pointer down, steps it down by the size, then loads.
SDValue DSCTargetLowering::LowerVAARG(SDValue Op, SelectionDAG &DAG) const {
  SDLoc DL(Op);
  EVT VT = Op.getValueType();
  SDValue Chain = Op.getOperand(0);
  SDValue Ptr = Op.getOperand(1);
  const Value *SV = cast<SrcValueSDNode>(Op.getOperand(2))->getValue();
  unsigned Size = VT.getStoreSize();
  if (Size > 4)
    report_fatal_error("DSC: 64-bit va_arg is not supported yet");
  unsigned Align = std::max(2u, Size);
  SDValue AP = DAG.getLoad(MVT::i32, DL, Chain, Ptr, MachinePointerInfo(SV));
  Chain = AP.getValue(1);
  SDValue Next = DAG.getNode(ISD::AND, DL, MVT::i32, AP,
                             DAG.getSignedConstant(-(int64_t)Align, DL, MVT::i32));
  Next = DAG.getNode(ISD::SUB, DL, MVT::i32, Next,
                     DAG.getConstant(Size, DL, MVT::i32));
  Chain = DAG.getStore(Chain, DL, Next, Ptr, MachinePointerInfo(SV));
  return DAG.getLoad(VT, DL, Chain, Next, MachinePointerInfo());
}

SDValue DSCTargetLowering::LowerCall(TargetLowering::CallLoweringInfo &CLI,
                                     SmallVectorImpl<SDValue> &InVals) const {
  SelectionDAG &DAG = CLI.DAG;
  SDLoc &DL = CLI.DL;
  SmallVectorImpl<ISD::OutputArg> &Outs = CLI.Outs;
  SmallVectorImpl<SDValue> &OutVals = CLI.OutVals;
  SmallVectorImpl<ISD::InputArg> &Ins = CLI.Ins;
  SDValue Chain = CLI.Chain;
  SDValue Callee = CLI.Callee;
  MachineFunction &MF = DAG.getMachineFunction();

  CLI.IsTailCall = false;

  SmallVector<CCValAssign, 16> ArgLocs;
  CCState CCInfo(CLI.CallConv, CLI.IsVarArg, MF, ArgLocs, *DAG.getContext());
  CCInfo.AnalyzeCallOperands(Outs, CLI.IsVarArg ? CC_DSC_VarArg : CC_DSC);
  unsigned NumBytes = alignTo(CCInfo.getStackSize(), 4);

  // Structs passed by value: the callee gets a pointer to a private copy in
  // our frame (the pointer then travels like any other). Copy before the
  // call sequence starts, as the copy may itself be a memcpy call.
  SmallVector<SDValue, 8> ByValCopies(ArgLocs.size());
  for (unsigned I = 0, E = ArgLocs.size(); I != E; ++I) {
    ISD::ArgFlagsTy Flags = Outs[I].Flags;
    if (!Flags.isByVal())
      continue;
    MachineFrameInfo &MFI = MF.getFrameInfo();
    int FI = MFI.CreateStackObject(Flags.getByValSize(),
                                   Flags.getNonZeroByValAlign(), false);
    SDValue Copy = DAG.getFrameIndex(FI, MVT::i32);
    Chain = DAG.getMemcpy(
        Chain, DL, Copy, OutVals[I],
        DAG.getConstant(Flags.getByValSize(), DL, MVT::i32),
        Flags.getNonZeroByValAlign(), Flags.getNonZeroByValAlign(),
        /*isVolatile=*/false, /*AlwaysInline=*/false, /*CI=*/nullptr,
        std::nullopt, MachinePointerInfo::getFixedStack(MF, FI),
        MachinePointerInfo());
    ByValCopies[I] = Copy;
  }

  Chain = DAG.getCALLSEQ_START(Chain, NumBytes, 0, DL);

  SmallVector<std::pair<Register, SDValue>, 4> RegsToPass;
  SmallVector<SDValue, 4> Stores;
  for (unsigned I = 0, E = ArgLocs.size(); I != E; ++I) {
    const CCValAssign &VA = ArgLocs[I];
    SDValue Arg = extendForLoc(OutVals[I], VA, DL, DAG);
    if (ByValCopies[I])
      Arg = ByValCopies[I];
    if (VA.isRegLoc()) {
      RegsToPass.push_back({VA.getLocReg(), Arg});
      continue;
    }
    // The reserved call frame is the top of our frame. The argument's
    // highest word goes to X:(SP-k) (for a long, MOVE.L through SP names
    // the upper word); the callee finds it at SP_in-2-k.
    int64_t K = VA.getLocMemOffset() / 2;
    Stores.push_back(DAG.getNode(DSCISD::SPSTORE, DL, MVT::Other, Chain, Arg,
                                 DAG.getTargetConstant(K, DL, MVT::i32)));
  }
  if (!Stores.empty())
    Chain = DAG.getNode(ISD::TokenFactor, DL, MVT::Other, Stores);

  SDValue InGlue;
  for (const auto &[Reg, Val] : RegsToPass) {
    Chain = DAG.getCopyToReg(Chain, DL, Reg, Val, InGlue);
    InGlue = Chain.getValue(1);
  }

  if (auto *G = dyn_cast<GlobalAddressSDNode>(Callee))
    Callee = DAG.getTargetGlobalAddress(G->getGlobal(), DL, MVT::i32,
                                        G->getOffset());
  else if (auto *S = dyn_cast<ExternalSymbolSDNode>(Callee))
    Callee = DAG.getTargetExternalSymbol(S->getSymbol(), MVT::i32);

  SmallVector<SDValue, 8> Ops = {Chain, Callee};
  for (const auto &[Reg, Val] : RegsToPass)
    Ops.push_back(DAG.getRegister(Reg, Val.getValueType()));
  const TargetRegisterInfo *TRI = DAG.getSubtarget().getRegisterInfo();
  Ops.push_back(DAG.getRegisterMask(TRI->getCallPreservedMask(MF, CLI.CallConv)));
  if (InGlue.getNode())
    Ops.push_back(InGlue);

  Chain = DAG.getNode(DSCISD::CALL, DL, DAG.getVTList(MVT::Other, MVT::Glue),
                      Ops);
  InGlue = Chain.getValue(1);
  Chain = DAG.getCALLSEQ_END(Chain, NumBytes, 0, InGlue, DL);
  InGlue = Chain.getValue(1);

  SmallVector<CCValAssign, 4> RVLocs;
  CCState RetInfo(CLI.CallConv, CLI.IsVarArg, MF, RVLocs, *DAG.getContext());
  RetInfo.AnalyzeCallResult(Ins, RetCC_DSC);
  for (const CCValAssign &VA : RVLocs) {
    SDValue Val =
        DAG.getCopyFromReg(Chain, DL, VA.getLocReg(), VA.getLocVT(), InGlue);
    Chain = Val.getValue(1);
    InGlue = Val.getValue(2);
    if (VA.getLocVT() != VA.getValVT())
      Val = fromLoc(Val, VA, DL, DAG);
    InVals.push_back(Val);
  }
  return Chain;
}

bool DSCTargetLowering::CanLowerReturn(
    CallingConv::ID CallConv, MachineFunction &MF, bool IsVarArg,
    const SmallVectorImpl<ISD::OutputArg> &Outs, LLVMContext &Context,
    const Type *RetTy) const {
  SmallVector<CCValAssign, 4> RVLocs;
  CCState CCInfo(CallConv, IsVarArg, MF, RVLocs, Context);
  return CCInfo.CheckReturn(Outs, RetCC_DSC);
}

SDValue
DSCTargetLowering::LowerReturn(SDValue Chain, CallingConv::ID CallConv,
                               bool IsVarArg,
                               const SmallVectorImpl<ISD::OutputArg> &Outs,
                               const SmallVectorImpl<SDValue> &OutVals,
                               const SDLoc &DL, SelectionDAG &DAG) const {
  SmallVector<CCValAssign, 4> RVLocs;
  CCState CCInfo(CallConv, IsVarArg, DAG.getMachineFunction(), RVLocs,
                 *DAG.getContext());
  CCInfo.AnalyzeReturn(Outs, RetCC_DSC);

  SDValue Glue;
  SmallVector<SDValue, 4> RetOps(1, Chain);
  for (unsigned I = 0, E = RVLocs.size(); I != E; ++I) {
    const CCValAssign &VA = RVLocs[I];
    Chain = DAG.getCopyToReg(Chain, DL, VA.getLocReg(),
                             extendForLoc(OutVals[I], VA, DL, DAG), Glue);
    Glue = Chain.getValue(1);
    RetOps.push_back(DAG.getRegister(VA.getLocReg(), VA.getLocVT()));
  }
  RetOps[0] = Chain;
  if (Glue.getNode())
    RetOps.push_back(Glue);
  bool Interrupt = DAG.getMachineFunction().getFunction().hasFnAttribute("interrupt");
  return DAG.getNode(Interrupt ? DSCISD::RETI_GLUE : DSCISD::RET_GLUE, DL,
                     MVT::Other, RetOps);
}

//===----------------------------------------------------------------------===//
// Custom inserters
//===----------------------------------------------------------------------===//

MachineBasicBlock *
DSCTargetLowering::EmitInstrWithCustomInserter(MachineInstr &MI,
                                               MachineBasicBlock *BB) const {
  assert((MI.getOpcode() == DSC::Select16 || MI.getOpcode() == DSC::Select32 ||
          MI.getOpcode() == DSC::SelectF32) &&
         "Unexpected instruction to insert");
  const TargetInstrInfo &TII = *BB->getParent()->getSubtarget().getInstrInfo();
  DebugLoc DL = MI.getDebugLoc();

  // A float select in a loop of one block stays branch-free: the bit
  // patterns through a Tcc on A or B (SEL32P), as a branch would split the
  // block and keep DSCHWLoops from making it a DO loop (bench/float's control
  // step: 68 simulated cycles a step this way, 103 with the branch).
  int64_t CC = MI.getOperand(3).getImm();
  const BasicBlock *IRBB = BB->getBasicBlock();
  if (MI.getOpcode() == DSC::SelectF32 && CC >= 0 && CC < 8 && IRBB &&
      is_contained(successors(IRBB), IRBB)) {
    MachineRegisterInfo &MRI = BB->getParent()->getRegInfo();
    Register T = MRI.createVirtualRegister(&DSC::ACCABRegClass);
    Register F = MRI.createVirtualRegister(&DSC::ACCABRegClass);
    Register R = MRI.createVirtualRegister(&DSC::ACCABRegClass);
    BuildMI(*BB, MI, DL, TII.get(DSC::FPST), T).addReg(MI.getOperand(1).getReg());
    BuildMI(*BB, MI, DL, TII.get(DSC::FPST), F).addReg(MI.getOperand(2).getReg());
    BuildMI(*BB, MI, DL, TII.get(DSC::SEL32P), R).addReg(T).addReg(F).addImm(CC);
    BuildMI(*BB, MI, DL, TII.get(DSC::FPLD), MI.getOperand(0).getReg()).addReg(R);
    MI.eraseFromParent();
    return BB;
  }

  //  ThisMBB:  ...; Bcc SinkMBB      (true value)
  //  FalseMBB: fall through
  //  SinkMBB:  Result = phi [True, ThisMBB], [False, FalseMBB]
  const BasicBlock *LLVMBB = BB->getBasicBlock();
  MachineFunction::iterator It = ++BB->getIterator();
  MachineBasicBlock *ThisMBB = BB;
  MachineFunction *F = BB->getParent();
  MachineBasicBlock *FalseMBB = F->CreateMachineBasicBlock(LLVMBB);
  MachineBasicBlock *SinkMBB = F->CreateMachineBasicBlock(LLVMBB);
  F->insert(It, FalseMBB);
  F->insert(It, SinkMBB);

  SinkMBB->splice(SinkMBB->begin(), BB,
                  std::next(MachineBasicBlock::iterator(MI)), BB->end());
  SinkMBB->transferSuccessorsAndUpdatePHIs(BB);
  BB->addSuccessor(FalseMBB);
  BB->addSuccessor(SinkMBB);
  BuildMI(BB, DL, TII.get(DSC::Bcc))
      .addMBB(SinkMBB)
      .addImm(MI.getOperand(3).getImm());

  FalseMBB->addSuccessor(SinkMBB);

  BuildMI(*SinkMBB, SinkMBB->begin(), DL, TII.get(DSC::PHI),
          MI.getOperand(0).getReg())
      .addReg(MI.getOperand(2).getReg())
      .addMBB(FalseMBB)
      .addReg(MI.getOperand(1).getReg())
      .addMBB(ThisMBB);

  MI.eraseFromParent();
  return SinkMBB;
}
