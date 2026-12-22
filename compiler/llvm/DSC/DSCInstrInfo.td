//===-- DSCInstrInfo.td - DSP56800E/EX instructions --------*- tablegen -*-===//
//
// Part of the LLVM Project, under the Apache License v2.0 with LLVM Exceptions.
// See https://llvm.org/LICENSE.txt for license information.
// SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
//
//===----------------------------------------------------------------------===//
//
// The backend emits assembly for tools/dsc-as, which picks encodings, sizes
// branches and inserts pipeline NOPs. So instructions here only carry
// assembly strings, not encodings.
//
//===----------------------------------------------------------------------===//

//===----------------------------------------------------------------------===//
// Instruction format
//===----------------------------------------------------------------------===//

class DSCInst<dag outs, dag ins, string asmstr, list<dag> pattern>
    : Instruction {
  let Namespace = "DSC";
  dag OutOperandList = outs;
  dag InOperandList = ins;
  let AsmString = asmstr;
  let Pattern = pattern;
  let Size = 2;

  // Frame accesses through X:(SP-k) address a long word by its upper word.
  bit LongFrame = 0;
  let TSFlags{0} = LongFrame;
}

class Pseudo<dag outs, dag ins, string asmstr, list<dag> pattern>
    : DSCInst<outs, ins, asmstr, pattern> {
  let isPseudo = 1;
  let isCodeGenOnly = 1;
  let Size = 0;
}

//===----------------------------------------------------------------------===//
// Target nodes
//===----------------------------------------------------------------------===//

def SDT_DSCCall         : SDTypeProfile<0, -1, [SDTCisVT<0, iPTR>]>;
def SDT_DSCCallSeqStart : SDCallSeqStart<[SDTCisVT<0, i32>,
                                          SDTCisVT<1, i32>]>;
def SDT_DSCCallSeqEnd   : SDCallSeqEnd<[SDTCisVT<0, i32>, SDTCisVT<1, i32>]>;
def SDT_DSCWrapper      : SDTypeProfile<1, 1, [SDTCisSameAs<0, 1>,
                                               SDTCisPtrTy<0>]>;
def SDT_DSCCmp          : SDTypeProfile<0, 2, [SDTCisSameAs<0, 1>]>;
def SDT_DSCBrCC         : SDTypeProfile<0, 2, [SDTCisVT<0, OtherVT>,
                                               SDTCisVT<1, i16>]>;
def SDT_DSCSelectCC     : SDTypeProfile<1, 3, [SDTCisSameAs<0, 1>,
                                               SDTCisSameAs<1, 2>,
                                               SDTCisVT<3, i16>]>;

// Return from a function.
def DSCret : SDNode<"DSCISD::RET_GLUE", SDTNone,
                    [SDNPHasChain, SDNPOptInGlue, SDNPVariadic]>;
// Return from an interrupt handler.
def DSCreti : SDNode<"DSCISD::RETI_GLUE", SDTNone,
                     [SDNPHasChain, SDNPOptInGlue, SDNPVariadic]>;
// Subroutine call (JSR).
def DSCcall : SDNode<"DSCISD::CALL", SDT_DSCCall,
                     [SDNPHasChain, SDNPOutGlue, SDNPOptInGlue, SDNPVariadic]>;
def DSCcallseq_start : SDNode<"ISD::CALLSEQ_START", SDT_DSCCallSeqStart,
                              [SDNPHasChain, SDNPOutGlue]>;
def DSCcallseq_end : SDNode<"ISD::CALLSEQ_END", SDT_DSCCallSeqEnd,
                            [SDNPHasChain, SDNPOptInGlue, SDNPOutGlue]>;
// Address of a global; the target flag says word or byte address.
def DSCWrapper : SDNode<"DSCISD::Wrapper", SDT_DSCWrapper>;
// Q1.31 x Q1.31: the high 32 bits of the fractional product 2ab, truncated
// (MULFR, MPY64's high half) or rounded half up (MULFRR, MPY32; crt0 sets
// OMR.R). Formed from C idioms by DSCTargetLowering::PerformDAGCombine.
def DSCmulfr  : SDNode<"DSCISD::MULFR", SDTIntBinOp, [SDNPCommutative]>;
def DSCmulfrr : SDNode<"DSCISD::MULFRR", SDTIntBinOp, [SDNPCommutative]>;
// CLB: leading zeros (or ones, for a negative value) minus one, as a 16-bit
// count; 32 bits of an accumulator, 16 of X0/Y0/Y1, but 31 for a 16-bit 0
// (tests/c/t_clb.c).
// Q15 x Q15 -> Q15: the high half of the fractional product 2ab, truncated
// (MPYFR, MPY) or rounded half up (MPYFRR, MPYR; crt0 sets OMR.R).
def SDT_DSCMulQ15 : SDTypeProfile<1, 2, [SDTCisVT<0, i16>, SDTCisVT<1, i16>, SDTCisVT<2, i16>]>;
def DSCmpyfr  : SDNode<"DSCISD::MPYFR", SDT_DSCMulQ15, [SDNPCommutative]>;
def DSCmpyfrr : SDNode<"DSCISD::MPYFRR", SDT_DSCMulQ15, [SDNPCommutative]>;
// Saturate a 32-bit value known to fit in 20 bits to 16 (SAT16P).
def DSCsat16 : SDNode<"DSCISD::SAT16", SDTypeProfile<1, 1, [SDTCisVT<0, i16>, SDTCisVT<1, i32>]>>;
// A 16-bit value zero-extended into an address register (moveu.w).
def DSCzxtagu : SDNode<"DSCISD::ZXTAGU", SDTypeProfile<1, 1, [SDTCisVT<0, i32>, SDTCisVT<1, i16>]>>;
def DSCclb : SDNode<"DSCISD::CLB", SDTypeProfile<1, 1, [SDTCisVT<0, i16>, SDTCisInt<1>]>>;
// Compare, setting the condition codes.
def DSCcmp : SDNode<"DSCISD::CMP", SDT_DSCCmp, [SDNPOutGlue]>;
// Bit-field tests: C = all bits of the mask clear (BFTSTL) / set (BFTSTH).
def SDT_DSCBfTst : SDTypeProfile<0, 2, [SDTCisVT<0, i16>, SDTCisVT<1, i16>]>;
def DSCbftstl : SDNode<"DSCISD::BFTSTL", SDT_DSCBfTst, [SDNPOutGlue]>;
def DSCbftsth : SDNode<"DSCISD::BFTSTH", SDT_DSCBfTst, [SDNPOutGlue]>;
// Conditional branch on the condition codes.
def DSCbrcc : SDNode<"DSCISD::BR_CC", SDT_DSCBrCC, [SDNPHasChain, SDNPInGlue]>;
// Store an outgoing stack argument at X:(SP-k), right before a call.
def DSCspstore : SDNode<"DSCISD::SPSTORE",
                        SDTypeProfile<0, 2, [SDTCisInt<0>, SDTCisVT<1, i32>]>,
                        [SDNPHasChain, SDNPMayStore]>;
// Select on the condition codes.
def DSCselectcc : SDNode<"DSCISD::SELECT_CC", SDT_DSCSelectCC, [SDNPInGlue]>;

//===----------------------------------------------------------------------===//
// Operands
//===----------------------------------------------------------------------===//

def brtarget   : Operand<OtherVT>;
def calltarget : Operand<i32>;

def cc : Operand<i16> {
  let PrintMethod = "printCCOperand";
}

def imm16 : Operand<i16> {
  let PrintMethod = "printImmOperand";
}
def imm32 : Operand<i32> {
  let PrintMethod = "printImmOperand";
}
def mask16 : Operand<i16> {
  let PrintMethod = "printMaskOperand";
}

// X:(SP-k): frame index plus byte offset before frame lowering, SP plus
// word distance k after.
def memsp : Operand<iPTR> {
  let PrintMethod = "printMemSP";
  let MIOperandInfo = (ops AGUSP, i32imm);
}
// X:(SP-k) with a fixed k (outgoing call arguments).
def spoff : Operand<i32> {
  let PrintMethod = "printSPOff";
}
// X:(Rn+d): d in the unit of the access (words, or bytes for .BP).
// X:(Rn+N): word address Rn plus a loop-invariant distance in N
// (DSCWordAddr). Measured: word accesses address Rn + N, long accesses
// Rn + 2 * N (N counts longs, like the encoded offset of X:(Rn+xxxx)), so
// words come as (w + d) << 1 and longs as (w + (n << 1)) << 1. Tried
// before the X:(Rn+d) forms (AddedComplexity), which take what they don't.
def memrn : Operand<iPTR> {
  let PrintMethod = "printMemRN";
  let MIOperandInfo = (ops AGUR, NR);
}
def memri : Operand<iPTR> {
  let PrintMethod = "printMemRI";
  let MIOperandInfo = (ops AGU, i32imm);
}
// X:address, a word or byte address expression.
def memabs : Operand<iPTR> {
  let PrintMethod = "printMemAbs";
}

// Accumulators printed whole ("A" for A1 or A10). ${op:lo} and ${op:hi}
// print the FF0 and FF1 words.
def DRf  : RegisterOperand<DR16, "printFullReg">;
def ACCf : RegisterOperand<ACC, "printFullReg">;
def ACCABf : RegisterOperand<ACCAB, "printFullReg">;
def ACCACf : RegisterOperand<ACCAC, "printFullReg">;
// A1 / B1 printed as the accumulator (A, B), as Tcc names its destination.
def AB1f : RegisterOperand<DRAB1, "printAccOfHalf">;
// Condition codes Tcc accepts (all but HI and LS; NN/NR are never used).
def tcc_cc : ImmLeaf<i16, [{ return Imm >= 0 && Imm < 8; }]>;

def AddrFI : ComplexPattern<iPTR, 2, "SelectAddrFI", [], []>;
def AddrW  : ComplexPattern<iPTR, 2, "SelectAddrW", [], []>;
def AddrWN : ComplexPattern<iPTR, 2, "SelectAddrWN", [], []>;
def AddrLN : ComplexPattern<iPTR, 2, "SelectAddrLN", [], []>;
def AddrB  : ComplexPattern<iPTR, 2, "SelectAddrB", [], []>;
def AbsW   : ComplexPattern<iPTR, 1, "SelectAbsW", [], []>;
def AbsB   : ComplexPattern<iPTR, 1, "SelectAbsB", [], []>;

def simm16_32 : ImmLeaf<i32, [{ return isInt<16>(Imm); }]>;
def uimm4 : ImmLeaf<i16, [{ return Imm >= 0 && Imm <= 15; }]>;
def uimm5 : ImmLeaf<i16, [{ return Imm >= 0 && Imm <= 31; }]>;

def INV16 : SDNodeXForm<imm, [{
  return CurDAG->getTargetConstant(~N->getZExtValue() & 0xffff, SDLoc(N),
                                   MVT::i16);
}]>;

//===----------------------------------------------------------------------===//
// Pseudo instructions
//===----------------------------------------------------------------------===//

let Defs = [SP], Uses = [SP] in {
def ADJCALLSTACKDOWN : Pseudo<(outs), (ins i32imm:$amt1, i32imm:$amt2),
                              "# ADJCALLSTACKDOWN $amt1 $amt2",
                              [(DSCcallseq_start timm:$amt1, timm:$amt2)]>;
def ADJCALLSTACKUP   : Pseudo<(outs), (ins i32imm:$amt1, i32imm:$amt2),
                              "# ADJCALLSTACKUP $amt1 $amt2",
                              [(DSCcallseq_end timm:$amt1, timm:$amt2)]>;
}

// Byte address of a frame object; expanded by eliminateFrameIndex.
let Uses = [SP] in
def FRMADDR : Pseudo<(outs AGU:$dst), (ins memsp:$addr), "# FRMADDR", []>;

// Selects without a branch: Tcc transfers the true value if the condition
// holds; the false value is already in the destination (tied). 32-bit values
// between A and B; 16-bit values from X0/Y0/Y1 into A1/B1 (Tcc DD,F writes
// the value sign-extended into A2:A1 with A0 cleared, which is how a 16-bit
// value sits in an accumulator). The flags are tested, not changed. Other
// conditions keep the branching Select pseudos below.
let Uses = [SR], Constraints = "$f = $d", hasSideEffects = 0 in {
def TCC32 : DSCInst<(outs ACCABf:$d), (ins ACCABf:$t, ACCABf:$f, cc:$cc),
                    "t$cc\t$t,$d", []>;
def TCC16 : DSCInst<(outs AB1f:$d), (ins DRXY:$t, AB1f:$f, cc:$cc),
                    "t$cc\t$t,$d", []>;
}
// Selected as pseudos on the full register classes (A and B alone are too
// few to allocate around) with hints towards Tcc's registers; expanded after
// register allocation into Tcc, through A/B when the registers don't fit
// (expandPostRAPseudo).
let isPseudo = 1, Uses = [SR], Constraints = "$f = $d", hasSideEffects = 0 in {
def SEL32P : DSCInst<(outs ACC:$d), (ins ACC:$t, ACC:$f, i16imm:$cc), "#SEL32P", []>;
def SEL16P : DSCInst<(outs DR16:$d), (ins DR16:$t, DR16:$f, i16imm:$cc), "#SEL16P", []>;
}
let AddedComplexity = 10 in {
def : Pat<(i32 (DSCselectcc ACC:$t, ACC:$f, tcc_cc:$cc)),
          (SEL32P ACC:$t, ACC:$f, imm:$cc)>;
def : Pat<(i16 (DSCselectcc DR16:$t, DR16:$f, tcc_cc:$cc)),
          (SEL16P DR16:$t, DR16:$f, imm:$cc)>;
}

let usesCustomInserter = 1, Uses = [SR] in {
def Select16 : Pseudo<(outs DR16:$dst),
                      (ins DR16:$t, DR16:$f, i16imm:$cc), "# Select16",
                      [(set DR16:$dst, (DSCselectcc DR16:$t, DR16:$f,
                                                    imm:$cc))]>;
def Select32 : Pseudo<(outs ACC:$dst),
                      (ins ACC:$t, ACC:$f, i16imm:$cc), "# Select32",
                      [(set ACC:$dst, (DSCselectcc ACC:$t, ACC:$f, imm:$cc))]>;
}

//===----------------------------------------------------------------------===//
// 16-bit data ALU
//===----------------------------------------------------------------------===//

let Defs = [SR] in {
let Constraints = "$src = $dst" in {
let isCommutable = 1 in {
def ADD16rr : DSCInst<(outs DRf:$dst), (ins DRf:$src, DRf:$rhs),
                      "add\t$rhs,$dst",
                      [(set DRf:$dst, (add DRf:$src, DRf:$rhs))]>;
def AND16rr : DSCInst<(outs DRf:$dst), (ins DRf:$src, DRf:$rhs),
                      "and.w\t$rhs,$dst",
                      [(set DRf:$dst, (and DRf:$src, DRf:$rhs))]>;
def OR16rr  : DSCInst<(outs DRf:$dst), (ins DRf:$src, DRf:$rhs),
                      "or.w\t$rhs,$dst",
                      [(set DRf:$dst, (or DRf:$src, DRf:$rhs))]>;
def XOR16rr : DSCInst<(outs DRf:$dst), (ins DRf:$src, DRf:$rhs),
                      "eor.w\t$rhs,$dst",
                      [(set DRf:$dst, (xor DRf:$src, DRf:$rhs))]>;
}
def SUB16rr : DSCInst<(outs DRf:$dst), (ins DRf:$src, DRf:$rhs),
                      "sub\t$rhs,$dst",
                      [(set DRf:$dst, (sub DRf:$src, DRf:$rhs))]>;
def ADD16ri : DSCInst<(outs DRf:$dst), (ins DRf:$src, imm16:$imm),
                      "add.w\t$imm,$dst",
                      [(set DRf:$dst, (add DRf:$src, imm:$imm))]>;
def SUB16ri : DSCInst<(outs DRf:$dst), (ins DRf:$src, imm16:$imm),
                      "sub.w\t$imm,$dst",
                      [(set DRf:$dst, (sub DRf:$src, imm:$imm))]>;

// Bit-field instructions on the FF1 word, so accumulators don't saturate.
def BFCLR16 : DSCInst<(outs DR16:$dst), (ins DR16:$src, mask16:$m),
                      "bfclr\t$m,$dst", []>;
def BFSET16 : DSCInst<(outs DR16:$dst), (ins DR16:$src, mask16:$m),
                      "bfset\t$m,$dst",
                      [(set DR16:$dst, (or DR16:$src, imm:$m))]>;
def BFCHG16 : DSCInst<(outs DR16:$dst), (ins DR16:$src, mask16:$m),
                      "bfchg\t$m,$dst",
                      [(set DR16:$dst, (xor DR16:$src, imm:$m))]>;

def SHL16ri : DSCInst<(outs DRf:$dst), (ins DRf:$src, imm16:$n),
                      "asll.w\t$n,$dst",
                      [(set DRf:$dst, (shl DRf:$src, uimm4:$n))]>;
def SRA16ri : DSCInst<(outs DRf:$dst), (ins DRf:$src, imm16:$n),
                      "asrr.w\t$n,$dst",
                      [(set DRf:$dst, (sra DRf:$src, uimm4:$n))]>;
def SRL16ri : DSCInst<(outs DRf:$dst), (ins DRf:$src, imm16:$n),
                      "lsrr.w\t$n,$dst",
                      [(set DRf:$dst, (srl DRf:$src, uimm4:$n))]>;
def SHL16rr : DSCInst<(outs DRf:$dst), (ins DRf:$src, DRf:$n),
                      "asll.w\t$n,$dst",
                      [(set DRf:$dst, (shl DRf:$src, DRf:$n))]>;
def SRA16rr : DSCInst<(outs DRf:$dst), (ins DRf:$src, DRf:$n),
                      "asrr.w\t$n,$dst",
                      [(set DRf:$dst, (sra DRf:$src, DRf:$n))]>;
def SRL16rr : DSCInst<(outs DRf:$dst), (ins DRf:$src, DRf:$n),
                      "lsrr.w\t$n,$dst",
                      [(set DRf:$dst, (srl DRf:$src, DRf:$n))]>;

def NEG16 : DSCInst<(outs DRf:$dst), (ins DRf:$src), "neg\t$dst",
                    [(set DRf:$dst, (ineg DRf:$src))]>;
def NOT16 : DSCInst<(outs DRf:$dst), (ins DRf:$src), "not.w\t$dst",
                    [(set DRf:$dst, (not DRf:$src))]>;
} // Constraints

def SXTB16 : DSCInst<(outs DRf:$dst), (ins DRf:$src), "sxt.b\t$src,$dst",
                     [(set DRf:$dst, (sext_inreg DRf:$src, i8))]>;
let AddedComplexity = 10 in
def ZXTB16 : DSCInst<(outs DRf:$dst), (ins DRf:$src), "zxt.b\t$src,$dst",
                     [(set DRf:$dst, (and DRf:$src, 255))]>;

// Bit tests for (x & m) == 0 / == m (DSCISelLowering emitCMP): on a
// register, or on memory in place (peripheral flags) when the load folds.
def BFTSTL16 : DSCInst<(outs), (ins DR16:$x, mask16:$m), "bftstl\t$m,$x",
                       [(DSCbftstl DR16:$x, timm:$m)]>;
def BFTSTH16 : DSCInst<(outs), (ins DR16:$x, mask16:$m), "bftsth\t$m,$x",
                       [(DSCbftsth DR16:$x, timm:$m)]>;
let mayLoad = 1 in {
def BFTSTLabs : DSCInst<(outs), (ins memabs:$a, mask16:$m), "bftstl\t$m,$a",
                        [(DSCbftstl (i16 (load AbsW:$a)), timm:$m)]>;
def BFTSTHabs : DSCInst<(outs), (ins memabs:$a, mask16:$m), "bftsth\t$m,$a",
                        [(DSCbftsth (i16 (load AbsW:$a)), timm:$m)]>;
def BFTSTLri : DSCInst<(outs), (ins memri:$a, mask16:$m), "bftstl\t$m,$a",
                       [(DSCbftstl (i16 (load AddrW:$a)), timm:$m)]>;
def BFTSTHri : DSCInst<(outs), (ins memri:$a, mask16:$m), "bftsth\t$m,$a",
                       [(DSCbftsth (i16 (load AddrW:$a)), timm:$m)]>;
}

def CMP16rr : DSCInst<(outs), (ins DRf:$lhs, DRf:$rhs), "cmp.w\t$rhs,$lhs",
                      [(DSCcmp DRf:$lhs, DRf:$rhs)]>;
def CMP16ri : DSCInst<(outs), (ins DRf:$lhs, imm16:$rhs), "cmp.w\t$rhs,$lhs",
                      [(DSCcmp DRf:$lhs, imm:$rhs)]>;
let AddedComplexity = 10 in
def TST16 : DSCInst<(outs), (ins DRf:$lhs), "tst.w\t$lhs",
                    [(DSCcmp DRf:$lhs, 0)]>;
} // Defs = [SR]

def : Pat<(and DR16:$src, imm:$m), (BFCLR16 DR16:$src, (INV16 imm:$m))>;

let hasSideEffects = 0 in
def MOV16rr : DSCInst<(outs DRf:$dst), (ins DR16:$src), "move.w\t$src,$dst",
                      []>;
let isReMaterializable = 1, isAsCheapAsAMove = 1 in
def MOV16ri : DSCInst<(outs DRf:$dst), (ins imm16:$imm), "move.w\t$imm,$dst",
                      [(set DRf:$dst, imm:$imm)]>;

//===----------------------------------------------------------------------===//
// 16-bit and byte loads and stores
//===----------------------------------------------------------------------===//

let mayLoad = 1 in {
def LD16fi  : DSCInst<(outs DRf:$dst), (ins memsp:$a), "move.w\t$a,$dst",
                      [(set DRf:$dst, (load AddrFI:$a))]>;
def LD16ri  : DSCInst<(outs DRf:$dst), (ins memri:$a), "move.w\t$a,$dst",
                      [(set DRf:$dst, (load AddrW:$a))]>;
let AddedComplexity = 10 in
def LD16rn  : DSCInst<(outs DRf:$dst), (ins memrn:$a), "move.w\t$a,$dst",
                      [(set DRf:$dst, (load AddrWN:$a))]>;
def LD16abs : DSCInst<(outs DRf:$dst), (ins memabs:$a), "move.w\t$a,$dst",
                      [(set DRf:$dst, (load AbsW:$a))]>;
def LDS8ri  : DSCInst<(outs DRf:$dst), (ins memri:$a), "move.bp\t$a,$dst",
                      [(set DRf:$dst, (sextloadi8 AddrB:$a))]>;
def LDZ8ri  : DSCInst<(outs DRf:$dst), (ins memri:$a), "moveu.bp\t$a,$dst",
                      [(set DRf:$dst, (zextloadi8 AddrB:$a))]>;
def LDS8abs : DSCInst<(outs DRf:$dst), (ins memabs:$a), "move.bp\t$a,$dst",
                      [(set DRf:$dst, (sextloadi8 AbsB:$a))]>;
def LDZ8abs : DSCInst<(outs DRf:$dst), (ins memabs:$a), "moveu.bp\t$a,$dst",
                      [(set DRf:$dst, (zextloadi8 AbsB:$a))]>;
}
def : Pat<(i16 (extloadi8 AddrB:$a)), (LDZ8ri AddrB:$a)>;
def : Pat<(i16 (extloadi8 AbsB:$a)), (LDZ8abs AbsB:$a)>;

let mayStore = 1 in {
def ST16fi  : DSCInst<(outs), (ins DR16:$src, memsp:$a), "move.w\t$src,$a",
                      [(store DR16:$src, AddrFI:$a)]>;
def ST16ri  : DSCInst<(outs), (ins DR16:$src, memri:$a), "move.w\t$src,$a",
                      [(store DR16:$src, AddrW:$a)]>;
let AddedComplexity = 10 in
def ST16rn  : DSCInst<(outs), (ins DR16:$src, memrn:$a), "move.w\t$src,$a",
                      [(store DR16:$src, AddrWN:$a)]>;
def ST16abs : DSCInst<(outs), (ins DR16:$src, memabs:$a), "move.w\t$src,$a",
                      [(store DR16:$src, AbsW:$a)]>;
def ST8ri   : DSCInst<(outs), (ins DR16:$src, memri:$a), "move.bp\t$src,$a",
                      [(truncstorei8 DR16:$src, AddrB:$a)]>;
def ST8abs  : DSCInst<(outs), (ins DR16:$src, memabs:$a), "move.bp\t$src,$a",
                      [(truncstorei8 DR16:$src, AbsB:$a)]>;
}

//===----------------------------------------------------------------------===//
// 32-bit data ALU (A10..D10)
//===----------------------------------------------------------------------===//

let Defs = [SR] in {
let Constraints = "$src = $dst" in {
let isCommutable = 1 in {
def ADD32rr : DSCInst<(outs ACCf:$dst), (ins ACCf:$src, ACCf:$rhs),
                      "add\t$rhs,$dst",
                      [(set ACCf:$dst, (add ACCf:$src, ACCf:$rhs))]>;
def AND32rr : DSCInst<(outs ACCf:$dst), (ins ACCf:$src, ACCf:$rhs),
                      "and.l\t$rhs,$dst",
                      [(set ACCf:$dst, (and ACCf:$src, ACCf:$rhs))]>;
def OR32rr  : DSCInst<(outs ACCf:$dst), (ins ACCf:$src, ACCf:$rhs),
                      "or.l\t$rhs,$dst",
                      [(set ACCf:$dst, (or ACCf:$src, ACCf:$rhs))]>;
def XOR32rr : DSCInst<(outs ACCf:$dst), (ins ACCf:$src, ACCf:$rhs),
                      "eor.l\t$rhs,$dst",
                      [(set ACCf:$dst, (xor ACCf:$src, ACCf:$rhs))]>;
}
def SUB32rr : DSCInst<(outs ACCf:$dst), (ins ACCf:$src, ACCf:$rhs),
                      "sub\t$rhs,$dst",
                      [(set ACCf:$dst, (sub ACCf:$src, ACCf:$rhs))]>;
def SHL32ri : DSCInst<(outs ACCf:$dst), (ins ACCf:$src, imm16:$n),
                      "asll.l\t$n,$dst",
                      [(set ACCf:$dst, (shl ACCf:$src, uimm5:$n))]>;
def SRA32ri : DSCInst<(outs ACCf:$dst), (ins ACCf:$src, imm16:$n),
                      "asrr.l\t$n,$dst",
                      [(set ACCf:$dst, (sra ACCf:$src, uimm5:$n))]>;
def SRL32ri : DSCInst<(outs ACCf:$dst), (ins ACCf:$src, imm16:$n),
                      "lsrr.l\t$n,$dst",
                      [(set ACCf:$dst, (srl ACCf:$src, uimm5:$n))]>;
def SHL32rr : DSCInst<(outs ACCf:$dst), (ins ACCf:$src, DRf:$n),
                      "asll.l\t$n,$dst",
                      [(set ACCf:$dst, (shl ACCf:$src, DRf:$n))]>;
def SRA32rr : DSCInst<(outs ACCf:$dst), (ins ACCf:$src, DRf:$n),
                      "asrr.l\t$n,$dst",
                      [(set ACCf:$dst, (sra ACCf:$src, DRf:$n))]>;
def SRL32rr : DSCInst<(outs ACCf:$dst), (ins ACCf:$src, DRf:$n),
                      "lsrr.l\t$n,$dst",
                      [(set ACCf:$dst, (srl ACCf:$src, DRf:$n))]>;
def NEG32 : DSCInst<(outs ACCf:$dst), (ins ACCf:$src), "neg\t$dst",
                    [(set ACCf:$dst, (ineg ACCf:$src))]>;
// 16-bit signed immediates, sign extended (flags from the 32-bit result).
def ADD32ri : DSCInst<(outs ACCf:$dst), (ins ACCf:$src, imm32:$imm),
                      "add.l\t$imm,$dst",
                      [(set ACCf:$dst, (add ACCf:$src, simm16_32:$imm))]>;
let AddedComplexity = 5 in {
def INC32 : DSCInst<(outs ACCf:$dst), (ins ACCf:$src), "inc.l\t$dst",
                    [(set ACCf:$dst, (add ACCf:$src, 1))]>;
def DEC32 : DSCInst<(outs ACCf:$dst), (ins ACCf:$src), "dec.l\t$dst",
                    [(set ACCf:$dst, (add ACCf:$src, -1))]>;
}
} // Constraints

def CMP32ri : DSCInst<(outs), (ins ACCf:$lhs, imm32:$imm), "cmp.l\t$imm,$lhs",
                      [(DSCcmp ACCf:$lhs, simm16_32:$imm)]>;

def CMP32rr : DSCInst<(outs), (ins ACCf:$lhs, ACCf:$rhs), "cmp.l\t$rhs,$lhs",
                      [(DSCcmp ACCf:$lhs, ACCf:$rhs)]>;
let AddedComplexity = 10 in
def TST32 : DSCInst<(outs), (ins ACCf:$lhs), "tst.l\t$lhs",
                    [(DSCcmp ACCf:$lhs, 0)]>;
} // Defs = [SR]

let hasSideEffects = 0 in
def MOV32rr : DSCInst<(outs ACCf:$dst), (ins ACCf:$src), "tfr\t$src,$dst", []>;
// Copies to and from Y (inline asm "y" operands).
def ACCYf : RegisterOperand<ACCY, "printFullReg">;
let hasSideEffects = 0 in
def MOV32yy : DSCInst<(outs ACCYf:$dst), (ins ACCYf:$src), "tfr\t$src,$dst", []>;
let isReMaterializable = 1, isAsCheapAsAMove = 1 in
def MOV32ri : DSCInst<(outs ACCf:$dst), (ins imm32:$imm), "move.l\t$imm,$dst",
                      [(set ACCf:$dst, imm:$imm)]>;

// Low word of a long.
def TRUNC32 : DSCInst<(outs DRf:$dst), (ins ACCABf:$src),
                      "move.w\t${src:lo},$dst",
                      [(set DRf:$dst, (trunc ACCABf:$src))]>;
let Defs = [SR] in
def SEXT16 : DSCInst<(outs ACCf:$dst), (ins DR16:$src),
                     "move.w\t$src,$dst\n\tasr16\t$dst,$dst",
                     [(set ACCf:$dst, (sext DR16:$src))]> {
  let Size = 4;
}
def ZEXT16 : DSCInst<(outs ACCABf:$dst), (ins DR16:$src),
                     "move.w\t$src,${dst:lo}\n\tclr.w\t${dst:hi}",
                     [(set ACCABf:$dst, (zext DR16:$src))]> {
  let Size = 4;
}
def : Pat<(i32 (anyext DR16:$src)), (ZEXT16 DR16:$src)>;
def : Pat<(sext_inreg ACC:$src, i16), (SEXT16 (TRUNC32 ACC:$src))>;
def : Pat<(sext_inreg ACC:$src, i8), (SEXT16 (SXTB16 (TRUNC32 ACC:$src)))>;
def : Pat<(DSCcmp ACCf:$lhs, imm:$rhs), (CMP32rr ACCf:$lhs, (MOV32ri imm:$rhs))>;

let mayLoad = 1 in {
let LongFrame = 1 in
def LD32fi  : DSCInst<(outs ACCf:$dst), (ins memsp:$a), "move.l\t$a,$dst",
                      [(set ACCf:$dst, (load AddrFI:$a))]>;
def LD32ri  : DSCInst<(outs ACCf:$dst), (ins memri:$a), "move.l\t$a,$dst",
                      [(set ACCf:$dst, (load AddrW:$a))]>;
let AddedComplexity = 10 in
def LD32rn  : DSCInst<(outs ACCf:$dst), (ins memrn:$a), "move.l\t$a,$dst",
                      [(set ACCf:$dst, (load AddrLN:$a))]>;
def LD32abs : DSCInst<(outs ACCf:$dst), (ins memabs:$a), "move.l\t$a,$dst",
                      [(set ACCf:$dst, (load AbsW:$a))]>;
}
let mayStore = 1 in {
let LongFrame = 1 in
def ST32fi  : DSCInst<(outs), (ins ACC:$src, memsp:$a), "move.l\t$src,$a",
                      [(store ACC:$src, AddrFI:$a)]>;
def ST32ri  : DSCInst<(outs), (ins ACC:$src, memri:$a), "move.l\t$src,$a",
                      [(store ACC:$src, AddrW:$a)]>;
let AddedComplexity = 10 in
def ST32rn  : DSCInst<(outs), (ins ACC:$src, memrn:$a), "move.l\t$src,$a",
                      [(store ACC:$src, AddrLN:$a)]>;
def ST32abs : DSCInst<(outs), (ins ACC:$src, memabs:$a), "move.l\t$src,$a",
                      [(store ACC:$src, AbsW:$a)]>;
}

//===----------------------------------------------------------------------===//
// Address generation unit
//===----------------------------------------------------------------------===//

let isReMaterializable = 1, isAsCheapAsAMove = 1 in
def MOVAri : DSCInst<(outs AGU:$dst), (ins imm32:$imm), "move.l\t$imm,$dst",
                     []>;
def : Pat<(DSCWrapper tglobaladdr:$g), (MOVAri tglobaladdr:$g)>;
def : Pat<(DSCWrapper texternalsym:$s), (MOVAri texternalsym:$s)>;

let hasSideEffects = 0 in {
def TFRA  : DSCInst<(outs AGUSP:$dst), (ins AGUSP:$src), "tfra\t$src,$dst", []>;
// Moves between the data ALU and the AGU.
def MOVLA : DSCInst<(outs AGU:$dst), (ins ACC:$src), "move.l\t$src,$dst", []>;
def MOVAL : DSCInst<(outs ACCf:$dst), (ins AGU:$src), "move.l\t$src,$dst", []>;
// Byte address <-> word address. The shift right is ASRA, arithmetic: loop
// strength reduction can step a pointer below its object (even below
// address 0, wrapping to 24 bits), and only an arithmetic shift keeps such
// an intermediate pointer's word address right (LSRA made X:(Rn+d) miss,
// tests/c/t_efpu.c at -Os). Valid pointers are below 2^23, where the two
// agree.
let Constraints = "$src = $dst" in
def LSRA  : DSCInst<(outs AGU:$dst), (ins AGU:$src), "asra\t$dst", []>;
def ASLA  : DSCInst<(outs AGU:$dst), (ins AGUSP:$src), "asla\t$src,$dst", []>;
def ADDAri : DSCInst<(outs AGUSP:$dst), (ins AGUSP:$src, imm32:$imm),
                     "adda\t$imm,$src,$dst", []>;
}

// ADDA #<0-15>,Rn: the one-word form of ADDAri when source and destination
// are the same register (DSCAsmPrinter picks it).
let hasSideEffects = 0, Constraints = "$src = $dst" in
def ADDAshort : DSCInst<(outs AGU:$dst), (ins AGU:$src, imm32:$imm),
                        "adda\t$imm,$dst", []>;

// Pointer arithmetic in address registers (DSCAGUOpt moves it there):
// ADDA Rm,Rn adds Rm to Rn (the three-operand form writes only N).
let hasSideEffects = 0, Constraints = "$src = $dst" in
def ADDArr : DSCInst<(outs AGU:$dst), (ins AGU:$src, AGU:$rhs),
                     "adda\t$rhs,$dst", []>;

// Word and long accesses with post-increment: X:(Rn)+ adds 1 for a word and
// 2 for a long, and 1 for a byte through a byte pointer (.BP). Formed by
// DSCAGUOpt from an access at offset 0 and an ADDAri of the same base.
let Constraints = "$base = $wb", hasSideEffects = 0 in {
let mayLoad = 1 in {
def LDS8pi : DSCInst<(outs DRf:$dst, AGU:$wb), (ins AGU:$base),
                     "move.bp\tX:($base)+,$dst", []>;
def LDZ8pi : DSCInst<(outs DRf:$dst, AGU:$wb), (ins AGU:$base),
                     "moveu.bp\tX:($base)+,$dst", []>;
def LD16pi : DSCInst<(outs DRf:$dst, AGU:$wb), (ins AGU:$base),
                     "move.w\tX:($base)+,$dst", []>;
def LD32pi : DSCInst<(outs ACCf:$dst, AGU:$wb), (ins AGU:$base),
                     "move.l\tX:($base)+,$dst", []>;
}
let mayStore = 1 in {
def ST16pi : DSCInst<(outs AGU:$wb), (ins DR16:$src, AGU:$base),
                     "move.w\t$src,X:($base)+", []>;
def ST8pi  : DSCInst<(outs AGU:$wb), (ins DR16:$src, AGU:$base),
                     "move.bp\t$src,X:($base)+", []>;
def ST32pi : DSCInst<(outs AGU:$wb), (ins ACC:$src, AGU:$base),
                     "move.l\t$src,X:($base)+", []>;
}
}

// Integer multiplies: the low 16 / 32 bits of the product, no saturation
// (OMR.SA is clear), as measured on the chip. Only some register pairs
// encode, so selection uses pseudos with any registers, expanded after
// register allocation (DSCInstrInfo::expandPostRAPseudo). Fixed-register
// operands ran out of registers; clobbering scratch registers (implicit
// defs) tripped LLVM's register pressure tracking in MachineSink.
// 16-bit: arguments arrive in Y0/Y1, so constraining operands to Y0/Y1 at
// selection time can be impossible at the function entry; MUL16P takes any
// data registers and expandPostRAPseudo picks an encodable form.
def IMPYW : DSCInst<(outs DRf:$d), (ins DR16:$a, DR16:$b), "impy.w\t$a,$b,$d", []>;
let isPseudo = 1, Defs = [SR] in
def MUL16P : DSCInst<(outs DR16:$d), (ins DR16:$a, DR16:$b), "#MUL16P",
                     [(set DR16:$d, (mul DR16:$a, DR16:$b))]>;
def IMPY32 : DSCInst<(outs ACCf:$d), (ins ACCf:$a, ACCf:$b), "impy32\t$a,$b,$d", []>;
let isPseudo = 1, Defs = [SR] in
def MUL32P : DSCInst<(outs ACCABC:$d), (ins ACCABC:$a, ACCABC:$b), "#MUL32P",
                     [(set ACCABC:$d, (mul ACCABC:$a, ACCABC:$b))]>;

// 32 x 32 -> 64: the upper half goes to the destination accumulator and the
// lower half to Y (measured, docs/hardware-findings.md). Same source pairs
// and destinations as IMPY32. With SMUL_LOHI / UMUL_LOHI legal, type
// legalization expands every i64 multiply inline (no __muldi3).
let Defs = [Y] in {
def IMPY64   : DSCInst<(outs ACCf:$d), (ins ACCf:$a, ACCf:$b), "impy64\t$a,$b,$d:Y", []>;
def IMPY64UU : DSCInst<(outs ACCf:$d), (ins ACCf:$a, ACCf:$b), "impy64uu\t$a,$b,$d:Y", []>;
}
let Uses = [Y] in
def TFRYL : DSCInst<(outs ACCf:$d), (ins), "tfr\tY,$d", []>;
let isPseudo = 1, Defs = [Y, SR] in {
def MUL64SP : DSCInst<(outs ACC:$lo, ACCABC:$hi), (ins ACCABC:$a, ACCABC:$b), "#MUL64SP",
                      [(set ACC:$lo, ACCABC:$hi, (smullohi ACCABC:$a, ACCABC:$b))]>;
def MUL64UP : DSCInst<(outs ACC:$lo, ACCABC:$hi), (ins ACCABC:$a, ACCABC:$b), "#MUL64UP",
                      [(set ACC:$lo, ACCABC:$hi, (umullohi ACCABC:$a, ACCABC:$b))]>;
}

// 32-bit fractional multiplies (measured: tests/c/t_frac32.c). Sources and
// destinations as for IMPY32; MPY64 also writes the low half to Y.
let Defs = [SR] in {
def MPY32 : DSCInst<(outs ACCf:$d), (ins ACCf:$a, ACCf:$b), "mpy32\t$a,$b,$d", []>;
let Defs = [SR, Y] in
def MPY64 : DSCInst<(outs ACCf:$d), (ins ACCf:$a, ACCf:$b), "mpy64\t$a,$b,$d", []>;
let Constraints = "$acc = $d" in {
def MAC32 : DSCInst<(outs ACCf:$d), (ins ACCf:$acc, ACCf:$a, ACCf:$b),
                    "mac32\t$a,$b,$d", []>;
// Integer: D += the low 32 bits of a * b.
def IMAC32 : DSCInst<(outs ACCf:$d), (ins ACCf:$acc, ACCf:$a, ACCf:$b),
                     "imac32\t$a,$b,$d", []>;
}
}
let isPseudo = 1, Defs = [SR] in {
def MPY32P : DSCInst<(outs ACCABC:$d), (ins ACCABC:$a, ACCABC:$b), "#MPY32P",
                     [(set ACCABC:$d, (DSCmulfrr ACCABC:$a, ACCABC:$b))]>;
let Defs = [SR, Y] in
def MPY64HP : DSCInst<(outs ACCABC:$d), (ins ACCABC:$a, ACCABC:$b), "#MPY64HP",
                      [(set ACCABC:$d, (DSCmulfr ACCABC:$a, ACCABC:$b))]>;
let Constraints = "$acc = $d" in {
def MAC32P : DSCInst<(outs ACCABC:$d), (ins ACCABC:$acc, ACCABC:$a, ACCABC:$b), "#MAC32P", []>;
def IMAC32P : DSCInst<(outs ACCABC:$d), (ins ACCABC:$acc, ACCABC:$a, ACCABC:$b), "#IMAC32P", []>;
}
}
// acc + round(2ab) in one MAC32 (the 36-bit addition's low 32 bits are the
// 32-bit sum).
let AddedComplexity = 10 in {
def : Pat<(add ACCABC:$acc, (DSCmulfrr ACCABC:$a, ACCABC:$b)),
          (MAC32P ACCABC:$acc, ACCABC:$a, ACCABC:$b)>;
}
// acc + a * b (32-bit integers): IMAC32, but only when the factors don't
// both fit in 16 bits: those products have their own 16-bit multiplies,
// and IMAC32 would tie up three of A, B, C (t_bigint ran out of registers).
def mul_wide : PatFrag<(ops node:$a, node:$b), (mul node:$a, node:$b), [{
  auto Fits16 = [&](SDValue V) {
    return CurDAG->ComputeNumSignBits(V) > 16 ||
           CurDAG->computeKnownBits(V).countMinLeadingZeros() >= 16;
  };
  return !(Fits16(N->getOperand(0)) && Fits16(N->getOperand(1)));
}]>;
def : Pat<(add ACCABC:$acc, (mul_wide ACCABC:$a, ACCABC:$b)),
          (IMAC32P ACCABC:$acc, ACCABC:$a, ACCABC:$b)>;

// 16-bit fractional multiplies: the accumulator gets 2ab (MPY) or 2ab
// rounded at bit 16 (MPYR); the Q15 result is its high half. Source pairs as
// IMPY.L (every pair of A1, B1, C1, D1, X0, Y0, Y1).
let Defs = [SR] in {
def MPY16  : DSCInst<(outs ACCf:$d), (ins DR16:$a, DR16:$b), "mpy\t$a,$b,$d", []>;
def MPYR16 : DSCInst<(outs ACCf:$d), (ins DR16:$a, DR16:$b), "mpyr\t$a,$b,$d", []>;
}
// The result lives in an accumulator's high half; after register
// allocation the pseudo becomes MPY / MPYR into the whole accumulator.
let isPseudo = 1, Defs = [SR] in {
def MPYQP  : DSCInst<(outs DRACC1:$d), (ins DR16:$a, DR16:$b), "#MPYQP",
                     [(set DRACC1:$d, (DSCmpyfr DR16:$a, DR16:$b))]>;
def MPYRQP : DSCInst<(outs DRACC1:$d), (ins DR16:$a, DR16:$b), "#MPYRQP",
                     [(set DRACC1:$d, (DSCmpyfrr DR16:$a, DR16:$b))]>;
}

// Saturation. SAT S,D copies accumulator S to D, substituting $7FFF/$8000
// when the 36-bit value doesn't fit (core manual 5.8). A 16-bit value
// moved to an accumulator lands in its high half with the extension, so
// a 16-bit sum or difference there is exact and SAT saturates it.
let Defs = [SR] in {
def MOVW2ACC : DSCInst<(outs ACCf:$d), (ins DR16:$s), "move.w\t$s,$d", []>;
let Constraints = "$acc = $d" in {
def ADDW2ACC : DSCInst<(outs ACCf:$d), (ins ACCf:$acc, DRXY:$s), "add\t$s,$d", []>;
def SUBW2ACC : DSCInst<(outs ACCf:$d), (ins ACCf:$acc, DRXY:$s), "sub\t$s,$d", []>;
}
def ASL16ACC : DSCInst<(outs ACCf:$d), (ins ACCf:$s), "asl16\t$s,$d", []>;
def SATW : DSCInst<(outs DRXY:$d), (ins ACCf:$s), "sat\t$s,$d", []>;
}
// Selected in DSCISelDAGToDAG (two results: the 16-bit value and the
// accumulator used on the way, which must not overlap the inputs).
let isPseudo = 1, Defs = [SR] in {
let Constraints = "@earlyclobber $t" in {
def SADDSAT16P : DSCInst<(outs DRXY:$d, ACC:$t), (ins DR16:$a, DRXY:$b), "#SADDSAT16P", []>;
def SSUBSAT16P : DSCInst<(outs DRXY:$d, ACC:$t), (ins DR16:$a, DRXY:$b), "#SSUBSAT16P", []>;
}
// x (32 bits, fitting in 20): SXT.L, ASL16 (into the extension), SAT.
let Constraints = "$x = $t" in
def SAT16P : DSCInst<(outs DRXY:$d, ACC:$t), (ins ACC:$x), "#SAT16P", []>;
}

// (u32)a16 * b16 for factors known to fit in 16 unsigned bits, held in
// the accumulators' low halves: IMPYUU, the 32-bit product, zero-extended.
def mul_uu : PatFrag<(ops node:$a, node:$b), (mul node:$a, node:$b), [{
  return CurDAG->computeKnownBits(N->getOperand(0)).countMinLeadingZeros() >= 16 &&
         CurDAG->computeKnownBits(N->getOperand(1)).countMinLeadingZeros() >= 16;
}]>;
let AddedComplexity = 5 in
def IMPYUU16 : DSCInst<(outs ACCf:$d), (ins ACCACf:$a, ACCf:$b),
                       "impyuu\t${a:lo},${b:lo},$d",
                       [(set ACCf:$d, (mul_uu ACCACf:$a, ACCf:$b))]>;
// The factors as 16-bit registers: only the low halves are set (IMPYUU
// doesn't read the high ones), one move each instead of ZEXT16's two.
// Only A0 and B0 can be written as words.
def MOVW2LO : DSCInst<(outs ACCABf:$d), (ins DR16:$s), "move.w\t$s,${d:lo}", []>;
// Second factor in B, first in A or C (A0,B0 and C0,B0 encode): A is
// then usually free for the first factor. The word moves can only write A0
// and B0; the first factor is copied to C when A is taken (at -O0, say).
def ACCBf : RegisterOperand<ACCB, "printFullReg">;
def IMPYUU16AB : DSCInst<(outs ACCf:$d), (ins ACCACf:$a, ACCBf:$b),
                         "impyuu\t${a:lo},${b:lo},$d", []>;
let AddedComplexity = 15 in
def : Pat<(mul (i32 (zext DR16:$a)), (i32 (zext DR16:$b))),
          (IMPYUU16AB (MOVW2LO DR16:$a), (MOVW2LO DR16:$b))>;

// An index for X:(Rn+N), zero-extended from 16 bits (DSCISelLowering).
def MOVEUW2AGU : DSCInst<(outs AGU:$d), (ins DR16:$s), "moveu.w\t$s,$d",
                         [(set AGU:$d, (DSCzxtagu DR16:$s))]>;

// abs() on 32 bits: SXT.L makes the extension a copy of bit 31, ABS then
// works on 36 bits; INT_MIN gives 0x80000000 in FF1:FF0, as C's wrap does.
let Defs = [SR], Constraints = "$s = $d", Size = 4 in
def ABS32 : DSCInst<(outs ACCf:$d), (ins ACCf:$s), "sxt.l\t$d,$d\n\tabs\t$d",
                    [(set ACCf:$d, (abs ACCf:$s))]>;

// Count leading bits: clz(x) = CLB(x >> 1) for x != 0 (DSCISelLowering).
let Defs = [SR] in {
def CLB32 : DSCInst<(outs DRXY:$d), (ins ACCf:$s), "clb\t$s,$d",
                    [(set DRXY:$d, (DSCclb ACCf:$s))]>;
def CLB16 : DSCInst<(outs DRXY:$d), (ins DRXY:$s), "clb\t$s,$d",
                    [(set DRXY:$d, (DSCclb DRXY:$s))]>;
}

// 64-bit add / subtract: ADDC/SUBC then ADDE/SUBE. With OMR.CM clear the
// carry is taken out of bit 35 of the accumulator; for operands whose
// extension (bits 35..32) is the sign of bit 31 that equals the carry out
// of bit 31, so the low halves are sign-extended first (SXT.L). ADC/SBC
// take their other operand in Y and write only A or B.
let Defs = [SR] in {
def SXTL : DSCInst<(outs ACCf:$d), (ins ACCf:$s), "sxt.l\t$s,$d", []>;
let Uses = [Y, SR], Constraints = "$s = $d" in {
def ADCY : DSCInst<(outs ACCABf:$d), (ins ACCABf:$s), "adc\tY,$d", []>;
def SBCY : DSCInst<(outs ACCABf:$d), (ins ACCABf:$s), "sbc\tY,$d", []>;
}
}
let Defs = [Y] in
def TFRLY : DSCInst<(outs), (ins ACCf:$s), "tfr\t$s,Y", []>;
let isPseudo = 1, Defs = [SR], Constraints = "$a = $d" in {
def ADDCP : DSCInst<(outs ACC:$d), (ins ACC:$a, ACC:$b), "#ADDCP",
                    [(set ACC:$d, (addc ACC:$a, ACC:$b))]>;
def SUBCP : DSCInst<(outs ACC:$d), (ins ACC:$a, ACC:$b), "#SUBCP",
                    [(set ACC:$d, (subc ACC:$a, ACC:$b))]>;
}
let isPseudo = 1, Uses = [SR], Defs = [SR, Y], Constraints = "$a = $d" in {
def ADDEP : DSCInst<(outs ACCAB:$d), (ins ACCAB:$a, ACC:$b), "#ADDEP", []>;
def SUBEP : DSCInst<(outs ACCAB:$d), (ins ACCAB:$a, ACC:$b), "#SUBEP", []>;
}
// The high halves' a is sign-extended too, before the glued ADDC/ADDE pair,
// so that ADC/SBC's own carry out is right (adds wider than 64 bits).
def : Pat<(adde ACC:$a, ACC:$b), (ADDEP (SXTL ACC:$a), ACC:$b)>;
def : Pat<(sube ACC:$a, ACC:$b), (SUBEP (SXTL ACC:$a), ACC:$b)>;

// 16 x 16 -> 32-bit signed integer multiply (-accumulate): the Q15 inner
// loop operation, without sign extensions and the 32 x 32 IMPY32. Every
// pair of FF1 registers {A1, B1, C1, D1, X0, Y0, Y1} (= DR16) encodes
// (manual, table A-8). IMAC.L adds into the 36-bit accumulator; the low 32
// bits are the C result, as with ADD.
let Defs = [SR] in {
def IMPYL : DSCInst<(outs ACCf:$d), (ins DR16:$a, DR16:$b), "impy.l\t$a,$b,$d",
                    [(set ACCf:$d, (mul (sext DR16:$a), (sext DR16:$b)))]>;
let Constraints = "$acc = $d" in
def IMACL : DSCInst<(outs ACCf:$d), (ins ACCf:$acc, DR16:$a, DR16:$b),
                    "imac.l\t$a,$b,$d",
                    [(set ACCf:$d, (add ACCf:$acc,
                                        (mul (sext DR16:$a), (sext DR16:$b))))]>;
}

// Hardware loops (DSCHWLoops). DOSETUP at the end of the preheader holds
// the trip count; DOEND ends the loop body (its latch) in place of the
// counter's compare and branch. After block placement, DSCHWLoops emits
// DO count,END right before the body and removes both pseudos. DO loads LC
// itself, so an interrupt can't come between loading LC and starting the
// loop.
// A terminator, so that copies at the end of the preheader (PHI
// elimination, spills) come before it and leave the count register alone.
let hasSideEffects = 1, isPseudo = 1, isTerminator = 1 in
def DOSETUP : DSCInst<(outs), (ins DR16:$cnt), "#DOSETUP", []>;
let hasSideEffects = 1 in
def DOr : DSCInst<(outs), (ins DR16:$cnt, brtarget:$end), "do\t$cnt,$end", []>;
let isBranch = 1, isTerminator = 1, hasSideEffects = 1, isNotDuplicable = 1,
    isPseudo = 1 in
def DOEND : DSCInst<(outs), (ins brtarget:$top), "#DOEND", []>;
// The first block of a hardware loop of several blocks: keeps the block
// from being tail-duplicated (a second entry); DSCHWLoopsFinal removes it.
let hasSideEffects = 1, isNotDuplicable = 1, isPseudo = 1 in
def DOTOP : DSCInst<(outs), (ins), "#DOTOP", []>;

// Reduction loops as REP + fractional MAC with a dual parallel read (one
// cycle per product), formed by DSCHWLoopsFinal after register allocation:
//   asl acc; preload; rep n-1; mac Yf,X0,acc X:(Rf)+,Yf X:(R3)+,X0;
//   mac Yf,X0,acc; asr acc
// Fractional MAC doubles each product; the ASL/ASR pair keeps the low 32
// bits exact. Only F = A or B, Rf = R0/R1/R4 and the second read through R3
// encode (manual, table 4-44).
let hasSideEffects = 0 in {
let Constraints = "$src = $d", Defs = [SR] in {
def DECW  : DSCInst<(outs DRf:$d), (ins DRf:$src), "dec.w\t$d", []>;
def INCW  : DSCInst<(outs DRf:$d), (ins DRf:$src), "inc.w\t$d", []>;
def ASL36 : DSCInst<(outs ACCf:$d), (ins ACCf:$src), "asl\t$d", []>;
def ASR36 : DSCInst<(outs ACCf:$d), (ins ACCf:$src), "asr\t$d", []>;
}
let Constraints = "$acc = $d", Defs = [SR] in
def MACF : DSCInst<(outs ACCf:$d), (ins ACCf:$acc, DR16:$a, DR16:$b),
                   "mac\t$a,$b,$d", []>;
let Constraints = "$acc = $d, $yin = $y, $x0in = $x0, $rf = $rfw, $r3 = $r3w",
    Defs = [SR], mayLoad = 1 in
def MACDR : DSCInst<(outs ACCf:$d, DR16:$y, DR16:$x0, AGU:$rfw, AGU:$r3w),
                    (ins ACCf:$acc, DR16:$yin, DR16:$x0in, AGU:$rf, AGU:$r3),
                    "mac\t$yin,$x0in,$d X:($rf)+,$y X:($r3)+,$x0", []>;
// The same with the first stream stepping by N (a strided operand, e.g. a
// matrix column): X:(R0|R1|R4)+N; with R4 the first value must go to Y0.
let Constraints = "$acc = $d, $yin = $y, $x0in = $x0, $rf = $rfw, $r3 = $r3w",
    Defs = [SR], Uses = [N], mayLoad = 1 in
def MACDRN : DSCInst<(outs ACCf:$d, DR16:$y, DR16:$x0, AGU:$rfw, AGU:$r3w),
                     (ins ACCf:$acc, DR16:$yin, DR16:$x0in, AGU:$rf, AGU:$r3),
                     "mac\t$yin,$x0in,$d X:($rf)+N,$y X:($r3)+,$x0", []>;
let Constraints = "$base = $wb", Uses = [N], mayLoad = 1, hasSideEffects = 0 in
def LD16piN : DSCInst<(outs DRf:$dst, AGU:$wb), (ins AGU:$base),
                      "move.w\tX:($base)+N,$dst", []>;
}
let hasSideEffects = 1 in
def REPr : DSCInst<(outs), (ins DR16:$cnt), "rep\t$cnt", []>;

// Indirect branch (computed goto): the target, a P word address, in N.
let isBranch = 1, isIndirectBranch = 1, isTerminator = 1, isBarrier = 1 in
def JMPN : DSCInst<(outs), (ins NR:$n), "jmp\t(N)", [(brind NR:$n)]>;
def : Pat<(DSCWrapper tblockaddress:$b), (MOVAri tblockaddress:$b)>;
def : Pat<(DSCWrapper tjumptable:$j), (MOVAri tjumptable:$j)>;

// Reading and writing SP for dynamic allocations. Only TFRA/ADDA reach SP:
// MOVE.L between SP and an accumulator assembles but doesn't work on the
// chip (reads 0, writes nothing).
let hasSideEffects = 1 in {
let Uses = [SP] in
def RDSP : DSCInst<(outs AGU:$dst), (ins), "tfra\tSP,$dst", []>;
let Defs = [SP] in
def WRSP : DSCInst<(outs), (ins AGU:$src), "tfra\t$src,SP", []>;
}

// Spills and reloads of pointers.
let LongFrame = 1 in {
let mayStore = 1 in
def STAfi : DSCInst<(outs), (ins AGU:$src, memsp:$a), "move.l\t$src,$a", []>;
let mayLoad = 1 in
def LDAfi : DSCInst<(outs AGU:$dst), (ins memsp:$a), "move.l\t$a,$dst", []>;
}

// Outgoing stack arguments.
let mayStore = 1 in {
def ST16sp : DSCInst<(outs), (ins DR16:$src, spoff:$k), "move.w\t$src,$k",
                     [(DSCspstore DR16:$src, timm:$k)]>;
def ST32sp : DSCInst<(outs), (ins ACC:$src, spoff:$k), "move.l\t$src,$k",
                     [(DSCspstore ACC:$src, timm:$k)]>;
}

// Stack pointer adjustment in prologues and epilogues.
let Defs = [SP], Uses = [SP], hasSideEffects = 0 in {
def ADDSPi : DSCInst<(outs), (ins imm32:$imm), "adda\t$imm,SP", []>;
def SUBSPi : DSCInst<(outs), (ins imm32:$imm), "suba\t$imm,SP", []>;
}

//===----------------------------------------------------------------------===//
// Control flow
//===----------------------------------------------------------------------===//

let isBranch = 1, isTerminator = 1 in {
let isBarrier = 1 in
def BRA : DSCInst<(outs), (ins brtarget:$dst), "bra\t$dst", [(br bb:$dst)]>;
let Uses = [SR] in
def Bcc : DSCInst<(outs), (ins brtarget:$dst, cc:$cc), "b$cc\t$dst",
                  [(DSCbrcc bb:$dst, imm:$cc)]>;
}

let isCall = 1, Defs = [SR], Uses = [SP] in {
def JSR  : DSCInst<(outs), (ins calltarget:$dst, variable_ops),
                   "jsr\t$dst", []>;
def JSRr : DSCInst<(outs), (ins AGU:$dst, variable_ops),
                   "jsr\t($dst)", [(DSCcall AGU:$dst)]>;
}
def : Pat<(DSCcall (i32 tglobaladdr:$dst)), (JSR tglobaladdr:$dst)>;
def : Pat<(DSCcall (i32 texternalsym:$dst)), (JSR texternalsym:$dst)>;

let isReturn = 1, isTerminator = 1, isBarrier = 1 in
def RTS : DSCInst<(outs), (ins), "rts", [(DSCret)]>;
let isReturn = 1, isTerminator = 1, isBarrier = 1 in
def RTI : DSCInst<(outs), (ins), "rti", [(DSCreti)]>;

let hasSideEffects = 0 in
def NOP : DSCInst<(outs), (ins), "nop", []>;

//===----------------------------------------------------------------------===//
// EFPU (DSP56800EF, -mcpu=56800ef)
//===----------------------------------------------------------------------===//
//
// f32 is a legal type only with the EFPU, so none of these patterns can
// match for the EX. Floats are loaded and stored as 32-bit integers and
// moved with FSPLD / FSPST; arguments and results travel in A and B like
// on the EX (DSCCallingConv.td). The EFPU never produces Inf, NaN or
// denormals (overflow gives +-max, underflow +-0) and compares order NaN
// bit patterns like numbers: C's float semantics hold for normal numbers.

def SDT_DSCFCmp : SDTypeProfile<0, 2, [SDTCisVT<0, f32>, SDTCisVT<1, f32>]>;
// FPCC and CCR: Z = equal (FSCMPEQ), Z = not greater (FSCMPGT), N = less
// (FSCMPLT); V and C cleared.
def DSCfcmpeq : SDNode<"DSCISD::FCMPEQ", SDT_DSCFCmp, [SDNPOutGlue]>;
def DSCfcmpgt : SDNode<"DSCISD::FCMPGT", SDT_DSCFCmp, [SDNPOutGlue]>;
def DSCfcmplt : SDNode<"DSCISD::FCMPLT", SDT_DSCFCmp, [SDNPOutGlue]>;

let hasSideEffects = 0 in {
def FPLD  : DSCInst<(outs FPR:$d), (ins ACCY:$s), "fspld\t$s,$d",
                    [(set FPR:$d, (bitconvert (i32 ACCY:$s)))]>;
def FPST  : DSCInst<(outs ACCY:$d), (ins FPR:$s), "fspst\t$s,$d",
                    [(set ACCY:$d, (bitconvert FPR:$s))]>;
def FMOV  : DSCInst<(outs FPR:$d), (ins FPR:$s), "fsfld\t$s,$d", []>;
}

// FPCSR to and from an accumulator: the interrupt-handler save of the
// rounding mode and flags (DSCFrameLowering::spillCalleeSavedRegisters).
let hasSideEffects = 1 in {
let Uses = [FPCSR] in
def FSSST : DSCInst<(outs ACCY:$d), (ins), "fssst\tFPCSR,$d", []>;
let Defs = [FPCSR] in
def FSSLD : DSCInst<(outs), (ins ACCY:$s), "fssld\t$s,FPCSR", []>;
}

// Float selects: a branch diamond on FPR (the custom inserter of Select16 /
// Select32), not the bit patterns through A and B (SEL32P), which have to
// save the accumulators around the Tcc when they hold live values.
let usesCustomInserter = 1, Uses = [SR] in
def SelectF32 : Pseudo<(outs FPR:$dst), (ins FPR:$t, FPR:$f, i16imm:$cc),
                       "# SelectF32",
                       [(set FPR:$dst, (f32 (DSCselectcc FPR:$t, FPR:$f,
                                                         imm:$cc)))]>;

class EFBin<string op, SDPatternOperator node>
    : DSCInst<(outs FPR:$d), (ins FPR:$a, FPR:$b), op#"\t$a,$b,$d",
              [(set FPR:$d, (node FPR:$a, FPR:$b))]>;
class EFUn<string op, SDPatternOperator node>
    : DSCInst<(outs FPR:$d), (ins FPR:$a), op#"\t$a,$d",
              [(set FPR:$d, (node FPR:$a))]>;
// Conversions: the integer side is a 32-bit pattern in an F register.
class EFCvt<string op> : DSCInst<(outs FPR:$d), (ins FPR:$b), op#"\t$b,$d", []>;

def fnabs : PatFrag<(ops node:$a), (fneg (fabs node:$a))>;
// A product used once only, so folding it into a multiply-add is free.
def fmul_oneuse : PatFrag<(ops node:$a, node:$b), (fmul node:$a, node:$b),
                          [{ return N->hasOneUse(); }]>;

// Arithmetic, conversions and compares read the rounding mode in FPCSR and
// set its flags: an FPCSR write (inline asm, include/dsc_efpu.h) orders
// them.
let hasSideEffects = 0, Uses = [FPCSR], Defs = [FPCSR] in {
let isCommutable = 1 in {
def FADD : EFBin<"fsadd", fadd>;
def FMUL : EFBin<"fsmul", fmul>;
// The non-NaN operand when one is a NaN pattern, as fmaxnum / fminnum.
def FMAX : EFBin<"fsmax", fmaxnum>;
def FMIN : EFBin<"fsmin", fminnum>;
}
def FSUB  : EFBin<"fssub", fsub>;
def FDIV  : EFBin<"fsdiv", fdiv>;
def FABS  : EFUn<"fsabs", fabs>;
def FNEG  : EFUn<"fsneg", fneg>;
def FNABS : EFUn<"fsnabs", fnabs>;
def FSQRT : EFUn<"fssqrt", fsqrt>;

// FSMADD and friends round the product, then the sum: exactly fmul then
// fadd/fsub. (d - a*b would be FSNMSUB, -(a*b - d), but that gives -0 where
// C gives +0, so it isn't used.)
let Constraints = "$acc = $d" in {
def FMADD  : DSCInst<(outs FPR:$d), (ins FPR:$a, FPR:$b, FPR:$acc),
                     "fsmadd\t$a,$b,$d",
                     [(set FPR:$d, (fadd (fmul_oneuse FPR:$a, FPR:$b), FPR:$acc))]>;
def FMSUB  : DSCInst<(outs FPR:$d), (ins FPR:$a, FPR:$b, FPR:$acc),
                     "fsmsub\t$a,$b,$d",
                     [(set FPR:$d, (fsub (fmul_oneuse FPR:$a, FPR:$b), FPR:$acc))]>;
def FNMADD : DSCInst<(outs FPR:$d), (ins FPR:$a, FPR:$b, FPR:$acc),
                     "fsnmadd\t$a,$b,$d",
                     [(set FPR:$d, (fneg (fadd (fmul_oneuse FPR:$a, FPR:$b), FPR:$acc)))]>;
}

def FCFSI   : EFCvt<"fscfsi">;
def FCFUI   : EFCvt<"fscfui">;
def FCTSIZ  : EFCvt<"fsctsiz">;
def FCTUIZ  : EFCvt<"fsctuiz">;
// Half precision: the 16-bit pattern in the low half of an F register.
def FCFH    : EFCvt<"fscfh">;
def FCTH    : EFCvt<"fscth">;
}

// Float constants: the bit pattern into an accumulator, then FSPLD (also
// for constants that appear after legalization).
def fpimm_bits : SDNodeXForm<fpimm, [{
  return CurDAG->getTargetConstant(
      N->getValueAPF().bitcastToAPInt().getZExtValue(), SDLoc(N), MVT::i32);
}]>;
def : Pat<(f32 fpimm:$c), (FPLD (MOV32ri (fpimm_bits fpimm:$c)))>;

// f16 <-> f32 (__fp16, _Float16; DSCTargetLowering::LowerOperation puts
// the half's bits in the low half of an F register and takes them back).
def DSCfcfh : SDNode<"DSCISD::FCFH", SDTFPUnaryOp>;
def DSCfcth : SDNode<"DSCISD::FCTH", SDTFPUnaryOp>;
def : Pat<(DSCfcfh FPR:$x), (FCFH FPR:$x)>;
def : Pat<(DSCfcth FPR:$x), (FCTH FPR:$x)>;

def : Pat<(f32 (sint_to_fp (i32 ACCY:$x))), (FCFSI (FPLD ACCY:$x))>;
def : Pat<(f32 (uint_to_fp (i32 ACCY:$x))), (FCFUI (FPLD ACCY:$x))>;
def : Pat<(i32 (fp_to_sint FPR:$f)), (FPST (FCTSIZ FPR:$f))>;
def : Pat<(i32 (fp_to_uint FPR:$f)), (FPST (FCTUIZ FPR:$f))>;

let Defs = [SR, FPCSR], Uses = [FPCSR] in {
def FCMPEQ : DSCInst<(outs), (ins FPR:$a, FPR:$b), "fscmpeq\t$a,$b",
                     [(DSCfcmpeq FPR:$a, FPR:$b)]>;
def FCMPGT : DSCInst<(outs), (ins FPR:$a, FPR:$b), "fscmpgt\t$a,$b",
                     [(DSCfcmpgt FPR:$a, FPR:$b)]>;
def FCMPLT : DSCInst<(outs), (ins FPR:$a, FPR:$b), "fscmplt\t$a,$b",
                     [(DSCfcmplt FPR:$a, FPR:$b)]>;
}

// Memory: FSMLD.L / FSMST.L with X:(Rn+d) (a word offset; the address
// must be even, as floats are long-aligned) and X:(SP-k) at the slot's low
// word (not LongFrame: the X:(Rn+xxxx) form names a long by its low, even
// word). No absolute or X:(Rn+N) forms: those go through an accumulator.
// The spill instructions are STFfi / LDFfi.
let mayStore = 1 in {
def STFfi : DSCInst<(outs), (ins FPR:$src, memsp:$a), "fsmst.l\t$src,$a",
                    [(store FPR:$src, AddrFI:$a)]>;
def STFri : DSCInst<(outs), (ins FPR:$src, memri:$a), "fsmst.l\t$src,$a",
                    [(store FPR:$src, AddrW:$a)]>;
}
let mayLoad = 1 in {
def LDFfi : DSCInst<(outs FPR:$dst), (ins memsp:$a), "fsmld.l\t$a,$dst",
                    [(set FPR:$dst, (load AddrFI:$a))]>;
def LDFri : DSCInst<(outs FPR:$dst), (ins memri:$a), "fsmld.l\t$a,$dst",
                    [(set FPR:$dst, (load AddrW:$a))]>;
// post-increment, formed by DSCAGUOpt (there is no such store)
let Constraints = "$base = $wb", hasSideEffects = 0 in
def LDFpi : DSCInst<(outs FPR:$dst, AGU:$wb), (ins AGU:$base),
                    "fsmld.l\tX:($base)+,$dst", []>;
}
let AddedComplexity = 10 in {
def : Pat<(f32 (load AddrLN:$a)), (FPLD (LD32rn AddrLN:$a))>;
def : Pat<(store FPR:$s, AddrLN:$a), (ST32rn (FPST FPR:$s), AddrLN:$a)>;
}
def : Pat<(f32 (load AbsW:$a)), (FPLD (LD32abs AbsW:$a))>;
def : Pat<(store FPR:$s, AbsW:$a), (ST32abs (FPST FPR:$s), AbsW:$a)>;
