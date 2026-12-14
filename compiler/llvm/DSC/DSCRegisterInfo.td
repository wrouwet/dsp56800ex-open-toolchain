//===-- DSCRegisterInfo.td - DSP56800E/EX registers --------*- tablegen -*-===//
//
// Part of the LLVM Project, under the Apache License v2.0 with LLVM Exceptions.
// See https://llvm.org/LICENSE.txt for license information.
// SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
//
//===----------------------------------------------------------------------===//
//
// Register model:
//  - 16-bit values live in X0, Y0, Y1 or in the FF1 word of an accumulator
//    (A1, B1, C1, D1). Instructions that need the whole accumulator print
//    "A" for A1; stores and copies print "A1" so nothing saturates.
//  - 32-bit values live in A10..D10 (FF1:FF0). The 4-bit extension words
//    (A2..D2) are not allocated.
//  - Pointers (byte addresses, see docs/compiler-notes.md) live in the AGU
//    registers R0-R5 and N, which are 24 bits wide.
//
//===----------------------------------------------------------------------===//

let Namespace = "DSC" in {
  def sub_lo : SubRegIndex<16>;
  def sub_hi : SubRegIndex<16, 16>;
}

class DSCReg<bits<16> enc, string n> : Register<n> {
  let Namespace = "DSC";
  let HWEncoding = enc;
}

class DSCRegWithSubregs<bits<16> enc, string n, list<Register> subregs>
    : RegisterWithSubRegs<n, subregs> {
  let Namespace = "DSC";
  let HWEncoding = enc;
  let SubRegIndices = [sub_lo, sub_hi];
  let CoveredBySubRegs = 1;
}

// DWARF register numbers: there is no published numbering for this core.
// 16-bit registers use the OSBDM probe's register numbers (tools/dsc-probe
// REGS), the 32-bit pairs 64 and up; tools/dsc-gdb maps them back.
def X0 : DSCReg<0, "X0">, DwarfRegNum<[0]>;
def Y0 : DSCReg<1, "Y0">, DwarfRegNum<[1]>;
def Y1 : DSCReg<2, "Y1">, DwarfRegNum<[2]>;

def A0 : DSCReg<0, "A0">, DwarfRegNum<[3]>;
def A1 : DSCReg<0, "A1">, DwarfRegNum<[4]>;
def B0 : DSCReg<0, "B0">, DwarfRegNum<[6]>;
def B1 : DSCReg<0, "B1">, DwarfRegNum<[7]>;
def C0 : DSCReg<0, "C0">, DwarfRegNum<[9]>;
def C1 : DSCReg<0, "C1">, DwarfRegNum<[10]>;
def D0 : DSCReg<0, "D0">, DwarfRegNum<[12]>;
def D1 : DSCReg<0, "D1">, DwarfRegNum<[13]>;

// A10 overlaps A1 and A0 but they are not sub-registers: a 16-bit write
// to an accumulator (MOVE.W x,A) also clears FF0 and sign-extends into FF2,
// so the register coalescer must never treat A1 as a part of a live A10.
let Aliases = [A0, A1] in def A10 : DSCReg<0, "A10">, DwarfRegNum<[64]>;
let Aliases = [B0, B1] in def B10 : DSCReg<1, "B10">, DwarfRegNum<[65]>;
let Aliases = [C0, C1] in def C10 : DSCReg<2, "C10">, DwarfRegNum<[66]>;
let Aliases = [D0, D1] in def D10 : DSCReg<3, "D10">, DwarfRegNum<[67]>;
def Y   : DSCRegWithSubregs<4, "Y",   [Y0, Y1]>, DwarfRegNum<[68]>;

def R0 : DSCReg<0, "R0">, DwarfRegNum<[27]>;
def R1 : DSCReg<1, "R1">, DwarfRegNum<[28]>;
def R2 : DSCReg<2, "R2">, DwarfRegNum<[29]>;
def R3 : DSCReg<3, "R3">, DwarfRegNum<[30]>;
def R4 : DSCReg<4, "R4">, DwarfRegNum<[31]>;
def R5 : DSCReg<5, "R5">, DwarfRegNum<[32]>;
def N  : DSCReg<6, "N">, DwarfRegNum<[26]>;
def SP : DSCReg<7, "SP">, DwarfRegNum<[23]>;

// EFPU (DSP56800EF only): eight 32-bit floating-point registers and the
// control/status register (rounding mode, flags, FPCC).
foreach I = 0-7 in
  def F#I : DSCReg<I, "F"#I>, DwarfRegNum<[!add(80, I)]>;
def FPCSR : DSCReg<0, "FPCSR">, DwarfRegNum<[88]>;

def SR : DSCReg<0, "SR">, DwarfRegNum<[16]>;
def PC : DSCReg<0, "PC">, DwarfRegNum<[37]>;

// Allocation order: argument registers first, callee-saved last.
def DR16 : RegisterClass<"DSC", [i16], 16,
                         (add Y0, Y1, A1, B1, X0, C1, D1)>;
def ACC : RegisterClass<"DSC", [i32], 32, (add A10, B10, C10, D10)>;
// Only A0/B0 can be moved as words (TRUNC32, ZEXT16).
def ACCAB : RegisterClass<"DSC", [i32], 32, (add A10, B10)>;
// IMPY32 / IMPY64 read and write only A, B and C.
def ACCABC : RegisterClass<"DSC", [i32], 32, (add A10, B10, C10)>;
// IMPYUU encodes every pair of low halves with one of them in A0 or C0.
def ACCAC : RegisterClass<"DSC", [i32], 32, (add A10, C10)>;
def ACCB : RegisterClass<"DSC", [i32], 32, (add B10)>;
def AGU : RegisterClass<"DSC", [i32], 32,
                        (add R0, R1, R2, R3, N, R4, R5)>;
def AGUSP : RegisterClass<"DSC", [i32], 32, (add AGU, SP)>;
// Inline asm "r" for 16-bit values: the plain data registers (the
// accumulator halves A1... print in forms most instructions don't take).
def DRXY : RegisterClass<"DSC", [i16], 16, (add Y0, Y1, X0)>;
// 16-bit values in A1 / B1: the destinations of Tcc (DSCInstrInfo.td).
def DRAB1 : RegisterClass<"DSC", [i16], 16, (add A1, B1)>;
// Accumulator high halves: Q15 multiply results (MPYQP, MPYRQP).
def DRACC1 : RegisterClass<"DSC", [i16], 16, (add A1, B1, C1, D1)>;
// JMP (N) is the only indirect jump.
def NR : RegisterClass<"DSC", [i32], 32, (add N)>;
// Base registers of X:(Rn+N).
def AGUR : RegisterClass<"DSC", [i32], 32, (add R0, R1, R2, R3, R4, R5)>;
// Inline asm only (never allocated by instruction selection): "y" is the
// 32-bit Y (Y1:Y0), the second operand of MPY32/MAC32 with a parallel move;
// "q" is R0-R3, the address registers of parallel moves; ACCY is what TFR
// copies between.
def YR : RegisterClass<"DSC", [i32], 32, (add Y)>;
def AGULO : RegisterClass<"DSC", [i32], 32, (add R0, R1, R2, R3)>;
def ACCY : RegisterClass<"DSC", [i32], 32, (add A10, B10, C10, D10, Y)>;

// Single-precision values (allocated only with -mcpu=56800ef).
def FPR : RegisterClass<"DSC", [f32], 32, (sequence "F%u", 0, 7)>;

// FPCSR, for inline asm clobbers (include/dsc_efpu.h).
def FPCSRC : RegisterClass<"DSC", [i32], 32, (add FPCSR)> {
  let CopyCost = -1;
  let isAllocatable = 0;
}

def CCR : RegisterClass<"DSC", [i16], 16, (add SR)> {
  let CopyCost = -1;
  let isAllocatable = 0;
}
