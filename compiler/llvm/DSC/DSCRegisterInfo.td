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

def X0 : DSCReg<0, "X0">;
def Y0 : DSCReg<1, "Y0">;
def Y1 : DSCReg<2, "Y1">;

foreach acc = ["A", "B", "C", "D"] in {
  def acc#"0" : DSCReg<0, acc#"0">;
  def acc#"1" : DSCReg<0, acc#"1">;
}

// A10 overlaps A1 and A0 but they are not sub-registers: a 16-bit write
// to an accumulator (MOVE.W x,A) also clears FF0 and sign-extends into FF2,
// so the register coalescer must never treat A1 as a part of a live A10.
let Aliases = [A0, A1] in def A10 : DSCReg<0, "A10">;
let Aliases = [B0, B1] in def B10 : DSCReg<1, "B10">;
let Aliases = [C0, C1] in def C10 : DSCReg<2, "C10">;
let Aliases = [D0, D1] in def D10 : DSCReg<3, "D10">;
def Y   : DSCRegWithSubregs<4, "Y",   [Y0, Y1]>;

def R0 : DSCReg<0, "R0">;
def R1 : DSCReg<1, "R1">;
def R2 : DSCReg<2, "R2">;
def R3 : DSCReg<3, "R3">;
def R4 : DSCReg<4, "R4">;
def R5 : DSCReg<5, "R5">;
def N  : DSCReg<6, "N">;
def SP : DSCReg<7, "SP">;

def SR : DSCReg<0, "SR">;
def PC : DSCReg<0, "PC">;

// Allocation order: argument registers first, callee-saved last.
def DR16 : RegisterClass<"DSC", [i16], 16,
                         (add Y0, Y1, A1, B1, X0, C1, D1)>;
def ACC : RegisterClass<"DSC", [i32], 32, (add A10, B10, C10, D10)>;
// Only A0/B0 can be moved as words (TRUNC32, ZEXT16).
def ACCAB : RegisterClass<"DSC", [i32], 32, (add A10, B10)>;
def AGU : RegisterClass<"DSC", [i32], 32,
                        (add R0, R1, R2, R3, N, R4, R5)>;
def AGUSP : RegisterClass<"DSC", [i32], 32, (add AGU, SP)>;

def CCR : RegisterClass<"DSC", [i16], 16, (add SR)> {
  let CopyCost = -1;
  let isAllocatable = 0;
}
