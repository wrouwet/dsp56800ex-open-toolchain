//===-- DSCCallingConv.td - DSC calling convention ---------*- tablegen -*-===//
//
// Part of the LLVM Project, under the Apache License v2.0 with LLVM Exceptions.
// See https://llvm.org/LICENSE.txt for license information.
// SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
//
//===----------------------------------------------------------------------===//
//
// Register assignment (see docs/compiler-notes.md). Allocating A1 also blocks A10 and vice versa, as
// they alias.
//
//===----------------------------------------------------------------------===//

def CC_DSC : CallingConv<[
  CCIfType<[i1, i8], CCPromoteToType<i16>>,
  // float travels like a 32-bit integer, also with the EFPU (one ABI for
  // EX and EF code; soft-float helpers keep working).
  CCIfType<[f32], CCBitConvertToType<i32>>,
  CCIfType<[i16], CCAssignToReg<[Y0, Y1, A1, B1]>>,
  // The address for a returned struct goes in R0.
  CCIfType<[i32], CCIfSRet<CCAssignToReg<[R0]>>>,
  CCIfType<[i32], CCIfPtr<CCAssignToReg<[R2, R3]>>>,
  CCIfType<[i32], CCAssignToReg<[A10, B10]>>,
  CCIfType<[i16], CCAssignToStack<2, 2>>,
  CCIfType<[i32], CCAssignToStack<4, 4>>
]>;

// Variadic functions and calls: everything on the stack, so va_arg can
// walk the arguments.
def CC_DSC_VarArg : CallingConv<[
  CCIfType<[i1, i8], CCPromoteToType<i16>>,
  CCIfType<[f32], CCBitConvertToType<i32>>,
  CCIfType<[i16], CCAssignToStack<2, 2>>,
  CCIfType<[i32], CCAssignToStack<4, 4>>
]>;

def RetCC_DSC : CallingConv<[
  CCIfType<[i1, i8], CCPromoteToType<i16>>,
  CCIfType<[f32], CCBitConvertToType<i32>>,
  CCIfType<[i16], CCAssignToReg<[Y0, Y1]>>,
  CCIfType<[i32], CCIfPtr<CCAssignToReg<[R2]>>>,
  CCIfType<[i32], CCAssignToReg<[A10, B10]>>
]>;

// Callee-saved registers.
def CSR_DSC : CalleeSavedRegs<(add C10, D10, R4, R5)>;
// __attribute__((interrupt)): every allocatable register (SR and PC are
// stacked by the hardware); only those the handler modifies are saved.
def CSR_DSC_Interrupt : CalleeSavedRegs<(add A10, B10, C10, D10, Y0, Y1, X0,
                                             R0, R1, R2, R3, N, R4, R5)>;
// With the EFPU an interrupt handler also saves the F registers it uses,
// and the FPCSR when its arithmetic changes it (through A10: last in the
// list, so A10 is stored before it and restored after it).
def CSR_DSC_Interrupt_EF : CalleeSavedRegs<(add CSR_DSC_Interrupt,
                                                (sequence "F%u", 0, 7), FPCSR)>;
