//===-- DSC.td - NXP DSP56800E/EX target description -------*- tablegen -*-===//
//
// Part of the LLVM Project, under the Apache License v2.0 with LLVM Exceptions.
// See https://llvm.org/LICENSE.txt for license information.
// SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
//
//===----------------------------------------------------------------------===//

include "llvm/Target/Target.td"

def : Processor<"generic", NoItineraries, []>;
def : Processor<"mc56f83789", NoItineraries, []>;

include "DSCRegisterInfo.td"
include "DSCCallingConv.td"
include "DSCInstrInfo.td"

defm : RemapAllTargetPseudoPointerOperands<AGUSP>;

def DSCInstrInfo : InstrInfo;

def DSCAsmWriter : AsmWriter {
  string AsmWriterClassName = "InstPrinter";
}

def DSC : Target {
  let InstructionSet = DSCInstrInfo;
  let AssemblyWriters = [DSCAsmWriter];
}
