//===-- DSC.td - NXP DSP56800E/EX target description -------*- tablegen -*-===//
//
// Part of the LLVM Project, under the Apache License v2.0 with LLVM Exceptions.
// See https://llvm.org/LICENSE.txt for license information.
// SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
//
//===----------------------------------------------------------------------===//

include "llvm/Target/Target.td"

// The DSP56800EF core (MC56F80xxx) adds an embedded floating-point unit:
// F0-F7 and FPCSR, single-precision arithmetic, compares and conversions.
def FeatureEFPU : SubtargetFeature<"efpu", "HasEFPU", "true",
                                   "DSP56800EF floating-point unit">;

def : Processor<"generic", NoItineraries, []>;
def : Processor<"56800ex", NoItineraries, []>;
def : Processor<"mc56f83789", NoItineraries, []>;
def : Processor<"56800ef", NoItineraries, [FeatureEFPU]>;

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
