add_llvm_component_group(DSC)

set(LLVM_TARGET_DEFINITIONS DSC.td)

tablegen(LLVM DSCGenAsmWriter.inc -gen-asm-writer)
tablegen(LLVM DSCGenCallingConv.inc -gen-callingconv)
tablegen(LLVM DSCGenDAGISel.inc -gen-dag-isel)
tablegen(LLVM DSCGenInstrInfo.inc -gen-instr-info)
tablegen(LLVM DSCGenRegisterInfo.inc -gen-register-info)
tablegen(LLVM DSCGenSDNodeInfo.inc -gen-sd-node-info)
tablegen(LLVM DSCGenSubtargetInfo.inc -gen-subtarget)

add_public_tablegen_target(DSCCommonTableGen)

add_llvm_target(DSCCodeGen
  DSCAGUOpt.cpp
  DSCAsmPrinter.cpp
  DSCFrameLowering.cpp
  DSCHWLoops.cpp
  DSCPeephole.cpp
  DSCInstrInfo.cpp
  DSCISelDAGToDAG.cpp
  DSCISelLowering.cpp
  DSCMCInstLower.cpp
  DSCRegisterInfo.cpp
  DSCSelectBranch.cpp
  DSCSelectionDAGInfo.cpp
  DSCSubtarget.cpp
  DSCTargetMachine.cpp
  DSCWordAddr.cpp

  LINK_COMPONENTS
  Analysis
  AsmPrinter
  CodeGen
  CodeGenTypes
  Core
  DSCDesc
  DSCInfo
  MC
  SelectionDAG
  Support
  Target
  TargetParser
  TransformUtils

  ADD_TO_COMPONENT
  DSC
  )

add_subdirectory(MCTargetDesc)
add_subdirectory(TargetInfo)
