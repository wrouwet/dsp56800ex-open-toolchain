add_llvm_component_library(LLVMDSCDesc
  DSCInstPrinter.cpp
  DSCMCAsmInfo.cpp
  DSCMCTargetDesc.cpp

  LINK_COMPONENTS
  MC
  DSCInfo
  Support
  TargetParser

  ADD_TO_COMPONENT
  DSC
  )
