add_llvm_component_library(LLVMDSCInfo
  DSCTargetInfo.cpp

  LINK_COMPONENTS
  MC
  Support

  ADD_TO_COMPONENT
  DSC
  )
