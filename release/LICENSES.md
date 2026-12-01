# Licenses

- `bin/clang`, `bin/llc`, `lib/clang/` (headers): LLVM and Clang 23.1.6 with the DSC backend,
  Apache License 2.0 with LLVM Exceptions (https://llvm.org/LICENSE.txt).
  `runtime/build/crt_*.s` are compiled from LLVM compiler-rt sources, same
  license. The binaries link GCC's libstdc++ and libgcc statically (GPL with
  the GCC Runtime Library Exception).
- `include/`: register addresses taken from NXP's mcux-devices-dsc headers
  (BSD-3-Clause, Copyright NXP).
- `isa/opcodes.json`: instruction encodings transcribed from the public
  DSP56800E/EX Core Reference Manual.
- Everything else (tools, runtime sources, examples, docs): MIT.
