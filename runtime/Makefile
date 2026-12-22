# DSC runtime: startup, libgcc-style helpers, string functions, printf,
# setjmp/longjmp (setjmp.asm, hand-written), and
# compiler-rt's soft-float and 64-bit helpers, compiled with our clang into
# build/*.s for dsc-as (there is no linker yet; programs assemble all of
# them together).
#   make            build build/*.s
#   make list       print the assembly files (for other Makefiles)

TOP     := ..
LLVM    ?= $(firstword $(wildcard $(abspath $(TOP)/bin)) $(abspath $(TOP)/../llvm-build/bin))
CRT     ?= $(abspath $(TOP)/../llvm-project/compiler-rt/lib/builtins)
CC      := $(LLVM)/clang --target=dsc -O2 -ffreestanding -fno-builtin
# a new compiler rebuilds everything (the soft-float routines once stayed
# as an early compiler made them, several times slower)
CLANG   := $(wildcard $(LLVM)/clang)

OURS    := libgcc string printf atomic libm
CRT_SRC := addsf3 subsf3 mulsf3 divsf3 negsf2 comparesf2 floatsisf floatunsisf \
           fixsfsi fixunssfsi ashldi3 lshrdi3 ashrdi3 muldi3 udivmoddi4 divdi3 \
           udivdi3 moddi3 umoddi3 fp_mode \
           adddf3 subdf3 muldf3 divdf3 negdf2 comparedf2 floatsidf floatunsidf fixdfsi fixunsdfsi extendsfdf2 truncdfsf2 floatdidf fixdfdi fixunsdfdi \
           extendhfsf2 truncsfhf2
ASM     := $(OURS:%=build/%.s) $(CRT_SRC:%=build/crt_%.s)

all: $(ASM)

build/%.s: %.c $(CLANG) | build
	$(CC) -S $< -o $@

# compiler-rt sources come with the LLVM tree (compiler/setup.sh); the
# release tarball ships these files prebuilt (no rebuild without the sources).
build/crt_%.s: $(if $(wildcard $(CRT)),$(CLANG)) | build
	$(CC) -I$(CRT) -S $(CRT)/$*.c -o $@

build:
	mkdir -p $@

list:
	@echo $(ASM) setjmp.asm

clean:
	rm -rf build

.PHONY: all list clean
