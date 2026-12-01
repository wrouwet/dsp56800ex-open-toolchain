# DSC runtime: startup, libgcc-style helpers, string functions, printf, and
# compiler-rt's soft-float and 64-bit helpers, compiled with our clang into
# build/*.s for dsc-as (there is no linker yet; programs assemble all of
# them together).
#   make            build build/*.s
#   make list       print the assembly files (for other Makefiles)

LLVM    ?= $(HOME)/mc56f83000-workspace/llvm-build/bin
CRT     ?= $(HOME)/mc56f83000-workspace/llvm-project/compiler-rt/lib/builtins
CC      := $(LLVM)/clang --target=dsc -O2 -ffreestanding -fno-builtin

OURS    := libgcc string printf
CRT_SRC := addsf3 subsf3 mulsf3 divsf3 negsf2 comparesf2 floatsisf floatunsisf \
           fixsfsi fixunssfsi ashldi3 lshrdi3 ashrdi3 muldi3 udivmoddi4 divdi3 \
           udivdi3 moddi3 umoddi3 fp_mode
ASM     := $(OURS:%=build/%.s) $(CRT_SRC:%=build/crt_%.s)

all: $(ASM)

build/%.s: %.c | build
	$(CC) -S $< -o $@

build/crt_%.s: $(CRT)/%.c | build
	$(CC) -I$(CRT) -S $< -o $@

build:
	mkdir -p $@

list:
	@echo $(ASM)

clean:
	rm -rf build

.PHONY: all list clean
