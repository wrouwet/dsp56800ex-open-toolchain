# dsp56800ex power control library: C and 56800EX assembly (see README.md).
#   make host-test    every function against double precision (gcc)
#   make              build/56800ex/board_test.bin for the MC56F83000-EVK
#   make sim-test     board-test on the instruction-set simulator (no board)
#   make CPU=56800ef sim-test   the same compiled for the DSP56800EF
#                     (-mcpu=56800ef: the integer code under the EF compiler)
#   make board-test   run it on the board: C vs asm bit for bit, board vs
#                     host checksum, cycles per call
# The board build needs a built dsp56800ex-open-toolchain: by default this
# directory is libs/pclib inside it (TOOLCHAIN=... otherwise).
# It links the core library (../core).

TOOLCHAIN ?= ../..
LLVM    ?= $(firstword $(wildcard $(abspath $(TOOLCHAIN)/bin)) $(abspath $(TOOLCHAIN)/../llvm-build/bin))
PYTHON  ?= python3
HOSTCC  ?= gcc
CPU     ?= 56800ex
B       := build/$(CPU)
CORE    := ../core
INC     := -I$(CORE)/include -I$(CORE)/src/c -Iinclude -Isrc/c -I../board
CC      := $(LLVM)/clang --target=dsc -mcpu=$(CPU) -O2 -g -ffreestanding -fno-builtin -I$(TOOLCHAIN)/include $(INC) -Itest
# a new compiler rebuilds the C
CLANG   := $(wildcard $(LLVM)/clang)
AS      := $(PYTHON) $(TOOLCHAIN)/tools/dsc-as --cpu=$(CPU)
CSRC    := $(wildcard $(CORE)/src/c/*.c) $(wildcard src/c/*.c)
ASRC    := $(CORE)/src/asm/dsp_dsc.asm src/asm/pclib_dsc.asm
HDRS    := $(CORE)/include/dsp.h $(CORE)/src/c/dsp_internal.h include/pclib.h

all: $(B)/board_test.bin

# one assembly file per C source, named after its library and file
LIBS    := $(foreach f,$(CSRC),$(B)/lib_$(notdir $(patsubst %/src/c/,%,$(dir $(f))))__$(basename $(notdir $(f))).s)

$(B)/lib_%.s: $(CSRC) $(HDRS) $(CLANG) | $(B)
	$(CC) -S $(word 1,$(foreach f,$(CSRC),$(if $(filter $*,$(notdir $(patsubst %/src/c/,%,$(dir $(f))))__$(basename $(notdir $(f)))),$(f)))) -o $@

$(B)/board_test.s: test/board_test.c $(HDRS) $(CLANG) | $(B)
	$(CC) -S $< -o $@

$(B)/board.s: ../board/board.c $(CLANG) | $(B)
	$(CC) -S $< -o $@

RUNTIME := $(addprefix $(TOOLCHAIN)/runtime/,$(shell $(MAKE) -s -C $(TOOLCHAIN)/runtime list))

$(RUNTIME):
	$(MAKE) -C $(TOOLCHAIN)/runtime

$(B)/board_test.bin: $(B)/board_test.s $(B)/board.s $(LIBS) $(ASRC) $(RUNTIME) | $(B)
	$(AS) -o $@ -l $(B)/board_test.lst $(TOOLCHAIN)/runtime/crt0.asm $(B)/board_test.s $(B)/board.s \
	    $(LIBS) $(ASRC) $(addprefix -L ,$(RUNTIME))

build/host_test: test/host_test.c $(CSRC) $(HDRS) | build
	$(HOSTCC) -std=c11 -O2 -Wall -Wextra $(INC) test/host_test.c $(CSRC) -lm -o $@

build/board_test_host: test/board_test.c $(CSRC) $(HDRS) | build
	$(HOSTCC) -std=c11 -O2 -Wall -Wextra -DHOST $(INC) test/board_test.c $(CSRC) -o $@

host-test: build/host_test build/board_test_host
	build/host_test
	build/board_test_host | tail -1

# the asm's calling convention: frames, callee-saved registers
asm-check:
	$(PYTHON) ../tools/asm_abi_check.py $(ASRC)

board-test: asm-check $(B)/board_test.bin build/board_test_host
	$(PYTHON) ../tools/board_run.py $(TOOLCHAIN) $(B)/board_test.bin $(B)/board_test.lst \
	    $$(build/board_test_host | sed -n 's/^checksum //p')

sim-test: asm-check $(B)/board_test.bin build/board_test_host
	$(PYTHON) ../tools/sim_run.py --cpu=$(CPU) $(TOOLCHAIN) $(B)/board_test.bin $(B)/board_test.lst \
	    $$(build/board_test_host | sed -n 's/^checksum //p')

build $(B):
	mkdir -p $@

clean:
	rm -rf build

.PHONY: all host-test board-test sim-test clean asm-check
