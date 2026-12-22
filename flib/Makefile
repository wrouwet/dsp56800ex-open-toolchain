# flib: single-precision kernels for the DSP56800EF (EFPU): C and EFPU assembly (see README.md).
#   make host-test    every function against double precision (gcc)
#   make sim-test     test/board_test.c built for the 56800EF and run on the
#                     instruction-set simulator: C vs asm bit for bit, checksum
#                     equal to the host build's, cycles from the simulator's
#                     timing model (estimates)
#   make CPU=56800ex board-test   the C alone in soft float on the EX board
#                     (MC56F83000-EVK): checksum equal to the host build's
# The target build needs a built dsp56800ex-open-toolchain: by default this
# directory is libs/flib inside it (TOOLCHAIN=... otherwise).

TOOLCHAIN ?= ../..
LLVM    ?= $(firstword $(wildcard $(abspath $(TOOLCHAIN)/bin)) $(abspath $(TOOLCHAIN)/../llvm-build/bin))
PYTHON  ?= python3
HOSTCC  ?= gcc
CPU     ?= 56800ef
INC     := -Iinclude -I../board
CC      := $(LLVM)/clang --target=dsc -mcpu=$(CPU) -O2 -g -ffreestanding -fno-builtin -I$(TOOLCHAIN)/include $(INC)
# a new compiler rebuilds the C
CLANG   := $(wildcard $(LLVM)/clang)
AS      := $(PYTHON) $(TOOLCHAIN)/tools/dsc-as --cpu=$(CPU)
CSRC    := $(wildcard src/c/*.c)
HDRS    := $(wildcard include/*.h)
B       := build/$(CPU)
# the EFPU assembly exists for the 56800EF only
ASRC    := $(if $(filter 56800ef,$(CPU)),$(wildcard src/asm/*_ef.asm))
TFLAGS  := $(if $(ASRC),,-DC_ONLY)

all: $(B)/board_test.bin

$(B)/lib_%.s: src/c/%.c $(HDRS) $(CLANG) | $(B)
	$(CC) -S $< -o $@

$(B)/board_test.s: test/board_test.c $(HDRS) $(ASRC) $(CLANG) | $(B)
	$(CC) $(TFLAGS) -S $< -o $@

$(B)/board.s: ../board/board.c $(CLANG) | $(B)
	$(CC) -S $< -o $@

RUNTIME := $(addprefix $(TOOLCHAIN)/runtime/,$(shell $(MAKE) -s -C $(TOOLCHAIN)/runtime list))

$(RUNTIME):
	$(MAKE) -C $(TOOLCHAIN)/runtime

LIBS    := $(patsubst src/c/%.c,$(B)/lib_%.s,$(CSRC))

$(B)/board_test.bin: $(B)/board_test.s $(B)/board.s $(LIBS) $(ASRC) $(RUNTIME)
	$(AS) -o $@ -l $(B)/board_test.lst $(TOOLCHAIN)/runtime/crt0.asm $(B)/board_test.s $(B)/board.s \
	    $(LIBS) $(ASRC) $(addprefix -L ,$(RUNTIME))

build/host_test: test/host_test.c $(CSRC) $(HDRS) | build
	$(HOSTCC) -std=c11 -D_DEFAULT_SOURCE -O2 -Wall -Wextra $(INC) test/host_test.c $(CSRC) -lm -o $@

build/board_test_host: test/board_test.c $(CSRC) $(HDRS) | build
	$(HOSTCC) -std=c11 -O2 -Wall -Wextra -DHOST $(INC) test/board_test.c $(CSRC) -lm -o $@

host-test: build/host_test build/board_test_host
	build/host_test
	build/board_test_host | tail -1

# the asm's calling convention: frames, callee-saved registers
asm-check:
	$(PYTHON) ../tools/asm_abi_check.py $(ASRC)

sim-test: asm-check $(B)/board_test.bin build/board_test_host
	$(PYTHON) ../tools/sim_run.py $(TOOLCHAIN) $(B)/board_test.bin $(B)/board_test.lst \
	    $$(build/board_test_host | sed -n 's/^checksum //p') --cpu=$(CPU)

board-test: asm-check $(B)/board_test.bin build/board_test_host
	@test $(CPU) = 56800ex || { echo "board-test: the board is a 56800EX (make CPU=56800ex board-test)"; exit 1; }
	$(PYTHON) ../tools/board_run.py $(TOOLCHAIN) $(B)/board_test.bin $(B)/board_test.lst \
	    $$(build/board_test_host | sed -n 's/^checksum //p')

build $(B):
	mkdir -p $@

clean:
	rm -rf build

.PHONY: all host-test sim-test board-test clean asm-check
