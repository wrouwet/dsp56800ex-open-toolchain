# dsp56800ex-mclib: motor-control and power-conversion library, C and
# 56800EX assembly (see README.md).
#   make host-test    every function against double precision (gcc)
#   make              build/board_test.bin for the MC56F83000-EVK
#   make board-test   run it on the board: C vs asm bit for bit, board vs
#                     host checksum, cycles per call
# The board build needs a built dsp56800ex-open-toolchain next to this
# directory (or TOOLCHAIN=...).

TOOLCHAIN ?= ../dsp56800ex-open-toolchain
LLVM    ?= $(firstword $(wildcard $(abspath $(TOOLCHAIN)/bin)) $(abspath $(TOOLCHAIN)/../llvm-build/bin))
PYTHON  ?= python3
HOSTCC  ?= gcc
CC      := $(LLVM)/clang --target=dsc -O2 -g -ffreestanding -fno-builtin -I$(TOOLCHAIN)/include -Iinclude -Isrc/c -Itest
AS      := $(PYTHON) $(TOOLCHAIN)/tools/dsc-as
CSRC    := $(wildcard src/c/*.c)
HDRS    := include/mclib.h src/c/mc_internal.h

all: build/board_test.bin

build/lib_%.s: src/c/%.c $(HDRS) | build
	$(CC) -S $< -o $@

build/board_test.s: test/board_test.c $(HDRS) | build
	$(CC) -S $< -o $@

build/board.s: test/board.c | build
	$(CC) -S $< -o $@

RUNTIME := $(addprefix $(TOOLCHAIN)/runtime/,$(shell $(MAKE) -s -C $(TOOLCHAIN)/runtime list))
LIBS    := $(patsubst src/c/%.c,build/lib_%.s,$(CSRC))

$(RUNTIME):
	$(MAKE) -C $(TOOLCHAIN)/runtime

build/board_test.bin: build/board_test.s build/board.s $(LIBS) src/asm/mclib_dsc.asm $(RUNTIME) | build
	$(AS) -o $@ -l build/board_test.lst $(TOOLCHAIN)/runtime/crt0.asm build/board_test.s build/board.s \
	    $(LIBS) src/asm/mclib_dsc.asm $(addprefix -L ,$(RUNTIME))

build/host_test: test/host_test.c $(CSRC) $(HDRS) | build
	$(HOSTCC) -std=c11 -O2 -Wall -Wextra -Iinclude -Isrc/c test/host_test.c $(CSRC) -lm -o $@

build/board_test_host: test/board_test.c $(CSRC) $(HDRS) | build
	$(HOSTCC) -std=c11 -O2 -Wall -Wextra -DHOST -Iinclude -Isrc/c test/board_test.c $(CSRC) -o $@

host-test: build/host_test build/board_test_host
	build/host_test
	build/board_test_host | tail -1

board-test: build/board_test.bin build/board_test_host
	$(PYTHON) tools/board_run.py $(TOOLCHAIN) build/board_test.bin build/board_test.lst \
	    $$(build/board_test_host | sed -n 's/^checksum //p')

build:
	mkdir -p $@

clean:
	rm -rf build

.PHONY: all host-test board-test clean
