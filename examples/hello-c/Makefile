# hello-c for the MC56F83000-EVK, compiled with clang (DSC backend).
#   make         compile and assemble build/hello.bin (+ listing)
#   make flash   program it with the on-board probe and run it
#   make uart    open the UART console in this terminal (picocom, 115200 8N1)
#   make gdb     source-level debugger (tools/dsc-gdb); make clean all OPT=-O0
#                first for code that steps line by line like the source
#   make halt | go | step | regs | reset     basic debugging through the probe
#   make dis     disassemble the image; build/hello.lst has the listing

TOP     := ../..
# clang/llc: bin/ of the release tarball, or compiler/setup.sh's build
LLVM    ?= $(firstword $(wildcard $(abspath $(TOP)/bin)) $(abspath $(TOP)/../llvm-build/bin))
PYTHON  ?= python3
OPT     ?= -O2
# -g adds debug info (build/hello.dbg); it doesn't change the code
CC      := $(LLVM)/clang --target=dsc $(OPT) -g -ffreestanding -fno-builtin -I$(TOP)/include
AS      := python3 $(TOP)/tools/dsc-as
PROBE   := $(PYTHON) $(TOP)/tools/dsc-probe

OUT     := build/hello

all: $(OUT).bin

build/%.s: %.c $(TOP)/include/mc56f83789.h | build
	$(CC) -S $< -o $@

RUNTIME := $(addprefix $(TOP)/runtime/,$(shell $(MAKE) -s -C $(TOP)/runtime list))

$(RUNTIME):
	$(MAKE) -C $(TOP)/runtime

$(OUT).bin: $(TOP)/runtime/crt0.asm build/hello.s $(RUNTIME) $(TOP)/include/mc56f83789.inc $(TOP)/tools/dsc-as | build
	$(AS) -o $@ -l $(OUT).lst $(TOP)/runtime/crt0.asm build/hello.s $(addprefix -L ,$(RUNTIME))

$(TOP)/include/mc56f83789.h: $(TOP)/include/mc56f83789.inc $(TOP)/tools/inc2h
	$(TOP)/tools/inc2h $< > $@

build:
	mkdir -p $@

flash: $(OUT).bin
	$(PROBE) flash 0 $<

uart:
	$(TOP)/tools/uart-console

gdb: $(OUT).bin
	$(PYTHON) $(TOP)/tools/dsc-gdb $<

halt go step regs reset:
	$(PROBE) $@

dis: $(OUT).bin
	python3 $(TOP)/tools/dsc-objdump $<

clean:
	rm -rf build

.PHONY: all flash uart gdb clean halt go step regs reset dis
