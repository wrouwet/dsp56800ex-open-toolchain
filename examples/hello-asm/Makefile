# hello-asm for the MC56F83000-EVK.
#   make         assemble build/hello.bin (+ listing)
#   make flash   program it with the on-board probe and run it
#   make dis     disassemble the image
#   make uart    open the UART console in this terminal

TOP     := ../..
PYTHON  ?= $(firstword $(wildcard $(HOME)/mc56f83000-workspace/venv/bin/python) python3)
AS      := python3 $(TOP)/tools/dsc-as
OBJDUMP := python3 $(TOP)/tools/dsc-objdump
PROBE   := $(PYTHON) $(TOP)/tools/dsc-probe

SRCS    := startup.asm main.asm
OUT     := build/hello

all: $(OUT).bin

$(OUT).bin: $(SRCS) $(TOP)/include/mc56f83789.inc $(TOP)/tools/dsc-as $(wildcard $(TOP)/tools/isa/*.py) | build
	$(AS) -o $@ -l $(OUT).lst $(SRCS)

build:
	mkdir -p $@

flash: $(OUT).bin
	$(PROBE) flash 0 $<

dis: $(OUT).bin
	$(OBJDUMP) --end 0x400 $<

uart:
	$(TOP)/tools/uart-console

clean:
	rm -rf build

.PHONY: all flash dis uart clean
