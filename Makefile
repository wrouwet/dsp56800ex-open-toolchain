# The libraries (see README.md): core, mclib (motor control), pclib
# (power control), flib (single precision for the DSP56800EF).
# TOOLCHAIN= is passed through.
LIBS := core mclib pclib flib

all host-test clean:
	for d in $(LIBS); do $(MAKE) -C $$d $@ || exit 1; done

.PHONY: all host-test clean
