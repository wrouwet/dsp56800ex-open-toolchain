# The three libraries (see README.md): core, mclib (motor control), pclib
# (power control). TOOLCHAIN= is passed through.
LIBS := core mclib pclib

all host-test clean:
	for d in $(LIBS); do $(MAKE) -C $$d $@ || exit 1; done

.PHONY: all host-test clean
