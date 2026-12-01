# Top-level targets for the DSP56800EX open toolchain.
#   make test    run the standalone test suite (no board needed)
#   make hello   build examples/hello-asm and examples/hello-c

test:
	python3 -m unittest discover -s tests -v

hello:
	$(MAKE) -C examples/hello-asm
	$(MAKE) -C examples/hello-c

.PHONY: test hello
