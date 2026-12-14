# Top-level targets for the DSP56800EX open toolchain.
#   make test    run the standalone test suite (no board needed)
#   make sim-test  the C differential tests on the simulator (needs llvm-build)
#   make hello   build examples/hello-asm and examples/hello-c

test:
	python3 -m unittest discover -s tests -v

sim-test:
	python3 tests/c/run_sim.py

hello:
	$(MAKE) -C examples/hello-asm
	$(MAKE) -C examples/hello-c

.PHONY: test sim-test hello
