Hardware experiment for docs/hardware-findings.md 14 (branches inside DO
loops). Copy t_dobranch.c and t_dobranch.asm into tests/c and run
`tests/c/run.py tests/c/t_dobranch.c` against the board; remove them
afterwards (they fail on the chip, by design of the experiment).
