#!/usr/bin/env python3
"""dsc-gdb test: build demo.c with -g (at -O0 and -O2), flash it, drive
dsc-gdb in batch mode and check its answers. Needs the board, or --sim
for the instruction-set simulator in its place (--cpu=56800ef: built
with -mcpu=56800ef and debugged on the simulated EF).

  tests/gdb/run.py [-O0|-O2 ...] [--sim] [--cpu=56800ex|56800ef]
"""
import os
import re
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
TOP = os.path.dirname(os.path.dirname(HERE))
LLVM = os.environ.get("LLVM", os.path.join(os.path.dirname(TOP), "llvm-build", "bin"))
BUILD = os.path.join(HERE, "build")
DUMP = os.path.join(BUILD, "table.bin")
SAVED = os.path.join(BUILD, "bps.gdb")
SCRIPT = os.path.join(BUILD, "script.gdb")   # written by main() for source
SCRIPT_TEXT = "# for the source step\ndefine dbl\nprint $arg0 * 2\nend\nprint table[4]\n"

# (commands, [regexes that must appear in the output, in order]); a step
# of several lines is one command reading the lines after it.
SESSION_O0 = [
    ("break area2", [r"Breakpoint 1 at P:\w+: area2 at demo.c:22"]),
    ("run", [r"Breakpoint 1, area2 \(\) at demo.c:22", r"22\s+int16_t a = 0;"]),
    ("print *s", [r"\*s = \{name = \"tri\", pts = \{\{x = 0, y = 0\}, \{x = 4, y = 0\}, "
                  r"\{x = 0, y = 3\}\}, n = 3 '\\003', scale = 1.5\}"]),
    ("print s->pts[2].y", [r"s->pts\[2\]\.y = 3"]),
    ("bt", [r"#0\s+P:\w+ in area2 \(\) at demo.c:2\d", r"#1\s+P:\w+ in main \(\) at demo.c:48"]),
    ("finish", [r"Run till exit from area2", r"Value returned: 12"]),
    ("next", [r"49\s+int32_t s = sum\(table, 5\);"]),
    ("next", [r"50\s+counter \+= "]),
    ("print s", [r"s = 150"]),
    ("print a", [r"a = 12"]),
    ("print local", [r"local = 7"]),
    ("print table", [r"table = \{10, 20, 30, 40, 50\}"]),
    ("print table[3] + 0", [r"= 40"]),
    ("print/x table[1]", [r"= 0x14"]),
    ("print mode", [r"mode = FAST"]),
    ("print greeting", [r"greeting = \(const char \*\) 0x\w+ \"hello\""]),
    ("print tri.scale", [r"tri\.scale = 1\.5"]),
    ("print &table[2]", [r"\(.*\*\) 0x\w+"]),
    ("step", [r"41\s+return sum\(table, 2\)"]),
    ("print v", [r"v = 7"]),
    ("up", [r"#1\s+main \(\) at demo.c:50"]),
    ("print local", [r"local = 7"]),
    ("down", [r"#0\s+twice"]),
    # Calling functions in the program; registers and stack come back intact.
    ("print sum(table, 5)", [r"= 150"]),
    ("print sum(table+1, 3) + 1", [r"= 91"]),
    ("print area2(&tri)", [r"= 12"]),
    ("call twice(-5)", [r"twice\(-5\) = 20"]),
    ("print *(table+4)", [r"= 50"]),
    ("print v", [r"v = 7"]),
    ("bt", [r"#0\s+P:\w+ in twice \(\) at demo.c:41", r"#1\s+P:\w+ in main \(\) at demo.c:50"]),
    ("delete", []),
    ("tbreak demo.c:51", [r"Temporary breakpoint 2 at P:\w+: demo.c:51"]),
    ("continue", [r"Temporary breakpoint 2, main \(\) at demo.c:51"]),
    ("set var local = 100", []),
    ("print local", [r"local = 100"]),
    ("info locals", [r"local = 100"]),
    ("x/5dh &table", [r"10\s+20\s+30\s+40\s+50"]),
    ("info registers sp pc", [r"sp = 0x\w+\s+pc = 0x\w+"]),
    # Two hardware comparators: two breakpoints, and a breakpoint that
    # stops a next over the call containing it.
    ("break area2", [r"Breakpoint 3"]),
    ("break sum", [r"Breakpoint 4"]),
    ("continue", [r"Breakpoint 3, area2 \(\)"]),
    ("continue", [r"Breakpoint 4, sum \(\)"]),
    ("disable", []),
    ("tbreak demo.c:49", [r"Temporary breakpoint 5"]),
    ("continue", [r"Temporary breakpoint 5, main \(\) at demo.c:49"]),
    ("enable 4", []),
    ("next", [r"Breakpoint 4, sum \(\) at demo.c:3\d"]),
    ("info breakpoints", [r"4\s+break\s+y\s+P:\w+\s+sum at demo.c:3\d\s+\(hit 2 times\)"]),
    # Types and casts.
    ("ptype tri", [r"type = struct shape \{", r"char name\[8\];", r"struct point pts\[3\];",
                   r"float scale;", r"\}  /\* 28 bytes \*/"]),
    ("ptype mode", [r"type = enum mode \{OFF = 0, SLOW = 1, FAST = 2\}"]),
    ("whatis table", [r"type = int16_t\[5\]"]),
    ("whatis &tri", [r"type = struct shape \*"]),
    ("print (char)65", [r"= 65 'A'"]),
    ("print (float)3", [r"= 3"]),
    ("print (unsigned short)-1", [r"= 65535"]),
    ("print *(struct point *)&tri.pts[1]", [r"= \{x = 4, y = 0\}"]),
    ("print/x *(unsigned short *)0x1c200", [r"= 0x\w+"]),
    ("print ((int16_t *)&table)[4]", [r"= 50"]),
    ("print (table[1] + 1) * 2 / 3", [r"= 14"]),
    ("print -7 / 2", [r"= -3"]),
    ("print table[4] % 7", [r"= 1"]),
    # Hardware watchpoint (EOnCE data comparator) on a long: counter
    # changes once per loop iteration.
    ("delete", []),
    ("watch counter", [r"Hardware watchpoint \d+: counter"]),
    ("info breakpoints", [r"hw watch\s+y\s+X:\w+\s+counter"]),
    ("continue", [r"Hardware watchpoint \d+: counter", r"Old value = -?\d+",
                  r"New value = -?\d+", r"51\s+local\+\+;"]),
    # Artificial arrays, strings, jump.
    ("print tri.pts[1]@2", [r"= \{\{x = 4, y = 0\}, \{x = 0, y = 3\}\}"]),
    ("print/x table[1]@3", [r"= \{0x14, 0x1e, 0x28\}"]),
    ("x/s greeting", [r"X:0x\w+ \(bytes\):\s+\"hello\""]),
    ("x/s tri.name", [r"\"tri\""]),
    ("delete", []),
    ("set var local = 100", []),
    ("tbreak demo.c:48", [r"Temporary breakpoint \d+"]),
    ("set var counter = 5", []),
    ("jump demo.c:51", [r"Continuing at P:\w+", r"Temporary breakpoint \d+, main \(\) at demo.c:48"]),
    ("print counter", [r"counter = 5"]),
    ("print local", [r"local = 101"]),
    # Comparisons, conditional breakpoints, ignore counts.
    ("print tri.scale > 1 && !(table[1] != 20)", [r"= 1"]),
    ("print table[0] >= 11 || local == 101", [r"= 1"]),
    ("break sum if n == 2", [r"Breakpoint 8 at P:\w+: sum"]),
    ("continue", [r"Breakpoint 8, sum \(\)"]),
    ("bt", [r"#1\s+P:\w+ in twice \(\)"]),
    # Parts of the stack, locals per frame, frames by function.
    ("bt 1", [r"#0\s+P:\w+ in sum \(\)", r"\(More stack frames follow\.\.\.\)"]),
    ("bt -1", [r"\n #2\s+P:\w+ in main \(\)"]),
    ("bt full", [r"#0\s+P:\w+ in sum", r"\n        s = \d+", r"#1\s+P:\w+ in twice",
                 r"\n        No locals\.", r"#2\s+P:\w+ in main", r"\n        local = 10\d"]),
    ("frame function main", [r"#2  main \(\) at demo.c:50"]),
    ("print local", [r"local = 10\d"]),
    ("frame function area2", [r'No frame for function "area2"']),
    ("frame apply all info locals", [r"#0  sum", r"s = \d+", r"#1  twice", r"No locals\.",
                                     r"#2  main", r"local = 10\d"]),
    ("frame", [r"#2  main"]),
    ("frame 0", [r"#0  sum"]),
    ("info breakpoints", [r"stop only if n == 2"]),
    ("delete", []),
    ("break area2", [r"Breakpoint 9"]),
    ("ignore 9 2", [r"Will ignore next 2 crossings of breakpoint 9"]),
    ("continue", [r"Breakpoint 9, area2 \(\)"]),
    ("up", [r"main \(\) at demo.c:48"]),
    ("print local", [r"local = 104"]),
    # printf / echo / output.
    (r'printf "%d|%4x|%-3u|%c|%s|%5.2f|%%\n", local, table[1], table[0], 65, greeting, tri.scale',
     [r"104\|  14\|10 \|A\|hello\| 1\.50\|%"]),
    (r"echo [\x41\t\"b\"]\n", [r'\[A\t"b"\]']),
    ("output table[2]", [r"\n30\n"]),
    ("output/x tri.pts[1].x", [r"\n0x4\b"]),
    # x/i and info symbol (frame 1, main, is selected).
    ("x/2i area2", [r"P:\w+ <area2>:  ", r"P:\w+ <area2\+\d+>:  "]),
    ("x/i $pc", [r"P:\w+ <main\+\d+>:  \w{4}"]),
    ("info symbol $pc", [r"main \+ \d+ in P memory"]),
    ("info symbol &table[1]", [r"table\+2 in X memory"]),
    # Convenience variables.
    ("set $t = table[1] * 3", []),
    ("print $t + 1", [r"= 61"]),
    ("set $p = &table[2]", []),
    ("print *$p", [r"= 30"]),
    ("print $bpnum", [r"= 9"]),
    ("show convenience", [r"\$bpnum = 9", r"\$t = 60", r"\$p = .*0x"]),
    ("print $nosuch", [r"no register or convenience variable \$nosuch"]),
    ("break sum if n == $t - 55", [r"Breakpoint 10 at"]),
    ("continue", [r"Breakpoint 10, sum \(\)"]),
    ("print n", [r"n = 5"]),
    # list ranges, search.
    ("list 39,41", [r"39\s+static int32_t twice", r"41\s+return sum\(table, 2\)"]),
    ("list demo.c:46,47", [r"46\s+int16_t local = 7;", r"47\s+for"]),
    ("list ,33", [r"\n\s*24\s", r"33\s+int32_t s = 0;"]),
    ("search counter \\+=", [r"50\s+counter \+="]),
    ("forward-search nosuchtext", [r"Expression not found"]),
    # until without an argument: leave sum's loop (stopped in sum, n == 5).
    ("next", [r"35\s+s \+= t\[i\];"]),
    ("until", [r"36\s+return s;"]),
    ("print s", [r"s = 150"]),
    # SR and OMR flags (crt0 masks interrupts: I=3).
    ("info registers sr omr", [r"sr = 0x\w+ \[ [A-Z ]*I=3", r"omr = 0x\w+ \[ [A-Z ]*\]"]),
    ("info registers", [r"x0 = 0x\w+", r"sr \[ [A-Z ]*I=3"]),
    # Functions as values.
    ("print main", [r"main = \{int \(void\)\} 0x\w+ <main>"]),
    ("print &twice", [r"\(int32_t \(\*\)\(int32_t\)\) 0x\w+ <twice>"]),
    ("print *&sum", [r"\{int32_t \(const int16_t \*, int\)\} 0x\w+ <sum>"]),
    ("whatis twice", [r"type = int32_t \(int32_t\)"]),
    ("print $pc", [r"\(void \(\*\)\(\)\) 0x\w+ <sum\+\d+>"]),
    ("print *42", [r"not a pointer"]),
    # info address / variables / display.
    ("info address counter", [r'Symbol "counter" is static storage at address X:0x\w+']),
    ("info address s", [r'Symbol "s" is a variable']),
    ("info address twice", [r'Symbol "twice" is a function at address P:0x\w+']),
    ("info variables ^ta", [r"int16_t table\[5\];"]),
    ("display/x table[1]", [r"\d+: table\[1\] = 0x14"]),
    ("info display", [r"1:\s+y\s+/x table\[1\]"]),
    ("undisplay", []),
    ("info display", [r"There are no auto-display expressions now."]),
    # info frame (stopped in sum, n == 5).
    ("info frame", [r"Stack level 0, frame at X:\w+:", r"pc = P:\w+ in sum \(demo.c:\d+\); saved pc = P:\w+",
                    r"called by frame at X:\w+", r"args: t=\(const int16_t \*\) 0x\w+ <table>, n=5"]),
    ("up", [r"#1\s+main \(\)"]),
    ("info frame", [r"Stack level 1, frame at X:\w+:", r"caller of frame at X:\w+", r"args: none"]),
    ("down", [r"#0\s+sum \(\)"]),
    # print/FMT.
    ("print/t table[1]", [r"= 10100"]),
    ("print/o table[1]", [r"= 024"]),
    ("print/z table[1]", [r"= 0x0014"]),
    ("print/c 65", [r"= 65 'A'"]),
    ("print/x table", [r"= \{0xa, 0x14, 0x1e, 0x28, 0x32\}"]),
    ("print/a twice", [r"= 0x\w+ <twice>"]),
    ("output/t 5", [r"\n101\b"]),
    # Assignment expressions, compound operators, floats and enums.
    ("print table[3] = 44", [r"= 44"]),
    ("set var table[3] += 6", []),
    ("print table[3]", [r"table\[3\] = 50"]),
    ("set var tri.scale = table[0] / 4.0", []),
    ("print tri.scale", [r"tri\.scale = 2\.5"]),
    ("print tri.scale *= 3", [r"= 7\.5"]),
    ("print 2.5 * 2 + 1", [r"= 6"]),
    ("set var mode = SLOW", []),
    ("print mode == SLOW", [r"= 1"]),
    ("set var mode = FAST", []),
    ("set $acc = 1", []),
    ("print $acc <<= 4", [r"= 16"]),
    ("print 3 = 4", [r"not an lvalue"]),
    ("set print pretty on", []),
    ("print tri", [r"tri = \{\n  name = \"tri\",\n  pts = \{\{x = 0, y = 0\}", r"\n\}"]),
    ("set print pretty off", []),
    ("set print elements 2", []),
    ("print table", [r"table = \{10, 20\.\.\.\}"]),
    ("set print elements 64", []),
    ("info types int", [r"typedef short int16_t;", r"typedef long int32_t;"]),
    ("disassemble sum,+2", [r"demo.c:3\d", r"P:\w+\s+\w{4}\s+adda\s+#\d+,SP"]),
    # Layout with offsets: the float needs an even word, so a hole after n.
    ("ptype/o struct shape", [r"/\*\s+20\s+\|\s+1 \*/\s+uint8_t n;", r"3-byte hole",
                              r"/\*\s+24\s+\|\s+4 \*/\s+float scale;",
                              r"total size \(bytes\):\s+28"]),
    # Breakpoint commands (silent: no stop banner), then return with a value.
    ("delete", []),
    ("tbreak 49", [r"Temporary breakpoint \d+ at P:\w+: .*demo.c:49"]),
    ("continue", [r"main \(\) at demo.c:49"]),
    ("break sum", [r"Breakpoint \d+ at"]),
    ("commands\nsilent\nprint n\nend", [r">silent", r">end"]),
    ("info breakpoints", [r"break\s+y", r"silent", r"print n"]),
    ("continue", [r"n = 5"]),
    ("return 1000", [r"main \(\) at demo.c:49"]),
    ("delete", []),
    ("next", [r"50\s+counter \+= "]),
    ("print s", [r"s = 1000"]),
    # Memory search, dump/restore, user commands and command files
    # (table[3] is 50 since the set var steps).
    ("find &table, +10, 30, 50", [r"0x\w+ <table\+4>", r"1 pattern found\."]),
    ("find/b &tri, +8, \"tri\"", [r"0x\w+ <tri>", r"1 pattern found\."]),
    ("find &table, +10, 99", [r"Pattern not found\."]),
    (f"dump binary memory {DUMP} &table +10", [r"10 bytes from 0x\w+ written"]),
    ("print table[2] = 99", [r"= 99"]),
    (f"restore {DUMP} binary &table", [r"Restoring 10 bytes to 0x\w+"]),
    ("print table", [r"table = \{10, 20, 30, 50, 50\}"]),
    ("define addtab\nprint table[$arg0] + table[$arg1] + $argc\nend", [r'definition of "addtab"']),
    ("addtab 1 3", [r"= 72"]),
    (f"source {SCRIPT}", [r"= 50"]),
    ("dbl table[1]", [r"= 40"]),
    # Control flow in scripts.
    ("set $i = 0", []),
    ("while $i < 5\nif table[$i] > 25\nprint table[$i]\nelse\nprint -table[$i]\nend\n"
     "set $i = $i + 1\nend", [r"= -10\n", r"= -20\n", r"= 30\n", r"= 50\n", r"= 50\n"]),
    ("set $i = 0", []),
    ("while 1\nset $i = $i + 1\nif $i < 3\nloop_continue\nend\nloop_break\nprint 999\nend", []),
    ("print $i", [r"= 3\n"]),
    ("loop_break", [r"outside a while"]),
    ("define big\nif $arg0 > 100\necho big\\n\nelse\necho small\\n\nend\nend", []),
    ("big 7", [r"\nsmall\n"]),
    ("big table[1]*9", [r"\nbig\n"]),
    # save breakpoints writes commands that recreate them.
    ("break sum if n == 5", [r"Breakpoint \d+ at"]),
    ("ignore $bpnum 2", [r"Will ignore next 2 crossings"]),
    ("commands\nsilent\nprint n\nend", []),
    ("tbreak demo.c:51", [r"Temporary breakpoint"]),
    ("disable $bpnum", []),
    (f"save breakpoints {SAVED}", [r"Saved to file"]),
    ("delete", []),
    (f"source {SAVED}", []),
    ("info breakpoints", [r"break\s+y\s+P:\w+\s+sum", r"stop only if n == 5", r"silent",
                          r"print n", r"ignore next 2", r"tbreak\s+n\s+P:\w+"]),
    ("delete", []),
    # Line ranges and the variables of a scope.
    ("info line demo.c:35", [r'Line 35 of "demo.c" starts at address P:\w+ <sum\+\d+> '
                             r"and ends at P:\w+ <sum\+\d+>\."]),
    ("x/1i $_", [r"P:\w+ <sum\+\d+>:"]),
    ("info scope demo.c:26", [r"Scope for demo.c:26:",
                              r"Symbol s is a variable at frame base offset -\d+, length 4\.",
                              r"Symbol i is a variable at frame base offset -\d+, length 2\.",
                              r"Symbol q is"]),
    # Peripheral registers from the header's equates (OCCS and SIM are
    # always clocked; a gated block may not answer).
    ("info io", [r"MCM\s+X:c000\s+1 register\n", r"PIT0\s+X:e100\s+3 registers",
                 r"GPIOG\s+X:e260\s+4 registers", r"OCCS\s+X:e2b0\s+6 registers", r"SIM\s+X:e400\s+\d+ registers"]),
    ("info io occs ctrl", [r"OCCS_CTRL\s+X:e2b0 = 0x\w{4}  .*PRECS=\d"]),
    ("info io sim pce0 pce2", [r"SIM_PCE0\s+X:e40c = 0x\w{4}", r"SIM_PCE2\s+X:e40e = 0x\w{4}"]),
    ("info io nope", [r'No peripheral block "NOPE"']),
    ("info io sim bogus", [r"no register SIM_BOGUS in SIM"]),
    ("info program", [r"Program stopped at P:\w+ \(main\+\d+\)\.", r"stepped or halted"]),
    ("kill", [r"program killed"]),
    ("info program", [r"Program stopped at P:\w+"]),
    # More watchpoints, after the numbered breakpoints above. Back to main
    # first: single-stepping through the boot ROM after kill takes forever.
    ("delete", []),
    ("tbreak demo.c:50", []),
    ("continue", [r"Temporary breakpoint \d+, main \(\) at demo.c:50"]),
    ("watch counter", [r"Hardware watchpoint \d+: counter"]),
    # Two watchpoints: one comparator, so continue single-steps.
    ("watch table[0]", [r"Hardware watchpoint \d+: table\[0\]"]),
    ("continue", [r"\nWatchpoint \d+: counter", r"Old value = -?\d+", r"51\s+local\+\+;"]),
    ("info breakpoints", [r"\d+\s+watch\s+y\s+X:\w+\s+counter"]),
    ("delete", []),
    ("rwatch table[4]", [r"Hardware read watchpoint \d+: table\[4\]"]),
    ("continue", [r"Hardware read watchpoint \d+: table\[4\]", r"Value = \d+",
                  r"35\s+s \+= t\[i\];"]),
    ("delete", []),
    ("awatch tri.n", [r"Hardware access \(read/write\) watchpoint \d+: tri\.n"]),
    ("continue", [r"Value = 3 '\\003'", r"\n2[3-5]\s"]),
    ("info breakpoints", [r"acc watch\s+y\s+X:\w+\s+tri\.n"]),
    ("tbreak area2", []),
    ("continue", [r"read/access watchpoints need the hardware"]),
    # Conditions on watchpoints; disable frees the comparator.
    ("delete", []),
    ("rwatch table[2] if s == 30", [r"Hardware read watchpoint \d+: table\[2\]"]),
    ("info breakpoints", [r"read watch y\s+X:\w+\s+table\[2\]\n\s+stop only if s == 30"]),
    ("continue", [r"Value = 30", r"35\s+s \+= t\[i\];"]),
    ("print i", [r"i = 2"]),
    ("watch counter", []),
    ("continue", [r"read/access watchpoints need the hardware"]),
    ("disable", []),
    ("enable $bpnum", []),
    ("continue", [r"Hardware watchpoint \d+: counter", r"51\s+local\+\+;"]),
    ("info breakpoints", [r"read watch n\s+X:\w+\s+table\[2\]  \(hit 1 time\)",
                          r"hw watch\s+y\s+X:\w+\s+counter  \(hit 1 time\)"]),
    # The end of main (crt0's done loop: DEBUGHLT) and an unhandled vector.
    ("delete", []),
    ("set var $y0 = 3", []),
    ("jump *done", [r"\[Inferior 1 \(program\) exited with code 3\]"]),
    ("print $_exitcode", [r"= 3"]),
    ("info program", [r"It stopped: exited with code 3\."]),
    ("continue", [r"The program is not being run\."]),
    ("next", [r"The program is not being run\."]),
    ("set var $y0 = 0", []),
    ("jump *done", [r"\[Inferior 1 \(program\) exited normally\]"]),
    ("jump *4", [r"reached unexpected_irq through vector entry 2 \(P:000004; no __vec_2 handler\)",
                 r"Unexpected interrupt, unexpected_irq \(\)"]),
    ("bt", [r"#1\s+P:000006 in __vectors \(\)"]),
    ("tbreak main", []),
    ("run", [r"Temporary breakpoint \d+, main \(\) at demo.c:46"]),
    # Bitwise operators, shifts and ?: with C precedence.
    ("print/x table[1] | 0x100", [r"= 0x114"]),
    ("print table[1] ^ 0xff", [r"= 235"]),
    ("print 6 & 3 == 3", [r"= 0"]),
    ("print 1 << 4 + 1", [r"= 32"]),
    ("print -64 >> 2", [r"= -16"]),
    ("print table[0] > 5 ? table[1] : -1", [r"= 20"]),
    ("print 0 ? 1 : 2 ? 3 : 4", [r"= 3"]),
    ("print/x ~0", [r"= 0xffffffff"]),
    # A real interrupt without a handler: PIT0 (vector 95) at level 1,
    # set up through the registers (byte pointers: X word address * 2).
    ("tbreak sum", []),
    ("continue", [r"Temporary breakpoint \d+, sum \(\)"]),
    ("set var *(unsigned short *)(2 * 0xe40e) |= 8", []),
    ("set var *(unsigned short *)(2 * 0xe30d) = 0", []),
    ("set var *(unsigned short *)(2 * 0xe30a) = (*(unsigned short *)(2 * 0xe30a) & ~0x3000) | 0x1000", []),
    ("set var *(unsigned short *)(2 * 0xe101) = 400", []),
    ("set var *(unsigned short *)(2 * 0xe100) = 3", []),
    ("set var $sr = $sr & ~0x300", []),
    ("print/x $sr & 0x300", [r"= 0x0"]),
    ("continue", [r"unexpected interrupt: vector 95 \(no __vec_95 handler\), "
                  r"taken at P:\w+ in sum\+\d+ at demo.c:3[3-5]\."]),
    ("bt", [r"#0\s+P:\w+ in unexpected_irq", r"#1\s+P:\w+ in sum \(\)", r"#2\s+P:\w+ in main \(\)"]),
    ("info io intc ctrl", [r"INTC_CTRL\s+X:e31b = 0x\w{4}  VAB=95"]),
    # Value history: every print adds $N; $ and $$ count from the end.
    ("print 6 * 7", [r"= 42"]),
    ("print $ + 1", [r"\$ \+ 1 = 43"]),
    ("print $$", [r"\$\$ = 42"]),
    ("print tri", []),
    ("print $.pts[1]", [r"= \{x = 4, y = 0\}"]),
    ("print $$3", [r"\$\$3 = 43"]),
    ("show values", [r"\$\d+ = 42\n\$\d+ = 43\n\$\d+ = 42\n\$\d+ = \{name = \"tri\""]),
    ("print $99999", [r"History has not yet reached \$99999\."]),
]
SESSION_O2 = [
    # Everything is inlined into main at -O2 (area2 keeps its inline scope;
    # sum's code merges with its callers' and loses its own).
    ("break area2", [r"Breakpoint 1 at P:\w+: area2 at demo.c:2\d"]),
    ("run", [r"Breakpoint 1, area2 \(\) \(inlined into main\) at demo.c:2\d"]),
    ("bt", [r"#0\s+P:\w+ in area2 \(\) \(inlined into main\) at demo.c:2\d",
            r"#1\s+P:\w+ in main \(\) at demo.c:48"]),
    ("up", [r"#1\s+main \(\) at demo.c:48"]),
    ("frame 0", [r"#0\s+area2 \(\) \(inlined into main\)"]),
    ("print tri.pts[1].x", [r"= 4"]),
    ("print table", [r"table = \{10, 20, 30, 40, 50\}"]),
    ("print greeting", [r"\"hello\""]),
    ("info locals", []),
    ("next", [r"\d+\s+"]),
    ("delete", []),
    ("break demo.c:51", [r"Breakpoint 2 at P:\w+: demo.c:5\d"]),
    # The first instruction of line 51 may carry an inlined function's line.
    ("continue", [r"Breakpoint 2, (main \(\) at demo.c:5\d|\w+ \(\) \(inlined into main\) at demo.c:\d+)"]),
    ("print counter", [r"counter = -?\d+"]),
    # finish from an inlined call: runs until its code is left.
    ("delete", []),
    ("break area2", [r"Breakpoint 3 at"]),
    ("continue", [r"Breakpoint 3, area2 \(\) \(inlined into main\)"]),
    ("finish", [r"Run till exit from area2 \(\) \(inlined into main\)",
                r"main \(\) at demo.c:\d+"]),
    # Optimized: locations change along the code (location lists).
    ("info scope demo.c:26", [r"Symbol local is multi-location:",
                              r"  Range P:\w+-P:\w+: constant 7", r"\n, length 2\."]),
]


def sh(cmd, **kw):
    r = subprocess.run(cmd, capture_output=True, text=True, **kw)
    if r.returncode:
        sys.exit(f"failed: {' '.join(cmd)}\n{r.stdout}{r.stderr}")
    return r.stdout


SIM = False
CPU = "56800ex"


def build(opt):
    os.makedirs(BUILD, exist_ok=True)
    s = os.path.join(BUILD, f"demo{opt}-{CPU}.s")
    sh([os.path.join(LLVM, "clang"), "--target=dsc", f"-mcpu={CPU}", opt, "-g", "-ffreestanding",
        "-fno-builtin", "-S", os.path.join(HERE, "demo.c"), "-o", s])
    rt = os.path.join(TOP, "runtime")
    sh(["make", "-s", "-C", rt, f"LLVM={LLVM}"])
    libs = sorted(os.path.join(rt, "build", f) for f in os.listdir(os.path.join(rt, "build"))
                  if f.endswith(".s"))
    image = os.path.join(BUILD, f"demo{opt}-{CPU}.bin")
    sh([sys.executable, os.path.join(TOP, "tools", "dsc-as"), f"--cpu={CPU}", "-o", image,
        os.path.join(rt, "crt0.asm"), s] + [x for lib in libs for x in ("-L", lib)])
    return image


def session(image, steps):
    if not SIM:
        sh([sys.executable, os.path.join(TOP, "tools", "dsc-probe"), "flash", "0", image])
    # A step that fails (say, no breakpoint set) shouldn't let the next
    # continue run for the default 120 s.
    args = [sys.executable, os.path.join(TOP, "tools", "dsc-gdb"), "--batch", "--timeout", "30",
            image] + (["--sim", f"--cpu={CPU}"] if SIM else [])
    for c, _ in steps:
        # A step of several lines (commands ... end) is one prompt: the
        # lines after the first are read by that command.
        for line in c.split("\n"):
            args += ["-ex", line]
    r = subprocess.run(args, capture_output=True, text=True, timeout=600)
    out = r.stdout + r.stderr
    # Split the transcript per command and check each part.
    parts = re.split(r"^\(dsc-gdb\) ", out, flags=re.M)[1:]
    fails = 0
    for (c, pats), part in zip(steps, parts):
        pos = 0
        for pat in pats:
            m = re.compile(pat).search(part, pos)
            if not m:
                fails += 1
                print(f"  FAIL {c!r}: no /{pat}/ in:\n    " + part.strip().replace("\n", "\n    "))
                break
            pos = m.end()
    if len(parts) < len(steps):
        fails += 1
        print(f"  FAIL: only {len(parts)} of {len(steps)} commands ran\n{out[-2000:]}")
    return fails, out


# DSP56800EF only (simulator): the F registers.
SESSION_EF = [
    ("tbreak main", []),
    ("run", [r"Temporary breakpoint \d+, main \(\) at demo.c:4[67]"]),
    ("set var $f1 = 2.5", []),
    ("info registers f1", [r"f1 = 0x40200000 \(2\.5\)"]),
    ("set var $f2 = -3", []),
    ("info registers f2 fpcsr", [r"f2 = 0xc0400000 \(-3\)", r"fpcsr = 0x\w{8}"]),
    ("info registers", [r"f0 = 0x\w{8}", r"f7 = 0x\w{8}", r"fpcsr = 0x\w{8}"]),
]


# On the simulator PIT0 interrupts follow its timing model, which is
# close to the board's but not exact: the interrupt may land in another
# function, or in a later call of sum(), deeper in the stack.
SIM_PATTERNS = {
    r"taken at P:\w+ in sum\+\d+ at demo.c:3[3-5]\.": r"taken at P:\w+ in \w+\+\d+ at demo.c:\d+\.",
    r"#1\s+P:\w+ in sum \(\)": r"#1\s+P:\w+ in \w+ \(\)",
    r"#2\s+P:\w+ in main \(\)": r"#\d\s+P:\w+ in main \(\)",
}


def for_sim(steps):
    def relax(p):
        for a, b in SIM_PATTERNS.items():
            p = p.replace(a, b)
        return p
    return [(c, [relax(p) for p in pats]) for c, pats in steps]


def main():
    global SIM, CPU
    args = sys.argv[1:]
    SIM = "--sim" in args
    for a in args:
        if a.startswith("--cpu="):
            CPU = a.split("=", 1)[1]
            SIM = SIM or CPU == "56800ef"
    opts = [a for a in args if not a.startswith("--")] or ["-O0", "-O2"]
    total = 0
    os.makedirs(BUILD, exist_ok=True)
    with open(SCRIPT, "w") as f:
        f.write(SCRIPT_TEXT)
    for opt in opts:
        image = build(opt)
        steps = SESSION_O0 if opt == "-O0" else SESSION_O2
        if SIM:
            steps = for_sim(steps)
        if CPU == "56800ef":
            steps = steps + SESSION_EF
        fails, out = session(image, steps)
        if os.environ.get("SHOW"):
            print(out)
        where = f" ({CPU}, simulator)" if SIM else ""
        print(f"dsc-gdb {opt}{where}: {'ok' if not fails else f'FAIL {fails}'} ({len(steps)} commands)")
        total += fails
    sys.exit(1 if total else 0)


if __name__ == "__main__":
    main()
