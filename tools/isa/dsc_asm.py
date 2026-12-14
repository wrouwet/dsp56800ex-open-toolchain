"""DSP56800EX instruction encoder: the inverse of dsc56800ex.render().

encode(text, addr, evaluate) returns the words for one instruction. It tries
every opcode entry with a matching mnemonic, matches the operand text against
the entry's template, and picks the shortest encoding that decodes back to
the same entry.
"""
import re

import dsc56800ef

import dsc56800ex as isa
from dsc56800ex import (T_SSS32, T_DD32, T_SS32, T_GG32, T_qqq_IMPY, T_qqq_IMAC,
                        T_qqq_IMPYUU_FF, T_CCC, T_CCCC, T_DD, T_DDDDD, T_EEE, T_F, T_FF, T_FFF, T_GGG,
                        T_GGGG, T_JJ, T_JJJ, T_JJJJJ, T_NNN, T_QQ, T_QQQ, T_QQQ_SHIFT,
                        T_QQQ_SU, T_RR, T_RRR, T_ccc, T_dd, T_dddd_L, T_ddddd, T_fff,
                        T_hhh, T_hhhh, T_iii_SP, T_vvvv, QQQ_SHIFT_OPS, QQQ_SU_OPS)

AGU24_REGS = {"R0", "R1", "R2", "R3", "R4", "R5", "N", "SP"}
UNSIGNED_REGS = {"R0", "R1", "R2", "R3", "R4", "R5", "N", "SP", "M01", "N3",
                 "LA", "LC", "HWS", "OMR", "SR"}


class AsmError(Exception):
    pass


class NoMatch(Exception):
    """This entry doesn't fit the operands; try the next one."""


def _idx(table, name):
    name = name.upper()
    for i, r in enumerate(table):
        if r is not None and r.upper() == name:
            return i
    raise NoMatch


class Fields:
    """Field values being assembled for one entry."""

    def __init__(self, entry):
        self.e = entry
        self.vals = {}          # letter -> value (whole letter)
        self.run_vals = {}      # (letter, run width) -> value
        self.ext = []           # extension words, template order
        self.prefix = None      # address bits 23:16 for the prefix word
        self.pairs = {}         # pair field -> {position: name}
        self.seen = {}          # token -> occurrences so far (Rn,Rn / FFF,FFF)

    def nth(self, t):
        k = self.seen.get(t, 0)
        self.seen[t] = k + 1
        return k

    def ext_imm(self, *words):
        self.ext += [("i", w) for w in words]

    def ext_addr(self, *words):
        self.ext += [("A", w) for w in words]

    def set(self, letter, value, width=None):
        key = (letter, width) if width else letter
        store = self.run_vals if width else self.vals
        if key in store and store[key] != value:
            raise NoMatch
        store[key] = value

    def words(self):
        e = self.e
        f, width, runs = e.fields([0] * len(e))
        out = []
        # Extension words in the order Entry.ext_words() reads them back
        # (tag order), then mapped onto pattern positions.
        letters = e.ext_letters()
        if "i" in letters and "A" in letters:
            imm = iter([w for c, w in self.ext if c == "i"])
            adr = iter([w for c, w in self.ext if c == "A"])
            try:
                ext = [next(imm) if c == "i" else next(adr) for c in letters]
            except StopIteration:
                raise NoMatch
        else:
            ext = [w for _, w in self.ext]
        tags = [t for t, k in zip(e.tags, e.kinds) if k == "ext"]
        if any(tags):
            order = {"s": 0, "d": 1, "lwr": 0, "upr": 1}
            ranked = sorted(range(len(tags)), key=lambda i: order.get(tags[i], 0))
            placed = [0] * len(tags)
            for src, dst in enumerate(ranked):
                placed[dst] = ext[src]
            ext = placed
        ext_iter = iter(ext)
        positions = self._positions()
        for w_i, (pat, kind) in enumerate(zip(e.words, e.kinds)):
            if kind == "ext":
                try:
                    out.append(next(ext_iter) & 0xFFFF)
                except StopIteration:
                    raise NoMatch
                continue
            if kind == "prefix":
                p = self.prefix or 0
                out.append(0xE030 | ((p >> 5) & 7) << 8 | ((p >> 4) & 1) << 6 | (p & 0xF))
                continue
            word = 0
            for bit, c in enumerate(pat):
                if c in "01":
                    word |= int(c) << (15 - bit)
            out.append(word)
        # Scatter field values into their bit positions.
        for letter, plist in positions.items():
            for (w_i, bit), v_bit in plist:
                out[w_i] |= v_bit << (15 - bit)
        return out

    def _positions(self):
        """(word, bit) -> value bit for every assigned field."""
        e = self.e
        runs = {}       # letter -> list of runs, each a list of (word, bit)
        for w_i, (pat, kind) in enumerate(zip(e.words, e.kinds)):
            if kind != "base":
                continue
            prev = None
            for bit, c in enumerate(pat):
                if c in "01":
                    prev = None
                    continue
                r = runs.setdefault(c, [])
                if prev == c:
                    r[-1].append((w_i, bit))
                else:
                    r.append([(w_i, bit)])
                prev = c
        out = {}
        for letter, rs in runs.items():
            plist = []
            for (key_letter, w), v in self.run_vals.items():
                if key_letter == letter:
                    run = next((r for r in rs if len(r) == w), None)
                    if run is None:
                        raise NoMatch
                    plist += [(pos, (v >> (w - 1 - k)) & 1) for k, pos in enumerate(run)]
            if letter in self.vals:
                # Same ordering as Entry.fields(): position order, except
                # the split condition field, whose lone bit is the MSB.
                if len(rs) > 1 and letter == "C":
                    longest = max(range(len(rs)), key=lambda k: len(rs[k]))
                    ordered = [p for k, r in enumerate(rs) if k != longest for p in r] + rs[longest]
                else:
                    ordered = [p for r in rs for p in r]
                n = len(ordered)
                v = self.vals[letter]
                if v >> n:
                    raise NoMatch
                plist += [(pos, (v >> (n - 1 - k)) & 1) for k, pos in enumerate(ordered)]
            out[letter] = plist
        return out


_NUM = r"(?P<num>[^,()]+?)"


def _template_regex(op):
    """Regex for one template operand, plus the template tokens in order."""
    parts, toks, last = [], [], 0
    for m in isa._TOKEN.finditer(op):
        parts.append(re.escape(op[last:m.start()]))
        t = m.group(0)
        toks.append(t)
        parts.append(_token_regex(t, len(toks) - 1))
        last = m.end()
    parts.append(re.escape(op[last:]))
    return re.compile("^" + "".join(parts) + "$", re.I), toks


def _token_regex(t, i):
    g = f"t{i}"
    if t.startswith("X:(") or t.startswith(("X:<", "P:<")):
        # Whole memory operand; parsed by the token handler.
        return f"(?P<{g}>[XP]:.+)"
    if t.startswith("#"):
        return f"(?P<{g}>#.+)"
    if t in ("X:xxxx", "X:xxxxxx", "X:aa"):
        return f"(?P<{g}>X:[^(<].*)"
    if t.startswith("<") or t == "AA":
        return f"(?P<{g}>[^,]+)"
    return f"(?P<{g}>[~-]?[A-Za-z][A-Za-z0-9]*)"


def _split_ops(s):
    """Split a template's operands (commas inside <...> belong to tokens)."""
    return isa._split_ops(s) if s else []


def _split_source_ops(s):
    """Split source operands on commas outside parentheses."""
    out, depth, cur = [], 0, ""
    for c in s:
        depth += c == "("
        depth -= c == ")"
        if c == "," and depth == 0:
            out.append(cur)
            cur = ""
        else:
            cur += c
    return out + [cur] if s else []


def encode(text, addr, evaluate, decoder, prefer=None):
    """Encode one instruction. evaluate(expr) -> int. With prefer, an
    encoding of exactly that many words is taken when one exists (dsc-as
    asks for the size it reserved in an earlier pass instead of padding a
    shorter form with NOPs).

    The result depends only on text, addr, prefer and what the expressions
    evaluate to, so it is cached with the expressions it evaluated; a hit is
    used when they still give the same values (dsc-as encodes every line on
    every pass)."""
    cache = decoder.__dict__.setdefault("_enc_cache", {})
    key = (text, addr, prefer)
    hit = cache.get(key)
    if hit is not None:
        deps, words = hit
        try:
            if all(evaluate(x) == v for x, v in deps):
                return list(words)
        except Exception:
            pass                        # encode again; it raises if it must
    deps = []

    def ev(x):
        v = evaluate(x)
        deps.append((x, v))
        return v
    words = _encode_uncached(text, addr, ev, decoder, prefer)
    cache[key] = (tuple(deps), tuple(words))
    return words


def _encode_uncached(text, addr, evaluate, decoder, prefer):
    text = text.strip()
    mn = text.split(None, 1)[0] if text else ""
    if dsc56800ef.is_efpu(mn):
        if getattr(decoder, "cpu", "56800ex") != "56800ef":
            raise AsmError(f"{mn}: an EFPU instruction (DSP56800EF): needs --cpu=56800ef")
        try:
            return dsc56800ef.encode(text, evaluate)
        except dsc56800ef.EFError as err:
            raise AsmError(str(err))
    plain = re.sub(r"\+0\)", ")", text)
    if plain != text:
        # X:(Rn+0): prefer the plain X:(Rn) form where one exists.
        try:
            short = _encode(plain, addr, evaluate, decoder, prefer)
        except AsmError:
            short = None
        try:
            other = _encode(text, addr, evaluate, decoder, prefer)
        except AsmError:
            other = None
        if short and (other is None or len(short) <= len(other)):
            return short
        if other:
            return other
        raise AsmError(f"can't encode: {text}")
    return _encode(text, addr, evaluate, decoder, prefer)


def _encode(text, addr, evaluate, decoder, prefer=None):
    parts = text.split(None, 1)
    mnem = parts[0].upper()
    rest = parts[1].strip() if len(parts) > 1 else ""
    # Core operands are the first whitespace-free group; the rest is a
    # parallel move (or two, for dual reads).
    core, pmove = "", ""
    if rest:
        groups = _operand_groups(rest)
        core, pmove = groups[0], " ".join(groups[1:])
        if mnem == "MOVE.W" and core.upper().startswith("X:") and pmove and \
                pmove.upper().startswith("X:"):
            core, pmove = "", rest      # MOVE.W dual parallel read
    best = exact = None
    for e, cond in _candidates(decoder, mnem):
        try:
            fl = _match(e, core, pmove, addr, evaluate, cond)
            words = fl.words()
        except NoMatch:
            continue
        if _decodes_as(decoder, addr, words) is not e:
            continue
        if best is None or len(words) < len(best):
            best = words
        if prefer is not None and len(words) == prefer:
            exact = words
    if prefer is not None and exact is not None:
        return exact
    if best is None:
        raise AsmError(f"can't encode: {text}")
    return best


def _candidates(decoder, mnem):
    """The table entries (and cc conditions) for a mnemonic, in table
    order; cached on the decoder."""
    cache = decoder.__dict__.setdefault("_enc_candidates", {})
    c = cache.get(mnem)
    if c is None:
        c = [(e, cond) for e in decoder.entries
             for cond in [_mnemonic_matches(e.mnemonic, mnem)] if cond is not False]
        cache[mnem] = c
    return c


def _decodes_as(decoder, addr, words):
    """The entry these words decode as (None if none); cached, as the
    assembler encodes the same lines on every pass. The address only goes
    into the rendered text (PC-relative targets), never into which entry
    matches, so the words alone are the key."""
    cache = decoder.__dict__.setdefault("_enc_decoded", {})
    key = tuple(words)
    if key not in cache:
        insn = decoder.decode(addr, words + [0, 0, 0])
        cache[key] = insn.entry if insn else None
    return cache[key]


def _operand_groups(rest):
    """Split operands into whitespace-separated groups (core operation,
    parallel moves), keeping expressions such as "#(3 << 2) | 1" whole."""
    ops = "+-*/%|&^<>~,"
    groups = []
    for g in rest.split():
        if groups:
            cur = groups[-1]
            open_parens = cur.count("(") - cur.count(")")
            if open_parens > 0 or cur[-1] in ops or g[0] in ops + ")":
                groups[-1] = cur + g
                continue
        groups.append(g)
    return groups


def _mnemonic_matches(entry_mn, mn):
    """True, False, or the condition string for cc-style mnemonics."""
    if entry_mn == mn:
        return True
    if "cc" in entry_mn:
        head, tail = entry_mn.split("cc", 1)
        if mn.startswith(head) and mn.endswith(tail) and len(mn) == len(head) + 2 + len(tail):
            return mn[len(head):len(head) + 2].lower()
    return False


def _match(e, core, pmove, addr, evaluate, cond):
    fl = Fields(e)
    tpl = e.template
    tparts = tpl.split(" ", 1)
    if tparts[0].startswith("X:<ea_m>,reg1"):
        tparts = ["", tpl]
    t_ops = _split_ops(tparts[0])
    t_pm = tparts[1] if len(tparts) > 1 else ""
    ops = _split_source_ops(core)
    if len(ops) != len(t_ops):
        raise NoMatch
    if bool(t_pm) != bool(pmove):
        raise NoMatch
    if isinstance(cond, str):
        n = 4 if e.fields([0] * len(e))[1].get("C") == 4 else 3
        fl.set("C", _idx(T_CCCC if n == 4 else T_CCC, cond))
    regs_to_mem = len(t_ops) == 2 and not t_ops[0].startswith(("X:", "P:")) and \
        t_ops[1].startswith(("X:", "P:"))
    reg_move = e.mnemonic.startswith("MOVE") and len(t_ops) == 2 and \
        not any(o.startswith(("X:", "P:", "#")) for o in t_ops)
    fl.dest = ops[-1].strip().upper() if ops else ""
    for i, (t_op, op) in enumerate(zip(t_ops, ops)):
        side = "src" if (regs_to_mem or reg_move) and i == 0 else "dst"
        _match_op(fl, e, t_op, op, i, side, addr, evaluate)
    if t_pm:
        if "reg1" in t_pm:
            _match_dual(fl, pmove)
        else:
            t_pops = _split_ops(t_pm)
            pops = _split_source_ops(pmove)
            if len(pops) != len(t_pops):
                raise NoMatch
            for i, (t_op, op) in enumerate(zip(t_pops, pops)):
                side = "src" if len(t_pops) == 2 and not t_pops[0].startswith("X:") \
                    and i == 0 else "dst"
                _match_op(fl, e, t_op, op, i, side, addr, evaluate)
    _resolve_pairs(fl, e)
    # A one-operand form whose pattern also has a source field (NEG FFF,
    # "011111FFFbbb1111"): the register is repeated in bbb.
    if len(t_ops) == 1 and t_ops[0] == "FFF" and "F" in fl.vals and "b" not in fl.vals:
        f, width, runs = e.fields([0] * len(e))
        if width.get("b") == 3:
            fl.set("b", fl.vals["F"])
    return fl


def _match_op(fl, e, t_op, op, pos, side, addr, evaluate):
    rx, toks = _template_regex(t_op)
    m = rx.match(op.replace(" ", ""))
    if not m:
        raise NoMatch
    for i, t in enumerate(toks):
        _match_token(fl, e, t, m.group(f"t{i}"), pos, side, addr, evaluate)


def _halve_long(e, v):
    """Long accesses encode absolute addresses and offsets halved."""
    if not e.mnemonic.endswith(".L"):
        return v
    if v & 1:
        raise NoMatch          # long words must be on even addresses
    return v // 2


_REG_NAMES = re.compile(r"^\(?(R[0-5]|N|N3|SP|M01|[XY][01]|Y|[A-D][012]?|[A-D]10|"
                        r"LA2?|LC2?|HWS|OMR|SR|PC)\)?$", re.I)


# Symbols the program defines that are spelled like a register (a C
# function c0 or variable n). A bare name in an address or immediate operand
# that matches one exactly is that symbol; the compiler prints registers in
# upper case, so C0 stays the register. Set by dsc-as.
REG_NAMED_SYMBOLS = set()


def _num(s, evaluate):
    s = s.strip()
    if s.startswith("#"):
        s = s[1:]
    if _REG_NAMES.match(s) and s not in REG_NAMED_SYMBOLS:
        raise NoMatch               # a register, e.g. JSR (R0), not an address
    try:
        return evaluate(s)
    except AsmError:
        raise
    except Exception:
        raise NoMatch


def _match_token(fl, e, t, s, pos, side, addr, evaluate):
    store = side == "src"
    f, width, runs = e.fields([0] * len(e))
    letters = set(width)
    S = s.upper()

    def reg(table, letter, run_width=None):
        fl.set(letter, _idx(table, S), run_width)

    if t == "F":
        return reg(T_F, "F")
    if t == "~F":
        return fl.set("F", _idx(T_F, S) ^ 1)
    if t == "F1":
        return fl.set("F", _idx(["A1", "B1"], S))
    if t == "FF":
        # SAT FF,FFF: the source is bb, F is the 3-bit destination.
        if "b" in letters and width["b"] == 2:
            return reg(T_FF, "b")
        if "F" in letters:
            return reg(T_FF, "F", 2 if width["F"] != 2 else None)
        return reg(T_FF, "b")
    if t == "FFF":
        if "F" in letters and "b" in letters and width["b"] == 3 and \
                e.template.count("FFF") >= 2 and fl.nth("FFF") == 0:
            return reg(T_FFF, "b")              # "FFF,FFF": source in bbb
        if "F" in letters:
            return reg(T_FFF, "F", 3 if width["F"] != 3 else None)
        return reg(T_FFF, "b")
    if t == "FFF1":
        if "J" in letters and width["J"] == 5:
            fl.pairs.setdefault("J", {})[pos] = S
            return
        return reg(T_ccc, "c" if "c" in letters else "F")
    if t == "fff":
        return reg(T_fff, "f")
    if t == "EEE":
        if "E" in letters and "a" in letters and width["a"] == 3:
            return reg(T_EEE, "a" if pos == 0 else "E")
        return reg(T_EEE, "E" if "E" in letters else "a")
    if t == "GGG":
        return reg(T_GGG, "G")
    if t == "GGGG":
        return reg(T_GGGG, "G")
    if t == "DD":
        if "J" in letters:
            fl.pairs.setdefault("JDD", {})[0] = S
            return
        return reg(T_DD, "D")
    if t in ("DDDDD", "HHHHH", "SSSS"):
        letter, lsb = e.reg5_field(pos)
        if lsb == 7:
            col = 1 if store else 0
            idx = next((i for i, r in enumerate(T_DDDDD) if r[col] and r[col] == S), None)
        else:
            idx = next((i for i, r in enumerate(T_ddddd) if r == S), None)
        if idx is None:
            raise NoMatch
        unsigned = S in UNSIGNED_REGS
        if t == "HHHHH" and unsigned or t == "SSSS" and not unsigned:
            raise NoMatch
        return fl.set(letter, idx)
    if t == "dd":
        return reg(T_dd, "d")
    if t in ("HHH", "HHH.L", "HHHH", "HHHH.L"):
        tab = T_hhh if t in ("HHH", "HHH.L") else T_hhhh
        col = (2 if t.endswith(".L") else 0) + (1 if store else 0)
        idx = next((i for i, r in enumerate(tab) if r[col] and r[col] == S), None)
        if idx is None:
            raise NoMatch
        return fl.set("h", idx)
    if t == "dddd.L":
        return reg(T_dddd_L, "d")
    if t == "SSS":
        return reg(T_NNN, "S")
    if t == "Rn" and len(re.findall(r"\bRn\b", e.template)) >= 2 and \
            "n" in letters and width["n"] == 3 and fl.nth("Rn") == 0:
        return fl.set("n", _idx(T_RRR, S))      # "Rn,Rn": source in the n field
    if t in ("RRR", "Rn"):
        return _set_rn(fl, letters, width, S)
    if t in ("q1.h", "q1.l", "q2.h", "q2.l"):
        fl.pairs.setdefault("q", {})[0 if t.startswith("q1") else 1] = S
        return
    if t in ("XA1", "XA2"):
        fl.pairs.setdefault("XA", {})[0 if t == "XA1" else 1] = S
        return
    if t == "XD":
        return fl.set("e", _idx(T_DD32, S))
    if t in ("XK1", "XK2"):
        fl.pairs.setdefault("XK", {})[0 if t == "XK1" else 1] = S
        return
    if t == "XG":
        return fl.set("g", _idx(T_GG32, S))
    if t == "#xxx":
        v = _num(s, evaluate)
        if not -0x8000 <= v <= 0xFFFF:
            raise NoMatch
        fl.ext_imm(v & 0xFFFF)
        return
    if t in ("Q1", "Q2", "Q3", "Q4", "-Q1"):
        first = t in ("Q1", "Q3", "-Q1")
        if e.mnemonic in QQQ_SU_OPS:
            first = pos == 0                    # MPYSU/MACSU: table order
        fl.pairs.setdefault("Q", {})[0 if first else 1] = S.lstrip("-")
        return
    if t == "#xxxx" and "V" in "".join(e.words):
        # ADDA #xxxx,Rm,Rn: signed 17-bit, bit V of the opcode is bit 16.
        v = _num(s, evaluate)
        if 0xFF0000 <= v <= 0xFFFFFF:
            v -= 0x1000000
        if not -0x10000 <= v <= 0xFFFF:
            raise NoMatch
        fl.set("V", (v >> 16) & 1)
        fl.ext_imm(v & 0xFFFF)
        return
    if t in ("#xxxx", "#<MASK16>"):
        v = _num(s, evaluate)
        if t == "#xxxx" and isa.sign_extends_imm16(e.mnemonic):
            # Sign-extended: accept the 32-bit form of a negative value, and
            # the 24-bit form for a 24-bit register (Rn, N, SP). For a 32-bit
            # destination $00FF8000..$00FFFFFF are positive and need the
            # long form.
            if 0xFF8000 <= v <= 0xFFFFFF and getattr(fl, "dest", "") in AGU24_REGS:
                v -= 0x1000000
            elif 0xFFFF8000 <= v <= 0xFFFFFFFF:
                v -= 0x100000000
            if not -0x8000 <= v <= 0x7FFF:
                raise NoMatch
        elif not -0x8000 <= v <= 0xFFFF:
            raise NoMatch
        fl.ext_imm(v & 0xFFFF)
        return
    if t == "#xxxxxx":
        v = _num(s, evaluate)
        if -0x800000 <= v < 0:
            v &= 0xFFFFFF               # signed 24-bit (ADDA, MOVE.L to Rn)
        if not 0 <= v <= 0xFFFFFF:
            raise NoMatch
        if "lwr" in e.tags:
            fl.ext_imm(v & 0xFFFF, v >> 16)
        else:
            fl.prefix = v >> 16
            fl.ext_imm(v & 0xFFFF)
        return
    if t == "#xxxxxxxx":
        v = _num(s, evaluate) & 0xFFFFFFFF
        fl.ext_imm(v & 0xFFFF, v >> 16)
        return
    if t.startswith("#<"):
        v = _num(s, evaluate)
        rng = t[2:-1].replace("–", "-")
        if rng == "MASK8":
            if 0 <= v <= 0xFF:
                fl.set("U", 0)
                fl.set("i", v)
            elif v & 0xFF == 0 and v <= 0xFF00:
                fl.set("U", 1)
                fl.set("i", v >> 8)
            else:
                raise NoMatch
            return
        letter = next((c for c in "Bia" if c in letters), None)
        if letter is None:
            raise NoMatch
        n = width[letter]
        lo, hi = _range(rng)
        if not lo <= v <= hi:
            raise NoMatch
        if rng == "1-64":
            v = (64 - v) & 63   # stored as 64 - n
        return fl.set(letter, v & ((1 << n) - 1))
    if t == "X:xxxx":
        v = _halve_long(e, _num(s[2:], evaluate))
        if not 0 <= v <= 0xFFFF:
            raise NoMatch
        fl.ext_addr(v)
        return
    if t == "X:xxxxxx":
        v = _halve_long(e, _num(s[2:], evaluate))
        if not 0 <= v <= 0xFFFFFF:
            raise NoMatch
        fl.prefix = v >> 16
        fl.ext_addr(v & 0xFFFF)
        return
    if t == "X:aa":
        v = _num(s[2:], evaluate)
        if not 0 <= v <= 63:
            raise NoMatch
        return fl.set("p", v)
    if t == "X:<<pp":
        if not S.startswith("X:<<"):
            raise NoMatch
        v = _num(s[4:], evaluate)
        if not 0xFFC0 <= v <= 0xFFFF:
            raise NoMatch
        return fl.set("p", v - 0xFFC0)
    if t in ("X:<ea_m>", "P:<ea_m>"):
        m = re.match(r"^([XP]):\((R[0-3])\)\+(N?)$", S)
        if not m or m.group(1) != t[0]:
            raise NoMatch
        fl.set("R", _idx(T_RR, m.group(2)))
        fl.set("m", 1 if m.group(3) else 0)
        return
    if t == "X:<ea_MM>":
        m = re.match(r"^X:\((R[0-5]|N|SP)(\)\+|\+N\)|\)-|\))$", S)
        if not m:
            raise NoMatch
        fl.set("M", {")+": 0, "+N)": 1, ")-": 2, ")": 3}[m.group(2)])
        return _set_rn(fl, letters, width, m.group(1))
    if t.startswith("X:("):
        return _match_indexed(fl, e, t, s, letters, width, evaluate)
    if t in ("<OFFSET7>", "AA"):
        # BRSET/BRCLR (AA) count from the end of the instruction.
        base = addr + len(e) if t == "AA" else addr + (2 if e.has_prefix else 1)
        off = _num(s, evaluate) - base
        if not -64 <= off <= 63:
            raise NoMatch
        fl.set("A", (off >> 6) & 1)
        fl.set("a", off & 0x3F)
        return
    if t == "<OFFSET18>":
        off = _num(s, evaluate) - (addr + (2 if e.has_prefix else 1))
        if not -(1 << 17) <= off < (1 << 17):
            raise NoMatch
        fl.set("A", (off >> 16) & 3)
        fl.ext_addr(off & 0xFFFF)
        return
    if t == "<OFFSET22>":
        off = _num(s, evaluate) - (addr + (2 if e.has_prefix else 1))
        if e.has_prefix:
            if not -(1 << 21) <= off < (1 << 21):
                raise NoMatch
            fl.prefix = (off >> 16) & 0xFF
            fl.ext_addr(off & 0xFFFF)
        else:
            if not -0x8000 <= off <= 0x7FFF:
                raise NoMatch
            fl.ext_addr(off & 0xFFFF)
        return
    if t == "<ABS16>":
        v = _num(s, evaluate) - (1 if e.mnemonic.startswith("DO") else 0)
        if not 0 <= v <= 0xFFFF:
            raise NoMatch
        fl.ext_addr(v)
        return
    if t == "<ABS19>":
        v = _num(s, evaluate)
        if not 0 <= v < (1 << 19):
            raise NoMatch
        fl.set("A", v >> 16)
        fl.ext_addr(v & 0xFFFF)
        return
    if t == "<ABS21>":
        v = _num(s, evaluate) - (1 if e.mnemonic.startswith("DO") else 0)
        if not 0 <= v < (1 << 21):
            raise NoMatch
        fl.prefix = v >> 16
        fl.ext_addr(v & 0xFFFF)
        return
    # Literal register or keyword in the template.
    if S != t.upper():
        raise NoMatch


def _range(rng):
    m = re.match(r"^(-?\d+)[-,](-?\d+)$", rng)
    if not m:
        raise NoMatch
    return int(m.group(1)), int(m.group(2))


def _set_rn(fl, letters, width, name):
    if "R" in letters:
        tab = T_RR if width["R"] == 2 else T_RRR
        return fl.set("R", _idx(tab, name))
    if "N" in letters:
        return fl.set("N", _idx(T_NNN, name))
    if "S" in letters:
        return fl.set("S", _idx(T_RRR, name))
    raise NoMatch


def _match_indexed(fl, e, t, s, letters, width, evaluate):
    inner = t[3:]
    S = s.upper().replace(" ", "")
    if inner.startswith("SP-xx)"):
        m = re.match(r"^X:\(SP-(.+)\)$", S)
        if not m:
            raise NoMatch
        n = _halve_long(e, _num(m.group(1), evaluate))
        if not 1 <= n <= 64:
            raise NoMatch
        return fl.set("a", 64 - n)
    if inner.startswith("SP-x)"):
        m = re.match(r"^X:\(SP-(.+)\)$", S)
        if not m:
            raise NoMatch
        n = -_num(m.group(1), evaluate)
        if n not in T_iii_SP:
            raise NoMatch
        return fl.set("i", T_iii_SP.index(n))
    m = re.match(r"^X:\((R[0-5]|N|SP)([+-].+)\)$", S)
    if m and m.group(2) == "+N":
        m = None        # X:(Rn+N) is the <ea_MM> form, not an offset named N
    if inner.startswith(("Rn+xxxxxx)", "RRR+xxxxxx)")):
        if not m:
            raise NoMatch
        v = _halve_long(e, _num(m.group(2), evaluate)) & 0xFFFFFF
        fl.prefix = v >> 16
        fl.ext_addr(v & 0xFFFF)
        return _set_rn(fl, letters, width, m.group(1))
    if inner.startswith(("Rn+xxxx)", "RRR+xxxx)")):
        if not m:
            raise NoMatch
        v = _halve_long(e, _num(m.group(2), evaluate))
        # Byte pointers (.BP) zero-extend the 16-bit offset (manual table
        # 6-4); word and long accesses sign-extend it (table 6-2).
        lo, hi = (0, 0xFFFF) if e.mnemonic.endswith(".BP") else (-0x8000, 0x7FFF)
        if not lo <= v <= hi:
            raise NoMatch
        fl.ext_addr(v & 0xFFFF)
        return _set_rn(fl, letters, width, m.group(1))
    if inner.startswith(("Rn+x)", "RRR+x)")):
        if not m:
            raise NoMatch
        v = _num(m.group(2), evaluate)
        if not 0 <= v <= 7:
            raise NoMatch
        fl.set("i", v)
        return _set_rn(fl, letters, width, m.group(1))
    if inner.startswith(("Rn)", "RRR)")):
        suffix = inner[inner.index(")"):].upper()
        m = re.match(r"^X:\((R[0-5]|N|SP)(\).*)$", S)
        if not m or m.group(2) != suffix:
            raise NoMatch
        return _set_rn(fl, letters, width, m.group(1))
    if S != t.upper():
        raise NoMatch


def _match_dual(fl, pmove):
    moves = pmove.upper().split()
    if len(moves) != 2:
        raise NoMatch
    m = re.match(r"^X:\((R[0-4])\)\+(N?),(\w+)$", moves[0])
    if not m:
        raise NoMatch
    primary = f"X:({m.group(1)}),{m.group(3)}"
    for v, (p, s) in T_vvvv.items():
        if p.upper() == primary and s.upper() == moves[1]:
            fl.set("v", v)
            fl.set("m", 1 if m.group(2) else 0)
            return
    raise NoMatch


# Products where swapping the two sources gives the same result; the
# assembler accepts either order for them.
COMMUTATIVE = {"MPY", "MPYR", "MAC", "MACR", "IMPY.L", "IMAC.L", "IMPY.W", "IMAC.W", "IMPYUU",
               "IMACUU", "MPY32", "MAC32", "IMPY32", "IMAC32", "MPY64", "IMPY64", "IMPY64UU"}


def _pair_index(tab, a, b, mn):
    for i, pr in enumerate(tab):
        if pr and pr[0] == a and pr[1] == b:
            return i
    if mn in COMMUTATIVE:
        for i, pr in enumerate(tab):
            if pr and pr[0] == b and pr[1] == a:
                return i
    raise NoMatch


def _resolve_pairs(fl, e):
    mn = e.mnemonic
    f, width, runs = e.fields([0] * len(e))
    if "Q" in fl.pairs:
        p = fl.pairs["Q"]
        tab = T_QQ if width.get("Q") == 2 else (
            T_QQQ_SHIFT if mn in QQQ_SHIFT_OPS else T_QQQ_SU if mn in QQQ_SU_OPS else T_QQQ)
        a, b = p.get(0), p.get(1)
        if "-C1" in e.template:                 # MAC -C1,Q2: Q2 is the second
            a, b = "C1", b if b is not None else a
        fl.set("Q", _pair_index(tab, a, b, mn))
    if "J" in fl.pairs:
        p = fl.pairs["J"]
        fl.set("J", _pair_index(T_JJJJJ, p.get(0), p.get(1), mn))
    if "q" in fl.pairs:
        p = fl.pairs["q"]
        tab = T_qqq_IMAC if mn.startswith("IMAC") else (
            T_qqq_IMPYUU_FF if mn == "IMPYUU" and e.template.endswith(",FF") else T_qqq_IMPY)
        fl.set("q", _pair_index(tab, p.get(0), p.get(1), mn))
    if "XA" in fl.pairs:
        p = fl.pairs["XA"]
        fl.set("s", _pair_index(T_SSS32, p.get(0), p.get(1), mn))
    if "XK" in fl.pairs:
        p = fl.pairs["XK"]
        fl.set("k", _pair_index(T_SS32, p.get(0), p.get(1), mn))
    if "JDD" in fl.pairs:
        src = fl.pairs["JDD"][0]
        tab = T_JJJ if width["J"] == 3 else T_JJ
        fval = fl.vals.get("F", 0)
        names = {"F": T_F[fval], "~F": T_F[fval ^ 1]}
        idx = next((i for i, s in enumerate(tab) if names.get(s, s) == src), None)
        if idx is None:
            raise NoMatch
        fl.set("J", idx)
