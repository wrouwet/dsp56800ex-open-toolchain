# DSP56800EX instruction tables

- `opcodes.json`: every opcode entry from the *DSP56800E and DSP56800EX
  Reference Manual* (DSP56800ERM Rev. 3, public), Appendix A, extracted with
  `tools/isa/extract_opcodes.py` from `pdftotext -layout` output, including
  the 56800EX 32-bit multiplies. BFSC isn't decoded yet.

The decoder (`tools/isa/dsc56800ex.py`) and encoder (`tools/isa/dsc_asm.py`)
are both driven by this table; `tools/isa/test_roundtrip.py` checks that
they are inverses on an image, and `tools/isa/lst_check.py` re-decodes a
dsc-as listing.

Rules learned beyond what the manual's tables say, checked by running
instructions on the chip:
- Split fields read in bit-position order, except the Bcc <OFFSET18>
  condition field, whose lone bit is the MSB.
- 5-bit register fields: bits 11:7 use Table A-11, bits 4:0 Table A-12;
  with two fields the source is at bits 4:0.
- Two-register forms (FFF,FFF / EEE,EEE / Rn,Rn) keep the source in the low
  field (bbb, aaa, n).
- Long accesses encode absolute addresses and offsets halved.
- PC-relative offsets count from the word after the opcode word; BRSET/BRCLR
  count from the end of the instruction. DO stores the loop's last address
  (operand - 1). SUBA #<1-64>,SP stores 64 - n.
- ADDA #xxxx,Rm,Rn is signed 17-bit: bit V of the opcode is bit 16.
- X:(Rn+xxxx) zero-extends the offset for .BP byte accesses and sign-extends
  it for word and long accesses.
- With both address and immediate extension words, the address word comes
  first.
- MOVE.W/MOVEU.W share encodings; the register decides which one it is.
- Product operand order is cosmetic, except MPYSU/MACSU, which use table
  order.
