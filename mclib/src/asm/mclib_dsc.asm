; dsp56800ex motor control library in 56800EX assembly: bit-exact with src/c (see
; include/mclib.h for the arithmetic). Calling convention of the LLVM
; toolchain: pointers in R2, R3, then A10 (as byte addresses: lsra makes
; word addresses), a frac16 argument in Y0, a frac16 result in Y0. C10,
; D10, R4, R5 are callee-saved; A, B, X0, Y0, Y1, R0-R3 are free.
;
; MPY/MAC give 2 * a * b exactly in a 36-bit accumulator; a move of the
; whole accumulator (A, not A1) to a 16-bit destination saturates, which
; is the C model's shift-and-saturate of the Q30 sum.

        .text

; void mc_phvolt_asm(const dsp_3ph_t *duty, frac16 udc, dsp_2ph_t *out)
mc_phvolt_asm:
        lsra    R2
        lsra    R3
        move.w  #21845,Y1               ; 2/3
        move.w  X:(R2),X0
        mpy     X0,Y1,A
        move.w  #-10923,Y1              ; -1/3
        move.w  X:(R2+1),X0
        mac     X0,Y1,A
        move.w  X:(R2+2),X0
        mac     X0,Y1,A
        move.w  A,X0                    ; u (saturating)
        mpy     X0,Y0,A
        move.w  A1,X:(R3)               ; alpha = (u udc) >> 15
        move.w  #18919,Y1               ; 1/sqrt3
        move.w  X:(R2+1),X0
        mpy     X0,Y1,A
        move.w  X:(R2+2),X0
        mac     -X0,Y1,A
        move.w  A,X0                    ; v
        mpy     X0,Y0,A
        move.w  A1,X:(R3+1)             ; beta
        rts

; frac16 mc_idc_asm(const dsp_3ph_t *duty, const dsp_3ph_t *i)
mc_idc_asm:
        lsra    R2
        lsra    R3
        move.w  X:(R2),X0               ; da
        move.w  X:(R3),Y0               ; ia
        mpy     X0,Y0,A
        move.w  X:(R2+1),X0
        move.w  X:(R3+1),Y0
        mac     X0,Y0,A
        move.w  X:(R2+2),X0
        move.w  X:(R3+2),Y0
        mac     X0,Y0,A                 ; 2 sum, 36 bits
        move.w  A,Y0                    ; saturated
        rts

; frac16 mc_vhz_asm(mc_vhz_t *c, frac16 f)
mc_vhz_asm:
        lsra    R2
        move.w  X:(R2+6),X0             ; kth
        mpy     X0,Y0,A
        move.w  A1,X0                   ; floor(kth f / 2^15)
        move.w  X:(R2+7),Y1
        add     X0,Y1                   ; wraps
        move.w  Y1,X:(R2+7)             ; theta
        move.w  Y0,A
        abs     A
        move.w  A,Y0                    ; |f|, saturated
        move.w  X:(R2),X0               ; flo
        cmp.w   X0,Y0
        ble     vh_min
        move.w  X:(R2+1),Y1             ; fhi
        cmp.w   Y1,Y0
        bge     vh_max
        sub     X0,Y0                   ; af - flo, > 0
        move.w  X:(R2+4),X0             ; slope
        mpy     X0,Y0,A
        move.w  X:(R2+5),X0             ; sh
        rep     X0
        asl     A
        move.w  X:(R2+2),B              ; vmin
        add     B,A
        move.w  X:(R2+3),B              ; vmax
        cmp     B,A
        tgt     B,A
        move.w  A1,Y0
        rts
vh_min:
        move.w  X:(R2+2),Y0
        rts
vh_max:
        move.w  X:(R2+3),Y0
        rts

; void mc_decouple_asm(const mc_decoup_t *k, dsp_dq_t *u)
; mc_decoup_t, word offsets: 0 ld, 1 lq, 2 psi, 3 w, 4 id, 5 iq.
mc_decouple_asm:
        lsra    R2
        lsra    R3
        move.w  X:(R2+3),Y0             ; w
        move.w  X:(R2+1),X0             ; lq
        mpy     X0,Y0,A
        move.w  A1,X0                   ; w lq / 2^15
        move.w  X:(R2+5),Y1             ; iq
        mpy     X0,Y1,B
        move.w  X:(R3),A                ; ud
        sub     B,A
        move.w  A,X:(R3)                ; ud, saturated
        move.w  X:(R2),X0               ; ld
        mpy     X0,Y0,A
        move.w  A1,X0                   ; w ld / 2^15
        move.w  X:(R2+4),Y1             ; id
        move.w  X:(R3+1),A              ; uq
        mac     X0,Y1,A
        move.w  X:(R2+2),X0             ; psi
        mac     X0,Y0,A
        move.w  A,X:(R3+1)              ; uq, saturated
        rts

; frac16 mc_torque_asm(const mc_torque_t *k, const dsp_dq_t *i)
mc_torque_asm:
        lsra    R2
        lsra    R3
        move.w  X:(R3),Y0               ; id
        move.w  X:(R2+1),X0             ; dl
        mpy     X0,Y0,A
        move.w  X:(R2),B                ; psi
        add     B,A
        move.w  A,Y0                    ; f, saturated
        move.w  X:(R3+1),Y1             ; iq
        mpy     Y0,Y1,A
        move.w  X:(R2+2),X0             ; sh
        rep     X0
        asl     A
        move.w  A,Y0                    ; saturated
        rts

; frac16 mc_plim_asm(mc_plim_t *l, const dsp_dq_t *v, frac16 id, frac16 iq)
; mc_plim_t, word offsets: 0 pmot, 1 pgen, 2 p.
mc_plim_asm:
        lsra    R2
        lsra    R3
        move.w  X:(R3),X0               ; vd
        mpy     Y0,X0,B                 ; 2 a
        move.w  X:(R3+1),X0             ; vq
        tfr     B,A
        mac     Y1,X0,A                 ; 2 s
        move.w  A,Y0
        move.w  Y0,X:(R2+2)             ; p, saturated
        tst.w   X0
        beq     pl_ret                  ; vq = 0
        move.w  X:(R2),Y0               ; pmot
        cmp     Y0,A
        bgt     pl_mot
        move.w  X:(R2+1),Y0             ; pgen
        add     Y0,A                    ; 2 s + pgen 2^16
        bge     pl_ret
        move.w  Y0,A
        neg     A                       ; lim = -pgen
        bfchg   #$8000,X0               ; flips the bound's direction
        bra     pl_div
pl_mot:
        move.w  Y0,A                    ; lim = pmot
pl_div:
        move.w  X0,R0                   ; sign: upper bound when >= 0
        sub     B,A
        move.w  A,Y0                    ; num, saturated
        move.w  Y1,R1                   ; iq
        move.w  X:(R3+1),Y1             ; vq
        jsr     dsp_div_asm              ; keeps R0, R1
        move.w  R1,A                    ; iq
        move.w  Y0,B                    ; q
        move.w  R0,X0
        tst.w   X0
        blt     pl_lower
        cmp     B,A
        tgt     B,A
        move.w  A,Y0
        rts
pl_lower:
        cmp     B,A
        tlt     B,A
        move.w  A,Y0
        rts
pl_ret:
        move.w  Y1,Y0                   ; iq
        rts

; frac16 mc_hfi_asm(mc_hfi_t *h, const dsp_dq_t *i)
mc_hfi_asm:
        lsra    R2
        lsra    R3
        move.w  X:(R2+1),X0             ; sgn
        move.w  X:(R3),Y0               ; id
        move.w  X:(R2+2),B              ; previous id
        move.w  Y0,A
        add     B,A
        asr     A
        move.w  A1,X:(R2+4)             ; fundamental d
        move.w  Y0,A
        sub     B,A                     ; dd
        move.w  Y0,X:(R2+2)
        tst.w   X0
        bge     hf_d
        neg     A
hf_d:
        move.w  A,X:(R2+7)              ; dmag, saturated
        move.w  X:(R3+1),Y0             ; iq
        move.w  X:(R2+3),B
        move.w  Y0,A
        add     B,A
        asr     A
        move.w  A1,X:(R2+5)             ; fundamental q
        move.w  Y0,A
        sub     B,A                     ; dq
        move.w  Y0,X:(R2+3)
        tst.w   X0
        bge     hf_q
        neg     A
hf_q:
        move.w  A,X:(R2+6)              ; err, saturated
        neg     X0
        move.w  X0,X:(R2+1)
        move.w  X:(R2),Y0               ; vh
        tst.w   X0
        bge     hf_v
        neg     Y0
hf_v:
        rts

; frac16 mc_bemfdq_asm(mc_bemfdq_t *o)
; Word offsets: 0 pid, 8 piq, 16 ki, 17 ku, 18 kw, 19 w, 20 i.d, 21 i.q,
; 22 u.d, 23 u.q, 24 iest.d, 25 iest.q, 26 e.d, 27 e.q. R4 keeps o (bytes).
mc_bemfdq_asm:
        adda    #2,SP
        move.l  R4,X:(SP)
        tfra    R2,R4
        tfra    R4,R0
        lsra    R0
        move.w  X:(R0+24),A
        move.w  X:(R0+20),B
        sub     B,A
        move.w  A,Y0                    ; iest.d - i.d, saturated
        jsr     dsp_pi_asm               ; R2 = &o->pid
        tfra    R4,R0
        lsra    R0
        move.w  Y0,X:(R0+26)            ; e.d
        move.w  X:(R0+25),A
        move.w  X:(R0+21),B
        sub     B,A
        move.w  A,Y0                    ; iest.q - i.q, saturated
        adda    #16,R4,R2               ; &o->piq, bytes
        jsr     dsp_pi_asm
        tfra    R4,R0
        lsra    R0
        move.w  Y0,X:(R0+27)            ; e.q
        move.w  X:(R0+19),Y0            ; w
        move.w  X:(R0+18),X0            ; kw
        mpy     X0,Y0,A
        move.w  A1,Y1                   ; wk = w kw / 2^15
        move.w  X:(R0+24),Y0            ; iest.d
        move.w  X:(R0+16),X0            ; ki
        mpy     X0,Y0,A                 ; ki id
        mpy     -Y1,Y0,B                ; -wk id
        move.w  X:(R0+25),Y0            ; iest.q
        mac     X0,Y0,B                 ; + ki iq
        mac     Y1,Y0,A                 ; + wk iq
        move.w  X:(R0+17),X0            ; ku
        move.w  X:(R0+22),Y0            ; u.d
        mac     X0,Y0,A
        move.w  X:(R0+26),Y0            ; e.d
        mac     -Y0,X0,A
        move.w  X:(R0+23),Y0            ; u.q
        mac     X0,Y0,B
        move.w  X:(R0+27),Y0            ; e.q
        mac     -Y0,X0,B
        move.w  A,X:(R0+24)             ; iest.d, saturated
        move.w  B,X:(R0+25)             ; iest.q, saturated
        move.w  X:(R0+26),A
        neg     A
        move.w  A,Y0                    ; -e.d, saturated
        move.w  X:(R0+27),Y1            ; e.q
        jsr     dsp_atan2_asm
        move.l  X:(SP),R4
        suba    #2,SP
        rts

; frac16 mc_ato_asm(mc_ato_t *o, frac16 sin_m, frac16 cos_m)
; Word offsets: 0 pi, 8 theta, 9 w, 10 kth, 11 sin, 12 cos. R4 keeps o
; (bytes); sin_m and cos_m at X:(SP-2), X:(SP-3).
mc_ato_asm:
        adda    #4,SP
        move.l  R4,X:(SP)
        move.w  Y0,X:(SP-2)             ; sin_m
        move.w  Y1,X:(SP-3)             ; cos_m
        tfra    R2,R4
        tfra    R4,R0
        lsra    R0
        move.w  X:(R0+8),Y0             ; theta
        adda    #22,R4,R2               ; &o->sc, bytes
        jsr     dsp_sincos_asm
        tfra    R4,R0
        lsra    R0
        move.w  X:(R0+12),X0            ; cos
        move.w  X:(SP-2),Y0             ; sin_m
        mpy     X0,Y0,A
        move.w  X:(R0+11),X0            ; sin
        move.w  X:(SP-3),Y1             ; cos_m
        mac     -X0,Y1,A
        move.w  A,Y0                    ; e, saturated
        tfra    R4,R2                   ; &o->pi
        jsr     dsp_pi_asm
        tfra    R4,R0
        lsra    R0
        move.w  Y0,X:(R0+9)             ; w
        move.w  X:(R0+10),X0            ; kth
        mpy     X0,Y0,A
        move.w  X:(R0+8),B              ; theta
        move.w  A1,A                    ; step = w kth / 2^15
        add     A,B
        move.w  B1,Y0                   ; theta + step, wrapped
        move.w  Y0,X:(R0+8)
        move.l  X:(SP),R4
        suba    #4,SP
        rts

; frac16 mc_speed_asm(mc_speed_t *s, frac16 theta)
; mc_speed_t, word offsets: 0 acc (long), 2 prev, 3 sh, 4 gsh.
mc_speed_asm:
        lsra    R2
        move.w  X:(R2+2),X0             ; prev
        move.w  Y0,X:(R2+2)
        move.w  Y0,B
        move.w  X0,A
        sub     A,B
        move.w  B1,B                    ; d = theta - prev, wrapped, << 16
        move.l  X:(R2),A                ; acc
        sub     A,B                     ; d - acc (36 bits)
        move.w  X:(R2+3),X0             ; sh
        tst.w   X0
        beq     spd_add
spd_shift:
        asr     B
        dec.w   X0
        bne     spd_shift
spd_add:
        add     B,A
        move.l  A10,X:(R2)              ; acc
        move.w  X:(R2+4),X0             ; gsh
        tst.w   X0
        beq     spd_out
spd_gain:
        asl     A                       ; up to 2^35: stays in 36 bits
        dec.w   X0
        bne     spd_gain
spd_out:
        move.w  A,Y0                    ; saturated
        rts

; frac16 mc_fw_asm(mc_fw_t *f, const dsp_dq_t *u)
; R4 keeps f (bytes) across the calls.
mc_fw_asm:
        adda    #2,SP
        move.l  R4,X:(SP)
        tfra    R2,R4
        lsra    R3
        move.w  X:(R3),Y0               ; ud
        mpy     Y0,Y0,A
        move.w  X:(R3+1),Y1             ; uq
        mac     Y1,Y1,A                 ; 2 (ud^2 + uq^2)
        move.l  #2147483647,B
        cmp     B,A
        tgt     B,A                     ; min(.., 2^31 - 1)
        jsr     dsp_sqrt_asm             ; Y0 = |u|
        tfra    R4,R0
        lsra    R0
        move.w  X:(R0+8),A              ; ulim
        move.w  Y0,B
        sub     B,A
        move.w  A,Y0                    ; ulim - |u|, saturated
        tfra    R4,R2                   ; &f->pi
        jsr     dsp_pi_asm
        move.l  X:(SP),R4
        suba    #2,SP
        rts

; frac16 mc_smo_asm(mc_smo_t *o)
; Word offsets: 0 f, 1 g, 2 kz, 3 zsh, 4 kslide, 5 kslf, 6 i, 8 v, 10 iest,
; 12 z, 14 e (alpha, beta). smo_axis works on one axis: R1 = o, R0 = o +
; axis (word addresses). Ends with a jump to dsp_atan2_asm, which returns.
mc_smo_asm:
        lsra    R2
        tfra    R2,R1
        tfra    R1,R0
        jsr     smo_axis
        adda    #1,R1,R0
        jsr     smo_axis
        move.w  X:(R1+14),A
        neg     A
        move.w  A,Y0                    ; -e.alpha, saturated
        move.w  X:(R1+15),Y1            ; e.beta
        jmp     dsp_atan2_asm

smo_axis:
        move.w  X:(R0+10),A             ; iest
        move.w  X:(R0+6),B              ; i
        sub     B,A
        move.w  A,Y0                    ; err, saturated
        move.w  X:(R1+2),X0             ; kz
        mpy     X0,Y0,A
        move.w  X:(R1+3),X0             ; zsh
        tst.w   X0
        beq     smo_clamp
smo_shift:
        asl     A
        dec.w   X0
        bne     smo_shift
smo_clamp:
        move.w  X:(R1+4),B              ; kslide
        cmp     B,A
        tgt     B,A
        neg     B
        cmp     B,A
        tlt     B,A
        move.w  A1,Y1                   ; z
        move.w  Y1,X:(R0+12)
        move.w  X:(R1),X0               ; f
        move.w  X:(R0+10),Y0            ; iest
        mpy     X0,Y0,A
        move.w  X:(R1+1),X0             ; g
        move.w  X:(R0+8),Y0             ; v
        mac     X0,Y0,A
        mac     -X0,Y1,A                ; - g z
        move.w  X:(R0+14),Y0            ; e
        mac     -Y0,X0,A                ; - g e
        move.w  A,X:(R0+10)             ; iest, saturated
        move.w  Y0,B                    ; e << 16
        move.w  X:(R1+5),X0             ; kslf
        mac     X0,Y1,B
        mac     -Y0,X0,B
        move.w  B,X:(R0+14)             ; e, saturated
        rts

; frac16 mc_mtpa_asm(frac16 k, frac16 iq)
; k in Y0, iq in Y1.
mc_mtpa_asm:
        adda    #2,SP
        move.w  Y0,X:(SP)               ; k
        mpy     Y0,Y0,A                 ; 2 k^2
        mac     Y1,Y1,A                 ; + 2 iq^2
        move.l  #2147483647,B
        cmp     B,A
        tgt     B,A
        jsr     dsp_sqrt_asm             ; Y0 = r
        move.w  X:(SP),A                ; k
        move.w  Y0,B
        sub     B,A
        move.w  A,Y0                    ; k - r, saturated
        suba    #2,SP
        rts

; frac16 mc_flux_asm(mc_flux_t *o)
; Word offsets: 0 r, 1 l, 2 kt, 3 sh, 4 v, 6 i, 8 lam.alpha, 10 lam.beta,
; 12 psi. flux_axis: R1 = o, R0 = o + axis, R3 = &lam (word addresses).
mc_flux_asm:
        lsra    R2
        tfra    R2,R1
        tfra    R1,R0
        adda    #8,R1,R3
        jsr     flux_axis
        adda    #1,R1,R0
        adda    #10,R1,R3
        jsr     flux_axis
        move.w  X:(R1+13),Y0            ; psi.beta
        move.w  X:(R1+12),Y1            ; psi.alpha
        jmp     dsp_atan2_asm

flux_axis:
        move.w  X:(R0+4),A              ; v << 16
        move.w  X:(R1),X0               ; r
        move.w  X:(R0+6),Y0             ; i
        mac     -Y0,X0,A
        move.l  #32768,B
        add     B,A                     ; round
        move.w  A,Y1                    ; u = v - r i, saturated
        move.l  X:(R3),B                ; lam
        tfr     B,A
        move.w  X:(R1+3),X0             ; sh
        tst.w   X0
        beq     flux_leak
flux_shift:
        asr     A
        dec.w   X0
        bne     flux_shift
flux_leak:
        sub     A,B                     ; lam - lam / 2^sh
        move.w  X:(R1+2),X0             ; kt
        mac     X0,Y1,B                 ; + 2 kt u
        move.l  B10,X:(R3)              ; lam, wrapped to 32 bits
        move.l  X:(R3),A
        move.w  X:(R1+1),X0             ; l
        mac     -Y0,X0,A                ; - 2 l i
        move.w  A,X:(R0+12)             ; psi, saturated
        rts

; void mc_cur3sh_asm(const dsp_3ph_t *meas, const dsp_3ph_t *duty, dsp_3ph_t *out)
; meas in R2, duty in R3, out in A (byte addresses).
mc_cur3sh_asm:
        move.l  A10,R0
        lsra    R0
        lsra    R2
        lsra    R3
        move.w  X:(R2),Y0               ; a
        move.w  X:(R2+1),Y1             ; b
        move.w  X:(R2+2),X0             ; c
        move.w  Y0,X:(R0)
        move.w  Y1,X:(R0+1)
        move.w  X0,X:(R0+2)
        move.w  X:(R3),A                ; duty a
        move.w  X:(R3+1),B              ; duty b
        cmp     A,B
        bgt     c3_b
        move.w  X:(R3+2),B              ; duty c against a
        cmp     A,B
        bgt     c3_set_c
        move.w  Y1,A                    ; a = -(b + c)
        move.w  X0,B
        add     B,A
        neg     A
        move.w  A,X:(R0)
        rts
c3_b:
        tfr     B,A                     ; duty b
        move.w  X:(R3+2),B
        cmp     A,B
        bgt     c3_set_c
        move.w  Y0,A                    ; b = -(a + c)
        move.w  X0,B
        add     B,A
        neg     A
        move.w  A,X:(R0+1)
        rts
c3_set_c:
        move.w  Y0,A                    ; c = -(a + b)
        move.w  Y1,B
        add     B,A
        neg     A
        move.w  A,X:(R0+2)
        rts

; void mc_deadtime_asm(const mc_dtc_t *c, const dsp_3ph_t *i, dsp_3ph_t *duty)
; c in R2, i in R3, duty in A. dtc_one: current in Y0, R1 = &duty[k].
mc_deadtime_asm:
        lsra    R2
        lsra    R3
        move.l  A10,R1
        lsra    R1
        move.w  X:(R3),Y0
        jsr     dtc_one
        adda    #1,R1
        move.w  X:(R3+1),Y0
        jsr     dtc_one
        adda    #1,R1
        move.w  X:(R3+2),Y0
        jsr     dtc_one
        rts

dtc_one:
        move.w  X:(R2+1),X0             ; kz
        mpy     X0,Y0,A
        move.w  X:(R2+2),X0             ; zsh
        tst.w   X0
        beq     dtc_clamp
dtc_shift:
        asl     A
        dec.w   X0
        bne     dtc_shift
dtc_clamp:
        move.w  X:(R2),B                ; vdt
        cmp     B,A
        tgt     B,A
        neg     B
        cmp     B,A
        tlt     B,A
        move.w  A1,Y0                   ; comp
        move.w  X:(R1),A                ; duty
        move.w  Y0,B
        add     B,A
        tst     A
        bge     dtc_store
        clr     A
dtc_store:
        move.w  A,X:(R1)                ; saturating: at most 32767
        rts

; frac16 mc_revup_asm(mc_revup_t *r)
; Word offsets: 0 w (long), 2 theta (long), 4 acc (long), 6 wtarget.
mc_revup_asm:
        lsra    R2
        move.l  X:(R2),B                ; w
        move.w  X:(R2+6),A              ; W
        cmp     A,B
        blt     revup_up
        move.l  X:(R2+4),A
        sub     A,B                     ; w - acc
        move.w  X:(R2+6),A
        cmp     A,B
        tlt     A,B
        bra     revup_w
revup_up:
        move.l  X:(R2+4),A
        add     A,B                     ; w + acc
        move.w  X:(R2+6),A
        cmp     A,B
        tgt     A,B
revup_w:
        move.l  B10,X:(R2)
        move.l  X:(R2+2),A
        add     B,A
        move.l  A10,X:(R2+2)            ; theta, wraps
        move.w  A1,Y0
        rts

; frac16 mc_amerge_asm(frac16 a, frac16 b, frac16 lam)
mc_amerge_asm:
        sub     Y0,Y1                   ; d, 16-bit wrap
        mpy     A1,Y1,A                 ; 2 lam d
        add     A,Y0                    ; a + A1, wraps
        rts

; void mc_1sh_pwm_asm(const dsp_3ph_t *duty, frac16 tmin, frac16 toff,
;                     mc_1sh_t *o)
; Word offsets of o: 0 rise[3], 3 fall[3], 6 t1, 7 t2, 8 imax, 9 imin.
; fall[k] holds d[k] until a shift, so d is read from there; R0, R1, R2
; point at rise[hi], rise[lo], rise[mid].
mc_1sh_pwm_asm:
        lsra    R2
        lsra    R3
        move.w  X:(R2),A
        move.w  A,X:(R3+3)
        neg     A
        move.w  A,X:(R3)
        move.w  X:(R2+1),A
        move.w  A,X:(R3+4)
        neg     A
        move.w  A,X:(R3+1)
        move.w  X:(R2+2),A
        move.w  A,X:(R3+5)
        neg     A
        move.w  A,X:(R3+2)
        move.w  #0,X0                   ; hi: first of the largest
        move.w  X:(R3+3),A
        move.w  X:(R3+4),B
        cmp     A,B
        ble     sh1_h1
        move.w  #1,X0
        tfr     B,A
sh1_h1:
        move.w  X:(R3+5),B
        cmp     A,B
        ble     sh1_h2
        move.w  #2,X0
sh1_h2:
        move.w  X0,X:(R3+8)
        move.w  X0,A0
        clr.w   A1
        move.l  A10,R0
        adda    R3,R0                   ; &rise[hi]
        move.w  #2,X0                   ; lo: last of the smallest
        move.w  X:(R3+5),A
        move.w  X:(R3+4),B
        cmp     A,B
        bge     sh1_l1
        move.w  #1,X0
        tfr     B,A
sh1_l1:
        move.w  X:(R3+3),B
        cmp     A,B
        bge     sh1_l2
        move.w  #0,X0
sh1_l2:
        move.w  X0,X:(R3+9)
        move.w  X0,A0
        clr.w   A1
        move.l  A10,R1
        adda    R3,R1                   ; &rise[lo]
        move.w  #3,A
        move.w  X:(R3+8),B
        sub     B,A
        sub     X0,A                    ; 3 - hi - lo
        move.w  A1,X0
        move.w  X0,A0
        clr.w   A1
        move.l  A10,R2
        adda    R3,R2                   ; &rise[mid]
        move.w  X:(R0+3),A              ; d[hi]
        move.w  X:(R2+3),B              ; d[mid]
        sub     B,A
        move.w  Y0,B
        sub     A,B                     ; sh = tmin - (d[hi] - d[mid])
        ble     sh1_w1
        move.w  X:(R0),A                ; -d[hi]
        sub     B,A
        move.w  A,X0                    ; rise[hi], saturated
        move.w  X0,X:(R0)
        move.w  X:(R0+3),A
        asl     A
        move.w  X0,B
        add     B,A
        move.w  A1,X:(R0+3)             ; fall[hi] = rise + 2 d
sh1_w1:
        move.w  X:(R2+3),A              ; d[mid]
        move.w  X:(R1+3),B              ; d[lo]
        sub     B,A
        move.w  Y0,B
        sub     A,B                     ; sl = tmin - (d[mid] - d[lo])
        ble     sh1_w2
        move.w  X:(R1+3),A              ; d[lo]
        add     B,A
        move.w  A,X0                    ; fall[lo], saturated
        move.w  X:(R1+3),A
        asl     A
        move.w  X0,B
        sub     A,B
        move.w  X0,X:(R1+3)
        move.w  B1,X:(R1)               ; rise[lo] = fall - 2 d
sh1_w2:
        move.w  X:(R2),A                ; -d[mid]
        move.w  Y1,B
        sub     B,A
        move.w  A,X:(R3+6)              ; t1, saturated
        move.w  X:(R1),A
        sub     B,A
        move.w  A,X:(R3+7)              ; t2, saturated
        move.w  X:(R2),A                ; rise[mid]
        move.w  X:(R0+3),B              ; fall[hi]
        cmp     A,B
        tlt     B,A
        move.w  X:(R0),B                ; rise[hi]
        sub     B,A
        move.w  Y0,B
        cmp     B,A
        blt     sh1_bad                 ; window 1 < tmin
        move.w  X:(R1),A                ; rise[lo]
        move.w  X:(R2+3),B              ; fall[mid]
        cmp     A,B
        tlt     B,A
        move.w  X:(R0+3),B              ; fall[hi]
        cmp     A,B
        tlt     B,A
        move.w  X:(R2),B                ; rise[mid]
        sub     B,A
        move.w  Y0,B
        cmp     B,A
        blt     sh1_bad                 ; window 2 < tmin
        move.w  #1,X:(R3+10)
        rts
sh1_bad:
        move.w  #0,X:(R3+10)
        rts

; void mc_1sh_cur_asm(const mc_1sh_t *o, frac16 s1, frac16 s2, dsp_3ph_t *i)
mc_1sh_cur_asm:
        lsra    R2
        lsra    R3
        move.w  X:(R2+8),X0             ; imax
        move.w  X0,A0
        clr.w   A1
        move.l  A10,R0
        adda    R3,R0
        move.w  Y0,X:(R0)               ; i[imax] = s1
        move.w  #3,B
        sub     X0,B
        move.w  X:(R2+9),X0             ; imin
        sub     X0,B                    ; mid
        move.w  X0,A0
        clr.w   A1
        move.l  A10,R0
        adda    R3,R0
        move.w  Y1,A
        neg     A
        move.w  A,X:(R0)                ; i[imin] = sat(-s2)
        move.w  B1,A0
        clr.w   A1
        move.l  A10,R0
        adda    R3,R0
        move.w  Y1,A
        move.w  Y0,B
        sub     B,A
        move.w  A,X:(R0)                ; i[mid] = sat(s2 - s1)
        rts

; frac16 mc_curmod_asm(mc_curmod_t *c, frac16 id, frac16 iq, frac16 wr)
; mc_curmod_t, word offsets: 0 imr (long), 2 kr, 3 kt, 4 sh, 5 theta, 6 we,
; 7 ws. Scratch: X:(SP) wr.
mc_curmod_asm:
        lsra    R2
        adda    #2,SP
        move.w  A1,X:(SP)               ; wr
        move.l  X:(R2),B                ; imr
        move.w  B1,A                    ; imr >> 16
        move.w  X:(R2+2),X0             ; kr
        mac     X0,Y0,B                 ; + 2 kr id
        move.w  A1,Y0
        mac     -X0,Y0,B                ; - 2 kr (imr >> 16)
        move.l  B10,X:(R2)
        move.w  X:(R2+3),Y0             ; kt
        mpy     Y0,Y1,A                 ; 2 kt iq
        asr     A
        move.w  X:(R2+4),Y0
        asrr.l  Y0,A                    ; n = (kt iq) >> sh
        move.w  B1,Y1                   ; d
        cmp.w   #2,Y1
        blt     cm_zero
        move.w  A1,X0                   ; sign of n
        abs     A
        move.w  Y1,B
        asr     B                       ; d << 15
        cmp     B,A
        bge     cm_sat
        tfr     A,B
        asl     B
        bfclr   #1,SR
        rep     #16
        div     Y1,B
        move.w  B0,B                    ; |n| / d
        bra     cm_sign
cm_sat: clr     B
        move.w  #$8000,B1               ; +32768
cm_sign:
        tst.w   X0
        bge     cm_pos
        neg     B
cm_pos: move.w  B,Y0                    ; ws (saturating: +32768 -> 32767)
        bra     cm_we
cm_zero:
        move.w  #0,Y0
cm_we:  move.w  Y0,X:(R2+7)
        move.w  X:(SP),A                ; wr
        add     Y0,A
        move.w  A,Y0                    ; we = sat(wr + ws)
        move.w  Y0,X:(R2+6)
        move.w  X:(R2+5),Y1
        add     Y1,Y0                   ; theta + we, wraps
        move.w  Y0,X:(R2+5)
        suba    #2,SP
        rts

; int16_t mc_bldc_asm(mc_bldc_t *b, const dsp_3ph_t *v, frac16 vn)
; vn in Y0; mc_bldc_float is the C file's.
mc_bldc_asm:
        lsra    R2
        lsra    R3
        move.w  #1,B
        move.w  X:(R2+2),A
        add     B,A
        move.w  A,X:(R2+2)              ; since + 1, saturated
        move.w  X:(R2+1),A
        add     B,A
        move.w  A,X:(R2+1)              ; cnt + 1, saturated
        move.w  X:(R2+3),X0             ; zc
        tst.w   X0
        bne     bl_wait
        move.w  X:(R2+1),Y1             ; cnt
        move.w  X:(R2+5),X0             ; blank
        cmp.w   X0,Y1
        ble     bl_tmax
        move.w  X:(R2),X0               ; step
        moveu.w X0,N
        move.l  #mc_bldc_float,R0
        move.w  X:(R0+N),Y1
        moveu.w Y1,N
        move.w  X:(R3+N),A              ; floating phase
        move.w  Y0,B
        sub     B,A                     ; e
        brclr   #1,X0,bl_rise
        tst     A
        bgt     bl_tmax                 ; falling: e <= 0
        bra     bl_found
bl_rise:
        tst     A
        blt     bl_tmax
bl_found:
        move.w  X:(R2+2),X0
        move.w  X0,X:(R2+4)             ; t60 = since
        move.w  #0,X:(R2+2)
        move.w  #1,X:(R2+3)
        bra     bl_wait
bl_tmax:
        move.w  X:(R2+1),Y1
        move.w  X:(R2+6),X0             ; tmax
        cmp.w   X0,Y1
        bge     bl_comm
        move.w  #0,Y0
        rts
bl_wait:
        move.w  X:(R2+4),A
        asr     A
        move.w  A1,X0                   ; t60 >> 1
        move.w  X:(R2+2),Y1             ; since
        cmp.w   X0,Y1
        bge     bl_comm
        move.w  #0,Y0
        rts
bl_comm:
        move.w  X:(R2),Y1
        move.w  #1,X0
        add     X0,Y1
        cmp.w   #6,Y1
        blt     bl_step
        move.w  #0,Y1
bl_step:
        move.w  Y1,X:(R2)
        move.w  #0,X:(R2+1)
        move.w  #0,X:(R2+3)
        move.w  #1,Y0
        rts

; frac16 mc_rsv_asm(mc_rsv_t *r, frac16 vs, frac16 vc, frac16 ref)
; vs Y0, vc Y1 (kept in R3), ref A1 (kept in X0).
mc_rsv_asm:
        lsra    R2
        move.w  A1,X0                   ; ref
        move.w  Y1,R3                   ; vc
        mpy     Y0,X0,A                 ; 2 vs ref
        move.l  X:(R2),B                ; s
        sub     B,A
        move.w  X:(R2+4),Y0             ; sh
        rep     Y0
        asr     A
        add     B,A
        move.l  A10,X:(R2)
        move.w  A1,X:(R2+5)             ; ys
        move.w  R3,Y1
        mpy     Y1,X0,A                 ; 2 vc ref
        move.l  X:(R2+2),B              ; c
        sub     B,A
        rep     Y0
        asr     A
        add     B,A
        move.l  A10,X:(R2+2)
        move.w  A1,Y1                   ; yc
        move.w  Y1,X:(R2+6)
        move.w  X:(R2+5),Y0
        mpy     Y0,Y0,A
        mac     Y1,Y1,A
        move.w  A,Y0                    ; mag, saturated
        move.w  Y0,X:(R2+7)
        rts

; frac16 mc_mras_asm(mc_mras_t *m)
; old pa, pb in R0, R1; w in R3; wpb, wpa parked in p (16, 17).
mc_mras_asm:
        lsra    R2
        move.l  X:(R2+10),A
        move.w  A1,X0                   ; pa
        move.w  X0,R0
        move.l  X:(R2+12),B
        move.w  B1,Y1                   ; pb
        move.w  Y1,R1
        move.w  X:(R2+7),Y0             ; psi.beta
        mpy     Y0,X0,A
        move.w  X:(R2+6),Y0             ; psi.alpha
        mac     -Y1,Y0,A                ; cross
        move.w  X:(R2+5),Y0
        rep     Y0
        asl     A
        move.w  A,Y0                    ; err, saturated
        move.w  Y0,X:(R2+18)
        move.l  X:(R2+14),A             ; integ
        move.w  X:(R2+4),B              ; ki
        mac     Y0,B1,A
        sat     A,A
        move.l  A10,X:(R2+14)
        move.w  X:(R2+3),B              ; kp
        mac     Y0,B1,A
        move.w  A,Y0                    ; w, saturated
        move.w  Y0,X:(R2+19)
        move.w  Y0,R3
        mpy     Y0,Y1,B                 ; 2 w pb
        mpy     Y0,X0,A                 ; 2 w pa
        move.w  B,X:(R2+16)             ; wpb, saturated
        move.w  A,X:(R2+17)             ; wpa, saturated
        move.l  X:(R2+10),A             ; lam.alpha
        move.w  X:(R2+8),Y0             ; i.alpha
        move.w  X:(R2),X0               ; km
        mac     X0,Y0,A
        move.w  X:(R2+1),X0             ; kr
        move.w  R0,Y0                   ; pa
        mac     -X0,Y0,A
        move.w  X:(R2+2),X0             ; kw
        move.w  X:(R2+16),Y0            ; wpb
        mac     -X0,Y0,A
        sat     A,A
        move.l  A10,X:(R2+10)
        move.w  A1,X:(R2+16)            ; p.alpha
        move.l  X:(R2+12),A             ; lam.beta
        move.w  X:(R2+9),Y0             ; i.beta
        move.w  X:(R2),X0               ; km
        mac     X0,Y0,A
        move.w  X:(R2+1),X0             ; kr
        move.w  R1,Y0                   ; pb
        mac     -X0,Y0,A
        move.w  X:(R2+2),X0             ; kw
        move.w  X:(R2+17),Y0            ; wpa
        mac     X0,Y0,A
        sat     A,A
        move.l  A10,X:(R2+12)
        move.w  A1,X:(R2+17)            ; p.beta
        move.w  R3,Y0
        rts

; frac16 mc_rse_asm(mc_rse_t *e, frac16 vd, frac16 id, frac16 iq)
; mc_rse_t, word offsets: 0 lq, 1 mu, 2 w, 3 vdh, 4 err (holds vd first),
; 6 rs32 (long).
mc_rse_asm:
        lsra    R2
        move.w  A1,X0                   ; iq
        move.w  Y0,X:(R2+4)             ; vd
        move.w  X:(R2+2),Y0             ; w
        move.w  X:(R2),B                ; lq
        mpy     Y0,B1,A
        move.w  A1,Y0                   ; wl
        move.l  X:(R2+6),B              ; rs32, r in B1
        clr     A
        mac     -X0,Y0,A                ; - 2 wl iq
        mac     Y1,B1,A                 ; + 2 r id
        move.w  A,X:(R2+3)              ; vdh, saturating
        move.w  X:(R2+3),X0
        move.w  X:(R2+4),A              ; vd
        sub     X0,A
        sat     A,A
        move.w  A1,Y0                   ; err
        move.w  Y0,X:(R2+4)
        clr     A
        move.w  #$8000,A0
        mac     Y0,Y1,A                 ; 2 err id + 2^15
        move.w  A1,Y0                   ; g
        move.w  X:(R2+1),X0             ; mu
        mpy     X0,Y0,A
        add     B,A                     ; rs32 + 2 mu g
        sat     A,A
        tst     A
        bge     rs_pos
        clr     A
rs_pos:
        move.l  A10,X:(R2+6)
        move.w  A1,Y0
        rts

; frac16 mc_fwff_asm(mc_fwff_t *f, frac16 w, frac16 iq)
; mc_fwff_t, word offsets: 0 vmax, 1 psi, 2 lq, 3 kd, 4 sh, 5 idmin, 6 r,
; 7 id (holds iq across the division). dsp_div_asm and dsp_sqrt_asm leave R2
; alone.
mc_fwff_asm:
        lsra    R2
        move.w  Y1,X:(R2+7)             ; iq
        move.w  Y0,Y1                   ; w
        move.w  X:(R2),Y0               ; vmax
        jsr     dsp_div_asm
        move.w  Y0,A
        abs     A
        move.w  A,X:(R2+6)              ; r, saturating (32768 -> 32767)
        move.w  X:(R2+6),Y0
        move.w  X:(R2+7),Y1             ; iq
        move.w  X:(R2+2),X0             ; lq
        mpy     X0,Y1,A
        move.w  A1,Y1                   ; lt
        mpy     Y0,Y0,A                 ; 2 r^2
        mac     -Y1,Y1,A                ; - 2 lt^2
        jsr     dsp_sqrt_asm             ; Y0 = sq (0 for A <= 0)
        move.w  Y0,A
        move.w  X:(R2+1),X0             ; psi
        sub     X0,A
        sat     A,A
        move.w  A1,Y0                   ; sq - psi
        move.w  X:(R2+3),X0             ; kd
        mpy     X0,Y0,A
        move.w  X:(R2+4),Y1             ; sh
        tst.w   Y1
        beq     ff_out
ff_shift:
        asl     A
        sat     A,A
        dec.w   Y1
        bne     ff_shift
ff_out:
        move.w  A1,Y0
        move.w  Y0,A                    ; v >> 16
        clr     B
        cmp     B,A
        tgt     B,A                     ; min(., 0)
        move.w  X:(R2+5),B              ; idmin
        cmp     B,A
        tlt     B,A
        move.w  A1,Y0
        move.w  Y0,X:(R2+7)
        rts

; frac16 mc_brake_asm(mc_brake_t *b, frac16 vdc)
; mc_brake_t, word offsets: 0 von, 1 voff, 2 kp, 3 sh, 4 dmax, 5 kth,
; 6 thmax, 7 thcool, 8 on, 9 hot, 10 d, 12 heat (long). vdc stays in Y0.
mc_brake_asm:
        lsra    R2
        move.w  X:(R2+13),A             ; hh << 16
        move.w  X:(R2+9),X0             ; hot
        tst.w   X0
        beq     bk_cold
        move.w  X:(R2+7),B              ; thcool
        cmp     B,A
        bge     bk_onoff
        move.w  #0,X:(R2+9)
        bra     bk_onoff
bk_cold:
        move.w  X:(R2+6),B              ; thmax
        cmp     B,A
        blt     bk_onoff
        move.w  #1,X:(R2+9)
bk_onoff:
        move.w  Y0,A
        move.w  X:(R2),B                ; von
        cmp     B,A
        ble     bk_notover
        move.w  #1,X:(R2+8)
        bra     bk_duty
bk_notover:
        move.w  X:(R2+1),B              ; voff
        cmp     B,A
        bge     bk_duty
        move.w  #0,X:(R2+8)
bk_duty:
        clr.w   Y1                      ; d = 0
        move.w  X:(R2+8),X0
        tst.w   X0
        beq     bk_store
        move.w  X:(R2+9),X0
        tst.w   X0
        bne     bk_store
        move.w  X:(R2+1),X0             ; voff
        sub     X0,A
        sat     A,A
        move.w  A1,Y1                   ; vdc - voff
        move.w  X:(R2+2),X0             ; kp
        mpy     X0,Y1,A
        move.w  X:(R2+3),Y1             ; sh
        tst.w   Y1
        beq     bk_noshift
bk_shift:
        asl     A
        sat     A,A
        dec.w   Y1
        bne     bk_shift
bk_noshift:
        move.w  A1,Y1
        move.w  Y1,A                    ; v >> 16
        clr     B
        cmp     B,A
        tlt     B,A
        move.w  X:(R2+4),B              ; dmax
        cmp     B,A
        tgt     B,A
        move.w  A1,Y1                   ; d
bk_store:
        move.w  Y1,X:(R2+10)
        mpy     Y0,Y0,A
        move.w  A,X0                    ; sat(vdc^2 >> 15)
        mpy     X0,Y1,A
        move.w  A,Y0                    ; p
        move.l  X:(R2+12),B             ; heat
        move.w  B1,X0
        sub     X0,Y0                   ; p - hh (wraps)
        move.w  X:(R2+5),X0             ; kth
        mac     X0,Y0,B
        move.l  B10,X:(R2+12)
        move.w  Y1,Y0
        rts

; int16_t mc_catch_asm(mc_catch_t *c, frac16 va, frac16 vb)
; mc_catch_t, word offsets: 0 emin, 1 sh, 2 ncnt, 3 st, 4 cnt, 5 th, 6 dth,
; 8 w32 (long). dsp_atan2_asm leaves R2 and X0 alone; X0 holds big across
; it. The squares are compared doubled (36 bits), so nothing saturates.
mc_catch_asm:
        lsra    R2
        move.w  Y0,A
        move.w  Y1,Y0                   ; vb
        move.w  A1,Y1                   ; va
        move.w  X:(R2),X0               ; emin
        mpy     X0,X0,B
        mpy     Y0,Y0,A
        mac     Y1,Y1,A
        clr.w   X0
        cmp     B,A
        blt     ct_small
        move.w  #1,X0
ct_small:
        jsr     dsp_atan2_asm            ; th in Y0
        move.w  X:(R2+5),Y1
        move.w  Y0,X:(R2+5)
        sub     Y1,Y0                   ; dth, wraps
        move.w  Y0,X:(R2+6)
        move.w  X:(R2+3),A              ; st
        tst     A
        bne     ct_ret
        move.w  X:(R2+4),Y1             ; cnt
        tst.w   X0
        beq     ct_low
        tst.w   Y1
        bge     ct_pos
        clr.w   Y1
ct_pos:
        cmp.w   #32767,Y1
        bge     ct_psat
        add.w   #1,Y1
ct_psat:
        move.w  Y0,A                    ; dth 2^16
        cmp.w   #2,Y1
        blt     ct_pchk
        beq     ct_wset
        move.l  X:(R2+8),B
        sub     B,A
        move.w  X:(R2+1),X0             ; sh
        rep     X0
        asr     A                       ; all 36 bits
        add     B,A
ct_wset:
        move.l  A10,X:(R2+8)
ct_pchk:
        move.w  X:(R2+2),X0             ; ncnt
        cmp.w   X0,Y1
        blt     ct_store
        move.w  #1,X:(R2+3)
        bra     ct_store
ct_low:
        tst.w   Y1
        ble     ct_neg
        clr.w   Y1
ct_neg:
        cmp.w   #-32767,Y1
        ble     ct_nsat
        dec.w   Y1
ct_nsat:
        move.w  X:(R2+2),A
        neg     A                       ; -ncnt
        move.w  Y1,B
        cmp     A,B
        bgt     ct_store
        move.w  #2,X:(R2+3)
ct_store:
        move.w  Y1,X:(R2+4)
ct_ret:
        move.w  X:(R2+3),Y0
        rts

; frac16 mc_mtpv_asm(mc_mtpv_t *m, frac16 w)
; mc_mtpv_t, word offsets: 0 vmax, 1 psi, 2 k, 3 kd, 4 kq, 5 sh, 6 idmin,
; 7 f, 8 psid, 9 psiq, 10 iqmax, 11 id. dsp_div_asm and dsp_sqrt_asm leave R2
; alone; psid and psiq hold kf f / 2^16 and kf until they are known.
mc_mtpv_asm:
        lsra    R2
        move.w  Y0,Y1                   ; w
        move.w  X:(R2),Y0               ; vmax
        jsr     dsp_div_asm
        move.w  Y0,A
        abs     A
        move.w  A,X:(R2+7)              ; f, saturating (32768 -> 32767)
        move.w  X:(R2+7),Y0
        move.w  X:(R2+2),X0             ; k
        mpy     X0,Y0,A
        move.w  A1,Y1                   ; kf
        move.w  Y1,X:(R2+9)
        mpy     Y1,Y0,A
        asr     A
        move.w  A1,X0
        move.w  X0,X:(R2+8)             ; floor(kf f / 2^16)
        move.w  X:(R2+1),X0             ; psi
        mpy     X0,X0,A
        rep     #4
        asr     A                       ; floor(psi^2 / 8)
        mpy     Y1,Y1,B
        asr     B                       ; kf^2
        add     B,A
        jsr     dsp_sqrt_asm             ; h
        move.w  X:(R2+1),A
        asr     A
        asr     A
        add     Y0,A
        move.w  A1,Y1                   ; (psi >> 2) + h
        move.w  X:(R2+8),Y0
        jsr     dsp_div_asm
        move.w  Y0,A
        neg     A
        move.w  A1,Y0                   ; psid
        move.w  Y0,X:(R2+8)
        move.w  X:(R2+7),X0             ; f
        mpy     X0,X0,A
        mac     -Y0,Y0,A
        jsr     dsp_sqrt_asm
        move.w  Y0,X:(R2+9)             ; psiq
        move.w  X:(R2+4),X0             ; kq
        mpy     X0,Y0,A
        bsr     mv_gain
        move.w  A1,Y0
        move.w  Y0,X:(R2+10)            ; iqmax
        move.w  X:(R2+8),A              ; psid
        move.w  X:(R2+1),X0             ; psi
        sub     X0,A
        sat     A,A
        move.w  A1,Y0
        move.w  X:(R2+3),X0             ; kd
        mpy     X0,Y0,A
        bsr     mv_gain
        move.w  A1,Y0
        move.w  Y0,A
        clr     B
        cmp     B,A
        tgt     B,A                     ; min(., 0)
        move.w  X:(R2+6),B              ; idmin
        cmp     B,A
        tlt     B,A
        move.w  A1,Y0
        move.w  Y0,X:(R2+11)
        rts
mv_gain:
        move.w  X:(R2+5),Y1             ; sh
        tst.w   Y1
        beq     mv_out
mv_shift:
        asl     A
        sat     A,A
        dec.w   Y1
        bne     mv_shift
mv_out:
        rts

; int16_t mc_stall_asm(mc_stall_t *s, frac16 ea, frac16 eb, frac16 w)
; mc_stall_t, word offsets: 0 kemf, 1 klo, 2 khm, 3 wmin, 4 nmax, 5 cnt,
; 6 fault. The squares are compared doubled, in 36 bits.
mc_stall_asm:
        lsra    R2
        move.w  A1,X0                   ; w
        move.w  X0,A
        abs     A                       ; |w|, 32768 for -32768
        move.w  X:(R2+3),B              ; wmin
        cmp     B,A
        blt     sl_ret
        mpy     Y0,Y0,B
        mac     Y1,Y1,B                 ; 2 (ea^2 + eb^2)
        move.w  X:(R2),Y0               ; kemf
        mpy     X0,Y0,A
        move.w  A,Y0                    ; x, saturating (only 32768)
        move.w  Y0,A
        abs     A
        move.w  A,Y0                    ; ax
        move.w  X:(R2+1),X0             ; klo
        mpy     X0,Y0,A
        move.w  A1,Y1                   ; lo
        move.w  X:(R2+2),X0             ; khm
        mpy     X0,Y0,A
        move.w  A1,X0
        move.w  Y0,A
        add     X0,A
        move.w  A,Y0                    ; hi, saturating
        mpy     Y1,Y1,A
        cmp     A,B
        blt     sl_bad
        mpy     Y0,Y0,A
        cmp     A,B
        bgt     sl_bad
        move.w  X:(R2+5),Y0             ; cnt
        tst.w   Y0
        ble     sl_ret
        dec.w   Y0
        bra     sl_st
sl_bad:
        move.w  X:(R2+5),Y0
        cmp.w   #32767,Y0
        bge     sl_chk
        add.w   #1,Y0
sl_chk:
        move.w  X:(R2+4),X0             ; nmax
        cmp.w   X0,Y0
        blt     sl_st
        move.w  #1,X:(R2+6)
sl_st:
        move.w  Y0,X:(R2+5)
sl_ret:
        move.w  X:(R2+6),Y0
        rts

; frac16 mc_cog_asm(const mc_cog_t *c, uint16_t theta, frac16 e)
; mc_cog_t, word offsets: 0 n, 1 g, 2 tab (long, byte address). R0 =
; &tab[i], R1 = &tab[i1]; N keeps e. The interpolation is dsp_lut1d's.
mc_cog_asm:
        lsra    R2
        move.w  Y1,N                    ; e
        move.w  X:(R2),X0               ; n
        move.w  #16,A
        sub     X0,A                    ; 16 - n
        move.w  Y0,B
        lsrr.w  A,B                     ; i
        tst.w   X0
        bne     cog_i
        clr     B                       ; n = 0: i = 0
cog_i:
        move.w  B1,R3
        move.w  #1,Y1
        asll.w  X0,Y1
        dec.w   Y1                      ; 2^n - 1
        asll.w  X0,Y0                   ; f
        move.w  Y1,B
        move.w  R3,X0
        add.w   #1,X0
        and.w   B,X0                    ; i1
        move.l  X:(R2+2),R1
        lsra    R1
        tfra    R1,R0
        adda    R3,R0                   ; &tab[i]
        move.w  X0,R3
        adda    R3,R1                   ; &tab[i1]
        move.w  X:(R2+1),X0             ; g
        move.w  N,Y1
        mpy     Y1,X0,A                 ; 2 g e
        move.w  X:(R0),B
        add     A,B
        move.w  B,Y1                    ; t0, saturated
        move.w  Y1,X:(R0)
        move.w  X:(R1),X0               ; t1
        bfchg   #$8000,Y0               ; fs
        mpy     X0,Y0,A                 ; 2 t1 fs
        mac     -Y1,Y0,A                ; - 2 t0 fs
        move.w  X0,B
        add     B,A
        move.w  Y1,B
        sub     B,A                     ; 2 (t1 - t0) f
        asr     A
        add     B,A
        move.w  A1,Y0
        rts

; frac16 mc_mff_asm(mc_mff_t *f, frac16 w)
; mc_mff_t, word offsets: 0 kj, 1 shj, 2 kb, 3 tc, 4 kz, 5 shz, 6 wprev.
; The terms are integers in A10 / B10 (32-bit shifts of products below
; 2^31); the clamps compare with integer constants built in B.
mc_mff_asm:
        lsra    R2
        move.w  X:(R2+4),X0             ; kz
        mpy     Y0,X0,A
        asr     A                       ; kz w
        move.w  X:(R2+5),Y1             ; shz
        asrr.l  Y1,A
        clr     B
        move.w  #32767,B0
        cmp     B,A
        tgt     B,A
        move.w  #-1,B
        move.w  #$8001,B0               ; -32767
        cmp     B,A
        tlt     B,A
        move.w  A0,Y1                   ; z
        move.w  X:(R2+3),X0             ; tc
        mpy     X0,Y1,A
        asr16   A,A                     ; tf
        move.w  X:(R2+2),X0             ; kb
        mpy     Y0,X0,B
        asr16   B,B                     ; tb
        add     B,A
        move.w  X:(R2+6),X0             ; wprev
        move.w  Y0,X:(R2+6)
        move.w  Y0,B
        sub     X0,B
        move.w  B,X0                    ; dw, saturated
        move.w  X:(R2),Y1               ; kj
        mpy     X0,Y1,B
        asr     B
        move.w  X:(R2+1),Y1             ; shj
        asrr.l  Y1,B                    ; tj
        add     B,A
        clr     B
        move.w  #32767,B0
        cmp     B,A
        tgt     B,A
        move.w  #-1,B
        move.w  #$8000,B0               ; -32768
        cmp     B,A
        tlt     B,A
        move.w  A0,Y0
        rts

; frac16 mc_ipd_asm(const frac16 *ip)
; The harmonic sums are kept as value x 2^16 in A (cosine) and B (sine):
; at most 2^18 x 2^16, within the 36 bits. The sine sums come from MACs
; with +-28378 (2 k x, doubled by the fractional multiply), then one left
; shift and clearing the low word give floor(k x / 2^14) x 2^16.
; ip_ang leaves X0 alone (as dsp_atan2_asm does); X0 holds ta across it.
mc_ipd_asm:
        lsra    R2
        move.w  X:(R2),A
        move.w  X:(R2+3),Y0
        add     Y0,A
        asl     A                       ; 2 p03
        move.w  X:(R2+1),Y0
        sub     Y0,A
        move.w  X:(R2+4),Y0
        sub     Y0,A
        move.w  X:(R2+2),Y0
        sub     Y0,A
        move.w  X:(R2+5),Y0
        sub     Y0,A                    ; c2
        move.w  #28378,Y0
        move.w  #-28378,Y1
        move.w  X:(R2+1),X0
        mpy     Y0,X0,B
        move.w  X:(R2+4),X0
        mac     Y0,X0,B
        move.w  X:(R2+2),X0
        mac     Y1,X0,B
        move.w  X:(R2+5),X0
        mac     Y1,X0,B
        asl     B
        move.w  #0,B0                   ; s2
        bsr     ip_ang
        move.w  Y0,A
        asr     A
        move.w  A1,X0                   ; ta
        move.w  X:(R2),A
        move.w  X:(R2+3),Y0
        sub     Y0,A
        asl     A                       ; 2 m03
        move.w  X:(R2+1),Y0
        add     Y0,A
        move.w  X:(R2+4),Y0
        sub     Y0,A
        move.w  X:(R2+2),Y0
        sub     Y0,A
        move.w  X:(R2+5),Y0
        add     Y0,A                    ; c1
        move.w  X0,N
        move.w  #28378,Y0
        move.w  #-28378,Y1
        move.w  X:(R2+1),X0
        mpy     Y0,X0,B
        move.w  X:(R2+4),X0
        mac     Y1,X0,B
        move.w  X:(R2+2),X0
        mac     Y0,X0,B
        move.w  X:(R2+5),X0
        mac     Y1,X0,B
        asl     B
        move.w  #0,B0                   ; s1
        move.w  N,X0
        bsr     ip_ang                  ; t1
        move.w  X0,Y1
        sub     Y0,Y1                   ; d = ta - t1
        cmp.w   #16384,Y1
        bgt     ip_flip
        cmp.w   #-16384,Y1
        bge     ip_ret
ip_flip:
        bfchg   #$8000,X0
ip_ret:
        move.w  X0,Y0
        rts
; Y0 = ang(A1, B1), both x 2^16 with a zero low word; uses A, B, Y0, Y1.
ip_ang:
        tst     A
        bne     ip_nz
        tst     B
        bne     ip_nz
        clr.w   Y0
        rts
ip_nz:
        move.w  #16383,Y0
        move.w  #-16383,Y1
ip_rlp:
        cmp     Y0,A
        bgt     ip_rsh
        cmp     Y1,A
        blt     ip_rsh
        cmp     Y0,B
        bgt     ip_rsh
        cmp     Y1,B
        blt     ip_rsh
        move.w  #8191,Y0
        move.w  #-8191,Y1
ip_llp:
        cmp     Y0,A
        bgt     ip_go
        cmp     Y1,A
        blt     ip_go
        cmp     Y0,B
        bgt     ip_go
        cmp     Y1,B
        blt     ip_go
        asl     A
        asl     B
        bra     ip_llp
ip_rsh:
        asr     A
        asr     B
        move.w  #0,A0
        move.w  #0,B0
        bra     ip_rlp
ip_go:
        move.w  A1,Y1
        move.w  B1,Y0
        jsr     dsp_atan2_asm
        rts

; int16_t mc_dtcv_asm(mc_dtcv_t *c, const dsp_2ph_t *psi, frac16 ef, frac16 et)
; mc_dtcv_t, word offsets: 0 hf, 1 ht, 2 sf, 3 st, 4 sv, 5 sector. The leg
; states come from mc_dtcv_pat (C table, word address).
mc_dtcv_asm:
        lsra    R2
        lsra    R3
        move.w  X:(R2+2),X0             ; sf
        move.w  Y0,A                    ; ef
        move.w  X:(R2),B                ; hf
        cmp     B,A
        ble     dtc_f0
        move.w  #1,X0
dtc_f0:
        neg     B
        cmp     B,A
        bge     dtc_f1
        clr.w   X0
dtc_f1:
        move.w  X0,X:(R2+2)
        move.w  X:(R2+3),X0             ; st
        move.w  Y1,A                    ; et
        move.w  X:(R2+1),B              ; ht
        cmp     B,A
        bgt     dtc_tp
        neg     B
        cmp     B,A
        blt     dtc_tn
        tst     A
        beq     dtc_td
        blt     dtc_tl
        tst.w   X0                      ; et > 0: -1 -> 0
        bge     dtc_td
        clr.w   X0
        bra     dtc_td
dtc_tl:
        tst.w   X0                      ; et < 0: 1 -> 0
        ble     dtc_td
        clr.w   X0
        bra     dtc_td
dtc_tp:
        move.w  #1,X0
        bra     dtc_td
dtc_tn:
        move.w  #-1,X0
dtc_td:
        move.w  X0,X:(R2+3)
        move.w  X:(R3+1),Y0             ; beta
        move.w  #28378,Y1
        mpy     Y0,Y1,A
        move.w  A1,Y1                   ; m
        move.w  Y1,A                    ; low word cleared
        move.w  X:(R3),Y0               ; alpha
        move.w  Y0,B
        asr     B
        move.w  B1,B                    ; h
        sub     B,A                     ; g2
        neg     B
        sub     Y1,B                    ; g3
        tst.w   Y0
        blt     dtc_an
        move.w  #1,X0
        tst     A
        bgt     dtc_sec
        move.w  #5,X0
        tst     B
        bgt     dtc_sec
        clr.w   X0
        bra     dtc_sec
dtc_an:
        move.w  #2,X0
        tst     B
        ble     dtc_sec
        move.w  #3,X0
        tst     A
        bgt     dtc_sec
        move.w  #4,X0
dtc_sec:
        move.w  X0,X:(R2+5)
        move.w  X:(R2+3),Y1             ; st
        move.w  X:(R2+2),Y0             ; sf
        tst.w   Y1
        beq     dtc_zero
        blt     dtc_neg
        move.w  #2,A
        sub     Y0,A                    ; 2 - sf
        bra     dtc_v
dtc_neg:
        move.w  #4,A
        add     Y0,A                    ; 4 + sf
dtc_v:
        add     X0,A
        move.w  #6,B
        cmp     B,A
        blt     dtc_v1
        sub     B,A
dtc_v1:
        move.w  #1,B
        add     B,A
        move.w  A1,X0                   ; sv
        bra     dtc_out
dtc_zero:
        move.w  X:(R2+4),X0             ; last sv
        tst.w   X0
        beq     dtc_out
        cmp.w   #7,X0
        beq     dtc_out
        move.w  X0,A
        asr     A
        move.w  A0,Y0                   ; $8000 when odd
        clr.w   X0
        tst.w   Y0
        bne     dtc_out
        move.w  #7,X0
dtc_out:
        move.w  X0,X:(R2+4)
        clr     A
        move.w  X0,A0
        move.l  A10,R1
        move.l  #mc_dtcv_pat,R0
        adda    R1,R0
        move.w  X:(R0),Y0
        rts

; int16_t mc_srm_asm(mc_srm_t *c, const dsp_3ph_t *i, frac16 theta, frac16 iref)
; mc_srm_t, word offsets: 0 on, 1 off, 2 h, 3 g. Y0 = theta - on, X0 = w;
; the band is saturated to 16 bits (same decisions); frame X:(SP) the new
; gates (g is read for the old ones), (SP-1) iref - h, (SP-2) iref + h.
mc_srm_asm:
        lsra    R2
        lsra    R3
        adda    #4,SP
        move.w  #0,X:(SP)
        move.w  X:(R2+2),X0             ; h
        move.w  Y1,A
        sub     X0,A
        move.w  A,X:(SP-1)              ; iref - h, saturated
        move.w  Y1,A
        add     X0,A
        move.w  A,X:(SP-2)              ; iref + h, saturated
        sub.w   X:(R2),Y0               ; theta - on
        move.w  X:(R2+1),X0
        sub.w   X:(R2),X0               ; w
        move.w  Y0,Y1
        cmp.w   X0,Y1
        bcc     srm_n0                 ; d >= w (unsigned)
        move.w  X:(R3),B
        cmp.w   X:(SP-1),B
        blt     srm_y0
        cmp.w   X:(SP-2),B
        bgt     srm_n0
        brclr   #1,X:(R2+3),srm_n0
srm_y0:
        bfset   #1,X:(SP)
srm_n0:
        move.w  Y0,Y1
        sub.w   #21845,Y1
        cmp.w   X0,Y1
        bcc     srm_n1                 ; d >= w (unsigned)
        move.w  X:(R3+1),B
        cmp.w   X:(SP-1),B
        blt     srm_y1
        cmp.w   X:(SP-2),B
        bgt     srm_n1
        brclr   #2,X:(R2+3),srm_n1
srm_y1:
        bfset   #2,X:(SP)
srm_n1:
        move.w  Y0,Y1
        sub.w   #-21846,Y1
        cmp.w   X0,Y1
        bcc     srm_n2                 ; d >= w (unsigned)
        move.w  X:(R3+2),B
        cmp.w   X:(SP-1),B
        blt     srm_y2
        cmp.w   X:(SP-2),B
        bgt     srm_n2
        brclr   #4,X:(R2+3),srm_n2
srm_y2:
        bfset   #4,X:(SP)
srm_n2:
        move.w  X:(SP),Y0
        move.w  Y0,X:(R2+3)
        suba    #4,SP
        rts

; frac16 mc_zvd_asm(mc_zvd_t *c, frac16 *buf, frac16 x)
; mc_zvd_t, word offsets: 0 a0, 1 a1, 2 a2, 3 d, 4 idx. B1 = 2d while the
; indices move, then the coefficients; the 36-bit sum saturates on the
; final move.
mc_zvd_asm:
        lsra    R2
        lsra    R3
        move.w  X:(R2+3),Y1             ; d
        move.w  Y1,B
        add     Y1,B                    ; 2d
        move.w  X:(R2+4),A              ; idx
        move.w  A1,N
        move.w  X:(R3+N),X0             ; x2
        move.w  Y0,X:(R3+N)
        inc.w   A
        cmp     B,A
        blt     zvd_i
        clr     A
zvd_i:
        move.w  A1,X:(R2+4)
        move.w  N,A
        add     Y1,A                    ; idx + d
        cmp     B,A
        blt     zvd_j
        sub     B,A
zvd_j:
        move.w  A1,N
        move.w  X:(R3+N),Y1             ; x1
        move.w  X:(R2),B                ; a0
        mpy     Y0,B1,A
        move.w  X:(R2+1),B              ; a1
        mac     Y1,B1,A
        move.w  X:(R2+2),B              ; a2
        mac     X0,B1,A
        move.w  A,Y0                    ; saturated
        rts

; frac16 mc_ustep_asm(mc_ustep_t *c, int16_t steps)
; mc_ustep_t, word offsets: 0 pos, 1 msh, 2 irun, 3 ihold, 4 idle,
; 5 nidle, 6 ib, 7 i, 8 sin, 9 cos. c (bytes) is kept at X:(SP) across
; dsp_sincos_asm. The step shift keeps the low 16 bits of A1 (wraps).
mc_ustep_asm:
        adda    #4,SP
        move.l  R2,X:(SP)
        tfra    R2,R0
        lsra    R0
        move.w  X:(R0+4),X0             ; idle
        tst.w   Y0
        bne     us_mov
        cmp.w   #32767,X0
        beq     us_idl
        inc.w   X0
        bra     us_idl
us_mov:
        clr.w   X0
        move.w  #14,Y1
        sub.w   X:(R0+1),Y1             ; 14 - msh
        move.w  Y0,A
        rep     Y1
        asl     A
        move.w  X:(R0),B                ; pos
        add     A,B
        move.w  B1,X:(R0)               ; wraps
us_idl:
        move.w  X0,X:(R0+4)
        move.w  X:(R0+5),Y1             ; nidle
        move.w  X:(R0+2),A              ; irun
        cmp.w   Y1,X0
        blt     us_cur
        move.w  X:(R0+3),A              ; ihold
us_cur:
        move.w  A1,X:(R0+7)             ; i
        move.w  X:(R0),Y0
        add.w   #8192,Y0                ; pos + 45 degrees
        adda    #16,R2,R2               ; &c->sc, bytes
        jsr     dsp_sincos_asm
        move.l  X:(SP),R2
        tfra    R2,R0
        lsra    R0
        move.w  X:(R0+7),X0             ; i
        move.w  X:(R0+8),Y0             ; sin
        mpy     X0,Y0,A
        move.w  A1,X:(R0+6)             ; ib
        move.w  X:(R0+9),Y0             ; cos
        mpy     X0,Y0,A
        move.w  A1,Y0                   ; ia
        suba    #4,SP
        rts

; frac16 mc_abg_asm(mc_abg_t *f, frac16 m)
; mc_abg_t, word offsets: 0 th, 2 w, 4 a (long), 6 ka, 7 kb, 8 kg, 9 sb,
; 10 sg. The 32-bit states wrap: sums in the 36-bit accumulator, stored
; with move.l A10 (the 2 k e products fit 32 bits, so ASRR.L shifts
; them). X0 = e.
mc_abg_asm:
        lsra    R2
        move.l  X:(R2+4),B              ; a
        asr     B
        move.l  X:(R2+2),A              ; w
        add     A,B                     ; w + a / 2
        move.l  X:(R2),A                ; th
        add     B,A
        move.l  A10,X:(R2)              ; th predicted
        move.w  A1,X0
        move.w  Y0,B
        sub     X0,B
        move.w  B1,X0                   ; e, wrapped
        move.l  X:(R2+4),B              ; a
        move.l  X:(R2+2),A              ; w
        add     B,A
        move.l  A10,X:(R2+2)            ; w predicted
        move.w  X:(R2+6),Y1             ; ka
        mpy     X0,Y1,B
        move.l  X:(R2),A
        add     B,A
        move.l  A10,X:(R2)
        move.w  X:(R2+8),Y1             ; kg
        mpy     X0,Y1,B
        move.w  X:(R2+10),Y0            ; sg
        asrr.l  Y0,B
        move.l  X:(R2+4),A
        add     B,A
        move.l  A10,X:(R2+4)
        move.w  X:(R2+7),Y1             ; kb
        mpy     X0,Y1,B
        move.w  X:(R2+9),Y0             ; sb
        asrr.l  Y0,B
        move.l  X:(R2+2),A
        add     B,A
        move.l  A10,X:(R2+2)
        move.w  A1,Y0                   ; w >> 16
        rts

; frac16 mc_rzpwm_asm(mc_rzpwm_t *c, dsp_3ph_t *d)
; mc_rzpwm_t, word offsets: 0 x, 1 kr, 2 q. The LCG takes the low word of
; IMPY.L (signed and unsigned agree there).
mc_rzpwm_asm:
        lsra    R2
        lsra    R3
        move.w  X:(R2),Y0               ; x
        move.w  #25173,X0
        impy.l  Y0,X0,A
        clr     B
        move.w  #13849,B0
        add     B,A
        move.w  A0,Y0
        move.w  Y0,X:(R2)               ; x
        clr     B
        move.w  Y0,B0
        asr     B                       ; r = x >> 1 in B0
        move.w  B0,A
        move.w  #16384,B
        sub     B,A
        move.w  A1,X0                   ; r - 16384
        move.w  X:(R2+1),Y1             ; kr
        mpy     X0,Y1,A
        add     B,A
        move.w  A1,Y1                   ; q
        move.w  Y1,X:(R2+2)
        move.w  X:(R3),A                ; min
        move.w  X:(R3),B                ; max
        move.w  X:(R3+1),X0
        cmp     X0,A
        tgt     X0,A
        cmp     X0,B
        tlt     X0,B
        move.w  X:(R3+2),X0
        cmp     X0,A
        tgt     X0,A
        cmp     X0,B
        tlt     X0,B
        sub     A,B
        move.w  B1,X0                   ; max - min
        move.w  #32767,B
        sub     X0,B
        move.w  B1,X0                   ; m
        mpy     X0,Y1,B                 ; q m
        sub     A,B
        move.w  B1,Y0                   ; off
        move.w  X:(R3),A
        add     Y0,A
        move.w  A1,X:(R3)
        move.w  X:(R3+1),A
        add     Y0,A
        move.w  A1,X:(R3+1)
        move.w  X:(R3+2),A
        add     Y0,A
        move.w  A1,X:(R3+2)
        rts

; frac16 mc_pwmin_asm(mc_pwmin_t *c, int16_t hi, int16_t per)
; mc_pwmin_t, word offsets: 0 pmin, 1 pmax, 2 don, 3 doff, 4 smin, 5 k,
; 6 sh, 7 nmiss, 8 sloss, 9 miss, 10 on, 11 d.
mc_pwmin_asm:
        lsra    R2
        move.w  X:(R2),X0               ; pmin
        cmp.w   X0,Y1
        blt     pwi_bad
        move.w  X:(R2+1),X0             ; pmax
        cmp.w   X0,Y1
        bgt     pwi_bad
        tst.w   Y0
        blt     pwi_bad
        clr.w   X0
        move.w  X0,X:(R2+9)             ; miss
        move.w  #32767,X0
        cmp.w   Y1,Y0
        bge     pwi_d                   ; hi >= per
        move.w  Y0,B
        asr     B                       ; hi << 15
        sxt.l   B,B
        asl     B
        bfclr   #1,SR
        rep     #16
        div     Y1,B
        move.w  B0,X0                   ; q < 2^15
pwi_d:
        move.w  X0,X:(R2+11)            ; d
        bra     pwi_on
pwi_bad:
        move.w  X:(R2+9),X0             ; miss
        move.w  X:(R2+7),Y1             ; nmiss
        cmp.w   Y1,X0
        bge     pwi_lost
        inc.w   X0
        move.w  X0,X:(R2+9)
        cmp.w   Y1,X0
        bge     pwi_lost
        move.w  X:(R2+11),X0            ; d
pwi_on:
        move.w  X:(R2+2),Y0             ; don
        move.w  X:(R2+3),Y1             ; doff
        move.w  X:(R2+10),A             ; on
        tst     A
        beq     pwi_th
        move.w  Y1,Y0                   ; threshold
pwi_th:
        cmp.w   Y0,X0
        blt     pwi_off
        move.w  #1,Y0
        move.w  Y0,X:(R2+10)            ; on
        move.w  X0,A
        sub     Y1,A
        move.w  A,Y0                    ; d - doff, saturated
        move.w  X:(R2+5),X0             ; k
        mpy     X0,Y0,A
        move.w  X:(R2+6),X0             ; sh
        rep     X0
        asl     A
        move.w  X:(R2+4),B              ; smin
        add     B,A
        move.w  A,Y0                    ; saturated
        rts
pwi_lost:
        clr.w   Y0
        move.w  Y0,X:(R2+10)            ; on
        move.w  X:(R2+8),Y0             ; sloss
        rts
pwi_off:
        clr.w   Y0
        move.w  Y0,X:(R2+10)
        rts

; frac16 mc_posctl_asm(mc_posctl_t *c, const frac32 *p, frac16 vff)
; mc_posctl_t, word offsets: 0 emax (long), 2 esh, 3 db, 4 kp, 5 sh,
; 6 wmax, 7 fault. The error is formed twice (for |e| against emax, then
; for the scaling) so both accumulators stay free.
mc_posctl_asm:
        lsra    R2
        lsra    R3
        move.w  X:(R2+7),X0             ; fault
        tst.w   X0
        bne     pc_zero
        move.l  X:(R3),A                ; reference
        move.l  X:(R3+2),B              ; measured
        sub     B,A
        sxt.l   A,A                     ; e, wrapped to 32 bits
        abs     A
        move.l  X:(R2),B                ; emax
        cmp     B,A
        bgt     pc_fault
        move.l  X:(R3),A
        move.l  X:(R3+2),B
        sub     B,A
        sxt.l   A,A
        move.w  X:(R2+2),X0             ; esh
        rep     X0
        asr     A                       ; e >> esh, an integer in A0
        clr     B
        move.w  #32767,B0
        cmp     B,A
        tgt     B,A
        move.w  #-1,B
        move.w  #$8000,B0               ; -32768
        cmp     B,A
        tlt     B,A
        move.w  A0,Y1                   ; e16
        move.w  Y1,A
        abs     A
        move.w  A,X0                    ; |e16|, saturated
        move.w  X:(R2+3),B              ; db
        cmp.w   X0,B
        blt     pc_kp
        clr.w   Y1
pc_kp:
        move.w  X:(R2+4),X0             ; kp
        mpy     X0,Y1,A
        sat     A,A
        move.w  X:(R2+5),Y1             ; sh
        tst.w   Y1
        beq     pc_ff
pc_shift:
        asl     A
        sat     A,A
        dec.w   Y1
        bne     pc_shift
pc_ff:
        move.w  Y0,B                    ; vff
        add     B,A
        move.w  X:(R2+6),B              ; wmax
        cmp     B,A
        tgt     B,A
        neg     B
        cmp     B,A
        tlt     B,A
        move.w  A1,Y0
        rts
pc_fault:
        move.w  #1,X0
        move.w  X0,X:(R2+7)
pc_zero:
        clr.w   Y0
        rts

; int16_t mc_ripcnt_asm(mc_ripcnt_t *c, frac16 i, int16_t dir)
; mc_ripcnt_t, word offsets: 0 m (long), 2 sh, 3 h, 4 tmin, 5 tmax,
; 6 nmax, 7 st, 8 since, 9 tlast, 10 nseq, 11 pos, 12 nins. The DC filter
; difference runs in 36 bits; since > 1.5 tlast compares against the
; exact half in A0.
mc_ripcnt_asm:
        lsra    R2
        move.w  Y0,A
        move.l  X:(R2),B                ; m
        sub     B,A
        move.w  X:(R2+2),X0             ; sh
        rep     X0
        asr     A
        add     B,A
        move.l  A10,X:(R2)
        move.w  A1,X0                   ; m >> 16
        move.w  Y0,B
        sub     X0,B
        move.w  B,X0                    ; x, saturated
        move.w  X:(R2+8),Y0             ; since
        cmp.w   #32767,Y0
        beq     rp_s
        inc.w   Y0
rp_s:
        move.w  X:(R2+3),B              ; h
        move.w  X:(R2+7),A              ; st
        tst     A
        bne     rp_hi
        cmp.w   X0,B
        bge     rp_miss                 ; x <= h
        move.w  #1,X:(R2+7)
        move.w  X:(R2+4),B              ; tmin
        cmp.w   Y0,B
        bgt     rp_miss
        move.w  X:(R2+9),A              ; tlast
        asr     A
        asr     A
        move.w  A1,B                    ; tlast >> 2
        cmp.w   Y0,B
        bgt     rp_miss
        move.w  X:(R2+5),B              ; tmax
        cmp.w   Y0,B
        blt     rp_unk                  ; since > tmax
        move.w  Y0,X:(R2+9)             ; tlast = since
        bra     rp_p
rp_unk:
        move.w  #0,X:(R2+9)
rp_p:
        clr.w   Y0
        move.w  #0,X:(R2+10)            ; nseq
        bra     rp_step
rp_hi:
        neg     B                       ; -h
        cmp.w   X0,B
        ble     rp_miss                 ; x >= -h
        move.w  #0,X:(R2+7)
rp_miss:
        move.w  X:(R2+9),A              ; tlast
        tst     A
        ble     rp_done
        move.w  X:(R2+10),X0            ; nseq
        move.w  X:(R2+6),B              ; nmax
        cmp.w   X0,B
        ble     rp_done
        tfr     A,B
        asr     A
        add     B,A                     ; 1.5 tlast
        move.w  Y0,B
        cmp     A,B
        ble     rp_done
        move.w  X:(R2+9),A
        move.w  Y0,B
        sub     A,B
        move.w  B1,Y0                   ; since -= tlast
        inc.w   X0
        move.w  X0,X:(R2+10)
        move.w  X:(R2+12),X0            ; nins
        cmp.w   #32767,X0
        beq     rp_step
        inc.w   X0
        move.w  X0,X:(R2+12)
rp_step:
        move.w  X:(R2+11),A
        add     Y1,A
        move.w  A1,X:(R2+11)            ; pos += dir, wraps
rp_done:
        move.w  Y0,X:(R2+8)
        move.w  X:(R2+11),Y0
        rts

; void mc_vsd6_asm(const frac16 *in, frac16 *out)
; One MAC chain per output, the coefficient in Y1 (reloaded when it
; changes), the saturating store.
mc_vsd6_asm:
        lsra    R2
        lsra    R3
        ; alpha
        move.w  #10923,Y1
        move.w  X:(R2),Y0
        mpy     Y0,Y1,A
        move.w  #-5461,Y1
        move.w  X:(R2+1),Y0
        mac     Y0,Y1,A
        move.w  X:(R2+2),Y0
        mac     Y0,Y1,A
        move.w  #9459,Y1
        move.w  X:(R2+3),Y0
        mac     Y0,Y1,A
        move.w  #-9459,Y1
        move.w  X:(R2+4),Y0
        mac     Y0,Y1,A
        move.w  A,X:(R3)
        ; beta
        move.w  #9459,Y1
        move.w  X:(R2+1),Y0
        mpy     Y0,Y1,A
        move.w  #-9459,Y1
        move.w  X:(R2+2),Y0
        mac     Y0,Y1,A
        move.w  #5461,Y1
        move.w  X:(R2+3),Y0
        mac     Y0,Y1,A
        move.w  X:(R2+4),Y0
        mac     Y0,Y1,A
        move.w  #-10923,Y1
        move.w  X:(R2+5),Y0
        mac     Y0,Y1,A
        move.w  A,X:(R3+1)
        ; x
        move.w  #10923,Y1
        move.w  X:(R2),Y0
        mpy     Y0,Y1,A
        move.w  #-5461,Y1
        move.w  X:(R2+1),Y0
        mac     Y0,Y1,A
        move.w  X:(R2+2),Y0
        mac     Y0,Y1,A
        move.w  #-9459,Y1
        move.w  X:(R2+3),Y0
        mac     Y0,Y1,A
        move.w  #9459,Y1
        move.w  X:(R2+4),Y0
        mac     Y0,Y1,A
        move.w  A,X:(R3+2)
        ; y
        move.w  #-9459,Y1
        move.w  X:(R2+1),Y0
        mpy     Y0,Y1,A
        move.w  #9459,Y1
        move.w  X:(R2+2),Y0
        mac     Y0,Y1,A
        move.w  #5461,Y1
        move.w  X:(R2+3),Y0
        mac     Y0,Y1,A
        move.w  X:(R2+4),Y0
        mac     Y0,Y1,A
        move.w  #-10923,Y1
        move.w  X:(R2+5),Y0
        mac     Y0,Y1,A
        move.w  A,X:(R3+3)
        ; z1
        move.w  #10923,Y1
        move.w  X:(R2),Y0
        mpy     Y0,Y1,A
        move.w  X:(R2+1),Y0
        mac     Y0,Y1,A
        move.w  X:(R2+2),Y0
        mac     Y0,Y1,A
        move.w  A,X:(R3+4)
        ; z2
        move.w  #10923,Y1
        move.w  X:(R2+3),Y0
        mpy     Y0,Y1,A
        move.w  X:(R2+4),Y0
        mac     Y0,Y1,A
        move.w  X:(R2+5),Y0
        mac     Y0,Y1,A
        move.w  A,X:(R3+5)
        rts

; void mc_vsd6_inv_asm(const frac16 *in, frac16 *out)
; A plain term is a load or add of the input (x 2^16); halves and
; sqrt 3 / 2 are MACs.
mc_vsd6_inv_asm:
        lsra    R2
        lsra    R3
        ; a1
        move.w  X:(R2),A
        move.w  X:(R2+2),Y0
        add     Y0,A
        move.w  X:(R2+4),Y0
        add     Y0,A
        move.w  A,X:(R3)
        ; b1
        move.w  X:(R2+4),A
        move.w  #-16384,Y1
        move.w  X:(R2),Y0
        mac     Y0,Y1,A
        move.w  X:(R2+2),Y0
        mac     Y0,Y1,A
        move.w  #28378,Y1
        move.w  X:(R2+1),Y0
        mac     Y0,Y1,A
        move.w  #-28378,Y1
        move.w  X:(R2+3),Y0
        mac     Y0,Y1,A
        move.w  A,X:(R3+1)
        ; c1
        move.w  X:(R2+4),A
        move.w  #-16384,Y1
        move.w  X:(R2),Y0
        mac     Y0,Y1,A
        move.w  X:(R2+2),Y0
        mac     Y0,Y1,A
        move.w  #-28378,Y1
        move.w  X:(R2+1),Y0
        mac     Y0,Y1,A
        move.w  #28378,Y1
        move.w  X:(R2+3),Y0
        mac     Y0,Y1,A
        move.w  A,X:(R3+2)
        ; a2
        move.w  X:(R2+5),A
        move.w  #28378,Y1
        move.w  X:(R2),Y0
        mac     Y0,Y1,A
        move.w  #-28378,Y1
        move.w  X:(R2+2),Y0
        mac     Y0,Y1,A
        move.w  #16384,Y1
        move.w  X:(R2+1),Y0
        mac     Y0,Y1,A
        move.w  X:(R2+3),Y0
        mac     Y0,Y1,A
        move.w  A,X:(R3+3)
        ; b2
        move.w  X:(R2+5),A
        move.w  #-28378,Y1
        move.w  X:(R2),Y0
        mac     Y0,Y1,A
        move.w  #28378,Y1
        move.w  X:(R2+2),Y0
        mac     Y0,Y1,A
        move.w  #16384,Y1
        move.w  X:(R2+1),Y0
        mac     Y0,Y1,A
        move.w  X:(R2+3),Y0
        mac     Y0,Y1,A
        move.w  A,X:(R3+4)
        ; c2
        move.w  X:(R2+5),A
        move.w  X:(R2+1),Y0
        sub     Y0,A
        move.w  X:(R2+3),Y0
        sub     Y0,A
        move.w  A,X:(R3+5)
        rts

; int16_t mc_egear_asm(mc_egear_t *c, uint16_t m)
; mc_egear_t, word offsets: 0 num, 1 den, 2 last, 3 rem, 4 pos (long).
; |t| = H 2^15 + L: q1 = H / den, then (|t| - q1 den 2^15) / den = q2,
; both quotients below 2^15 as the DIV iteration needs (den >= 2).
mc_egear_asm:
        lsra    R2
        move.w  X:(R2+2),Y1             ; last
        move.w  Y0,X:(R2+2)
        move.w  Y0,A
        sub     Y1,A
        move.w  A1,Y0                   ; dm, wrapped
        move.w  X:(R2),Y1               ; num
        mpy     Y0,Y1,A
        asr     A                       ; dm num
        clr     B
        move.w  X:(R2+3),B0             ; rem
        add     B,A                     ; t
        clr.w   X0
        tst     A
        bge     eg_pos
        neg     A
        move.w  #1,X0
eg_pos:
        moveu.w X0,N                    ; sign of t
        move.w  X:(R2+1),Y1             ; den
        cmp.w   #1,Y1
        bgt     eg_div
        tfr     A,B                     ; den 1: q = |t|, r = 0
        clr     A
        bra     eg_q
eg_div:
        tfr     A,B
        asl     B
        asr16   B,B                     ; H = |t| >> 15
        sxt.l   B,B
        asl     B
        bfclr   #1,SR
        rep     #16
        div     Y1,B
        move.w  B0,X0                   ; q1
        mpy     X0,Y1,B
        rep     #14
        asl     B                       ; q1 den 2^15
        sub     B,A                     ; r1 2^15 + L < den 2^15
        tfr     A,B
        sxt.l   B,B
        asl     B
        bfclr   #1,SR
        rep     #16
        div     Y1,B
        move.w  B0,Y0                   ; q2
        mpy     Y0,Y1,B
        asr     B
        sub     B,A                     ; r = |t| mod den
        move.w  A0,X:(R2+3)
        move.w  X0,B
        asr     B                       ; q1 2^15
        clr     A
        move.w  Y0,A0
        add     A,B                     ; q
        clr     A
        move.w  X:(R2+3),A0             ; r
eg_q:
        move.w  N,X0
        tst.w   X0
        beq     eg_st
        neg     B
        tst     A
        beq     eg_st
        dec.l   B                       ; floor: -q - 1
        move.w  A0,X0
        move.w  Y1,Y0
        sub     X0,Y0                   ; den - r
        clr     A
        move.w  Y0,A0
eg_st:
        move.w  A0,X:(R2+3)             ; rem
        move.l  X:(R2+4),A
        add     B,A
        move.l  A10,X:(R2+4)            ; pos += q, wraps
        move.w  A0,Y0
        rts

; frac16 mc_blash_asm(mc_blash_t *c, frac16 v)
; mc_blash_t, word offsets: 0 b, 1 rate, 2 vdb, 3 dir, 4 off. The step
; and its clamp run in 36 bits.
mc_blash_asm:
        lsra    R2
        move.w  X:(R2+2),B              ; vdb
        cmp.w   Y0,B
        bge     bk_ng                   ; v <= vdb
        move.w  #1,X:(R2+3)
        bra     bk_t
bk_ng:
        neg     B                       ; -vdb
        cmp.w   Y0,B
        ble     bk_t                    ; v >= -vdb
        move.w  #-1,X:(R2+3)
bk_t:
        clr     A
        move.w  X:(R2+3),X0             ; dir
        tst.w   X0
        beq     bk_d
        move.w  X:(R2),A                ; b
        tst.w   X0
        bgt     bk_d
        neg     A                       ; -b
bk_d:
        move.w  X:(R2+4),B              ; off
        sub     B,A                     ; tgt - off
        move.w  X:(R2+1),B              ; rate
        cmp     B,A
        tgt     B,A
        neg     B
        cmp     B,A
        tlt     B,A
        move.w  X:(R2+4),B
        add     B,A
        move.w  A,Y0                    ; off, saturated
        move.w  Y0,X:(R2+4)
        rts

; frac16 mc_lmc_asm(mc_lmc_t *c, frac16 p, frac16 tq)
; mc_lmc_t, word offsets: 0 pacc (long), 2 pprev (long), 4 step, 5 fmin,
; 6 fmax, 7 tqthr, 8 nwin, 9 nskip, 10 cnt, 11 flux, 12 tq0, 13 dir,
; 14 have. p is added at bit 0 of the long sum.
mc_lmc_asm:
        lsra    R2
        move.w  Y1,A
        move.w  X:(R2+12),B             ; tq0
        sub     B,A
        abs     A
        move.w  X:(R2+7),B              ; tqthr
        cmp     B,A
        ble     lm_run
        move.w  Y1,X:(R2+12)            ; tq0 = tq
        move.w  X:(R2+6),Y0
        move.w  Y0,X:(R2+11)            ; flux = fmax
        clr     A
        move.l  A10,X:(R2)              ; pacc = 0
        move.w  #0,X:(R2+10)
        move.w  #0,X:(R2+14)
        move.w  #-1,X:(R2+13)
        rts
lm_run:
        move.w  X:(R2+10),X0            ; cnt
        move.w  X:(R2+9),B              ; nskip
        cmp.w   X0,B
        bgt     lm_cnt                  ; cnt < nskip
        move.l  X:(R2),A
        move.w  Y0,B
        asr16   B,B                     ; p at bit 0
        add     B,A
        move.l  A10,X:(R2)              ; pacc += p (wraps)
lm_cnt:
        inc.w   X0
        move.w  X0,X:(R2+10)
        move.w  X:(R2+8),B              ; nwin
        cmp.w   X0,B
        bgt     lm_out                  ; cnt < nwin
        move.w  X:(R2+14),Y1            ; have
        move.l  X:(R2),A                ; pacc
        tst.w   Y1
        beq     lm_keep
        move.l  X:(R2+2),B              ; pprev
        cmp     B,A
        ble     lm_keep
        move.w  X:(R2+13),B
        neg     B
        move.w  B1,X:(R2+13)            ; dir = -dir
lm_keep:
        move.l  A10,X:(R2+2)            ; pprev = pacc
        move.w  #1,X:(R2+14)
        move.w  X:(R2+11),A             ; flux
        move.w  X:(R2+4),B              ; step
        move.w  X:(R2+13),Y1            ; dir
        tst.w   Y1
        bgt     lm_up
        sub     B,A
        bra     lm_cl
lm_up:
        add     B,A
lm_cl:
        move.w  X:(R2+6),B              ; fmax
        cmp     B,A
        tgt     B,A
        move.w  X:(R2+5),B              ; fmin
        cmp     B,A
        tlt     B,A
        move.w  A1,Y0
        move.w  Y0,X:(R2+11)
        clr     A
        move.l  A10,X:(R2)
        move.w  #0,X:(R2+10)
lm_out:
        move.w  X:(R2+11),Y0
        rts

; frac16 mc_vfcomp_asm(mc_vfcomp_t *c, frac16 fref, frac16 iact, frac16 imag)
; mc_vfcomp_t, word offsets: 0 ilf (long), 2 fred (long), 4 sh, 5 ks,
; 6 kir, 7 ilim, 8 ki, 9 dv. imag arrives in A1; fref waits in dv's word
; while Y0 carries the gains.
mc_vfcomp_asm:
        lsra    R2
        move.w  A1,X0                   ; imag
        move.w  Y0,X:(R2+9)             ; fref
        move.w  Y1,A
        move.l  X:(R2),B                ; ilf
        sub     B,A
        move.w  X:(R2+4),Y1             ; sh
        rep     Y1
        asr     A
        add     B,A
        move.l  A10,X:(R2)
        move.w  A1,Y1                   ; ia
        move.w  X0,A
        move.w  X:(R2+7),B              ; ilim
        sub     B,A
        move.w  A,X0                    ; e, saturated
        move.w  X:(R2+8),Y0             ; ki
        move.l  X:(R2+2),A              ; fred
        mac     X0,Y0,A
        move.w  #32767,B
        move.w  #$ffff,B0               ; 2^31 - 1
        cmp     B,A
        tgt     B,A
        clr     B
        cmp     B,A
        tlt     B,A
        move.l  A10,X:(R2+2)
        tfr     A,B                     ; fred
        move.w  X:(R2+9),A              ; fref 2^16
        move.w  X:(R2+5),Y0             ; ks
        mac     Y0,Y1,A
        sub     B,A
        clr     B
        cmp     B,A
        tlt     B,A                     ; >= 0
        move.w  A,X0                    ; f, saturated
        move.w  X:(R2+6),Y0             ; kir
        mpy     Y0,Y1,A
        move.w  A,Y0
        move.w  Y0,X:(R2+9)             ; dv
        move.w  X0,Y0
        rts

; frac16 mc_keb_asm(mc_keb_t *c, frac16 wref, frac16 vdc)
; mc_keb_t, word offsets: 0 integ (long), 2 von, 3 voff, 4 vset, 5 kp,
; 6 ki, 7 act, 8 w. Both clamps to 0 .. 2^31 - 1 in 36 bits.
mc_keb_asm:
        lsra    R2
        move.w  X:(R2+7),X0             ; act
        tst.w   X0
        bne     kb_on
        move.w  X:(R2+2),B              ; von
        cmp.w   Y1,B
        bgt     kb_start                ; vdc < von
        bra     kb_off
kb_on:
        move.w  X:(R2+3),B              ; voff
        cmp.w   Y1,B
        bge     kb_run                  ; vdc <= voff
        move.w  #0,X:(R2+7)
kb_off:
        move.w  Y0,X:(R2+8)             ; w = wref
        rts
kb_start:
        move.w  #1,X:(R2+7)
        clr     A
        move.l  A10,X:(R2)
        move.w  Y0,X:(R2+8)
kb_run:
        move.w  X:(R2+4),A              ; vset
        sub     Y1,A
        move.w  A,X0                    ; e, saturated
        move.w  X:(R2+6),Y0             ; ki
        move.l  X:(R2),A
        mac     X0,Y0,A
        move.w  #32767,B
        move.w  #$ffff,B0
        cmp     B,A
        tgt     B,A
        clr     B
        cmp     B,A
        tlt     B,A
        move.l  A10,X:(R2)              ; integ
        move.w  X:(R2+5),Y0             ; kp
        mac     X0,Y0,A
        move.w  #32767,B
        move.w  #$ffff,B0
        cmp     B,A
        tgt     B,A
        clr     B
        cmp     B,A
        tlt     B,A
        move.w  A1,Y0                   ; dw
        move.w  X:(R2+8),B
        sub     Y0,B                    ; w - dw
        clr     A
        cmp     A,B
        tlt     A,B                     ; >= 0
        move.w  B1,Y0
        move.w  Y0,X:(R2+8)
        rts

; int16_t mc_dtq_asm(mc_dtq_t *d, frac16 pa, frac16 pb, frac16 et)
; mc_dtq_t, word offsets: 0 psir, 1 hf, 2 ht, 3 cf, 4 ct, 5 v, 6 sw.
; The squares are compared doubled (36 bits). The sector lines use
; A = 2 28378 pb and B = pa 2^15, so A - B and A + B are exact.
mc_dtq_asm:
        lsra    R2
        move.w  A1,N                    ; et
        mpy     Y0,Y0,B
        mac     Y1,Y1,B                 ; 2 m
        move.w  X:(R2),A                ; psir
        move.w  X:(R2+1),X0             ; hf
        add     X0,A
        move.w  A,X0                    ; hi, saturated
        mpy     X0,X0,A
        cmp     A,B
        ble     dq_lo
        move.w  #0,X:(R2+3)
        bra     dq_sec
dq_lo:
        move.w  X:(R2),A
        move.w  X:(R2+1),X0
        sub     X0,A
        tst     A
        bge     dq_lop
        clr     A
dq_lop:
        move.w  A1,X0                   ; lo
        mpy     X0,X0,A
        cmp     A,B
        bge     dq_sec
        move.w  #1,X:(R2+3)
dq_sec:
        move.w  #28378,X0
        mpy     Y1,X0,A                 ; u
        move.w  Y0,B
        asr     B                       ; p
        sub     B,A                     ; u - p
        blt     dq_neg
        move.w  #1,X0
        tst.w   Y0
        bgt     dq_tq
        add     B,A
        add     B,A                     ; u + p
        move.w  #2,X0
        tst     A
        bgt     dq_tq
        move.w  #3,X0
        bra     dq_tq
dq_neg:
        move.w  #4,X0
        tst.w   Y0
        blt     dq_tq
        add     B,A
        add     B,A
        move.w  #5,X0
        tst     A
        blt     dq_tq
        clr.w   X0
dq_tq:
        move.w  N,Y0                    ; et
        move.w  X:(R2+2),Y1             ; ht
        cmp.w   Y1,Y0
        ble     dq_t1
        move.w  #1,Y1
        bra     dq_tst
dq_t1:
        move.w  Y0,B
        add     Y1,B                    ; et + ht
        bge     dq_t2
        move.w  #-1,Y1
        bra     dq_tst
dq_t2:
        move.w  X:(R2+4),Y1             ; ct
        cmp.w   #1,Y1
        bne     dq_t3
        tst.w   Y0
        bgt     dq_tst
        clr.w   Y1
        bra     dq_tst
dq_t3:
        cmp.w   #-1,Y1
        bne     dq_tst
        tst.w   Y0
        blt     dq_tst
        clr.w   Y1
dq_tst:
        move.w  Y1,X:(R2+4)
        tst.w   Y1
        bne     dq_act
        move.w  X:(R2+5),Y0             ; v
        bra     dq_look
dq_act:
        move.w  X:(R2+3),A              ; cf
        asl     A
        move.w  A1,Y0
        add.w   #16,Y0
        tst.w   Y1
        ble     dq_ofs
        add.w   #1,Y0
dq_ofs:
        clr     A
        move.w  Y0,A0
        move.l  A10,R1
        move.l  #mc_dtq_tab,R0
        adda    R1,R0
        move.w  X:(R0),Y0               ; o
        add     X0,Y0                   ; s + o
        cmp.w   #6,Y0
        blt     dq_mod
        add.w   #-6,Y0
dq_mod:
        add.w   #1,Y0
        bra     dq_vst
dq_look:
        clr     A
        move.w  Y0,A0
        move.l  A10,R1
        move.l  #mc_dtq_tab,R0
        adda    R1,R0
        move.w  X:(R0),Y0               ; zero vector
dq_vst:
        move.w  Y0,X:(R2+5)
        clr     A
        move.w  Y0,A0
        move.l  A10,R1
        move.l  #mc_dtq_tab+8,R0
        adda    R1,R0
        move.w  X:(R0),Y1
        move.w  Y1,X:(R2+6)
        rts

; frac16 mc_ltob_asm(mc_ltob_t *o, frac16 w, frac16 iq)
; Word offsets: 0 kt, 1 l1, 2 l2, 3 sh, 4 wh, 5 tl, 6 W, 8 T (longs).
; w in Y0, iq in Y1; e stays in X0.
mc_ltob_asm:
        lsra    R2
        move.l  X:(R2+6),A              ; W
        move.w  Y0,B
        move.w  A1,X0
        sub     X0,B
        move.w  B,X0                    ; e, saturated
        move.w  X:(R2),Y0               ; kt
        mac     Y0,Y1,A
        move.l  X:(R2+8),B              ; T
        sub     B,A
        move.w  X:(R2+1),Y0             ; l1
        mac     Y0,X0,A
        sat     A,A
        move.l  A10,X:(R2+6)
        move.w  A1,X:(R2+4)             ; wh
        move.w  X:(R2+2),Y0             ; l2
        mac     -Y0,X0,B
        sat     B,B
        move.l  B10,X:(R2+8)
        move.l  X:(R2+8),A              ; T, sign-extended
        move.w  X:(R2+3),Y0             ; sh
        move.w  #16,X0
        sub     Y0,X0
        asrr.l  X0,A                    ; T >> (16 - sh)
        move.l  #32767,B
        cmp     B,A
        ble     lt_lo
        tfr     B,A
lt_lo:  move.l  #-32768,B
        cmp     B,A
        bge     lt_out
        tfr     B,A
lt_out: move.w  A0,Y0
        move.w  Y0,X:(R2+5)
        rts

; uint16_t mc_ophase_asm(mc_ophase_t *o, const dsp_3ph_t *i)
; Word offsets: 0 sh, 1 kr, 2 imin, 3 n, 4 fault, 5..7 cnt, 8 Ma, 10 Mb,
; 12 Mc (longs). The low-passes stay inside 32 bits, so the 36-bit
; accumulators give the C's sums.
mc_ophase_asm:
        lsra    R2
        lsra    R3
        move.w  X:(R2),X0               ; sh
        move.w  X:(R3+0),A
        abs     A
        move.w  A,Y0                    ; |i|, saturated
        move.w  Y0,B
        move.l  X:(R2+8),A
        sub     A,B
        rep     X0
        asr     B
        add     B,A
        move.l  A10,X:(R2+8)
        move.w  X:(R3+1),A
        abs     A
        move.w  A,Y0                    ; |i|, saturated
        move.w  Y0,B
        move.l  X:(R2+10),A
        sub     A,B
        rep     X0
        asr     B
        add     B,A
        move.l  A10,X:(R2+10)
        move.w  X:(R3+2),A
        abs     A
        move.w  A,Y0                    ; |i|, saturated
        move.w  Y0,B
        move.l  X:(R2+12),A
        sub     A,B
        rep     X0
        asr     B
        add     B,A
        move.l  A10,X:(R2+12)
        move.w  X:(R2+9),A
        move.w  X:(R2+11),X0
        add     X0,A
        move.w  X:(R2+13),X0
        add     X0,A
        asr     A
        asr     A
        move.w  A1,Y1                   ; s
        move.w  X:(R2+2),X0             ; imin
        cmp.w   X0,Y1
        bge     op_on
        move.w  #0,X:(R2+5)
        move.w  #0,X:(R2+6)
        move.w  #0,X:(R2+7)
        move.w  X:(R2+4),Y0
        rts
op_on:  move.w  X:(R2+1),X0             ; kr
        mpy     X0,Y1,A
        move.w  A1,Y1                   ; thr
        move.w  X:(R2+9),X0         ; m
        move.w  X:(R2+5),Y0             ; cnt
        cmp.w   Y1,X0
        bge     op_r0
        cmp.w   #32767,Y0
        beq     op_c0
        inc.w   Y0
op_c0:  move.w  Y0,X:(R2+5)
        move.w  X:(R2+3),X0             ; n
        cmp.w   X0,Y0
        blt     op_n0
        bfset   #1,X:(R2+4)
        bra     op_n0
op_r0:  move.w  #0,X:(R2+5)
op_n0:
        move.w  X:(R2+11),X0         ; m
        move.w  X:(R2+6),Y0             ; cnt
        cmp.w   Y1,X0
        bge     op_r1
        cmp.w   #32767,Y0
        beq     op_c1
        inc.w   Y0
op_c1:  move.w  Y0,X:(R2+6)
        move.w  X:(R2+3),X0             ; n
        cmp.w   X0,Y0
        blt     op_n1
        bfset   #2,X:(R2+4)
        bra     op_n1
op_r1:  move.w  #0,X:(R2+6)
op_n1:
        move.w  X:(R2+13),X0         ; m
        move.w  X:(R2+7),Y0             ; cnt
        cmp.w   Y1,X0
        bge     op_r2
        cmp.w   #32767,Y0
        beq     op_c2
        inc.w   Y0
op_c2:  move.w  Y0,X:(R2+7)
        move.w  X:(R2+3),X0             ; n
        cmp.w   X0,Y0
        blt     op_n2
        bfset   #4,X:(R2+4)
        bra     op_n2
op_r2:  move.w  #0,X:(R2+7)
op_n2:
        move.w  X:(R2+4),Y0             ; fault
        rts

; int16_t mc_ofs_asm(mc_ofs_t *o, const dsp_3ph_t *raw, dsp_3ph_t *out)
; Word offsets: 0 sh, 1 omax, 2 st, 3 cnt, 4..6 off, 8 sum_a, 10 sum_b,
; 12 sum_c (longs). out comes in A10, kept in R1.
mc_ofs_asm:
        lsra    R2
        lsra    R3
        move.l  A10,R1
        lsra    R1
        move.w  X:(R2+2),X0             ; st
        tst.w   X0
        bne     of_out
        move.w  X:(R3+0),B
        asr16   B,B                     ; raw, as a long
        move.l  X:(R2+8),A
        add     B,A
        move.l  A10,X:(R2+8)
        move.w  X:(R3+1),B
        asr16   B,B                     ; raw, as a long
        move.l  X:(R2+10),A
        add     B,A
        move.l  A10,X:(R2+10)
        move.w  X:(R3+2),B
        asr16   B,B                     ; raw, as a long
        move.l  X:(R2+12),A
        add     B,A
        move.l  A10,X:(R2+12)
        move.w  X:(R2+3),Y0
        inc.w   Y0
        move.w  Y0,X:(R2+3)             ; ++cnt
        move.w  X:(R2),Y1               ; sh
        move.l  #1,B
        rep     Y1
        asl     B                       ; 2^sh
        move.w  Y0,A
        asr16   A,A
        cmp     B,A
        blt     of_out
        move.w  #1,X:(R2+2)
        move.l  #1,B
        rep     Y1
        asl     B
        asr     B                       ; 2^sh >> 1
        move.l  X:(R2+8),A
        add     B,A
        rep     Y1
        asr     A
        move.w  A0,X0                   ; off
        move.w  X0,X:(R2+4)
        move.w  X0,A
        abs     A
        move.w  X:(R2+1),B              ; omax
        cmp     B,A
        ble     of_ok0
        move.w  #2,X:(R2+2)
of_ok0:
        move.l  #1,B
        rep     Y1
        asl     B
        asr     B                       ; 2^sh >> 1
        move.l  X:(R2+10),A
        add     B,A
        rep     Y1
        asr     A
        move.w  A0,X0                   ; off
        move.w  X0,X:(R2+5)
        move.w  X0,A
        abs     A
        move.w  X:(R2+1),B              ; omax
        cmp     B,A
        ble     of_ok1
        move.w  #2,X:(R2+2)
of_ok1:
        move.l  #1,B
        rep     Y1
        asl     B
        asr     B                       ; 2^sh >> 1
        move.l  X:(R2+12),A
        add     B,A
        rep     Y1
        asr     A
        move.w  A0,X0                   ; off
        move.w  X0,X:(R2+6)
        move.w  X0,A
        abs     A
        move.w  X:(R2+1),B              ; omax
        cmp     B,A
        ble     of_ok2
        move.w  #2,X:(R2+2)
of_ok2:
of_out: move.w  X:(R2+2),X0
        tst.w   X0
        bne     of_corr
        move.w  #0,X:(R1)
        move.w  #0,X:(R1+1)
        move.w  #0,X:(R1+2)
        move.w  X0,Y0
        rts
of_corr:
        move.w  X:(R3+0),A
        move.w  X:(R2+4),B
        sub     B,A
        move.w  A,Y0                    ; saturated
        move.w  Y0,X:(R1+0)
        move.w  X:(R3+1),A
        move.w  X:(R2+5),B
        sub     B,A
        move.w  A,Y0                    ; saturated
        move.w  Y0,X:(R1+1)
        move.w  X:(R3+2),A
        move.w  X:(R2+6),B
        sub     B,A
        move.w  A,Y0                    ; saturated
        move.w  Y0,X:(R1+2)
        move.w  X:(R2+2),Y0             ; st
        rts

; frac16 mc_sccal_asm(mc_sccal_t *e, frac16 s, frac16 c)
; Word offsets: 0 dec, 1 os, 2 oc, 3 as, 4 ac, 5 theta, 6 MXs, 8 MNs,
; 10 MXc, 12 MNc (longs). c waits in R3, ds in N. sc_env: envelopes at R0
; (MX, MN), x in Y0, o to X:(R1) and a to X:(R1+2); uses A, B, X0, Y1.
mc_sccal_asm:
        lsra    R2
        move.w  Y1,R3                   ; c
        adda    #6,R2,R0
        adda    #1,R2,R1
        bsr     sc_env
        move.w  Y0,A
        move.w  X:(R2+1),B              ; os
        sub     B,A
        move.w  A,Y0                    ; ds, saturated
        move.w  Y0,N
        move.w  R3,Y0
        adda    #10,R2,R0
        adda    #2,R2,R1
        bsr     sc_env
        move.w  R3,A
        move.w  X:(R2+2),B              ; oc
        sub     B,A
        move.w  A,X0                    ; dc, saturated
        move.w  X:(R2+3),Y1             ; as
        mpy     X0,Y1,A
        move.w  A1,Y1                   ; x = dc as >> 15
        move.w  N,X0
        move.w  X:(R2+4),Y0             ; ac
        mpy     X0,Y0,A
        move.w  A1,Y0                   ; y = ds ac >> 15
        jsr     dsp_atan2_asm            ; keeps R2
        move.w  Y0,X:(R2+5)
        rts
sc_env:
        move.w  X:(R2),B
        asr16   B,B                     ; dec, as a long
        move.l  X:(R0),A
        sub     B,A
        sat     A,A
        move.w  Y0,B                    ; x 2^16
        cmp     B,A
        bge     se_mx
        tfr     B,A
se_mx:  move.l  A10,X:(R0)
        move.w  A1,Y1                   ; hi
        move.w  X:(R2),B
        asr16   B,B
        move.l  X:(R0+2),A
        add     B,A
        sat     A,A
        move.w  Y0,B
        cmp     B,A
        ble     se_mn
        tfr     B,A
se_mn:  move.l  A10,X:(R0+2)
        move.w  A1,X0                   ; lo
        move.w  Y1,A
        add     X0,A
        asr     A
        move.w  A1,X:(R1)               ; o
        move.w  Y1,B
        sub     X0,B
        asr     B
        move.w  B1,X:(R1+2)             ; a
        rts

; frac16 mc_lid_asm(mc_lid_t *m, frac16 i)
; mc_lid_t, word offsets: 0 u, 1 nh, 2 nskip, 3 sh, 4 cl, 5 cnt, 6 k,
; 7 neg, 8 iprev, 9 l, 10 done, 12 sum (long).
mc_lid_asm:
        lsra    R2
        move.w  X:(R2+10),X0            ; done
        tst.w   X0
        bne     lid_zero
        move.w  X:(R2+5),X0
        add.w   #1,X0                   ; cnt + 1
        move.w  X:(R2+1),Y1             ; nh
        cmp.w   Y1,X0
        blt     lid_keep
        move.w  #0,X:(R2+5)
        move.w  Y0,A
        move.w  X:(R2+8),B
        sub     B,A
        abs     A                       ; |i - iprev| 2^16
        move.w  Y0,X:(R2+8)
        move.w  X:(R2+6),X0             ; k
        move.w  X:(R2+2),Y1             ; nskip
        cmp.w   Y1,X0
        blt     lid_nosum
        asr16   A,A
        move.l  X:(R2+12),B
        add     A,B
        move.l  B10,X:(R2+12)           ; sum
lid_nosum:
        add.w   #1,X0
        move.w  X0,X:(R2+6)             ; k + 1
        move.w  X:(R2+7),Y0
        bfchg   #1,Y0
        move.w  Y0,X:(R2+7)             ; neg ^= 1
        sub     Y1,X0                   ; k - nskip
        move.w  X:(R2+3),Y1             ; sh
        move.w  #1,Y0
        asll.w  Y1,Y0
        cmp.w   Y0,X0
        bne     lid_out
        move.l  X:(R2+12),A
        rep     Y1
        asr     A                       ; sum >> sh
        move.l  #32767,B
        cmp     B,A
        tgt     B,A
        move.w  A0,Y1                   ; avg
        move.w  X:(R2+4),Y0             ; cl
        jsr     dsp_div_asm
        move.w  Y0,X:(R2+9)             ; l
        move.w  #1,X:(R2+10)
        bra     lid_zero
lid_keep:
        move.w  X0,X:(R2+5)
lid_out:
        move.w  X:(R2),Y0               ; u
        move.w  X:(R2+7),X0
        tst.w   X0
        beq     lid_ret
        move.w  Y0,A
        neg     A
        move.w  A1,Y0
lid_ret:
        rts
lid_zero:
        move.w  #0,Y0
        rts

; frac16 mc_rid_asm(mc_rid_t *m, frac16 i)
; mc_rid_t, word offsets: 0 i1, 1 i2, 2 ki, 3 vmax, 4 nskip, 5 sh, 6 st,
; 7 cnt, 8 r, 9 va0, 10 ia0, 12 v, 14 sv, 16 si (longs). N keeps vo.
mc_rid_asm:
        lsra    R2
        move.w  X:(R2+6),X0             ; st
        move.w  #2,Y1
        cmp.w   Y1,X0
        bge     rid_zero
        move.w  X:(R2),Y1               ; i1
        tst.w   X0
        beq     rid_ref
        move.w  X:(R2+1),Y1             ; i2
rid_ref:
        move.w  Y1,A
        move.w  Y0,B
        sub     B,A
        move.w  A,X0                    ; e, saturated
        move.l  X:(R2+12),A
        move.w  X:(R2+2),Y1             ; ki
        mac     Y1,X0,A
        move.w  X:(R2+3),B              ; vmax
        cmp     B,A
        tgt     B,A
        neg     B
        cmp     B,A
        tlt     B,A
        move.l  A10,X:(R2+12)
        move.w  A1,N                    ; vo
        move.w  X:(R2+7),X0
        add.w   #1,X0
        move.w  X0,X:(R2+7)             ; cnt
        move.w  X0,A
        move.w  X:(R2+4),B              ; nskip
        cmp     B,A
        ble     rid_nosum
        move.w  N,A
        asr16   A,A
        move.l  X:(R2+14),B
        add     A,B
        move.l  B10,X:(R2+14)           ; sv += vo
        move.w  Y0,A
        asr16   A,A
        move.l  X:(R2+16),B
        add     A,B
        move.l  B10,X:(R2+16)           ; si += i
rid_nosum:
        move.w  X:(R2+4),Y0
        sub     Y0,X0                   ; cnt - nskip
        move.w  X:(R2+5),Y1             ; sh
        move.w  #1,Y0
        asll.w  Y1,Y0
        cmp.w   Y0,X0
        bne     rid_out
        move.l  X:(R2+14),A
        rep     Y1
        asr     A
        move.w  A0,X0                   ; va
        move.l  X:(R2+16),B
        rep     Y1
        asr     B
        move.w  B0,Y0                   ; ia
        move.w  X:(R2+6),Y1
        tst.w   Y1
        bne     rid_r
        move.w  X0,X:(R2+9)
        move.w  Y0,X:(R2+10)
        bra     rid_next
rid_r:
        move.w  Y0,A
        move.w  X:(R2+10),B
        sub     B,A
        move.w  A,Y1                    ; sat16(ia - ia0)
        move.w  X0,A
        move.w  X:(R2+9),B
        sub     B,A
        move.w  A,Y0                    ; sat16(va - va0)
        jsr     dsp_div_asm
        move.w  Y0,X:(R2+8)             ; r
rid_next:
        move.w  X:(R2+6),X0
        add.w   #1,X0
        move.w  X0,X:(R2+6)             ; st + 1
        move.w  #0,X:(R2+7)
        clr     A
        move.l  A10,X:(R2+14)
        move.l  A10,X:(R2+16)
        move.w  #2,Y1
        cmp.w   Y1,X0
        beq     rid_zero
rid_out:
        move.w  N,Y0
        rts
rid_zero:
        move.w  #0,Y0
        rts

; frac16 mc_keid_asm(mc_keid_t *k, const dsp_dq_t *v, const dsp_dq_t *i, frac16 w)
; mc_keid_t, word offsets: 0 rs, 1 ld, 2 lq, 3 nskip, 4 sh, 5 cnt,
; 6 done, 7 psi, 8 sd, 10 sq, 12 sw (longs). k in R2, v in R3, i in A
; (to R1), w in Y0. psi holds the mean w across dsp_sqrt_asm, which with
; dsp_div_asm leaves R2 alone.
mc_keid_asm:
        lsra    R2
        move.w  X:(R2+6),X0             ; done
        tst.w   X0
        bne     ke_ret
        move.w  X:(R2+5),X0
        add.w   #1,X0
        move.w  X0,X:(R2+5)             ; cnt
        move.w  X:(R2+3),Y1             ; nskip
        cmp.w   Y1,X0
        ble     ke_ret
        lsra    R3
        move.l  A10,R1
        lsra    R1
        move.w  X:(R3),A                ; vd
        move.w  X:(R2),Y1               ; rs
        move.w  X:(R1),X0               ; id
        mac     -Y1,X0,A
        move.w  X:(R2+2),Y1             ; lq
        mpy     Y0,Y1,B
        move.w  B1,Y1                   ; tq
        move.w  X:(R1+1),X0             ; iq
        mac     Y1,X0,A
        move.w  A,Y1                    ; ed, saturated
        move.w  Y1,A
        asr16   A,A
        move.l  X:(R2+8),B
        add     A,B
        move.l  B10,X:(R2+8)            ; sd
        move.w  X:(R3+1),A              ; vq
        move.w  X:(R2),Y1               ; rs
        move.w  X:(R1+1),X0             ; iq
        mac     -Y1,X0,A
        move.w  X:(R2+1),Y1             ; ld
        mpy     Y0,Y1,B
        move.w  B1,Y1                   ; td
        move.w  X:(R1),X0               ; id
        mac     -Y1,X0,A
        move.w  A,Y1                    ; eq, saturated
        move.w  Y1,A
        asr16   A,A
        move.l  X:(R2+10),B
        add     A,B
        move.l  B10,X:(R2+10)           ; sq
        move.w  Y0,A
        asr16   A,A
        move.l  X:(R2+12),B
        add     A,B
        move.l  B10,X:(R2+12)           ; sw
        move.w  X:(R2+5),X0
        move.w  X:(R2+3),Y1
        sub     Y1,X0                   ; cnt - nskip
        move.w  X:(R2+4),Y1             ; sh
        move.w  #1,Y0
        asll.w  Y1,Y0
        cmp.w   Y0,X0
        bne     ke_ret
        move.l  X:(R2+12),A
        rep     Y1
        asr     A
        move.w  A0,X:(R2+7)             ; aw, for now
        move.l  X:(R2+8),A
        rep     Y1
        asr     A
        move.w  A0,X0                   ; ad
        move.l  X:(R2+10),B
        rep     Y1
        asr     B
        move.w  B0,Y0                   ; aq
        move.w  X0,Y1
        mpy     Y1,X0,A
        move.w  Y0,X0
        move.w  Y0,Y1
        mac     Y1,X0,A                 ; 2 (ad^2 + aq^2)
        sat     A,A
        jsr     dsp_sqrt_asm
        move.w  X:(R2+7),A
        abs     A
        move.w  A,Y1                    ; min(|aw|, 32767)
        jsr     dsp_div_asm
        move.w  Y0,X:(R2+7)             ; psi
        move.w  #1,X:(R2+6)
ke_ret:
        move.w  X:(R2+7),Y0
        rts

; frac16 mc_dtid_asm(mc_dtid_t *m, frac16 i)
; mc_dtid_t, word offsets: 0 imax, 1 step, 2 ki, 3 vmax, 4 nskip, 5 sh,
; 6 np, 7 p, 8 cnt, 9 done, 10 rs, 11 vdt, 12 ir, 14 v, 16 sv, 18 tab
; (longs, tab a byte address). N keeps vo, R1 walks the table.
mc_dtid_asm:
        lsra    R2
        move.w  X:(R2+9),X0             ; done
        tst.w   X0
        bne     dti_zero
        move.w  X:(R2+12),A             ; ir
        move.w  Y0,B
        sub     B,A
        move.w  A,X0                    ; e, saturated
        move.l  X:(R2+14),A
        move.w  X:(R2+2),Y1             ; ki
        mac     Y1,X0,A
        move.w  X:(R2+3),B              ; vmax
        cmp     B,A
        tgt     B,A
        neg     B
        cmp     B,A
        tlt     B,A
        move.l  A10,X:(R2+14)
        move.w  A1,N                    ; vo
        move.w  X:(R2+8),X0
        add.w   #1,X0
        move.w  X0,X:(R2+8)             ; cnt
        move.w  X0,A
        move.w  X:(R2+4),B              ; nskip
        cmp     B,A
        ble     dti_nosum
        move.w  N,A
        asr16   A,A
        move.l  X:(R2+16),B
        add     A,B
        move.l  B10,X:(R2+16)           ; sv += vo
dti_nosum:
        move.w  X:(R2+4),Y0
        sub     Y0,X0                   ; cnt - nskip
        move.w  X:(R2+5),Y1             ; sh
        move.w  #1,Y0
        asll.w  Y1,Y0
        cmp.w   Y0,X0
        bne     dti_out
        move.l  X:(R2+16),A
        rep     Y1
        asr     A
        move.w  A0,Y0                   ; mean
        move.l  X:(R2+18),R1
        lsra    R1
        move.w  X:(R2+7),X0             ; p
        move.w  X0,R3
        adda    R3,R1
        move.w  Y0,X:(R1)               ; tab[p]
        clr     A
        move.l  A10,X:(R2+16)
        move.w  #0,X:(R2+8)
        add.w   #1,X0
        move.w  X0,X:(R2+7)             ; p + 1
        move.w  X:(R2+12),Y0
        move.w  X:(R2+1),Y1
        add     Y1,Y0
        move.w  Y0,X:(R2+12)            ; ir += step
        move.w  X:(R2+6),Y1             ; np
        cmp.w   Y1,X0
        bne     dti_out
        move.w  X:(R1),A                ; tab[np - 1]
        move.l  X:(R2+18),R1
        lsra    R1
        move.w  X:(R1),B                ; tab[0]
        sub     B,A
        asr     A
        move.w  #0,A0                   ; floor(d / 2)
        move.w  X:(R2+10),Y1            ; rs
        move.w  X:(R2),X0               ; imax
        mpy     Y1,X0,B
        move.w  #0,B0                   ; floor(2 rs imax / 2^16)
        sub     B,A
        move.w  A,Y0
        move.w  Y0,X:(R2+11)            ; vdt, saturated
        move.w  #1,X:(R2+9)
        bra     dti_zero
dti_out:
        move.w  N,Y0
        rts
dti_zero:
        move.w  #0,Y0
        rts

; frac16 mc_enc_asm(mc_enc_t *e, uint16_t cnt)
; Word offsets: 0 kth (long: 0 kl, 1 kh), 2 cpr, 3 prev, 4 pos, 5 w.
; x kth >> 16 mod 2^16 = x kh + floor(x kl / 2^16): MPYSU (kl unsigned)
; halved gives x kl, its upper word is the floor; MPY halved gives x kh,
; its lower word is x kh mod 2^16.
mc_enc_asm:
        lsra    R2
        move.w  X:(R2+3),X0             ; prev
        move.w  Y0,X:(R2+3)
        move.w  Y0,A
        sub     X0,A
        move.w  A1,Y0                   ; d, wrapped
        move.w  X:(R2+4),B
        move.w  Y0,A
        add     A,B                     ; pos + d
        tst     B
        bge     enc_nn
        move.w  X:(R2+2),A
        add     A,B                     ; + cpr
        bra     enc_ok
enc_nn:
        move.w  X:(R2+2),A
        cmp     A,B
        blt     enc_ok
        sub     A,B                     ; - cpr
enc_ok:
        move.w  B1,X:(R2+4)
        move.w  B1,X0                   ; pos
        move.w  X:(R2),Y1               ; kl
        mpysu   Y0,Y1,A
        asr     A                       ; d kl
        move.w  A1,B
        move.w  X:(R2+1),Y1             ; kh
        mpy     Y0,Y1,A
        asr     A                       ; d kh
        move.w  A0,Y1
        add     Y1,B
        move.w  B1,X:(R2+5)             ; w, wrapped
        move.w  X:(R2),Y1
        mpysu   X0,Y1,A
        asr     A                       ; pos kl
        move.w  A1,B
        move.w  X:(R2+1),Y1
        mpy     X0,Y1,A
        asr     A                       ; pos kh
        move.w  A0,Y1
        add     Y1,B
        move.w  B1,Y0                   ; theta
        rts

; int16_t mc_sinenc_asm(mc_sinenc_t *e, frac16 s, frac16 c, uint16_t cnt)
; e in R2, s in Y0, c in Y1, cnt in A1. Word offsets: 0 sofs, 1 cofs,
; 2 sgain, 3 cgain, 4 amin2, 5 cnt, 6 phi, 7 amp2. R4 keeps e (bytes), cnt
; at X:(SP-2).
mc_sinenc_asm:
        adda    #4,SP
        move.l  R4,X:(SP)
        move.w  A1,X:(SP-2)             ; cnt
        tfra    R2,R4
        lsra    R2
        move.w  Y0,A
        move.w  X:(R2),X0
        sub     X0,A                    ; s - sofs
        move.w  A,Y0                    ; ds, saturated
        move.w  Y1,B
        move.w  X:(R2+1),X0
        sub     X0,B                    ; c - cofs
        move.w  B,Y1                    ; dc, saturated
        move.w  X:(R2+2),X0
        mpy     Y0,X0,A                 ; 2 ds sgain
        asl     A                       ; A1 = (ds sgain) >> 14
        move.w  A,Y0                    ; ss, saturated
        move.w  X:(R2+3),X0
        mpy     Y1,X0,B
        asl     B
        move.w  B,Y1                    ; cc, saturated
        mpy     Y0,Y0,A
        mac     Y1,Y1,A                 ; 2 (ss^2 + cc^2)
        move.w  A,X:(R2+7)              ; amp2, saturated
        jsr     dsp_atan2_asm           ; phi = atan2(ss, cc)
        tfra    R4,R0
        lsra    R0
        move.w  Y0,X:(R0+6)             ; phi
        move.w  Y0,X0
        lsrr.w  #14,X0                  ; quadrant of phi
        move.w  X:(SP-2),Y1             ; cnt
        sub     Y1,X0
        bfclr   #$fffc,X0               ; d = (q - cnt) & 3
        cmp.w   #2,X0
        blt     sinenc_d
        add.w   #-4,X0                  ; -2 .. 1
sinenc_d:
        add     X0,Y1
        move.w  Y1,X:(R0+5)             ; cnt + d
        move.w  #0,Y0
        move.w  X:(R0+7),A
        move.w  X:(R0+4),X0
        cmp     X0,A
        bge     sinenc_ok
        move.w  #1,Y0                   ; amp2 < amin2
sinenc_ok:
        move.l  X:(SP),R4
        suba    #4,SP
        rts

; frac16 mc_jid_asm(mc_jid_t *j, frac16 w)
; Y0 holds ph from the counter update on; dsp_div_asm leaves R2 alone.
mc_jid_asm:
        lsra    R2
        move.w  Y0,Y1                   ; w
        move.w  X:(R2+4),A              ; k
        asl     A
        move.w  X:(R2+2),B              ; n
        sub     B,A
        move.w  #1,B
        add     B,A
        move.w  A1,X0                   ; 2k - n + 1 (wraps)
        impy.l  X0,Y1,A                 ; weight w
        move.w  X:(R2+5),Y0             ; ph
        tst.w   Y0
        bne     jd_p1
        move.l  X:(R2+6),B
        add     B,A
        move.l  A10,X:(R2+6)            ; s0
        bra     jd_cnt
jd_p1:
        move.l  X:(R2+8),B
        add     B,A
        move.l  A10,X:(R2+8)            ; s1
jd_cnt:
        move.w  X:(R2+4),A
        move.w  #1,B
        add     B,A
        move.w  A1,X0                   ; k + 1
        move.w  X:(R2+2),Y1             ; n
        cmp.w   Y1,X0
        blt     jd_keep
        move.w  #0,X0
        move.w  X0,X:(R2+4)
        tst.w   Y0
        beq     jd_flip
        move.l  X:(R2+6),A
        move.l  X:(R2+8),B
        sub     B,A
        sat     A,A                     ; d
        move.w  X:(R2+3),Y1             ; sh
        tst.w   Y1
        beq     jd_ns
jd_sh:
        asl     A
        sat     A,A
        dec.w   Y1
        bne     jd_sh
jd_ns:
        move.w  A1,Y1                   ; da
        move.w  Y1,X:(R2+10)
        tst.w   Y1
        ble     jd_inv
        move.w  X:(R2+1),Y0             ; tq
        jsr     dsp_div_asm
        bra     jd_j
jd_inv:
        move.w  #32767,Y0
jd_j:
        move.w  Y0,X:(R2+11)            ; jest
        clr     A
        move.l  A10,X:(R2+6)
        move.l  A10,X:(R2+8)
        move.w  X:(R2+13),A
        move.w  #1,B
        add     B,A
        move.w  A1,X:(R2+13)            ; cnt
        move.w  #0,Y0
        bra     jd_ph
jd_flip:
        move.w  #1,Y0
jd_ph:
        move.w  Y0,X:(R2+5)
        bra     jd_te
jd_keep:
        move.w  X0,X:(R2+4)
jd_te:
        move.w  X:(R2),A                ; tb
        move.w  X:(R2+1),B              ; tq
        tst.w   Y0
        beq     jd_add
        neg     B
jd_add:
        add     B,A
        move.w  A,Y0                    ; te, saturated
        move.w  Y0,X:(R2+12)
        rts

; int16_t mc_i2t_asm(mc_i2t_t *p, frac16 i)
; mc_i2t_t, word offsets: 0 t (long), 2 k, 3 lim, 4 hys, 5 trip.
mc_i2t_asm:
        lsra    R2
        mpy     Y0,Y0,A                 ; 2 i i (-1 * -1 gives +1.0)
        move.w  A,Y0                    ; i2 = sat(i i >> 15)
        move.l  X:(R2),B                ; t
        move.w  B1,X0
        sub     X0,Y0                   ; i2 - (t >> 16)
        move.w  X:(R2+2),Y1             ; k
        mac     Y0,Y1,B                 ; t + 2 k d (no overflow, see mclib.h)
        move.l  B10,X:(R2)
        move.w  X:(R2+3),A              ; lim << 16
        cmp     A,B
        blt     i2t_low
        move.w  #1,X:(R2+5)
        move.w  #1,Y0
        rts
i2t_low:
        move.w  X:(R2+4),A              ; hys << 16
        cmp     A,B
        bge     i2t_keep
        move.w  #0,X:(R2+5)
i2t_keep:
        move.w  X:(R2+5),Y0
        rts

; frac16 mc_hall_asm(mc_hall_t *h, int16_t code)
; Word offsets: 0 tab, 8 theta, 9 w, 10 cnt, 11 prev, 12 base, 13 maxcnt.
; X0 = cnt throughout.
mc_hall_asm:
        lsra    R2
        move.w  X:(R2+10),X0            ; cnt
        cmp.w   #32767,X0
        beq     hall_cnt
        add.w   #1,X0
hall_cnt:
        move.w  X:(R2+11),Y1            ; prev
        move.w  Y0,A
        move.w  Y1,B
        cmp     A,B
        beq     hall_same
        move.w  Y0,X:(R2+11)            ; prev = code
        move.w  Y0,A0
        clr.w   A1
        move.l  A10,R1
        tfra    R2,R0
        adda    R1,R0                   ; &tab[code]
        move.w  Y1,B0
        clr.w   B1
        move.l  B10,R1
        tfra    R2,R3
        adda    R1,R3                   ; &tab[prev]
        move.w  X:(R0),A
        move.w  X:(R3),B
        sub     B,A
        move.w  A1,Y1                   ; d, wrapped
        move.w  Y1,A
        asr     A
        add     B,A
        move.w  A1,X:(R2+12)            ; base = tab[prev] + d / 2, wrapped
        cmp.w   #2,X0
        blt     hall_q1
        move.l  #10923,B
        sxt.l   B,B
        asl     B
        bfclr   #1,SR
        rep     #16
        div     X0,B
        move.w  B0,Y0                   ; q = 10923 / cnt
        bra     hall_sign
hall_q1:
        move.w  #10923,Y0
hall_sign:
        tst.w   Y1
        bge     hall_w
        move.w  Y0,A
        neg     A
        move.w  A1,Y0                   ; -q
hall_w:
        move.w  Y0,X:(R2+9)             ; w
        clr.w   X0                      ; cnt = 0
        bra     hall_out
hall_same:
        move.w  X:(R2+13),A             ; maxcnt
        move.w  X0,B
        cmp     A,B
        ble     hall_out
        clr.w   Y0
        move.w  Y0,X:(R2+9)             ; stalled: w = 0
hall_out:
        move.w  X0,X:(R2+10)            ; cnt
        move.w  X:(R2+9),Y0             ; w
        mpy     X0,Y0,A
        asr     A                       ; w cnt (integer, in A10)
        move.l  #10923,B
        cmp     B,A
        tgt     B,A
        neg     B
        cmp     B,A
        tlt     B,A
        move.w  A0,Y0                   ; ext
        move.w  X:(R2+12),A             ; base
        move.w  Y0,B
        add     B,A
        move.w  A1,Y0                   ; theta, wrapped
        move.w  Y0,X:(R2+8)
        rts

; int16_t mc_angchk_asm(mc_angchk_t *c, uint16_t th1, uint16_t th2, frac16 w)
; mc_angchk_t, word offsets: 0 o (long), 2 tol, 3 wmin, 4 sh, 5 nmax,
; 6 cnt, 7 fault, 8 d. The offset step (d 2^16 - o) is exact in 36 bits.
mc_angchk_asm:
        lsra    R2
        sub     Y1,Y0                   ; d = th1 - th2, 16-bit wrap
        move.w  Y0,X:(R2+8)
        move.w  A1,X0                   ; w
        move.w  X0,A
        abs     A                       ; |w|, 32768 for -32768
        move.w  X:(R2+3),B              ; wmin
        cmp     B,A
        bge     ach_go
        move.w  #0,X:(R2+6)             ; too slow: cnt = 0
        bra     ach_ret
ach_go:
        move.w  Y0,A                    ; d 2^16
        move.l  X:(R2),B                ; o
        sub     B,A
        move.w  X:(R2+4),X0             ; sh
        rep     X0
        asr     A
        add     B,A
        move.l  A10,X:(R2)              ; o += (d 2^16 - o) >> sh
        move.w  Y0,A
        abs     A                       ; |d| 2^16
        move.w  X:(R2+2),B              ; tol
        move.w  X:(R2+6),Y0             ; cnt
        cmp     B,A
        ble     ach_ok
        cmp.w   #32767,Y0
        bge     ach_chk
        add.w   #1,Y0
        bra     ach_chk
ach_ok:
        tst.w   Y0
        ble     ach_chk
        dec.w   Y0
ach_chk:
        move.w  Y0,X:(R2+6)
        move.w  X:(R2+5),X0             ; nmax
        cmp.w   X0,Y0
        blt     ach_ret
        move.w  #1,X:(R2+7)
ach_ret:
        move.w  X:(R2+7),Y0
        rts

; int16_t mc_ctune_asm(const mc_ctune_t *t, dsp_pi_t *pi)
; mc_ctune_t, word offsets: 0 r, 1 l, 2 lsh, 3 wc; dsp_pi_t: 0 kp, 1 ki, 2 sh
mc_ctune_asm:
        lsra    R2
        lsra    R3
        move.w  X:(R2+3),Y0             ; wc
        move.w  X:(R2+1),X0             ; l
        mpy     X0,Y0,A                 ; 2 l wc
        move.w  #16,B
        move.w  X:(R2+2),X0             ; lsh
        sub     X0,B
        move.w  B,Y1
        rep     Y1
        asr     A                       ; kpx, at bit 0
        move.w  X:(R2),X0               ; r
        mpy     X0,Y0,B
        asr16   B,B
        move.w  B0,X0                   ; kix = 2 r wc >> 16 (<= 32766)
        move.l  #32767,B
        move.w  #0,Y1                   ; sh
ctn_loop:
        cmp.l   B,A
        ble     ctn_fits
        asr     A
        inc.w   Y1
        cmp.w   #3,Y1
        blt     ctn_loop
        cmp.l   B,A
        ble     ctn_fits
        tfr     B,A                     ; kp saturated
        move.w  #-1,Y0
        bra     ctn_store
ctn_fits:
        move.w  Y1,Y0                   ; the result: sh
ctn_store:
        move.w  A0,X:(R3)               ; kp
        move.w  Y1,X:(R3+2)             ; sh
        move.w  X0,B
        rep     Y1
        asr     B
        move.w  B1,X:(R3+1)             ; ki = kix >> sh
        rts

; frac16 mc_fid_asm(mc_fid_t *f, frac16 w, frac16 t)
; mc_fid_t, word offsets: 0 tcl, 2 kbl (longs), 4 shc, 5 shb, 6 wmin, 7 e.
; s in X0 (then A1 for its sign); t waits in N.
mc_fid_asm:
        lsra    R2
        move.w  Y1,N                    ; t
        move.w  X:(R2+6),A              ; wmin
        move.w  Y0,B                    ; w
        move.w  #0,X0                   ; s
        cmp     A,B
        ble     fid_notpos
        move.w  #1,X0
        bra     fid_s
fid_notpos:
        neg     A
        cmp     A,B
        bge     fid_s
        move.w  #-1,X0
fid_s:
        move.w  X:(R2+3),Y1             ; kb
        mpy     Y0,Y1,A                 ; 2 kb w
        move.w  X:(R2+1),B              ; tc 2^16
        tst.w   X0
        beq     fid_p
        bgt     fid_padd
        sub     B,A
        bra     fid_p
fid_padd:
        add     B,A
fid_p:
        move.w  A,Y1                    ; p = sat16(tc s + floor(kb w / 2^15))
        move.w  N,B
        sub     Y1,B
        move.w  B,Y1                    ; e = sat16(t - p)
        move.w  Y1,X:(R2+7)
        tst.w   X0
        beq     fid_ret                 ; stiction band
        move.w  X0,A                    ; s, for the sign below
        move.w  Y1,B                    ; e 2^16
        move.w  X:(R2+4),X0             ; shc
        rep     X0
        asr     B                       ; floor(e 2^16 / 2^shc)
        tst     A
        move.l  X:(R2),A
        blt     fid_tcneg
        add     B,A
        bra     fid_tc
fid_tcneg:
        sub     B,A
fid_tc:
        sat     A,A
        move.l  A10,X:(R2)              ; tcl += s floor(e 2^16 / 2^shc)
        mpy     Y0,Y1,B                 ; 2 e w
        move.w  X:(R2+5),X0             ; shb
        rep     X0
        asr     B
        move.l  X:(R2+2),A
        add     B,A
        sat     A,A
        move.l  A10,X:(R2+2)            ; kbl
fid_ret:
        move.w  Y1,Y0
        rts

; int16_t mc_gfd_asm(mc_gfd_t *g, const dsp_3ph_t *i)
; mc_gfd_t, word offsets: 0 m (long), 2 sh, 3 ilo, 4 nlo, 5 ihi, 6 nhi,
; 7 clo, 8 chi, 9 trip, 10 i0. Y1 = a0, Y0 = chi, then clo in Y1.
mc_gfd_asm:
        lsra    R2
        lsra    R3
        move.w  X:(R3),A
        move.w  X:(R3+1),B
        add     B,A
        move.w  X:(R3+2),B
        add     B,A
        move.w  A,Y0                    ; i0 = sat16(a + b + c)
        move.w  Y0,X:(R2+10)
        move.w  Y0,B
        abs     B
        move.w  B,Y1                    ; a0 = min(|i0|, 32767)
        move.w  Y1,B                    ; a0 2^16
        move.l  X:(R2),A                ; m
        sub     A,B
        move.w  X:(R2+2),X0             ; sh
        rep     X0
        asr     B
        add     B,A
        move.l  A10,X:(R2)              ; m
        move.w  Y1,B
        move.w  X:(R2+5),X0             ; ihi
        move.w  X:(R2+8),Y0             ; chi
        cmp     X0,B
        ble     gfd_hiz
        cmp.w   #32767,Y0
        beq     gfd_hic
        inc.w   Y0
        bra     gfd_hic
gfd_hiz:
        move.w  #0,Y0
gfd_hic:
        move.w  Y0,X:(R2+8)
        move.w  A1,B                    ; m >> 16
        move.w  X:(R2+3),X0             ; ilo
        move.w  X:(R2+7),Y1             ; clo
        cmp     X0,B
        ble     gfd_loz
        cmp.w   #32767,Y1
        beq     gfd_loc
        inc.w   Y1
        bra     gfd_loc
gfd_loz:
        move.w  #0,Y1
gfd_loc:
        move.w  Y1,X:(R2+7)
        move.w  X:(R2+9),X0             ; trip
        move.w  X:(R2+6),B              ; nhi
        cmp     Y0,B
        bgt     gfd_t2                  ; chi < nhi
        move.w  #1,Y0
        or.w    Y0,X0
gfd_t2:
        move.w  X:(R2+4),B              ; nlo
        cmp     Y1,B
        bgt     gfd_t3
        move.w  #2,Y1
        or.w    Y1,X0
gfd_t3:
        move.w  X0,X:(R2+9)
        move.w  X0,Y0
        rts

; frac16 mc_spdlim_asm(mc_spdlim_t *l, frac16 tref, frac16 w)
; mc_spdlim_t, word offsets: 0 wlim, 1 kp, 2 sh, 3 wtrip, 4 n, 5 cnt,
; 6 trip, 7 lim. tref in Y0 (kept in N), w in Y1; the result in Y0.
mc_spdlim_asm:
        lsra    R2
        move.w  Y0,N                    ; tref
        move.w  Y1,B
        abs     B                       ; |w|
        move.w  X:(R2),A                ; wlim
        sub     B,A
        move.w  A,X0                    ; e = sat16(wlim - |w|)
        move.w  X:(R2+1),Y0             ; kp
        mpy     X0,Y0,A                 ; 2 kp e
        move.w  #16,B
        move.w  X:(R2+2),X0             ; sh
        sub     X0,B
        move.w  B,X0
        rep     X0
        asr     A                       ; floor(kp e / 2^(15 - sh)), at bit 0
        move.l  #32767,B
        cmp     B,A
        tgt     B,A
        move.l  #-32768,B
        cmp     B,A
        tlt     B,A
        move.w  A0,X0                   ; lim
        move.w  X0,X:(R2+7)
        move.w  N,B
        tst.w   Y1
        bge     spl_dir
        neg     B                       ; the accelerating part of tref
spl_dir:
        move.w  X0,A
        cmp     A,B
        ble     spl_keep
        tst.w   Y1
        bge     spl_lim
        neg     A                       ; -lim (saturated by the move)
spl_lim:
        move.w  A,Y0
        bra     spl_ovs
spl_keep:
        move.w  N,Y0
spl_ovs:
        move.w  Y1,B
        abs     B
        move.w  X:(R2+3),A              ; wtrip
        move.w  X:(R2+5),X0             ; cnt
        cmp     A,B
        ble     spl_quiet
        cmp.w   #32767,X0
        beq     spl_chk
        inc.w   X0
        bra     spl_cnt
spl_quiet:
        move.w  #0,X0
spl_cnt:
        move.w  X0,X:(R2+5)
spl_chk:
        move.w  X:(R2+4),B              ; n
        cmp     X0,B
        bgt     spl_out
        move.w  #1,X:(R2+6)
spl_out:
        rts

; frac16 mc_dcbrake_asm(mc_dcbrake_t *b, int16_t cmd, frac16 w)
; mc_dcbrake_t, word offsets: 0 td, 1 idc, 2 step, 3 wstop, 4 tb, 5 ihold,
; 6 st, 7 cnt, 8 i. cmd in Y0, w in Y1; st in X0.
mc_dcbrake_asm:
        lsra    R2
        tst.w   Y0
        bne     dcb_on
        move.w  #0,X:(R2+6)
        move.w  #0,X:(R2+7)
        move.w  #0,X:(R2+8)
        move.w  #0,Y0
        rts
dcb_on:
        move.w  X:(R2+6),X0             ; st
        tst.w   X0
        bne     dcb_st1
        move.w  #1,X0
        move.w  X0,X:(R2+6)
        move.w  #0,X:(R2+7)
        move.w  #0,X:(R2+8)
dcb_st1:
        cmp.w   #1,X0
        bne     dcb_st2
        move.w  X:(R2+7),Y0
        inc.w   Y0                      ; cnt + 1
        move.w  X:(R2),B                ; td
        cmp     Y0,B
        bgt     dcb_cnt                 ; cnt < td
        move.w  #2,X:(R2+6)
        move.w  #0,Y0
dcb_cnt:
        move.w  Y0,X:(R2+7)
        bra     dcb_ret
dcb_st2:
        cmp.w   #2,X0
        bne     dcb_st3
        move.w  X:(R2+8),A              ; i
        move.w  X:(R2+2),B              ; step
        add     B,A
        move.w  X:(R2+1),B              ; idc
        cmp     B,A
        blt     dcb_ramp
        tfr     B,A
        move.w  #3,X:(R2+6)
dcb_ramp:
        move.w  A1,Y0
        move.w  Y0,X:(R2+8)
        rts
dcb_st3:
        cmp.w   #3,X0
        bne     dcb_ret
        move.w  Y1,B
        abs     B                       ; |w|
        move.w  X:(R2+3),A              ; wstop
        cmp     A,B
        bgt     dcb_fast
        move.w  X:(R2+7),Y0
        inc.w   Y0
        move.w  Y0,X:(R2+7)
        move.w  X:(R2+4),B              ; tb
        cmp     Y0,B
        bgt     dcb_ret                 ; cnt < tb
        move.w  #4,X:(R2+6)
        move.w  X:(R2+5),Y0             ; ihold
        move.w  Y0,X:(R2+8)
        bra     dcb_ret
dcb_fast:
        move.w  #0,X:(R2+7)
dcb_ret:
        move.w  X:(R2+8),Y0
        rts

; frac16 mc_therm_asm(mc_therm_t *t, frac16 id, frac16 iq, frac16 w)
; mc_therm_t, word offsets: 0 kcu, 1 alpha, 2 kfe, 3 kw, 4 kwf, 5 kfw,
; 6 kfa, 7 kv, 8 ta, 9 tlim, 10 thys, 11 trip, 12 tw, 13 tf, 14 rw,
; 16 rf (longs; the high words dw, df at 15, 17). id in Y0, iq in Y1, w in
; A1; g, pfe, kc wait in R1, R0, R3.
mc_therm_asm:
        lsra    R2
        move.w  A1,X0                   ; w
        mpy     Y0,Y0,B
        mac     Y1,Y1,B
        move.w  B,Y1                    ; isq
        move.w  X:(R2),Y0               ; kcu
        mpy     Y0,Y1,B
        move.w  B,Y1                    ; g
        move.w  Y1,R1
        mpy     X0,X0,B
        move.w  B,Y0                    ; w2
        move.w  X:(R2+2),Y1             ; kfe
        mpy     Y0,Y1,B
        move.w  B,Y0                    ; pfe
        move.w  Y0,R0
        move.w  X0,B
        abs     B
        move.w  B,Y0                    ; |w|, saturated
        move.w  X:(R2+7),Y1             ; kv
        move.w  X:(R2+6),B              ; kfa << 16
        mac     Y0,Y1,B
        move.w  B,Y0                    ; kc
        move.w  Y0,R3
        move.w  X:(R2+15),A             ; dw
        move.w  X:(R2+8),B              ; ta
        add     B,A
        move.w  A,X0                    ; tt
        move.w  R1,Y1                   ; g
        move.w  X:(R2+1),Y0             ; alpha
        mpy     Y0,Y1,A
        move.w  A,Y0                    ; h
        move.w  Y1,A                    ; g << 16
        mac     X0,Y0,A
        move.w  A,Y0                    ; pcu
        move.w  R0,Y1                   ; pfe
        move.w  Y0,A
        add     Y1,A
        move.w  A,Y0                    ; p
        move.l  X:(R2+14),A             ; rw
        move.w  X:(R2+3),Y1             ; kw
        mac     Y0,Y1,A
        move.w  X:(R2+15),B             ; dw
        move.w  X:(R2+17),Y1            ; df
        sub     Y1,B
        move.w  B,Y0                    ; d
        move.w  X:(R2+4),X0             ; kwf
        mpy     X0,Y0,B
        sub     B,A
        sat     A,A
        move.l  A10,X:(R2+14)
        move.l  X:(R2+16),A             ; rf
        move.w  X:(R2+5),X0             ; kfw
        mac     X0,Y0,A
        move.w  R3,X0                   ; kc
        mpy     X0,Y1,B
        sub     B,A
        sat     A,A
        move.l  A10,X:(R2+16)
        move.w  X:(R2+8),X0             ; ta
        move.w  A1,B
        add     X0,B
        move.w  B,Y0
        move.w  Y0,X:(R2+13)            ; tf
        move.w  X:(R2+15),B
        add     X0,B
        move.w  B,Y0                    ; tw
        move.w  Y0,X:(R2+12)
        move.w  Y0,A
        move.w  X:(R2+9),B              ; tlim
        cmp     B,A
        blt     thm_low
        move.w  #1,X:(R2+11)
        rts
thm_low:
        move.w  X:(R2+10),B             ; thys
        cmp     B,A
        bge     thm_out
        move.w  #0,X:(R2+11)
thm_out:
        rts

; int16_t mc_hbrake_asm(mc_hbrake_t *b, int16_t in, frac16 w)
; mc_hbrake_t, word offsets: 0 tmag, 1 topen, 2 wstop, 3 nstop, 4 tclose,
; 5 nfb, 6 st, 7 cnt, 8 rel, 9 fcnt, 10 fault. in in Y0 (cmd stays there),
; w in Y1 (needed in st 4 only; the other states count in Y1); st in X0.
; The result's en and hold bits come from $0D7C, two bits per state
; (hold, en), shifted right by 2 st.
mc_hbrake_asm:
        lsra    R2
        move.w  Y0,X0
        lsr.w   X0
        bfclr   #$fffe,X0               ; fb
        bfclr   #$fffe,Y0               ; cmd
        move.w  X:(R2+8),A              ; rel
        cmp     X0,A
        beq     hb_fbok
        move.w  X:(R2+9),X0             ; fcnt
        cmp.w   #32767,X0
        beq     hb_fchk
        inc.w   X0
        move.w  X0,X:(R2+9)
        bra     hb_fchk
hb_fbok:
        move.w  #0,X:(R2+9)
hb_fchk:
        move.w  X:(R2+9),A
        move.w  X:(R2+5),B              ; nfb
        cmp     B,A
        blt     hb_nf
        move.w  #1,X:(R2+10)
hb_nf:
        move.w  X:(R2+6),X0             ; st
        move.w  X:(R2+10),A             ; fault
        tst     A
        beq     hb_sw
        tst.w   X0
        beq     hb_sw
        cmp.w   #5,X0
        bge     hb_sw
        move.w  #5,X:(R2+6)
        move.w  #0,X:(R2+8)
        move.w  #0,X:(R2+7)
        bra     hb_out
hb_sw:
        cmp.w   #3,X0
        beq     hb_s3
        bgt     hb_s45
        tst.w   X0
        beq     hb_s0
        cmp.w   #1,X0
        beq     hb_s1
        cmp.w   #2,X0
        bne     hb_out
        tst.w   Y0                      ; st 2
        bne     hb_s2c
        move.w  #0,X:(R2+8)
        move.w  #5,X:(R2+6)
        move.w  #0,X:(R2+7)
        bra     hb_out
hb_s2c:
        move.w  X:(R2+7),Y1
        inc.w   Y1
        move.w  Y1,X:(R2+7)
        move.w  X:(R2+1),B              ; topen
        cmp     Y1,B
        bgt     hb_out
        move.w  #3,X:(R2+6)
        bra     hb_out
hb_s0:
        move.w  #0,X:(R2+8)
        tst.w   Y0
        beq     hb_out
        move.w  X:(R2+10),A
        tst     A
        bne     hb_out
        move.w  #1,X:(R2+6)
        move.w  #0,X:(R2+7)
        bra     hb_out
hb_s1:
        tst.w   Y0
        bne     hb_s1c
        move.w  #0,X:(R2+6)
        bra     hb_out
hb_s1c:
        move.w  X:(R2+7),Y1
        inc.w   Y1
        move.w  Y1,X:(R2+7)
        move.w  X:(R2),B                ; tmag
        cmp     Y1,B
        bgt     hb_out                  ; cnt < tmag
        move.w  #1,X:(R2+8)
        move.w  #2,X:(R2+6)
        move.w  #0,X:(R2+7)
        bra     hb_out
hb_s3:
        tst.w   Y0
        bne     hb_out
        move.w  #4,X:(R2+6)
        move.w  #0,X:(R2+7)
        bra     hb_out
hb_s45:
        cmp.w   #4,X0
        bne     hb_s5
        tst.w   Y0
        beq     hb_s4c
        move.w  #3,X:(R2+6)
        bra     hb_out
hb_s4c:
        move.w  Y1,B
        abs     B                       ; |w|, 36 bits
        move.w  X:(R2+2),A              ; wstop
        cmp     A,B
        bgt     hb_fast
        move.w  X:(R2+7),Y1
        inc.w   Y1
        move.w  Y1,X:(R2+7)
        move.w  X:(R2+3),B              ; nstop
        cmp     Y1,B
        bgt     hb_out
        move.w  #0,X:(R2+8)
        move.w  #5,X:(R2+6)
        move.w  #0,X:(R2+7)
        bra     hb_out
hb_fast:
        move.w  #0,X:(R2+7)
        bra     hb_out
hb_s5:
        cmp.w   #5,X0
        bne     hb_out
        move.w  X:(R2+7),Y1
        inc.w   Y1
        move.w  Y1,X:(R2+7)
        move.w  X:(R2+4),B              ; tclose
        cmp     Y1,B
        bgt     hb_out
        move.w  #0,X:(R2+6)
hb_out:
        move.w  X:(R2+6),A              ; st
        asl     A                       ; 2 st
        move.w  #$0D7C,B
        lsrr.w  A,B
        move.w  B1,Y0
        bfclr   #$fffc,Y0               ; hold, en
        asll.w  #1,Y0
        move.w  X:(R2+8),X0             ; rel
        or.w    X0,Y0
        move.w  X:(R2+10),X0            ; fault
        asll.w  #3,X0
        or.w    X0,Y0
        rts
