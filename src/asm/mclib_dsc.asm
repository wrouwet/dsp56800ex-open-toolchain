; dsp56800ex-mclib in 56800EX assembly: bit-exact with src/c (see
; include/mclib.h for the arithmetic). Calling convention of the LLVM
; toolchain: pointers in R2, R3, then A10 (as byte addresses: lsra makes
; word addresses), a frac16 argument in Y0, a frac16 result in Y0. C10,
; D10, R4, R5 are callee-saved; A, B, X0, Y0, Y1, R0-R3 are free.
;
; MPY/MAC give 2 * a * b exactly in a 36-bit accumulator; a move of the
; whole accumulator (A, not A1) to a 16-bit destination saturates, which
; is the C model's shift-and-saturate of the Q30 sum.

        .text

; void mc_clarke_asm(const mc_3ph_t *in, mc_2ph_t *out)
mc_clarke_asm:
        lsra    R2
        lsra    R3
        move.w  X:(R2),Y0               ; a
        move.w  X:(R2+1),Y1             ; b
        move.w  #18919,X0               ; 1/sqrt 3
        move.w  Y0,X:(R3)               ; alpha = a
        mpy     X0,Y0,A
        mac     X0,Y1,A
        mac     X0,Y1,A                 ; 2 (a + 2b) / sqrt 3
        move.w  A,X:(R3+1)              ; beta, saturated
        rts

; void mc_clarke_inv_asm(const mc_2ph_t *in, mc_3ph_t *out)
mc_clarke_inv_asm:
        lsra    R2
        lsra    R3
        move.w  X:(R2),Y0               ; alpha
        move.w  X:(R2+1),Y1             ; beta
        move.w  Y0,X:(R3)               ; a = alpha
        move.w  #-16384,X0
        mpy     X0,Y0,A                 ; -alpha / 2
        tfr     A,B
        move.w  #28378,X0               ; sqrt 3 / 2
        mac     X0,Y1,A
        mac     -X0,Y1,B
        move.w  A,X:(R3+1)              ; b
        move.w  B,X:(R3+2)              ; c
        rts

; void mc_park_asm(const mc_2ph_t *in, const mc_sincos_t *sc, mc_dq_t *out)
mc_park_asm:
        lsra    R2
        lsra    R3
        move.l  A10,R0
        lsra    R0
        move.w  X:(R2),Y0               ; alpha
        move.w  X:(R2+1),Y1             ; beta
        move.w  X:(R3),X0               ; sin
        mpy     X0,Y1,A                 ; beta sin
        mpy     -Y0,X0,B                ; -alpha sin
        move.w  X:(R3+1),X0             ; cos
        mac     X0,Y0,A                 ; d = alpha cos + beta sin
        mac     X0,Y1,B                 ; q = beta cos - alpha sin
        move.w  A,X:(R0)
        move.w  B,X:(R0+1)
        rts

; void mc_park_inv_asm(const mc_dq_t *in, const mc_sincos_t *sc, mc_2ph_t *out)
mc_park_inv_asm:
        lsra    R2
        lsra    R3
        move.l  A10,R0
        lsra    R0
        move.w  X:(R2),Y0               ; d
        move.w  X:(R2+1),Y1             ; q
        move.w  X:(R3),X0               ; sin
        mpy     -Y1,X0,A                ; -q sin
        mpy     X0,Y0,B                 ; d sin
        move.w  X:(R3+1),X0             ; cos
        mac     X0,Y0,A                 ; alpha = d cos - q sin
        mac     X0,Y1,B                 ; beta = d sin + q cos
        move.w  A,X:(R0)
        move.w  B,X:(R0+1)
        rts

; sin(pi x) of x in Y0, result in A (whole accumulator: saturate when
; storing). Uses A, B, X0, Y0, Y1. See src/c/sincos.c.
sin_poly:
        move.w  Y0,A
        move.w  #16384,B
        cmp     B,A
        ble     sin_lo
        move.w  #-32768,B
        add     B,A                     ; x - 1
        neg     A                       ; 1 - x
        bra     sin_red
sin_lo:
        move.w  #-16384,B
        cmp     B,A
        bge     sin_red
        move.w  #-32768,B
        sub     B,A                     ; x + 1
        neg     A                       ; -1 - x
sin_red:
        asl     A                       ; t = 2x
        move.w  A,Y1                    ; saturates t = +1 to 32767
        mpy     Y1,Y1,A                 ; t^2
        move.w  A,X0                    ; u, saturates only at t = -1
        move.w  #2,Y0                   ; Horner on u: p = c4
        move.w  #-77,A
        mac     Y0,X0,A
        move.w  A1,Y0                   ; p = c3 + p u
        move.w  #1308,A
        mac     Y0,X0,A
        move.w  A1,Y0                   ; c2
        move.w  #-10583,A
        mac     Y0,X0,A
        move.w  A1,Y0                   ; c1
        move.w  #25736,A
        mac     Y0,X0,A
        move.w  A1,Y0                   ; c0
        mpy     Y0,Y1,A                 ; 2 p t
        asl     A                       ; p t / 2^14 in A1
        rts

; void mc_sincos_asm(frac16 angle, mc_sincos_t *out)
mc_sincos_asm:
        lsra    R2
        move.w  Y0,X:(R2+1)             ; keep the angle
        jsr     sin_poly
        move.w  A,X:(R2)                ; sin
        move.w  X:(R2+1),A
        move.w  #16384,B
        add     B,A                     ; angle + 1/2, wraps in A1
        move.w  A1,Y0
        jsr     sin_poly
        move.w  A,X:(R2+1)              ; cos
        rts

; void mc_svm_asm(const mc_2ph_t *in, mc_3ph_t *duty)
mc_svm_asm:
        lsra    R2
        lsra    R3
        adda    #2,SP
        move.l  C10,X:(SP)
        move.w  X:(R2),Y0               ; va = alpha
        move.w  X:(R2+1),Y1             ; beta
        move.w  #-16384,X0
        mpy     X0,Y0,A                 ; -alpha / 2
        tfr     A,B
        move.w  #28378,X0
        mac     X0,Y1,A
        mac     -X0,Y1,B
        move.w  A,Y1                    ; vb (saturated)
        move.w  B,X0                    ; vc
        move.w  Y0,A                    ; max of va, vb, vc in A
        move.w  Y1,B
        cmp     B,A
        tlt     B,A
        move.w  X0,B
        cmp     B,A
        tlt     B,A
        tfr     A,C                     ; C = max
        move.w  Y0,A                    ; min in A
        move.w  Y1,B
        cmp     B,A
        tgt     B,A
        move.w  X0,B
        cmp     B,A
        tgt     B,A
        add     C,A                     ; max + min
        asr     A                       ; off = (max + min) / 2 in A1
        move.w  A1,B                    ; B = off
        move.w  #18919,C                ; 1/sqrt 3 in C1
        move.w  Y0,A                    ; duty a
        sub     B,A
        move.w  A,Y0                    ; va - off, saturated
        mpy     Y0,C1,A
        move.w  #16384,Y0
        clr.w   A0
        add     Y0,A
        tst     A
        bge     svm_a
        clr     A
svm_a:  move.w  A,X:(R3)
        move.w  Y1,A                    ; duty b
        sub     B,A
        move.w  A,Y0
        mpy     Y0,C1,A
        move.w  #16384,Y0
        clr.w   A0
        add     Y0,A
        tst     A
        bge     svm_b
        clr     A
svm_b:  move.w  A,X:(R3+1)
        move.w  X0,A                    ; duty c
        sub     B,A
        move.w  A,Y0
        mpy     Y0,C1,A
        move.w  #16384,Y0
        clr.w   A0
        add     Y0,A
        tst     A
        bge     svm_c
        clr     A
svm_c:  move.w  A,X:(R3+2)
        move.l  X:(SP),C
        suba    #2,SP
        rts

; void mc_phvolt_asm(const mc_3ph_t *duty, frac16 udc, mc_2ph_t *out)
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

; frac16 mc_idc_asm(const mc_3ph_t *duty, const mc_3ph_t *i)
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

; frac16 mc_svm_ovm_asm(const mc_2ph_t *in, mc_3ph_t *duty)
mc_svm_ovm_asm:
        lsra    R2
        lsra    R3
        adda    #4,SP
        move.l  C10,X:(SP)
        move.l  D10,X:(SP-2)
        move.w  X:(R2),Y0               ; va = alpha
        move.w  X:(R2+1),Y1             ; beta
        move.w  #-16384,X0
        mpy     X0,Y0,A                 ; -alpha / 2
        tfr     A,B
        move.w  #28378,X0
        mac     X0,Y1,A
        mac     -X0,Y1,B
        move.w  A,Y1                    ; vb (saturated)
        move.w  B,X0                    ; vc
        move.w  Y0,A                    ; max of va, vb, vc in A
        move.w  Y1,B
        cmp     B,A
        tlt     B,A
        move.w  X0,B
        cmp     B,A
        tlt     B,A
        tfr     A,C                     ; C = max
        move.w  Y0,A                    ; min in A
        move.w  Y1,B
        cmp     B,A
        tgt     B,A
        move.w  X0,B
        cmp     B,A
        tgt     B,A
        tfr     C,B
        sub     A,B                     ; span in B1 (up to 65535)
        add     C,A
        asr     A
        move.w  A1,D                    ; D = off
        move.w  #32767,A
        cmp     A,B
        bgt     ovm_scale
        move.w  Y0,A                    ; duty a = 16384 + sat(va - off)
        sub     D,A
        move.w  A,Y0
        move.w  #16384,A
        add     Y0,A
        tst     A
        bge     ovm_la
        clr     A
ovm_la: move.w  A,X:(R3)
        move.w  Y1,A                    ; duty b
        sub     D,A
        move.w  A,Y0
        move.w  #16384,A
        add     Y0,A
        tst     A
        bge     ovm_lb
        clr     A
ovm_lb: move.w  A,X:(R3+1)
        move.w  X0,A                    ; duty c
        sub     D,A
        move.w  A,Y0
        move.w  #16384,A
        add     Y0,A
        tst     A
        bge     ovm_lc
        clr     A
ovm_lc: move.w  A,X:(R3+2)
        move.w  #32767,Y0
        bra     ovm_done
ovm_scale:
        move.w  X0,C                    ; vc
        asr     B
        move.w  B1,X0                   ; span >> 1, 16384 .. 32767
        move.l  #$1FFFFFFF,B
        asl     B
        bfclr   #1,SR
        rep     #16
        div     X0,B
        move.w  B0,X0                   ; g
        move.w  Y0,A                    ; duty a = 16384 + (sat(va - off) g >> 15)
        sub     D,A
        move.w  A,Y0
        mpy     Y0,X0,A
        move.w  #16384,Y0
        clr.w   A0
        add     Y0,A
        tst     A
        bge     ovm_sa
        clr     A
ovm_sa: move.w  A,X:(R3)
        move.w  Y1,A                    ; duty b
        sub     D,A
        move.w  A,Y0
        mpy     Y0,X0,A
        move.w  #16384,Y0
        clr.w   A0
        add     Y0,A
        tst     A
        bge     ovm_sb
        clr     A
ovm_sb: move.w  A,X:(R3+1)
        tfr     C,A                     ; duty c
        sub     D,A
        move.w  A,Y0
        mpy     Y0,X0,A
        move.w  #16384,Y0
        clr.w   A0
        add     Y0,A
        tst     A
        bge     ovm_sc
        clr     A
ovm_sc: move.w  A,X:(R3+2)
        move.w  X0,Y0
ovm_done:
        move.l  X:(SP-2),D
        move.l  X:(SP),C
        suba    #4,SP
        rts

; frac16 mc_pi_asm(mc_pi_t *p, frac16 err)
; mc_pi_t, word offsets: 0 kp, 1 ki, 2 sh, 3 upper, 4 lower, 6 integ.
mc_pi_asm:
        lsra    R2
        move.w  X:(R2+2),X0             ; sh
        move.w  X:(R2+1),Y1             ; ki
        mpy     Y0,Y1,A                 ; 2 ki e
        tst.w   X0
        beq     pi_i_done
        move.w  X0,B
pi_i_shift:
        asl     A                       ; whole 36 bits
        dec.w   B
        bne     pi_i_shift
pi_i_done:
        move.l  X:(R2+6),B              ; integ
        add     A,B
        move.w  X:(R2+3),A              ; upper << 16
        cmp     A,B
        tgt     A,B
        move.w  X:(R2+4),A              ; lower << 16
        cmp     A,B
        tlt     A,B
        move.l  B10,X:(R2+6)            ; integ, clamped
        move.w  X:(R2),Y1               ; kp
        mpy     Y0,Y1,A                 ; 2 kp e
        tst.w   X0
        beq     pi_p_done
pi_p_shift:
        asl     A
        dec.w   X0
        bne     pi_p_shift
pi_p_done:
        add     B,A                     ; u = prop + integ
        move.w  X:(R2+3),B
        cmp     B,A
        tgt     B,A
        move.w  X:(R2+4),B
        cmp     B,A
        tlt     B,A
        move.w  A1,Y0
        rts

; frac16 mc_iir1_asm(mc_iir1_t *f, frac16 x)
; mc_iir1_t, word offsets: 0 b0, 1 b1, 2 a1, 3 x1, 4 y1 (coefficients Q14).
mc_iir1_asm:
        lsra    R2
        move.w  X:(R2),X0               ; b0
        mpy     X0,Y0,A
        move.w  X:(R2+1),X0             ; b1
        move.w  X:(R2+3),Y1             ; x1
        mac     X0,Y1,A
        move.w  X:(R2+2),X0             ; a1
        move.w  X:(R2+4),Y1             ; y1
        mac     X0,Y1,A
        asl     A                       ; Q14 coefficients: sum / 2^14
        move.w  Y0,X:(R2+3)             ; x1 = x
        move.w  A,Y0                    ; y, saturated
        move.w  Y0,X:(R2+4)             ; y1 = y
        rts

; frac16 mc_ramp_asm(mc_ramp_t *r, frac16 target)
; mc_ramp_t, word offsets: 0 state, 1 up, 2 down.
mc_ramp_asm:
        lsra    R2
        move.w  X:(R2),A                ; state
        move.w  Y0,B                    ; target
        cmp     B,A
        bge     ramp_down
        move.w  X:(R2+1),X0             ; rising: state + up, at most target
        add     X0,A
        cmp     B,A
        tgt     B,A
        bra     ramp_done
ramp_down:
        move.w  X:(R2+2),X0             ; falling: state - down, at least target
        sub     X0,A
        cmp     B,A
        tlt     B,A
ramp_done:
        move.w  A1,Y0
        move.w  Y0,X:(R2)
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

; frac16 mc_foldback_asm(const mc_foldback_t *f, frac16 x)
; mc_foldback_t, word offsets: 0 x0, 1 g, 2 sh, 3 lim, 4 omin.
mc_foldback_asm:
        lsra    R2
        move.w  X:(R2),X0               ; x0
        cmp.w   X0,Y0
        ble     fb_flat
        sub     X0,Y0                   ; d = x - x0, 1 .. 65535 (unsigned)
        move.w  Y0,Y1
        move.w  X:(R2+1),Y0             ; g
        mpysu   Y0,Y1,A                 ; 2 g d
        asr     A                       ; g d (< 2^31)
        move.w  X:(R2+2),Y1             ; sh
        asrr.l  Y1,A                    ; q
        move.w  X:(R2+3),B
        asr16   B,B                     ; lim
        sub     A,B                     ; lim - q
        move.w  X:(R2+4),A
        asr16   A,A                     ; omin
        cmp     A,B
        tlt     A,B
        move.w  B0,Y0
        rts
fb_flat:
        move.w  X:(R2+3),Y0             ; lim
        rts

; frac16 mc_ema_asm(mc_ema_t *f, frac16 x)
; mc_ema_t, word offsets: 0 acc (long), 2 sh.
mc_ema_asm:
        lsra    R2
        move.l  X:(R2),A                ; acc
        move.w  Y0,B                    ; x << 16
        sub     A,B                     ; x - acc (36 bits)
        move.w  X:(R2+2),X0             ; sh
        tst.w   X0
        beq     ema_add
ema_shift:
        asr     B
        dec.w   X0
        bne     ema_shift
ema_add:
        add     B,A
        move.l  A10,X:(R2)
        move.w  A1,Y0
        rts

; frac16 mc_mavg_asm(mc_mavg_t *f, frac16 x)
; mc_mavg_t, word offsets: 0 sum (long), 2 buf (long, byte address), 4 sh,
; 5 idx.
mc_mavg_asm:
        lsra    R2
        move.w  X:(R2+5),X0             ; idx
        move.w  X0,A0
        clr.w   A1
        asll.l  #1,A                    ; idx in bytes
        move.l  X:(R2+2),B              ; buf
        add     A,B
        move.l  B10,R0
        lsra    R0                      ; &buf[idx], word address
        move.w  X:(R0),A                ; old
        move.w  Y0,X:(R0)               ; buf[idx] = x
        move.w  Y0,B
        sub     A,B                     ; (x - old) << 16
        asr16   B,B
        move.l  X:(R2),A
        add     B,A                     ; sum
        move.l  A10,X:(R2)
        move.w  X:(R2+4),Y1             ; sh
        asrr.l  Y1,A
        move.w  A0,Y0                   ; sum >> sh
        move.w  #-1,B
        asll.w  Y1,B
        not.w   B                       ; 2^sh - 1
        add.w   #1,X0
        and.w   B,X0
        move.w  X0,X:(R2+5)             ; idx
        rts

; frac16 mc_df22_asm(mc_df22_t *f, frac16 x)
; mc_df22_t, word offsets: 0 b0, 1 b1, 2 b2, 3 a1, 4 a2, 5 upper, 6 lower,
; 7 x1, 8 x2, 9 y1, 10 y2 (coefficients Q14). Each state word moves along
; right after its product is taken.
mc_df22_asm:
        lsra    R2
        move.w  X:(R2),X0               ; b0
        mpy     X0,Y0,A
        move.w  X:(R2+2),X0             ; b2
        move.w  X:(R2+8),Y1             ; x2
        mac     X0,Y1,A
        move.w  X:(R2+1),X0             ; b1
        move.w  X:(R2+7),Y1             ; x1
        mac     X0,Y1,A
        move.w  Y1,X:(R2+8)             ; x2 = x1
        move.w  Y0,X:(R2+7)             ; x1 = x
        move.w  X:(R2+4),X0             ; a2
        move.w  X:(R2+10),Y1            ; y2
        mac     X0,Y1,A
        move.w  X:(R2+3),X0             ; a1
        move.w  X:(R2+9),Y1             ; y1
        mac     X0,Y1,A
        move.w  Y1,X:(R2+10)            ; y2 = y1
        asl     A                       ; Q14 coefficients: sum / 2^14
        move.w  A,Y0                    ; y, saturated
        move.w  Y0,A
        move.w  X:(R2+5),B              ; clamp to upper
        cmp     B,A
        tgt     B,A
        move.w  X:(R2+6),B              ; and lower
        cmp     B,A
        tlt     B,A
        move.w  A1,Y0
        move.w  Y0,X:(R2+9)             ; y1 = y
        rts

; frac16 mc_df23_asm(mc_df23_t *f, frac16 x)
; mc_df23_t, word offsets: 0 b0, 1 b1, 2 b2, 3 b3, 4 a1, 5 a2, 6 a3,
; 7 upper, 8 lower, 9 x1, 10 x2, 11 x3, 12 y1, 13 y2, 14 y3. Seven
; products of at most 2^31 each fit the 36-bit accumulator, also after ASL.
mc_df23_asm:
        lsra    R2
        move.w  X:(R2),X0               ; b0
        mpy     X0,Y0,A
        move.w  X:(R2+3),X0             ; b3
        move.w  X:(R2+11),Y1            ; x3
        mac     X0,Y1,A
        move.w  X:(R2+2),X0             ; b2
        move.w  X:(R2+10),Y1            ; x2
        mac     X0,Y1,A
        move.w  Y1,X:(R2+11)            ; x3 = x2
        move.w  X:(R2+1),X0             ; b1
        move.w  X:(R2+9),Y1             ; x1
        mac     X0,Y1,A
        move.w  Y1,X:(R2+10)            ; x2 = x1
        move.w  Y0,X:(R2+9)             ; x1 = x
        move.w  X:(R2+6),X0             ; a3
        move.w  X:(R2+14),Y1            ; y3
        mac     X0,Y1,A
        move.w  X:(R2+5),X0             ; a2
        move.w  X:(R2+13),Y1            ; y2
        mac     X0,Y1,A
        move.w  Y1,X:(R2+14)            ; y3 = y2
        move.w  X:(R2+4),X0             ; a1
        move.w  X:(R2+12),Y1            ; y1
        mac     X0,Y1,A
        move.w  Y1,X:(R2+13)            ; y2 = y1
        asl     A
        move.w  A,Y0                    ; y, saturated
        move.w  Y0,A
        move.w  X:(R2+7),B              ; clamp to upper
        cmp     B,A
        tgt     B,A
        move.w  X:(R2+8),B              ; and lower
        cmp     B,A
        tlt     B,A
        move.w  A1,Y0
        move.w  Y0,X:(R2+12)            ; y1 = y
        rts

; frac16 mc_sqrt_asm(frac32 x)
; Restoring square root, one result bit per step: MPY gives 2 t^2, and
; 2 t^2 <= x is t^2 <= floor(x / 2), which is sqrt in Q15 of a Q31 x.
; Uses A, B, X0, Y0, Y1.
mc_sqrt_asm:
        tfr     A,B                     ; x
        clr.w   Y0                      ; r = 0
        tst     B
        ble     sqrt_done               ; x <= 0: 0
        move.w  #$4000,X0               ; bit 14 first
sqrt_loop:
        move.w  Y0,Y1
        or.w    X0,Y1                   ; t = r | bit
        mpy     Y1,Y1,A                 ; 2 t^2
        cmp     B,A
        bgt     sqrt_skip               ; 2 t^2 > x: keep r
        move.w  Y1,Y0                   ; r = t
sqrt_skip:
        lsr.w   X0
        bne     sqrt_loop
sqrt_done:
        rts

; void mc_dqlimit_asm(mc_dq_t *v, frac16 max)
; d clamped to [-max, max], then q to +/- sqrt(max^2 - d^2) through
; mc_sqrt_asm (which leaves R2 alone).
mc_dqlimit_asm:
        lsra    R2
        move.w  X:(R2),A                ; d
        move.w  Y0,B                    ; max
        cmp     B,A
        tgt     B,A
        neg     B                       ; -max
        cmp     B,A
        tlt     B,A
        move.w  A1,Y1                   ; d, clamped
        move.w  Y1,X:(R2)
        mpy     Y0,Y0,B                 ; 2 max^2
        mac     -Y1,Y1,B                ; 2 (max^2 - d^2): Q31, >= 0
        tfr     B,A
        jsr     mc_sqrt_asm             ; Y0 = q limit
        move.w  X:(R2+1),A              ; q
        move.w  Y0,B
        cmp     B,A
        tgt     B,A
        neg     B
        cmp     B,A
        tlt     B,A
        move.w  A1,Y0
        move.w  Y0,X:(R2+1)
        rts

; void mc_ripple_asm(const mc_2ph_t *in, frac16 mod, frac16 udc, mc_2ph_t *out)
; Per component: m = |in * mod| (Q30), q = m / udc with the DIV iteration
; (core manual 5.3.4.2: needs m < udc * 2^15 and 2 <= udc < 2^15, else the
; result saturates), then the sign. A saturated result is +32768 in A,
; which the saturating store makes 32767, or negated -32768.
mc_ripple_asm:
        lsra    R2
        lsra    R3
        jsr     ripple_one
        adda    #1,R2
        adda    #1,R3
        jsr     ripple_one
        rts
; one component: X:(R2) -> X:(R3); mod in Y0, udc in Y1; uses A, B, X0
ripple_one:
        move.w  X:(R2),X0
        mpy     X0,Y0,B                 ; 2 p
        asr     B                       ; p, exact
        clr.w   X0                      ; sign flag
        tst     B
        beq     rip_store_b             ; 0
        bge     rip_pos
        neg     B                       ; m = |p|
        move.w  #1,X0
rip_pos:
        cmp.w   #2,Y1                   ; udc < 2: saturate
        blt     rip_sat
        clr     A
        move.w  Y1,A1                   ; udc << 16
        asr     A                       ; udc << 15
        cmp     A,B
        bge     rip_sat                 ; m >= udc << 15
        sxt.l   B,B
        asl     B
        bfclr   #1,SR
        rep     #16
        div     Y1,B
        clr     A
        move.w  B0,A1                   ; q < 2^15
        bra     rip_sign
rip_sat:
        clr     A
        move.w  #$8000,A1               ; +32768
rip_sign:
        tst.w   X0
        beq     rip_store
        neg     A
rip_store:
        move.w  A,X:(R3)                ; saturating: +32768 -> 32767
        rts
rip_store_b:
        move.w  B,X:(R3)
        rts

; frac16 mc_pid_asm(mc_pid_t *p, frac16 err)
; mc_pid_t, word offsets: 0 kp, 1 ki, 2 kd, 3 c, 4 sh, 5 upper, 6 lower,
; 7 e1, 8 d1, 10 integ. Integrator as in mc_pi_asm; the derivative is
; c d1 + kd e - kd e1 in one MAC chain (no 17-bit e - e1), saturated.
mc_pid_asm:
        lsra    R2
        move.w  X:(R2+4),X0             ; sh
        move.w  X:(R2+1),Y1             ; ki
        mpy     Y0,Y1,A                 ; 2 ki e
        tst.w   X0
        beq     pid_i_done
pid_i_shift:
        asl     A
        dec.w   X0
        bne     pid_i_shift
pid_i_done:
        move.l  X:(R2+10),B             ; integ
        add     A,B
        move.w  X:(R2+5),A              ; upper << 16
        cmp     A,B
        tgt     A,B
        move.w  X:(R2+6),A              ; lower << 16
        cmp     A,B
        tlt     A,B
        move.l  B10,X:(R2+10)           ; integ, clamped
        move.w  X:(R2+3),Y1             ; c
        move.w  X:(R2+8),X0             ; d1
        mpy     X0,Y1,A
        move.w  X:(R2+2),Y1             ; kd
        mac     Y0,Y1,A                 ; + kd e
        move.w  X:(R2+7),X0             ; e1
        mac     -X0,Y1,A                ; - kd e1
        move.w  A,X0                    ; d, saturated
        move.w  X0,X:(R2+8)             ; d1 = d
        move.w  Y0,X:(R2+7)             ; e1 = e
        move.w  X0,A                    ; d << 16
        add     A,B                     ; integ + d
        move.w  X:(R2),Y1               ; kp
        mpy     Y0,Y1,A                 ; 2 kp e
        move.w  X:(R2+4),X0             ; sh
        tst.w   X0
        beq     pid_p_done
pid_p_shift:
        asl     A
        dec.w   X0
        bne     pid_p_shift
pid_p_done:
        add     B,A                     ; u
        move.w  X:(R2+5),B
        cmp     B,A
        tgt     B,A
        move.w  X:(R2+6),B
        cmp     B,A
        tlt     B,A
        move.w  A1,Y0
        rts

; void mc_pmeas_asm(mc_pmeas_t *m, frac16 v, frac16 i)
; mc_pmeas_t, word offsets: 0 vv, 2 ii, 4 vi, 6 sh. Each average:
; x = a b in Q30 (MPY, then ASR: exact), acc += (x - acc) >> sh with the
; 36-bit difference shifted one bit at a time (it can need 33 bits).
mc_pmeas_asm:
        lsra    R2
        tfra    R2,R3
        adda    #6,R3                   ; &m->sh
        mpy     Y0,Y0,B                 ; v^2
        jsr     pmeas_avg
        adda    #2,R2
        mpy     Y1,Y1,B                 ; i^2
        jsr     pmeas_avg
        adda    #2,R2
        mpy     Y0,Y1,B                 ; v i
        jsr     pmeas_avg
        rts
; B = 2 x; R2 points at the accumulator (vv, ii or vi), R3 at sh.
pmeas_avg:
        asr     B                       ; x, Q30
        move.l  X:(R2),A                ; acc
        sub     A,B                     ; x - acc
        move.w  X:(R3),X0               ; sh (R3 = &m->sh, set below)
        tst.w   X0
        beq     pmeas_add
pmeas_shift:
        asr     B
        dec.w   X0
        bne     pmeas_shift
pmeas_add:
        add     B,A
        move.l  A10,X:(R2)
        rts

; void mc_pmeas_get_asm(const mc_pmeas_t *m, mc_power_t *out)
; rms = mc_sqrt_asm(2 ms): the 36-bit 2 ms (up to 2^31) gives the same
; result as the saturated Q31 value would; P = vi in Q15 (saturating move).
mc_pmeas_get_asm:
        lsra    R2
        lsra    R3
        move.l  X:(R2),A                ; vv
        asl     A
        jsr     mc_sqrt_asm
        move.w  Y0,X:(R3)               ; vrms
        move.l  X:(R2+2),A              ; ii
        asl     A
        jsr     mc_sqrt_asm
        move.w  Y0,X:(R3+1)             ; irms
        move.l  X:(R2+4),A              ; vi, Q30
        asl     A
        move.w  A,Y0                    ; Q15, saturated
        move.w  Y0,X:(R3+2)             ; p
        rts

; frac16 mc_mppt_po_asm(mc_mppt_t *m, frac16 v, frac16 i)
; mc_mppt_t, word offsets: 0 vref, 1 step, 2 vmin, 3 vmax, 4 pprev, 5 vprev.
mc_mppt_po_asm:
        lsra    R2
        mpy     Y0,Y1,A                 ; 2 v i
        move.w  A,X0                    ; p, saturated
        move.w  X0,A
        move.w  X:(R2+4),B              ; pprev
        move.w  X0,X:(R2+4)             ; pprev = p
        cmp     B,A
        beq     po_clamp                ; same power: no step
        move.w  X:(R2+1),B              ; step (moves leave the flags)
        bgt     po_rose
        neg     B
po_rose:
        move.w  Y0,A                    ; v
        move.w  X:(R2+5),X0             ; vprev
        cmp     X0,A
        bgt     po_vup
        neg     B
po_vup:
        move.w  X:(R2),A                ; vref
        add     B,A
        bra     po_limit
po_clamp:
        move.w  X:(R2),A
po_limit:
        move.w  X:(R2+3),B              ; vmax
        cmp     B,A
        tgt     B,A
        move.w  X:(R2+2),B              ; vmin
        cmp     B,A
        tlt     B,A
        move.w  A1,Y1
        move.w  Y1,X:(R2)
        move.w  Y0,X:(R2+5)             ; vprev = v
        move.w  Y1,Y0
        rts

; frac16 mc_mppt_ic_asm(mc_mppt_t *m, frac16 v, frac16 i)
; Word offsets: 0 vref, 1 step, 2 vmin, 3 vmax, 4 iprev, 5 vprev.
; A = 2 S = 4 i v - 2 iprev v - 2 i vprev (at most 2^33: fits 36 bits).
mc_mppt_ic_asm:
        lsra    R2
        move.w  X:(R2+5),X0             ; vprev
        move.w  Y0,A
        cmp     X0,A
        bne     ic_dv
        move.w  Y1,A                    ; dV = 0: follow dI
        move.w  X:(R2+4),X0             ; iprev
        cmp     X0,A
        beq     ic_hold
        move.w  X:(R2+1),B              ; step
        bgt     ic_step
        neg     B
        bra     ic_step
ic_dv:
        mpy     Y0,Y1,A                 ; 2 v i
        asl     A                       ; 4 v i
        move.w  X:(R2+4),X0             ; iprev
        mac     -X0,Y0,A                ; - 2 iprev v
        move.w  X:(R2+5),X0             ; vprev
        mac     -X0,Y1,A                ; - 2 i vprev
        move.w  Y0,B
        cmp     X0,B                    ; sign of dV
        bgt     ic_sign
        neg     A
ic_sign:
        tst     A
        beq     ic_hold
        move.w  X:(R2+1),B              ; step (moves leave the flags)
        bgt     ic_step
        neg     B
ic_step:
        move.w  X:(R2),A                ; vref
        add     B,A
        bra     ic_limit
ic_hold:
        move.w  X:(R2),A
ic_limit:
        move.w  X:(R2+3),B              ; vmax
        cmp     B,A
        tgt     B,A
        move.w  X:(R2+2),B              ; vmin
        cmp     B,A
        tlt     B,A
        move.w  A1,X0
        move.w  X0,X:(R2)
        move.w  Y1,X:(R2+4)             ; iprev = i
        move.w  Y0,X:(R2+5)             ; vprev = v
        move.w  X0,Y0
        rts

; frac16 mc_spll3_asm(mc_spll3_t *s, frac16 alpha, frac16 beta)
; Word offsets: 0 pi (mc_pi_t), 8 theta, 9 wff, 10 w, 11 sin, 12 cos.
; The struct's byte address stays in R4 (saved) across mc_sincos_asm and
; mc_pi_asm; alpha and beta wait on the stack.
mc_spll3_asm:
        adda    #4,SP
        move.l  R4,X:(SP)
        move.w  Y0,X:(SP-2)             ; alpha
        move.w  Y1,X:(SP-3)             ; beta
        tfra    R2,R4
        tfra    R4,R0
        lsra    R0
        move.w  X:(R0+8),Y0             ; theta
        adda    #22,R4,R2               ; &s->sc, bytes
        jsr     mc_sincos_asm
        tfra    R4,R0
        lsra    R0
        move.w  X:(R0+11),X0            ; sin
        move.w  X:(SP-2),Y0             ; alpha
        mpy     -Y0,X0,A                ; -alpha sin
        move.w  X:(R0+12),X0            ; cos
        move.w  X:(SP-3),Y1             ; beta
        mac     X0,Y1,A                 ; q = beta cos - alpha sin
        move.w  A,Y0                    ; saturated, as mc_park
        tfra    R4,R2                   ; &s->pi
        jsr     mc_pi_asm               ; Y0 = PI output
        tfra    R4,R0
        lsra    R0
        move.w  X:(R0+9),A              ; wff
        move.w  Y0,B
        add     B,A
        move.w  A,Y0                    ; w, saturated
        move.w  Y0,X:(R0+10)
        move.w  X:(R0+8),B              ; theta
        move.w  Y0,A
        add     A,B
        move.w  B1,Y0                   ; theta + w, wrapped
        move.w  Y0,X:(R0+8)
        move.l  X:(SP),R4
        suba    #4,SP
        rts

; frac16 mc_spll1_asm(mc_spll1_t *s, frac16 v)
; Word offsets: 0 pi, 8 theta, 9 wff, 10 w, 11 sin, 12 cos, 13 k,
; 14 al (long), 16 be (long).
mc_spll1_asm:
        adda    #4,SP
        move.l  R4,X:(SP)
        tfra    R2,R4
        tfra    R4,R0
        lsra    R0
        move.w  X:(R0+10),X0            ; w
        move.w  #25736,Y1               ; pi / 4
        mpy     X0,Y1,A
        asl     A
        asl     A
        move.w  A,X0                    ; wt, saturated
        move.w  Y0,A
        move.w  X:(R0+15),B             ; ah
        sub     B,A
        move.w  A,Y0                    ; d = v - ah, saturated
        move.w  X:(R0+13),Y1            ; k
        mpy     Y1,Y0,A
        asl     A                       ; 4 k d / 2^16 in A1
        move.w  X:(R0+17),B             ; bh
        sub     B,A
        move.w  A,Y0                    ; err, saturated
        mpy     X0,Y0,A                 ; 2 wt err
        move.l  X:(R0+14),B
        add     A,B
        sat     B,B
        move.l  B10,X:(R0+14)           ; al
        move.w  B1,Y0                   ; ah
        mpy     X0,Y0,A                 ; 2 wt ah
        move.l  X:(R0+16),B             ; be
        add     B,A
        sat     A,A                     ; be'
        move.l  A10,X:(R0+16)
        add     A,B
        asr     B                       ; (be + be') / 2
        move.w  B1,X:(SP-2)             ; bh
        move.w  X:(R0+8),B              ; theta
        move.w  X:(R0+10),A             ; w
        add     A,B
        move.w  B1,Y0                   ; wrapped
        move.w  Y0,X:(R0+8)
        adda    #22,R4,R2               ; &s->sc, bytes
        jsr     mc_sincos_asm
        tfra    R4,R0
        lsra    R0
        move.w  X:(R0+11),X0            ; sin
        move.w  X:(R0+15),Y0            ; ah
        mpy     -Y0,X0,A
        move.w  X:(R0+12),X0            ; cos
        move.w  X:(SP-2),Y1             ; bh
        mac     X0,Y1,A                 ; q = bh cos - ah sin
        move.w  A,Y0                    ; saturated
        tfra    R4,R2                   ; &s->pi
        jsr     mc_pi_asm
        tfra    R4,R0
        lsra    R0
        move.w  X:(R0+9),A              ; wff
        move.w  Y0,B
        add     B,A
        move.w  A,Y0                    ; w, saturated
        move.w  Y0,X:(R0+10)
        move.w  X:(R0+8),Y0             ; theta
        move.l  X:(SP),R4
        suba    #4,SP
        rts

; void mc_decouple_asm(const mc_decoup_t *k, mc_dq_t *u)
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

; frac16 mc_vimp_asm(const mc_vimp_t *z, const mc_dq_t *i, mc_dq_t *v)
; mc_vimp_t, word offsets: 0 rv, 1 xv, 2 ith, 3 kr, 4 kx. mc_sqrt_asm
; leaves the R registers alone; mag is kept on the stack.
mc_vimp_asm:
        lsra    R2
        lsra    R3
        move.l  A10,R1
        lsra    R1
        move.w  X:(R3),Y0               ; id
        move.w  X:(R3+1),Y1             ; iq
        mpy     Y0,Y0,A
        mac     Y1,Y1,A                 ; 2 (id^2 + iq^2)
        sat     A,A
        jsr     mc_sqrt_asm             ; Y0 = mag
        adda    #2,SP
        move.w  Y0,X:(SP)
        move.w  Y0,A
        move.w  X:(R2+2),X0             ; ith
        sub     X0,A
        clr     B
        cmp     B,A
        tlt     B,A
        move.w  A1,X0                   ; e
        move.w  X:(R2),A                ; rv
        move.w  X:(R2+3),Y0             ; kr
        mac     Y0,X0,A
        move.w  A,Y1                    ; r, saturated
        move.w  X:(R2+1),B              ; xv
        move.w  X:(R2+4),Y0             ; kx
        mac     Y0,X0,B
        move.w  B,Y0                    ; x, saturated
        move.w  X:(R3),X0               ; id
        move.w  X:(R1),A                ; vd
        mac     -Y1,X0,A
        move.w  X:(R1+1),B              ; vq
        mac     -Y0,X0,B
        move.w  X:(R3+1),X0             ; iq
        mac     Y0,X0,A
        mac     -Y1,X0,B
        move.w  A,X0
        move.w  X0,X:(R1)
        move.w  B,X0
        move.w  X0,X:(R1+1)
        move.w  X:(SP),Y0               ; mag
        suba    #2,SP
        rts

; frac16 mc_dbeat_asm(mc_dbeat_t *c, frac16 iref, frac16 i, frac16 e)
; iref in Y0, i in Y1, e in A1; iref waits in R0.
mc_dbeat_asm:
        lsra    R2
        move.w  Y0,R0                   ; iref
        move.w  A1,X0                   ; e
        move.w  X:(R2+4),A              ; up
        move.w  X0,B
        sub     B,A                     ; up - e
        move.w  X:(R2),Y0               ; r
        mpy     Y0,Y1,B
        sub     B,A                     ; - r i
        move.w  A,Y0                    ; v, saturated
        move.w  Y1,A
        move.w  X:(R2+1),Y1             ; a
        mac     Y0,Y1,A                 ; i + a v
        move.w  A,Y1                    ; ip, saturated
        move.w  R0,A
        move.w  Y1,B
        sub     B,A
        move.w  A,Y0                    ; d = sat(iref - ip)
        move.w  X0,B                    ; e
        move.w  X:(R2+2),X0             ; g
        mpy     X0,Y0,A
        move.w  X:(R2+3),X0             ; sh
        rep     X0
        asl     A                       ; g d << sh, all 36 bits
        add     B,A
        move.w  X:(R2),X0               ; r
        mac     X0,Y1,A                 ; + r ip
        move.w  A,Y0                    ; saturated
        move.w  Y0,X:(R2+4)
        rts

; frac16 mc_torque_asm(const mc_torque_t *k, const mc_dq_t *i)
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

; frac16 mc_plim_asm(mc_plim_t *l, const mc_dq_t *v, frac16 id, frac16 iq)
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
        jsr     mc_div_asm              ; keeps R0, R1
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

; int16_t mc_llc_asm(mc_llc_t *c, frac16 u)
mc_llc_asm:
        lsra    R2
        move.w  X:(R2+4),Y1             ; en
        tst.w   Y1
        beq     ll_off
        move.w  X:(R2+2),X0             ; uoff
        cmp.w   X0,Y0
        bge     ll_run
        move.w  #0,Y1
        bra     ll_store
ll_off:
        move.w  X:(R2+3),X0             ; uon
        cmp.w   X0,Y0
        ble     ll_run
        move.w  #1,Y1
ll_store:
        move.w  Y1,X:(R2+4)
ll_run:
        move.w  #0,A
        tst.w   Y0
        tgt     Y0,A                    ; max(u, 0)
        move.w  X:(R2+1),Y0             ; pspan
        mpy     Y0,A1,A
        move.w  X:(R2),Y0               ; pmin
        add     A,Y0
        move.w  Y0,X:(R2+5)             ; period
        move.w  Y1,Y0
        rts

; int16_t mc_psfb_asm(mc_psfb_t *p, frac16 u, frac16 il)
; u in Y0, il in Y1; phase kept in R3, max(il, 0) in X0.
mc_psfb_asm:
        lsra    R2
        move.w  #0,A
        tst.w   Y0
        tgt     Y0,A
        move.w  A1,X0                   ; max(u, 0)
        move.w  X:(R2+1),Y0             ; phspan
        mpy     Y0,X0,A
        move.w  X:(R2),Y0               ; phmin
        add     A,Y0
        move.w  Y0,X:(R2+9)             ; phase
        move.w  Y0,R3
        move.w  #0,A
        tst.w   Y1
        tgt     Y1,A
        move.w  A1,X0                   ; max(il, 0)
        move.w  X:(R2+3),Y0             ; das
        mpy     Y0,X0,A
        move.w  X:(R2+2),Y0             ; dal
        add     A,Y0
        move.w  Y0,X:(R2+10)            ; dta
        move.w  X:(R2+5),Y0             ; dbs
        mpy     Y0,X0,A
        move.w  X:(R2+4),Y0             ; dbl
        add     A,Y0
        move.w  Y0,X:(R2+11)            ; dtb
        move.w  X:(R2+8),Y1             ; sren
        tst.w   Y1
        beq     ps_off
        move.w  X:(R2+6),Y0             ; sroff
        cmp.w   Y0,X0
        bge     ps_done
        move.w  #0,Y1
        bra     ps_store
ps_off:
        move.w  X:(R2+7),Y0             ; sron
        cmp.w   Y0,X0
        ble     ps_done
        move.w  #1,Y1
ps_store:
        move.w  Y1,X:(R2+8)
ps_done:
        move.w  R3,Y0
        rts

; frac16 mc_adrc_asm(mc_adrc_t *a, frac16 r, frac16 y)
; r in Y0 (kept in R3), y in Y1.
mc_adrc_asm:
        lsra    R2
        move.w  Y0,R3                   ; r
        move.l  X:(R2+10),A             ; z1
        move.w  A1,X0
        move.w  Y1,B
        sub     X0,B
        move.w  B,Y1                    ; e, saturated
        move.w  Y1,X:(R2+9)
        move.l  X:(R2+12),B             ; z2
        add     B,A
        move.w  X:(R2),X0               ; cb
        move.w  X:(R2+8),Y0             ; u
        mac     X0,Y0,A
        move.w  X:(R2+1),X0             ; c2
        mac     X0,Y1,A
        sat     A,A
        move.l  A10,X:(R2+10)           ; z1
        move.w  X:(R2+2),X0             ; c3
        mac     X0,Y1,B
        sat     B,B
        move.l  B10,X:(R2+12)           ; z2
        move.w  B0,Y0                   ; z2 low
        move.w  A1,X0                   ; z1 >> 16
        move.w  R3,Y1
        move.w  Y1,A
        sub     X0,A
        move.w  A,Y1                    ; r - z1, saturated
        move.w  X:(R2+4),X0             ; kz
        mpysu   X0,Y0,B
        asr16   B,B
        move.w  X:(R2+13),Y0            ; z2 high
        mac     X0,Y0,B                 ; floor(2 kz z2 / 2^16)
        move.w  X:(R2+3),X0             ; kp
        mpy     X0,Y1,A
        sub     B,A
        sat     A,A
        move.w  X:(R2+5),Y1             ; sh
        tst.w   Y1
        beq     ad_out
ad_shift:
        asl     A
        sat     A,A
        dec.w   Y1
        bne     ad_shift
ad_out:
        move.w  A1,Y0
        move.w  X:(R2+6),X0             ; umin
        cmp.w   X0,Y0
        bge     ad_lo
        move.w  X0,Y0
ad_lo:
        move.w  X:(R2+7),X0             ; umax
        cmp.w   X0,Y0
        ble     ad_hi
        move.w  X0,Y0
ad_hi:
        move.w  Y0,X:(R2+8)
        rts

; frac16 mc_fal_asm(const mc_fal_t *c, frac16 e)
; e in Y0, kept in R3 for the sign; the tables are the C file's.
mc_fal_asm:
        lsra    R2
        move.w  Y0,A
        abs     A
        move.w  A,Y1                    ; a = |e|, saturated
        move.w  X:(R2+1),X0             ; delta
        cmp.w   X0,Y1
        bgt     fa_pow
        move.w  X:(R2+2),X0             ; kd
        mpy     X0,Y0,A
        move.w  X:(R2+3),X0             ; sh
        rep     X0
        asl     A
        move.w  A,Y0                    ; saturated
        rts
fa_pow:
        move.w  Y0,R3                   ; e
        clb     Y1,X0                   ; n
        asll.w  X0,Y1                   ; m = a 2^n in [16384, 32767]
        move.w  X:(R2),Y0               ; alpha
        impy.l  Y0,X0,B                 ; alpha n
        move.w  Y1,A
        lsrr.w  #8,A                    ; 64 + i
        move.w  A1,A0
        clr.w   A1
        move.l  A10,R1
        move.l  #mc_log2_tab-64,R0
        adda    R1,R0
        bfclr   #$ff00,Y1               ; fr
        move.w  X:(R0),Y0               ; t0
        move.w  X:(R0+1),X0             ; t1
        sub     Y0,X0
        impy.l  X0,Y1,A
        asrr.l  #8,A
        move.w  A0,X0
        add     Y0,X0                   ; l = log2(m / 32768)
        move.w  X:(R2),Y0               ; alpha
        mpy     X0,Y0,A
        asr16   A,A                     ; floor(alpha l / 2^15)
        sub     B,A                     ; z = alpha log2 a
        tfr     A,B
        asrr.l  #15,B                   ; zi in B0
        move.w  A0,Y1
        bfclr   #$8000,Y1               ; f
        move.w  Y1,A
        lsrr.w  #9,A                    ; i
        move.w  A1,A0
        clr.w   A1
        move.l  A10,R1
        move.l  #mc_exp2_tab,R0
        adda    R1,R0
        bfclr   #$fe00,Y1               ; fr
        move.w  X:(R0),Y0               ; t0
        move.w  X:(R0+1),X0             ; t1
        sub     Y0,X0
        impy.l  X0,Y1,A
        asrr.l  #9,A
        move.w  A0,X0
        add     Y0,X0                   ; p = 2^(f - 1)
        move.w  B0,Y1
        not.w   Y1                      ; s = -zi - 1
        move.w  X0,A
        asrr.l  Y1,A
        move.w  A1,Y0                   ; p >> s
        move.w  R3,X0
        tst.w   X0
        bge     fa_pos
        neg     Y0
fa_pos:
        rts

; frac16 mc_hfi_asm(mc_hfi_t *h, const mc_dq_t *i)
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

; void mc_ilbal_asm(mc_ilbal_t *c)
mc_ilbal_asm:
        lsra    R2
        move.w  X:(R2),X0               ; ln
        move.w  #1,Y0
        asll.w  X0,Y0                   ; n
        adda    #5,R2,R0                ; i[]
        move.w  Y0,Y1
        clr     A
il_sum:
        move.w  X:(R0)+,B
        add     B,A
        dec.w   Y1
        bne     il_sum
        rep     X0
        asr     A                       ; all 36 bits
        move.w  A1,X:(R2+13)            ; avg
        adda    #5,R2,R0
        adda    #9,R2,R1                ; dk[]
il_loop:
        move.w  X:(R2+13),A
        move.w  X:(R0)+,B
        sub     B,A
        move.w  A,X0                    ; e, saturated
        move.w  X:(R2+1),Y1             ; kb
        mpy     X0,Y1,A
        move.w  X:(R2+2),X0             ; sh
        rep     X0
        asl     A
        move.w  X:(R2+4),B              ; d
        add     B,A
        move.w  X:(R2+3),B              ; dmax
        cmp     B,A
        tgt     B,A
        clr     B
        cmp     B,A
        tlt     B,A
        move.w  A1,X:(R1)+
        dec.w   Y0
        bne     il_loop
        rts

; frac16 mc_atan2_asm(frac16 y, frac16 x)
; y in Y0, x in Y1. A = x, B = y (Q29), C = angle (Q31), D scratch; the
; table mc_atan_tab is the C file's. Frame: X:(SP) x, (SP-2) C, (SP-4) D.
mc_atan2_asm:
        adda    #6,SP
        move.l  C10,X:(SP-2)
        move.l  D10,X:(SP-4)
        move.w  Y1,A
        asr     A
        asr     A                       ; x << 14
        move.w  Y0,B
        asr     B
        asr     B                       ; y << 14
        move.l  #0,C
        tst     A
        bge     at_start
        neg     A
        neg     B
        move.l  #-2147483648,C          ; pi
at_start:
        move.l  #mc_atan_tab*2,R0
        lsra    R0
        move.w  #0,Y0                   ; i
at_loop:
        move.l  A10,X:(SP)
        tfr     B,D
        asrr.l  Y0,D                    ; y >> i
        tst     B
        blt     at_neg
        add     D,A                     ; x += y >> i
        move.l  X:(SP),D
        asrr.l  Y0,D
        sub     D,B                     ; y -= x >> i
        move.l  X:(R0),D
        add     D,C                     ; z += atan(2^-i)
        bra     at_next
at_neg:
        sub     D,A
        move.l  X:(SP),D
        asrr.l  Y0,D
        add     D,B
        move.l  X:(R0),D
        sub     D,C
at_next:
        adda    #2,R0
        add.w   #1,Y0
        cmp.w   #16,Y0
        bne     at_loop
        move.l  #32768,D
        add     D,C                     ; round
        move.w  C1,Y0
        move.l  X:(SP-2),C
        move.l  X:(SP-4),D
        suba    #6,SP
        rts

; frac16 mc_asin_asm(frac16 x)
; x is kept on the stack across mc_sqrt_asm.
mc_asin_asm:
        adda    #2,SP
        move.w  Y0,X:(SP)
        mpy     Y0,Y0,A                 ; 2 x^2
        move.l  #$7fffffff,B
        sub     A,B                     ; >= -1
        tfr     B,A
        jsr     mc_sqrt_asm             ; Y0 = cos
        move.w  Y0,Y1
        move.w  X:(SP),Y0
        jsr     mc_atan2_asm
        suba    #2,SP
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
        jsr     mc_pi_asm               ; R2 = &o->pid
        tfra    R4,R0
        lsra    R0
        move.w  Y0,X:(R0+26)            ; e.d
        move.w  X:(R0+25),A
        move.w  X:(R0+21),B
        sub     B,A
        move.w  A,Y0                    ; iest.q - i.q, saturated
        adda    #16,R4,R2               ; &o->piq, bytes
        jsr     mc_pi_asm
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
        jsr     mc_atan2_asm
        move.l  X:(SP),R4
        suba    #2,SP
        rts

; void mc_svm_dpwm_asm(const mc_2ph_t *in, int16_t mode, mc_3ph_t *duty)
; Phase voltages as in mc_svm_asm (Y0, Y1, X0), offset in B (up to 17
; bits, aligned as a word in B1). Frame: X:(SP) C, X:(SP-2) mode.
mc_svm_dpwm_asm:
        lsra    R2
        lsra    R3
        adda    #4,SP
        move.l  C10,X:(SP)
        move.w  Y0,X:(SP-2)             ; mode
        move.w  X:(R2),Y0               ; va = alpha
        move.w  X:(R2+1),Y1             ; beta
        move.w  #-16384,X0
        mpy     X0,Y0,A                 ; -alpha / 2
        tfr     A,B
        move.w  #28378,X0
        mac     X0,Y1,A
        mac     -X0,Y1,B
        move.w  A,Y1                    ; vb (saturated)
        move.w  B,X0                    ; vc
        move.w  Y0,A                    ; max in A
        move.w  Y1,B
        cmp     B,A
        tlt     B,A
        move.w  X0,B
        cmp     B,A
        tlt     B,A
        tfr     A,C                     ; C = max
        move.w  Y0,A                    ; min in A
        move.w  Y1,B
        cmp     B,A
        tgt     B,A
        move.w  X0,B
        cmp     B,A
        tgt     B,A
        move.w  X:(SP-2),B              ; mode
        cmp.w   #2,B
        blt     dp_mode
        bgt     dp_sine
        tfr     C,B                     ; 60 degree clamp: max + min decides
        add     A,B
        tst     B
        bge     dp_max
        bra     dp_min
dp_mode:
        tst.w   B
        bne     dp_max
dp_min:
        move.w  #28378,B
        add     A,B                     ; off = min + sqrt3 / 2
        bra     dp_duty
dp_max:
        tfr     C,B
        move.w  #28378,A
        sub     A,B                     ; off = max - sqrt3 / 2
        bra     dp_duty
dp_sine:
        clr     B
dp_duty:
        move.w  #18919,C                ; 1/sqrt 3 in C1
        move.w  Y0,A                    ; duty a
        sub     B,A
        move.w  A,Y0                    ; va - off, saturated
        mpy     Y0,C1,A
        move.w  #16384,Y0
        clr.w   A0
        add     Y0,A
        tst     A
        bge     dp_a
        clr     A
dp_a:   move.w  A,X:(R3)
        move.w  Y1,A                    ; duty b
        sub     B,A
        move.w  A,Y0
        mpy     Y0,C1,A
        move.w  #16384,Y0
        clr.w   A0
        add     Y0,A
        tst     A
        bge     dp_b
        clr     A
dp_b:   move.w  A,X:(R3+1)
        move.w  X0,A                    ; duty c
        sub     B,A
        move.w  A,Y0
        mpy     Y0,C1,A
        move.w  #16384,Y0
        clr.w   A0
        add     Y0,A
        tst     A
        bge     dp_c
        clr     A
dp_c:   move.w  A,X:(R3+2)
        move.l  X:(SP),C
        suba    #4,SP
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
        jsr     mc_sincos_asm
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
        jsr     mc_pi_asm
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

; frac16 mc_anf_asm(mc_anf_t *f, frac16 x)
; mc_anf_t, word offsets: 0 rho, 1 rho2, 2 mu, 3 x1, 4 x2, 5 y1, 6 y2,
; 8 A (long, a in the high word). N keeps x, Y1 keeps y.
mc_anf_asm:
        lsra    R2
        move.w  Y0,N                    ; x
        move.l  X:(R2+8),B
        move.w  B1,X0                   ; a
        move.w  Y0,A
        move.w  X:(R2+4),B
        add     B,A                     ; (x + x2) 2^16
        move.w  X:(R2+3),Y1             ; x1
        mac     Y1,X0,A
        mac     Y1,X0,A                 ; + 4 a x1
        move.w  X:(R2),Y1               ; rho
        mpy     Y1,X0,B
        move.w  B1,X0                   ; ra
        move.w  X:(R2+5),Y1             ; y1
        mac     -Y1,X0,A
        mac     -Y1,X0,A                ; - 4 ra y1
        move.w  X:(R2+6),Y1             ; y2
        move.w  X:(R2+1),X0             ; rho2
        mac     -Y1,X0,A                ; - 2 rho2 y2
        move.w  A,Y1                    ; y, saturated
        move.w  X:(R2+3),A              ; x1 2^16
        move.w  X:(R2),X0               ; rho
        move.w  X:(R2+5),Y0             ; y1
        mac     -X0,Y0,A
        move.w  A,X0                    ; g, saturated
        mpy     Y1,X0,B
        move.w  B,X0                    ; d, saturated
        move.l  X:(R2+8),A
        move.w  X:(R2+2),Y0             ; mu
        mac     -Y0,X0,A
        sat     A,A
        move.l  A10,X:(R2+8)
        move.w  X:(R2+3),X0
        move.w  X0,X:(R2+4)             ; x2 = x1
        move.w  N,X0
        move.w  X0,X:(R2+3)             ; x1 = x
        move.w  X:(R2+5),X0
        move.w  X0,X:(R2+6)             ; y2 = y1
        move.w  Y1,X:(R2+5)             ; y1 = y
        move.w  Y1,Y0
        rts

; void mc_notch_asm(frac16 w0, frac16 r, mc_df22_t *f)
; mc_sincos_asm writes sin and cos to f->b1 and f->b2 first.
mc_notch_asm:
        adda    #4,SP
        move.l  R4,X:(SP)
        move.w  Y1,X:(SP-2)             ; r
        tfra    R2,R4
        adda    #2,R4,R2                ; &f->b1, bytes
        jsr     mc_sincos_asm           ; Y0 = w0
        tfra    R4,R0
        lsra    R0
        move.w  X:(R0+2),Y0             ; cos
        move.w  Y0,A
        neg     A
        move.w  A,X:(R0+1)              ; b1 = -cos, saturated
        move.w  #16384,X0
        move.w  X0,X:(R0)               ; b0
        move.w  X0,X:(R0+2)             ; b2
        move.w  X:(SP-2),Y1             ; r
        mpy     Y0,Y1,A
        move.w  A1,X:(R0+3)             ; a1 = r cos / 2^15
        move.w  Y1,X0
        mpy     X0,Y1,A
        asr     A
        move.w  A1,B
        neg     B
        move.w  B1,X:(R0+4)             ; a2 = -(r^2 / 2^16)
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

; frac16 mc_fw_asm(mc_fw_t *f, const mc_dq_t *u)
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
        jsr     mc_sqrt_asm             ; Y0 = |u|
        tfra    R4,R0
        lsra    R0
        move.w  X:(R0+8),A              ; ulim
        move.w  Y0,B
        sub     B,A
        move.w  A,Y0                    ; ulim - |u|, saturated
        tfra    R4,R2                   ; &f->pi
        jsr     mc_pi_asm
        move.l  X:(SP),R4
        suba    #2,SP
        rts

; frac16 mc_smo_asm(mc_smo_t *o)
; Word offsets: 0 f, 1 g, 2 kz, 3 zsh, 4 kslide, 5 kslf, 6 i, 8 v, 10 iest,
; 12 z, 14 e (alpha, beta). smo_axis works on one axis: R1 = o, R0 = o +
; axis (word addresses). Ends with a jump to mc_atan2_asm, which returns.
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
        jmp     mc_atan2_asm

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

; frac16 mc_ttpfc_asm(mc_ttpfc_t *t, frac16 vac, frac16 d)
; mc_ttpfc_t, word offsets: 0 vth, 1 step, 2 pol, 3 lim.
mc_ttpfc_asm:
        lsra    R2
        move.w  X:(R2+2),X0             ; p = pol
        move.w  Y0,A                    ; vac << 16
        move.w  X:(R2),B
        asr     B
        clr.w   B0                      ; (vth >> 1) << 16
        tst.w   X0
        beq     tt_zero
        blt     tt_neg
        cmp     B,A                     ; +1: vac < vth >> 1 ?
        bge     tt_keep
        bra     tt_off
tt_neg: neg     B                       ; -1: vac > -(vth >> 1) ?
        cmp     B,A
        ble     tt_keep
tt_off: move.w  #0,X0
tt_zero:
        move.w  X:(R2),B                ; vth << 16
        cmp     B,A
        ble     tt_z2
        move.w  #1,X0
        bra     tt_keep
tt_z2:  neg     B
        cmp     B,A
        bge     tt_keep
        move.w  #-1,X0
tt_keep:
        move.w  X:(R2+2),Y0
        cmp.w   X0,Y0
        beq     tt_same
        move.w  X0,X:(R2+2)
        move.w  #0,X:(R2+3)
tt_same:
        tst.w   X0
        beq     tt_ret0
        move.w  X:(R2+3),A              ; lim << 16
        move.w  X:(R2+1),Y0
        add     Y0,A                    ; lim + step
        move.w  A,Y0                    ; saturated
        move.w  Y0,X:(R2+3)
        move.w  Y1,A                    ; d
        move.w  Y0,B
        cmp     B,A
        tgt     B,A                     ; min(d, lim)
        tst     A
        bge     tt_pos
        clr     A
tt_pos: tst.w   X0
        blt     tt_ret
        move.w  #32767,B
        sub     A,B
        move.w  B1,Y0
        rts
tt_ret: move.w  A1,Y0
        rts
tt_ret0:
        move.w  #0,Y0
        rts

; frac16 mc_pfc_iref_asm(frac16 vpi, frac16 vin, frac16 vrms)
; vpi in Y0, vin in Y1, vrms in A. vin goes through ripple_one in a stack
; slot (in place).
mc_pfc_iref_asm:
        adda    #2,SP
        move.w  Y1,X:(SP)               ; vin
        move.w  A1,X0                   ; vrms
        mpy     X0,X0,A
        move.w  A1,Y1                   ; den = vrms^2 / 2^15
        tfra    SP,R2
        tfra    SP,R3
        jsr     ripple_one              ; mod = vpi (Y0)
        move.w  X:(SP),Y0
        suba    #2,SP
        rts

; frac16 mc_dab_phase_asm(frac16 p)
mc_dab_phase_asm:
        adda    #2,SP
        move.w  Y0,X:(SP)               ; p
        move.w  Y0,B
        abs     B                       ; |p| << 16
        clr     A
        move.w  #$4000,A1
        asl     A                       ; 2^31
        sub     B,A                     ; (1 - |p|) in Q31
        move.l  #2147483647,B
        cmp     B,A
        tgt     B,A
        jsr     mc_sqrt_asm             ; Y0 = s
        clr     A
        move.w  #$4000,A1
        asl     A                       ; 32768 << 16
        move.w  Y0,B
        sub     B,A
        asr     A                       ; (32768 - s) / 2
        move.w  A1,Y0
        move.w  X:(SP),X0
        tst.w   X0
        bge     dab_done
        move.w  Y0,A
        neg     A
        move.w  A1,Y0
dab_done:
        suba    #2,SP
        rts

; frac16 mc_dabeps_asm(frac16 *d1, frac16 p, frac16 m)
; Frame: X:(SP) p, (SP-1) a, (SP-2) d1, (SP-3) q. mc_sqrt_asm and
; mc_div_asm leave R2 alone.
mc_dabeps_asm:
        lsra    R2
        adda    #4,SP
        move.w  Y0,X:(SP)               ; p
        move.w  Y0,B
        abs     B
        move.w  B,X0                    ; a, saturated
        move.w  X0,X:(SP-1)
        clr     A
        move.w  #$4000,A1
        asl     A                       ; 32768 << 16
        sub     Y1,A
        move.w  A1,Y0                   ; d1 = 32768 - m
        mpy     Y0,Y0,A                 ; 2 d1^2
        move.w  X0,B
        add     B,A                     ; + 65536 a
        clr     B
        move.w  #$4000,B1
        asl     B                       ; 2^31
        cmp     B,A
        ble     eps_d1
        move.w  X0,A
        sub     A,B                     ; (32768 - a) 65536
        tfr     B,A
        jsr     mc_sqrt_asm             ; d1 = sqrt(1 - a)
eps_d1:
        move.w  Y0,X:(R2)
        move.w  Y0,X:(SP-2)
        clr     A
        move.w  #$4000,A1
        asl     A
        sub     Y0,A
        move.w  A1,X0                   ; q = 32768 - d1
        move.w  X0,X:(SP-3)
        mpy     Y0,X0,A                 ; A1 = e
        move.w  A1,X0
        move.w  X0,A
        asl     A                       ; 2 e << 16
        move.w  X:(SP-1),B              ; a << 16
        cmp     A,B
        blt     eps_light
        mpy     Y0,Y0,B                 ; 2 d1^2
        clr     A
        move.w  #$4000,A1
        asl     A                       ; 2^31
        sub     B,A
        move.w  X:(SP-1),B
        sub     B,A                     ; - 65536 a
        move.l  #2147483647,B
        cmp     B,A
        tgt     B,A
        jsr     mc_sqrt_asm             ; s
        clr     A
        move.w  #$4000,A1
        asl     A
        move.w  X:(SP-2),B              ; d1
        add     B,A
        move.w  Y0,B
        sub     B,A
        asr     A                       ; (32768 + d1 - s) / 2
        move.w  A1,Y0
        bra     eps_sign
eps_light:
        add     B,A                     ; (a + 2 e) << 16
        asr     A
        asr     A
        move.w  A1,Y0                   ; floor((a + 2 e) / 4)
        move.w  X:(SP-3),Y1             ; q
        jsr     mc_div_asm
eps_sign:
        move.w  X:(SP),X0
        tst.w   X0
        bge     eps_done
        move.w  Y0,A
        neg     A
        move.w  A1,Y0
eps_done:
        suba    #4,SP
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
        jsr     mc_sqrt_asm             ; Y0 = r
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
        jmp     mc_atan2_asm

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

; void mc_droop_asm(mc_droop_t *d, frac16 p, frac16 q)
; Word offsets: 0 pf, 2 qf, 4 f0, 5 v0, 6 kp, 7 kq, 8 sh, 9 f, 10 v.
; droop_one: R2 = d (words), R0 = d + axis (words), R3 = &pf or &qf, input
; in Y0.
mc_droop_asm:
        lsra    R2
        tfra    R2,R0
        tfra    R2,R3
        jsr     droop_one
        move.w  Y1,Y0
        adda    #1,R2,R0
        adda    #2,R2,R3
        jsr     droop_one
        rts

droop_one:
        move.l  X:(R3),A                ; acc
        move.w  Y0,B                    ; x << 16
        sub     A,B
        move.w  X:(R2+8),X0             ; sh
        tst.w   X0
        beq     droop_add
droop_shift:
        asr     B
        dec.w   X0
        bne     droop_shift
droop_add:
        add     B,A
        move.l  A10,X:(R3)
        move.w  A1,Y0                   ; filtered value, upper word
        move.w  X:(R0+4),A              ; f0 / v0
        move.w  X:(R0+6),X0             ; kp / kq
        mac     -Y0,X0,A
        move.w  A,X:(R0+9)              ; f / v, saturated
        rts

; void mc_cur3sh_asm(const mc_3ph_t *meas, const mc_3ph_t *duty, mc_3ph_t *out)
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

; frac16 mc_npbal_asm(const mc_npbal_t *c, mc_3ph_t *d, const mc_3ph_t *i, frac16 dv)
; c in R2, d in R3, i in A (to R1), dv in Y0. B = s 2^16; A = v0 2^16,
; then X0 = max(d), Y0 = min(d) for the limits.
mc_npbal_asm:
        lsra    R2
        lsra    R3
        move.l  A10,R1
        lsra    R1
        clr     B
        move.w  X:(R1),A                ; ia
        move.w  X:(R3),X0
        tst.w   X0
        bge     npb_a
        neg     A
npb_a:
        add     A,B
        move.w  X:(R1+1),A
        move.w  X:(R3+1),X0
        tst.w   X0
        bge     npb_b
        neg     A
npb_b:
        add     A,B
        move.w  X:(R1+2),A
        move.w  X:(R3+2),X0
        tst.w   X0
        bge     npb_c
        neg     A
npb_c:
        add     A,B                     ; s
        move.w  X:(R2+2),A              ; smin
        cmp     A,B
        bgt     npb_pos
        neg     A
        cmp     A,B
        blt     npb_neg
        clr     A
        bra     npb_lim
npb_neg:
        bsr     npb_p
        neg     A
        bra     npb_lim
npb_pos:
        bsr     npb_p
npb_lim:
        move.w  X:(R3),X0               ; max
        move.w  X0,Y0                   ; min
        move.w  X:(R3+1),Y1
        cmp.w   X0,Y1
        ble     npb_m1
        move.w  Y1,X0
npb_m1:
        cmp.w   Y0,Y1
        bge     npb_m2
        move.w  Y1,Y0
npb_m2:
        move.w  X:(R3+2),Y1
        cmp.w   X0,Y1
        ble     npb_m3
        move.w  Y1,X0
npb_m3:
        cmp.w   Y0,Y1
        bge     npb_m4
        move.w  Y1,Y0
npb_m4:
        move.w  X:(R2+3),B              ; dmax
        sub     X0,B
        cmp     B,A
        tgt     B,A
        move.w  X:(R2+3),B
        neg     B
        sub     Y0,B
        cmp     B,A
        tlt     B,A
        move.w  A1,Y1                   ; v0
        move.w  X:(R3),X0
        add     Y1,X0
        move.w  X0,X:(R3)
        move.w  X:(R3+1),X0
        add     Y1,X0
        move.w  X0,X:(R3+1)
        move.w  X:(R3+2),X0
        add     Y1,X0
        move.w  X0,X:(R3+2)
        move.w  Y1,Y0
        rts
npb_p:
        move.w  X:(R2),X0               ; kp
        mpy     X0,Y0,A                 ; 2 kp dv
        move.w  X:(R2+1),X0             ; sh
        rep     X0
        asl     A
        move.w  A,Y1                    ; p, saturated
        move.w  Y1,A
        move.w  #-32767,B
        cmp     B,A
        tlt     B,A
        rts

; frac16 mc_vienna_asm(const mc_3ph_t *v, const mc_3ph_t *i, frac16 v0, mc_3ph_t *d)
mc_vienna_asm:
        lsra    R2
        lsra    R3
        move.l  A10,R1
        lsra    R1
        move.w  X:(R2),A                ; max
        tfr     A,B                     ; min
        move.w  X:(R2+1),X0
        cmp     X0,A
        bge     vn_mx1
        move.w  X0,A
vn_mx1:
        cmp     X0,B
        ble     vn_mn1
        move.w  X0,B
vn_mn1:
        move.w  X:(R2+2),X0
        cmp     X0,A
        bge     vn_mx2
        move.w  X0,A
vn_mx2:
        cmp     X0,B
        ble     vn_mn2
        move.w  X0,B
vn_mn2:
        add     B,A
        asr     A
        move.w  #0,A0                   ; floor((max + min) / 2)
        move.w  Y0,B
        sub     A,B
        move.w  B,Y0                    ; vz, saturated
        move.w  X:(R2+0),A
        add     Y0,A
        move.w  A,X0                    ; u, saturated
        move.w  X0,B
        abs     B
        move.w  #32767,A
        sub     B,A
        clr     B
        cmp     B,A
        tlt     B,A                     ; 32767 - |u|, >= 0
        move.w  X:(R3+0),Y1           ; i
        eor.w   Y1,X0                   ; sign bit set: u, i disagree
        move.w  #32767,B
        tst.w   X0
        tlt     B,A
        move.w  A1,X:(R1+0)
        move.w  X:(R2+1),A
        add     Y0,A
        move.w  A,X0                    ; u, saturated
        move.w  X0,B
        abs     B
        move.w  #32767,A
        sub     B,A
        clr     B
        cmp     B,A
        tlt     B,A                     ; 32767 - |u|, >= 0
        move.w  X:(R3+1),Y1           ; i
        eor.w   Y1,X0                   ; sign bit set: u, i disagree
        move.w  #32767,B
        tst.w   X0
        tlt     B,A
        move.w  A1,X:(R1+1)
        move.w  X:(R2+2),A
        add     Y0,A
        move.w  A,X0                    ; u, saturated
        move.w  X0,B
        abs     B
        move.w  #32767,A
        sub     B,A
        clr     B
        cmp     B,A
        tlt     B,A                     ; 32767 - |u|, >= 0
        move.w  X:(R3+2),Y1           ; i
        eor.w   Y1,X0                   ; sign bit set: u, i disagree
        move.w  #32767,B
        tst.w   X0
        tlt     B,A
        move.w  A1,X:(R1+2)
        move.w  X:(R1),X0
        move.w  X:(R3),Y1
        mpy     X0,Y1,A
        move.w  X:(R1+1),X0
        move.w  X:(R3+1),Y1
        mac     X0,Y1,A
        move.w  X:(R1+2),X0
        move.w  X:(R3+2),Y1
        mac     X0,Y1,A
        move.w  A,Y0                    ; inp, saturated
        rts

; int16_t mc_minpulse_asm(mc_minp_t *m, mc_3ph_t *duty)
; m in R2, duty in R3. mp_one: X0 = dmin, Y1 = h, R2 + 1 -> e[k],
; R3 -> duty[k]; R1 counts the changed phases. x = duty + e can pass
; 32767, so it is compared in the accumulator.
mc_minpulse_asm:
        lsra    R2
        lsra    R3
        move.w  X:(R2),X0               ; dmin
        move.w  X0,A
        asr     A
        move.w  A1,Y1                   ; h
        move.w  #0,R1
        bsr     mp_one
        adda    #1,R2
        adda    #1,R3
        bsr     mp_one
        adda    #1,R2
        adda    #1,R3
        bsr     mp_one
        move.w  R1,Y0
        rts
mp_one:
        move.w  X:(R3),A                ; duty
        move.w  X:(R2+1),B              ; e
        add     B,A                     ; x, up to 17 bits
        move.w  Y1,B
        cmp     B,A
        bge     mp_mid
        clr     B                       ; out = 0
        bra     mp_out
mp_mid:
        move.w  X0,B                    ; out = dmin
        cmp     B,A
        blt     mp_out
        move.w  #32767,B
        sub     Y1,B
        cmp     B,A
        ble     mp_low
        move.w  #32767,B                ; out = 32767
        bra     mp_out
mp_low:
        move.w  #32767,B
        sub     X0,B
        cmp     B,A
        bgt     mp_out                  ; out = 32767 - dmin
        tfr     A,B                     ; out = x
mp_out:
        move.w  B1,X:(R3)
        sub     B,A                     ; e = x - out
        move.w  A1,X:(R2+1)
        tst     A
        beq     mp_ret
        adda    #1,R1
mp_ret:
        rts

; void mc_deadtime_asm(const mc_dtc_t *c, const mc_3ph_t *i, mc_3ph_t *duty)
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

; frac16 mc_cccv_asm(mc_cccv_t *c, frac16 ev, frac16 ei)
; Word offsets: 0 piv, 8 pii (integ at 6 and 14). R4 keeps c (bytes); ei
; and uv in the frame at X:(SP-2), X:(SP-3).
mc_cccv_asm:
        adda    #4,SP
        move.l  R4,X:(SP)
        move.w  Y1,X:(SP-2)             ; ei
        tfra    R2,R4
        jsr     mc_pi_asm               ; uv
        move.w  Y0,X:(SP-3)
        move.w  X:(SP-2),Y0
        adda    #16,R4,R2               ; &c->pii, bytes
        jsr     mc_pi_asm               ; ui in Y0
        tfra    R4,R0
        lsra    R0
        move.w  X:(SP-3),A              ; uv
        move.w  Y0,B                    ; ui
        cmp     B,A
        blt     cv_v
        move.l  B10,X:(R0+6)            ; piv.integ = ui << 16
        bra     cv_done
cv_v:
        move.l  A10,X:(R0+14)           ; pii.integ = uv << 16
        move.w  A1,Y0
cv_done:
        move.l  X:(SP),R4
        suba    #4,SP
        rts

; frac16 mc_lut1d_asm(const frac16 *tab, frac16 x, int16_t n)
; tab in R2, x in Y0, n in Y1. (t1 - t0) f is computed as
; (t1 - t0) fs + (t1 - t0) 2^15 with fs = f - 2^15 signed.
mc_lut1d_asm:
        move.w  #16,A
        sub     Y1,A                    ; 16 - n
        bfchg   #$8000,Y0               ; u = x + 1, unsigned
        move.w  Y0,B
        lsrr.w  A,B                     ; i
        tst.w   Y1
        bne     lut_i
        clr     B                       ; n = 0: i = 0 (a shift by 16 isn't)
lut_i:
        asll.w  Y1,Y0                   ; f
        lsra    R2
        move.w  B1,A0
        clr.w   A1
        move.l  A10,R1
        adda    R1,R2                   ; &t[i], words
        move.w  X:(R2),Y1               ; t0
        move.w  X:(R2+1),X0             ; t1
        bfchg   #$8000,Y0               ; fs
        mpy     X0,Y0,A                 ; 2 t1 fs
        mac     -Y1,Y0,A                ; - 2 t0 fs
        move.w  X0,B
        add     B,A                     ; + t1 2^16
        move.w  Y1,B
        sub     B,A                     ; - t0 2^16: A = 2 (t1 - t0) f
        asr     A
        add     B,A                     ; + t0 << 16
        move.w  A1,Y0
        rts

; frac16 mc_lut2d_asm(const mc_lut2d_t *l, frac16 x, frac16 y)
; mc_lut2d_t, word offsets: 0 tab (long, byte address), 2 nx, 3 ny.
; Scratch: X:(SP) fy (signed), X:(SP-1) iy w, then r0.
mc_lut2d_asm:
        lsra    R2
        adda    #4,SP
        move.w  X:(R2+3),X0             ; ny
        bfchg   #$8000,Y1               ; uy
        move.w  #16,A
        sub     X0,A                    ; 16 - ny
        move.w  Y1,B
        lsrr.w  A,B                     ; iy
        tst.w   X0
        bne     l2_y
        clr     B                       ; ny = 0: iy = 0
l2_y:   asll.w  X0,Y1                   ; fy
        bfchg   #$8000,Y1
        move.w  Y1,X:(SP)
        move.w  X:(R2+2),X0             ; nx
        move.w  B1,Y1
        asll.w  X0,Y1                   ; iy 2^nx
        add     Y1,B                    ; iy w
        move.w  B1,X:(SP-1)
        bfchg   #$8000,Y0               ; ux
        move.w  #16,A
        sub     X0,A
        move.w  Y0,B
        lsrr.w  A,B                     ; ix
        tst.w   X0
        bne     l2_x
        clr     B
l2_x:   asll.w  X0,Y0                   ; fx
        bfchg   #$8000,Y0               ; signed for the multiplies
        move.w  X:(SP-1),Y1
        add     Y1,B                    ; iy w + ix
        move.w  #1,Y1
        asll.w  X0,Y1                   ; 2^nx
        move.w  B1,X0
        move.l  X:(R2),A
        move.l  A10,R0
        lsra    R0                      ; tab, words
        move.w  Y1,A0
        clr.w   A1
        move.l  A10,R1                  ; 2^nx
        move.w  X0,A0
        clr.w   A1
        move.l  A10,R3
        adda    R3,R0                   ; p
        move.w  X:(R0),Y1
        move.w  X:(R0+1),X0
        mpy     X0,Y0,A                 ; A1 = Y1 + floor((X0 - Y1) f / 2^16),
        mac     -Y1,Y0,A                ; Y0 = f - 2^15 (as in mc_lut1d_asm)
        move.w  X0,B
        add     B,A
        move.w  Y1,B
        sub     B,A
        asr     A
        add     B,A
        move.w  A1,X:(SP-1)             ; r0
        adda    R1,R0                   ; p + w - 1
        move.w  X:(R0+1),Y1
        move.w  X:(R0+2),X0
        mpy     X0,Y0,A                 ; the same
        mac     -Y1,Y0,A
        move.w  X0,B
        add     B,A
        move.w  Y1,B
        sub     B,A
        asr     A
        add     B,A
        move.w  A1,X0
        move.w  X:(SP-1),Y1
        move.w  X:(SP),Y0
        mpy     X0,Y0,A                 ; the same
        mac     -Y1,Y0,A
        move.w  X0,B
        add     B,A
        move.w  Y1,B
        sub     B,A
        asr     A
        add     B,A
        move.w  A1,Y0
        suba    #4,SP
        rts

; frac16 mc_integ_asm(mc_integ_t *g, frac16 x)
; Word offsets: 0 acc, 2 x1, 3 k.
mc_integ_asm:
        lsra    R2
        move.w  X:(R2+3),X0             ; k
        mpy     X0,Y0,B                 ; 2 k x
        move.w  X:(R2+2),Y1             ; x1
        mac     X0,Y1,B                 ; + 2 k x1
        asr     B                       ; k x + k x1, exact
        move.w  Y0,X:(R2+2)             ; x1 = x
        move.l  X:(R2),A
        add     B,A
        move.l  A10,X:(R2)              ; wraps
        move.w  A1,Y0
        rts

; void mc_goertzel_asm(mc_goertzel_t *g, frac16 x)
; mc_goertzel_t, word offsets: 0 s1, 2 s2, 4 c, 6 sn (longs), 8 sh.
mc_goertzel_asm:
        lsra    R2
        move.w  Y0,X0                   ; x (MPY64 writes Y)
        move.l  X:(R2),A                ; s1
        move.l  X:(R2+4),B              ; c
        mpy64   A,B,A                   ; m(s1) = (c s1) >> 31
        asl     A
        move.l  X:(R2+2),B
        sub     B,A                     ; 2 m(s1) - s2
        move.w  X0,B
        move.w  X:(R2+8),Y1
        asrr.l  Y1,B                    ; x 2^16 >> sh
        add     B,A
        sat     A,A
        move.l  X:(R2),B
        move.l  B10,X:(R2+2)            ; s2 = s1
        move.l  A10,X:(R2)              ; s1 = s0
        rts

; void mc_goertzel_get_asm(const mc_goertzel_t *g, mc_2ph_t *out)
mc_goertzel_get_asm:
        lsra    R2
        lsra    R3
        move.l  X:(R2+2),A              ; s2
        move.l  X:(R2+4),B              ; c
        mpy64   A,B,B                   ; m(s2)
        move.l  X:(R2),A
        sub     B,A
        move.w  A,X:(R3)                ; re, saturating
        move.l  X:(R2+2),A
        move.l  X:(R2+6),B              ; sn
        mpy64   A,B,B
        move.w  B1,X:(R3+1)             ; im
        rts

; frac16 mc_pr_asm(mc_pr_t *p, frac16 e)
; Word offsets: 0 v1 (long), 2 v2 (long), 4 kp, 5 krt, 6 wt, 7 lim.
; m(x) = floor(wt x / 2^15) = 2 wt xh + floor(2 wt xl / 2^16): MPYSU with
; the low word unsigned, shifted down, then MAC with the high word.
mc_pr_asm:
        lsra    R2
        move.w  X:(R2+6),X0             ; wt
        move.w  X:(R2+2),Y1             ; v2 low
        mpysu   X0,Y1,A
        asr16   A,A
        move.w  X:(R2+3),Y1             ; v2 high
        mac     X0,Y1,A                 ; m(v2)
        move.w  X:(R2+5),Y1             ; krt
        mpy     Y1,Y0,B                 ; 2 krt e
        sub     A,B
        move.l  X:(R2),A
        add     A,B                     ; v1 + 2 krt e - m(v2)
        move.w  X:(R2+7),A              ; L
        cmp     A,B
        tgt     A,B
        neg     A
        cmp     A,B
        tlt     A,B
        move.l  B10,X:(R2)              ; v1
        move.w  B0,Y1
        mpysu   X0,Y1,A
        asr16   A,A
        move.w  B1,Y1
        mac     X0,Y1,A                 ; m(v1)
        move.l  X:(R2+2),B
        add     A,B
        move.w  X:(R2+7),A
        cmp     A,B
        tgt     A,B
        neg     A
        cmp     A,B
        tlt     A,B
        move.l  B10,X:(R2+2)            ; v2
        move.w  X:(R2+4),Y1             ; kp
        mpy     Y1,Y0,A                 ; 2 kp e
        move.l  X:(R2),B
        add     B,A
        move.w  X:(R2+7),B
        cmp     B,A
        tgt     B,A
        neg     B
        cmp     B,A
        tlt     B,A
        move.w  A1,Y0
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

; void mc_1sh_pwm_asm(const mc_3ph_t *duty, frac16 tmin, frac16 toff,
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

; void mc_1sh_cur_asm(const mc_1sh_t *o, frac16 s1, frac16 s2, mc_3ph_t *i)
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

; frac16 mc_div_asm(frac16 x, frac16 y)
; |x| 2^15 / |y| with the DIV recipe of ripple_one (|x| < |y| < 2^15,
; |y| >= 2); X0 bit 0 = sign of the result.
mc_div_asm:
        tst.w   Y0
        beq     div_ret                 ; 0 / y = 0
        clr.w   X0
        move.w  Y0,B
        tst     B
        bge     div_xpos
        neg     B                       ; |x| << 16
        bfchg   #1,X0
div_xpos:
        move.w  Y1,A
        tst     A
        bge     div_ypos
        neg     A                       ; |y| << 16
        bfchg   #1,X0
div_ypos:
        cmp     A,B
        bge     div_sat                 ; |x| >= |y| (also y = 0)
        cmp.w   #-32768,Y1
        beq     div_m                   ; y = -1: q = |x|
        move.w  A1,Y1                   ; |y|
        asr     B                       ; |x| << 15
        sxt.l   B,B
        asl     B
        bfclr   #1,SR
        rep     #16
        div     Y1,B
        move.w  B0,B                    ; q < 2^15
        bra     div_sign
div_m:
        move.w  B1,B
        bra     div_sign
div_sat:
        clr     B
        move.w  #$8000,B1               ; +32768
div_sign:
        tst.w   X0
        beq     div_store
        neg     B
div_store:
        move.w  B,Y0                    ; saturating: +32768 -> 32767
div_ret:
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

; frac16 mc_speedpr_asm(mc_speedpr_t *s, uint16_t cap, int16_t edge)
; mc_speedpr_t, word offsets: 0 k (long), 2 prev, 3 stall, 4 w.
mc_speedpr_asm:
        lsra    R2
        move.w  X:(R2+2),X0             ; prev
        tst.w   Y1
        beq     sp_noedge
        move.w  Y0,X:(R2+2)             ; prev = cap
        sub     X0,Y0                   ; el
        move.w  X:(R2+3),X0
        tst.w   X0
        bne     sp_unstall
        tst.w   Y0
        bge     sp_e1
        move.w  #32767,Y0               ; el > 32767
sp_e1:  bsr     sp_q
        move.w  Y0,X:(R2+4)
        rts
sp_unstall:
        move.w  #0,X:(R2+3)
        bra     sp_zero
sp_noedge:
        sub     X0,Y0                   ; el
        move.w  X:(R2+3),X0
        tst.w   X0
        bne     sp_ret                  ; stalled
        tst.w   Y0
        bge     sp_n1
        move.w  #1,X:(R2+3)             ; el > 32767: stall
sp_zero:
        move.w  #0,X:(R2+4)
        move.w  #0,Y0
        rts
sp_n1:  bsr     sp_q
        move.w  X:(R2+4),X0
        cmp.w   X0,Y0
        bge     sp_ret
        move.w  Y0,X:(R2+4)             ; w = min(w, q(el))
sp_ret: move.w  X:(R2+4),Y0
        rts
; Y0 = q(Y0) (0 .. 32767) for k at X:(R2); uses A, B, Y1
sp_q:   cmp.w   #2,Y0
        blt     sq_sat
        move.l  X:(R2),A                ; k
        move.w  Y0,B
        asr     B                       ; p << 15
        cmp     B,A
        bge     sq_sat
        tfr     A,B
        asl     B
        bfclr   #1,SR
        move.w  Y0,Y1
        rep     #16
        div     Y1,B
        move.w  B0,Y0
        rts
sq_sat: move.w  #32767,Y0
        rts

; int16_t mc_zcd_asm(mc_zcd_t *z, frac16 x)
; x in Y0, the previous sample in Y1; q(period) by mc_speedpr_asm's sp_q.
mc_zcd_asm:
        lsra    R2
        move.w  X:(R2+5),A
        move.w  #16,B
        add     B,A
        move.w  A,X:(R2+5)              ; c + 16, saturated
        move.w  X:(R2+4),Y1             ; xp
        move.w  Y0,X:(R2+4)
        move.w  X:(R2+3),X0             ; armed
        tst.w   X0
        bne     zc_armed
        move.w  X:(R2+2),A              ; hyst
        neg     A
        move.w  Y0,B
        cmp     A,B
        bge     zc_none
        move.w  #1,X:(R2+3)
        bra     zc_none
zc_armed:
        tst.w   Y0
        blt     zc_none
        move.w  Y1,A
        neg     A                       ; num
        move.w  Y0,B
        sub     Y1,B                    ; den
        move.w  #32767,X0
        cmp     X0,B
        ble     zc_div
        asr     A
        clr.w   A0                      ; num >> 1
        asr     B                       ; den >> 1
zc_div:
        move.w  B1,Y1
        move.w  #16,Y0                  ; den = 1: fr = 16
        cmp.w   #2,Y1
        blt     zc_fr
        asrr.l  #12,A                   ; 16 num
        tfr     A,B
        asl     B
        bfclr   #1,SR
        rep     #16
        div     Y1,B
        move.w  B0,Y0                   ; fr
zc_fr:
        move.w  X:(R2+5),X0             ; c
        move.w  #0,X:(R2+3)             ; disarm
        move.w  #16,A
        sub     Y0,A
        move.w  A1,X:(R2+5)             ; c = 16 - fr
        cmp.w   #32767,X0
        beq     zc_fire
        move.w  X0,A
        add     Y0,A
        move.w  #16,B
        sub     B,A
        move.w  A1,Y0
        move.w  Y0,X:(R2+8)             ; period = c - 16 + fr
        bsr     sp_q
        move.w  Y0,A
        move.w  X:(R2+6),B
        sub     B,A
        move.w  A,X:(R2+7)              ; rocof, saturated
        move.w  Y0,X:(R2+6)             ; f
zc_fire:
        move.w  #1,Y0
        rts
zc_none:
        move.w  X:(R2+5),X0
        cmp.w   #32767,X0
        bne     zc_ret
        move.w  #0,X:(R2+6)
        move.w  #0,X:(R2+7)
zc_ret:
        move.w  #0,Y0
        rts

; int16_t mc_bldc_asm(mc_bldc_t *b, const mc_3ph_t *v, frac16 vn)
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

; int16_t mc_dither_asm(mc_dither_t *d, frac16 duty)
; duty kept in R3. A collects pnom 2^16 + 2^15 + 2 tri tspan + 2 lfsr rspan.
mc_dither_asm:
        lsra    R2
        move.w  Y0,R3                   ; duty
        move.w  X:(R2+4),A              ; tri
        move.w  X:(R2+3),B              ; step
        add     B,A                     ; t, 36 bits
        move.w  #32767,X0
        cmp     X0,A
        ble     di_lo
        neg     A
        add     X0,A
        add     X0,A                    ; 65534 - t
        bra     di_flip
di_lo:
        move.w  #-32767,X0
        cmp     X0,A
        bge     di_tri
        neg     A
        add     X0,A
        add     X0,A                    ; -65534 - t
di_flip:
        neg     B
        move.w  B,X:(R2+3)              ; step = -step
di_tri:
        move.w  A1,Y1
        move.w  Y1,X:(R2+4)             ; tri
        move.w  X:(R2+5),X0             ; lfsr
        move.w  X0,Y0
        lsr.w   X0
        brclr   #1,Y0,di_lf
        bfchg   #$B400,X0               ; ^= polynomial
di_lf:
        move.w  X0,X:(R2+5)
        move.w  X:(R2),A                ; pnom
        move.w  #$8000,A0               ; rounding
        move.w  X:(R2+1),Y0             ; tspan
        mac     Y0,Y1,A
        move.w  X:(R2+2),Y0             ; rspan
        mac     X0,Y0,A
        move.w  A,Y1                    ; period, saturated
        move.w  Y1,X:(R2+6)
        move.w  R3,Y0
        mpy     Y0,Y1,A
        move.w  A1,X:(R2+7)             ; cmp
        move.w  Y1,Y0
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

; void mc_dsogi_asm(mc_dsogi_t *d, frac16 alpha, frac16 beta)
; alpha in Y0, beta in Y1 (kept in R3). dsg_one: one SOGI step on the
; states at word address R0 (al, be), v in Y0, k in Y1, wt in X0; returns
; f in Y0, q in Y1; uses A, B.
mc_dsogi_asm:
        lsra    R2
        move.w  Y1,R3                   ; beta
        move.w  X:(R2+1),X0             ; w
        move.w  #25736,Y1               ; pi / 4
        mpy     X0,Y1,A
        asl     A
        asl     A
        move.w  A,X0                    ; wt, saturated
        move.w  X:(R2),Y1               ; k
        adda    #2,R2,R0
        bsr     dsg_one
        move.w  Y0,X:(R2+10)            ; f.alpha
        move.w  Y1,X:(R2+12)            ; q.alpha
        move.w  R3,Y0
        move.w  X:(R2),Y1
        adda    #6,R2,R0
        bsr     dsg_one
        move.w  Y0,X:(R2+11)            ; f.beta
        move.w  Y1,X:(R2+13)            ; q.beta
        move.w  X:(R2+10),A
        sub     Y1,A
        asr     A
        move.w  A1,X:(R2+14)            ; pos.alpha
        move.w  X:(R2+10),A
        add     Y1,A
        asr     A
        move.w  A1,X:(R2+16)            ; neg.alpha
        move.w  X:(R2+12),X0            ; q.alpha
        move.w  Y0,A
        add     X0,A
        asr     A
        move.w  A1,X:(R2+15)            ; pos.beta
        move.w  Y0,A
        sub     X0,A
        asr     A
        move.w  A1,X:(R2+17)            ; neg.beta
        rts
dsg_one:
        move.w  Y0,A
        move.w  X:(R0+1),B              ; ah
        sub     B,A
        move.w  A,Y0                    ; d, saturated
        mpy     Y1,Y0,A
        asl     A                       ; 4 k d
        move.w  X:(R0+3),B              ; bh
        sub     B,A
        move.w  A,Y0                    ; err, saturated
        mpy     X0,Y0,A
        move.l  X:(R0),B
        add     A,B
        sat     B,B
        move.l  B10,X:(R0)              ; al
        move.w  B1,Y0                   ; f = ah
        mpy     X0,Y0,A
        move.l  X:(R0+2),B
        add     B,A
        sat     A,A
        move.l  A10,X:(R0+2)            ; be'
        add     A,B
        asr     B
        move.w  B1,Y1                   ; q = (be + be') >> 17
        rts

; frac16 mc_fll_asm(mc_fll_t *s, frac16 v)
; Word offsets: 0 k, 1 g, 2 amin, 3 wmin, 4 wmax, 5 wff, 6 w, 7 f, 8 q,
; 9 sh, 10 al, 12 be, 14 wi (longs). The SOGI step is dsg_one
; (mc_dsogi); d and then e wait in R1.
mc_fll_asm:
        lsra    R2
        move.w  Y0,A                    ; v
        move.w  X:(R2+11),B             ; ah
        sub     B,A
        move.w  A,X0                    ; d, saturated
        move.w  X0,R1
        move.w  X:(R2+6),X0             ; w
        move.w  #25736,Y1
        mpy     X0,Y1,A
        asl     A
        asl     A
        move.w  A,X0                    ; wt, saturated
        move.w  X:(R2),Y1               ; k
        adda    #10,R2,R0
        bsr     dsg_one
        move.w  Y0,X:(R2+7)             ; f
        move.w  Y1,X:(R2+8)             ; q
        move.w  R1,X0
        mpy     X0,Y1,A
        move.w  A,X0                    ; e, saturated
        move.w  X0,R1
        mpy     Y0,Y0,A
        mac     Y1,Y1,A
        move.w  A,Y1                    ; a2, saturated
        move.w  X:(R2+2),X0             ; amin
        cmp.w   X0,Y1
        bge     fl_div
        move.w  X0,Y1
fl_div: move.w  R1,Y0
        jsr     mc_div_asm              ; keeps R2
        move.w  X:(R2+1),X0             ; g
        mpy     X0,Y0,B
        move.w  X:(R2+9),X0             ; sh
        rep     X0
        asr     B                       ; all 36 bits
        move.l  X:(R2+14),A             ; wi
        sub     B,A
        sat     A,A
        move.l  A10,X:(R2+14)
        move.w  A1,Y0
        move.w  X:(R2+5),A              ; wff
        add     Y0,A
        move.w  X:(R2+4),B              ; wmax
        cmp     B,A
        ble     fl_lo
        tfr     B,A
fl_lo:  move.w  X:(R2+3),B              ; wmin
        cmp     B,A
        bge     fl_out
        tfr     B,A
fl_out: move.w  A1,Y0
        move.w  Y0,X:(R2+6)
        rts

; int16_t mc_gprot_asm(mc_gprot_t *p, frac16 v, frac16 f)
; f kept in R3; trip collects in Y0. gp_over / gp_under: one limit at R0
; (word address) for x in X0, bit in Y1; use A, B.
mc_gprot_asm:
        lsra    R2
        move.w  Y1,R3                   ; f
        move.w  Y0,X0                   ; v
        move.w  X:(R2+24),Y0            ; trip
        tfra    R2,R0
        move.w  #1,Y1
        bsr     gp_over
        adda    #3,R2,R0
        move.w  #2,Y1
        bsr     gp_over
        adda    #6,R2,R0
        move.w  #4,Y1
        bsr     gp_under
        adda    #9,R2,R0
        move.w  #8,Y1
        bsr     gp_under
        move.w  R3,X0                   ; f
        adda    #12,R2,R0
        move.w  #16,Y1
        bsr     gp_over
        adda    #15,R2,R0
        move.w  #32,Y1
        bsr     gp_over
        adda    #18,R2,R0
        move.w  #64,Y1
        bsr     gp_under
        adda    #21,R2,R0
        move.w  #128,Y1
        bsr     gp_under
        move.w  Y0,X:(R2+24)
        rts
gp_over:
        move.w  X:(R0),B                ; thr
        move.w  X0,A
        cmp     B,A
        bgt     gp_out
        bra     gp_in
gp_under:
        move.w  X:(R0),B
        move.w  X0,A
        cmp     B,A
        blt     gp_out
gp_in:
        move.w  #0,B
        move.w  B1,X:(R0+2)             ; cnt = 0
        rts
gp_out:
        move.w  X:(R0+2),A
        move.w  #1,B
        add     B,A
        move.w  A,B                     ; saturated: stays at 32767
        move.w  B1,X:(R0+2)
        move.w  X:(R0+1),A              ; time
        cmp     A,B
        blt     gp_ret
        or.w    Y1,Y0
gp_ret:
        rts

; frac16 mc_gcurve_asm(mc_gcurve_t *g, frac16 x)
; mc_gcurve_t, word offsets: 0 x0 .. 3 x3, 4 y0 .. 7 y3, 8 sh, 10 acc
; (long). R0 points at breakpoint k (mc_div_asm leaves R0 alone).
mc_gcurve_asm:
        lsra    R2
        tfra    R2,R0
        move.w  X:(R2),X0
        cmp.w   X0,Y0
        bgt     gc_above
        move.w  X:(R2+4),Y0             ; y0
        bra     gc_filt
gc_above:
        move.w  X:(R2+3),X0
        cmp.w   X0,Y0
        blt     gc_in
        move.w  X:(R2+7),Y0             ; y3
        bra     gc_filt
gc_in:
        move.w  X:(R2+1),X0
        cmp.w   X0,Y0
        blt     gc_seg
        adda    #1,R0
        move.w  X:(R2+2),X0
        cmp.w   X0,Y0
        blt     gc_seg
        adda    #1,R0
gc_seg:
        move.w  Y0,A
        move.w  X:(R0),X0               ; xk
        sub     X0,A
        move.w  A,Y0                    ; x - xk, saturated
        move.w  X:(R0+1),A
        sub     X0,A
        move.w  A,Y1                    ; xk+1 - xk, saturated
        jsr     mc_div_asm              ; f
        move.w  X:(R0+4),X0             ; yk
        move.w  X:(R0+5),A
        sub     X0,A
        move.w  A,Y1                    ; dy, saturated
        mpy     Y0,Y1,A                 ; A1 = floor(dy f / 2^15)
        add     X0,A
        move.w  A,Y0                    ; q, saturated
gc_filt:
        move.w  Y0,B
        move.l  X:(R2+10),A             ; acc
        sub     A,B
        move.w  X:(R2+8),Y1             ; sh
        rep     Y1
        asr     B
        add     B,A
        move.l  A10,X:(R2+10)
        move.w  A1,Y0
        rts

; frac16 mc_pcmc_asm(mc_pcmc_t *c, frac16 iref, frac16 i0)
; mc_pcmc_t, word offsets: 0 m1, 1 m2, 2 ka, 3 dmin, 4 dmax, 5 d, 6 ipk,
; 7 inext (holds i0 across the division).
mc_pcmc_asm:
        lsra    R2
        move.w  Y1,X:(R2+7)             ; i0
        move.w  Y0,A
        sub     Y1,A
        sat     A,A                     ; iref - i0
        move.w  X:(R2+2),X0             ; ka
        move.w  X:(R2+1),Y1             ; m2
        mpy     X0,Y1,B
        move.w  B1,B                    ; ma
        move.w  X:(R2),X0               ; m1
        add     X0,B
        sat     B,B                     ; m1 + ma
        move.w  A1,Y0
        move.w  B1,Y1
        jsr     mc_div_asm
        move.w  X:(R2+3),X0             ; dmin
        cmp.w   X0,Y0
        bge     pc_lo
        move.w  X0,Y0
pc_lo:
        move.w  X:(R2+4),X0             ; dmax
        cmp.w   X0,Y0
        ble     pc_hi
        move.w  X0,Y0
pc_hi:
        move.w  Y0,X:(R2+5)             ; d
        move.w  X:(R2+7),A              ; i0 2^16
        move.w  X:(R2),X0
        mac     X0,Y0,A                 ; + 2 m1 d
        move.w  A,X:(R2+6)              ; ipk, saturating
        move.w  X:(R2+1),X0
        mac     X0,Y0,A                 ; + 2 m2 d
        sub     X0,A                    ; - m2 2^16
        move.w  A,X:(R2+7)              ; inext, saturating
        rts

; frac16 mc_sms_asm(mc_sms_t *s, frac16 theta, frac16 f)
; mc_sms_t, word offsets: 0 fg, 1 kf, 2 sh, 3 thm, 4 x, 5 dth (holds theta
; across sin_poly).
mc_sms_asm:
        lsra    R2
        move.w  Y0,X:(R2+5)             ; theta
        move.w  Y1,A
        move.w  X:(R2),X0               ; fg
        sub     X0,A
        sat     A,A                     ; e
        move.w  A1,Y0
        move.w  X:(R2+1),X0             ; kf
        mpy     X0,Y0,A                 ; 2 kf e
        move.w  X:(R2+2),Y1             ; sh
        tst.w   Y1
        beq     sm_out
sm_shift:
        asl     A
        sat     A,A
        dec.w   Y1
        bne     sm_shift
sm_out:
        move.w  A1,Y0                   ; v >> 16
        cmp.w   #16384,Y0
        ble     sm_hi
        move.w  #16384,Y0
sm_hi:
        cmp.w   #-16384,Y0
        bge     sm_lo
        move.w  #-16384,Y0
sm_lo:
        move.w  Y0,X:(R2+4)             ; x
        jsr     sin_poly
        sat     A,A
        move.w  A1,Y0                   ; sin(pi x)
        move.w  X:(R2+3),X0             ; thm
        mpy     X0,Y0,A
        move.w  A1,Y1                   ; dth
        move.w  X:(R2+5),Y0             ; theta
        move.w  Y1,X:(R2+5)
        add     Y1,Y0                   ; wraps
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
; 7 id (holds iq across the division). mc_div_asm and mc_sqrt_asm leave R2
; alone.
mc_fwff_asm:
        lsra    R2
        move.w  Y1,X:(R2+7)             ; iq
        move.w  Y0,Y1                   ; w
        move.w  X:(R2),Y0               ; vmax
        jsr     mc_div_asm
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
        jsr     mc_sqrt_asm             ; Y0 = sq (0 for A <= 0)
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

; frac16 mc_vsg_asm(mc_vsg_t *g, frac16 p, frac16 q)
; mc_vsg_t, word offsets: 0 pref, 1 qref, 2 kj, 3 kd, 4 kq, 5 e0, 6 wg,
; 7 sh, 8 e, 10 dw32 (long), 12 th32 (long).
mc_vsg_asm:
        lsra    R2
        move.w  X:(R2+1),A              ; qref
        sub     Y1,A
        sat     A,A
        move.w  A1,Y1                   ; qref - q
        move.w  X:(R2+4),X0             ; kq
        move.w  X:(R2+5),B              ; e0 2^16
        mac     X0,Y1,B
        move.w  B,X:(R2+8)              ; e, saturating
        move.w  X:(R2),A                ; pref
        sub     Y0,A
        sat     A,A
        move.w  A1,X0
        move.w  X0,A                    ; a 2^16 (low word 0 after a saturation)
        move.l  X:(R2+10),B             ; dw32
        move.w  B1,Y0                   ; dwh
        move.w  X:(R2+3),X0             ; kd
        mac     -X0,Y0,A
        sat     A,A
        move.w  A1,Y0                   ; t
        move.w  X:(R2+2),X0             ; kj
        mac     X0,Y0,B
        sat     B,B
        move.l  B10,X:(R2+10)           ; dw32
        move.w  X:(R2+7),Y0             ; sh
        rep     Y0
        asr     B                       ; dw32 >> sh
        move.l  X:(R2+12),A             ; th32
        add     B,A
        move.w  X:(R2+6),X0             ; wg
        add     X0,A
        move.l  A10,X:(R2+12)           ; wraps
        move.w  A1,Y0                   ; theta
        rts

; frac16 mc_rc_asm(mc_rc_t *r, frac16 *buf, frac16 e)
; mc_rc_t, word offsets: 0 len, 1 m, 2 qg, 3 kr, 4 k, 5 u (holds e first).
; Indexes in Y0, stepped by rc_inc (X0 = len).
mc_rc_asm:
        lsra    R2
        lsra    R3
        move.w  Y0,X:(R2+5)             ; e
        move.w  X:(R2),X0               ; len
        move.w  X:(R2+4),Y0             ; k
        move.w  Y0,N
        move.w  X:(R3+N),A              ; b0
        bsr     rc_inc
        move.w  Y0,N
        move.w  X:(R3+N),B              ; b1
        add     B,A
        add     B,A
        bsr     rc_inc
        move.w  Y0,N
        move.w  X:(R3+N),B              ; b2
        add     B,A
        asr     A
        asr     A
        move.w  A1,Y1                   ; f
        move.w  X:(R2+2),X0             ; qg
        mpy     X0,Y1,A
        move.w  X:(R2+3),X0             ; kr
        move.w  X:(R2+5),Y1             ; e
        mac     X0,Y1,A                 ; w in A
        move.w  X:(R2),X0               ; len
        move.w  X:(R2+4),Y0             ; k
        move.w  X:(R2+1),Y1             ; m
        add     Y1,Y0
        cmp.w   X0,Y0
        blt     rc_m
        sub     X0,Y0
rc_m:
        bsr     rc_inc
        move.w  Y0,N
        move.w  X:(R3+N),Y1             ; u
        move.w  Y1,X:(R2+5)
        move.w  X:(R2+4),Y0             ; k
        move.w  Y0,N
        move.w  A,X:(R3+N)              ; buf[k] = w, saturating
        bsr     rc_inc
        move.w  Y0,X:(R2+4)
        move.w  Y1,Y0
        rts
rc_inc:
        add.w   #1,Y0
        cmp.w   X0,Y0
        blt     rc_ok
        sub     X0,Y0
rc_ok:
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

; frac16 mc_burst_asm(mc_burst_t *b, frac16 u)
; mc_burst_t, word offsets: 0 uoff, 1 uon, 2 umin, 3 minon, 4 minoff, 5 en,
; 6 cnt, 7 nb, 8 d.
mc_burst_asm:
        lsra    R2
        move.w  X:(R2+6),Y1             ; cnt
        cmp.w   #32767,Y1
        bge     bu_sat
        add.w   #1,Y1
bu_sat:
        move.w  X:(R2+5),X0             ; en
        tst.w   X0
        beq     bu_off
        move.w  X:(R2),X0               ; uoff
        cmp.w   X0,Y0
        bge     bu_keep
        move.w  X:(R2+3),X0             ; minon
        cmp.w   X0,Y1
        blt     bu_keep
        move.w  #0,X:(R2+5)
        clr.w   Y1
        bra     bu_keep
bu_off:
        move.w  X:(R2+1),X0             ; uon
        cmp.w   X0,Y0
        ble     bu_keep
        move.w  X:(R2+4),X0             ; minoff
        cmp.w   X0,Y1
        blt     bu_keep
        move.w  #1,X:(R2+5)
        clr.w   Y1
        move.w  X:(R2+7),X0
        add.w   #1,X0                   ; nb, wraps
        move.w  X0,X:(R2+7)
bu_keep:
        move.w  Y1,X:(R2+6)
        move.w  X:(R2+5),X0
        tst.w   X0
        beq     bu_zero
        move.w  X:(R2+2),X0             ; umin
        cmp.w   X0,Y0
        bgt     bu_out
        move.w  X0,Y0
        bra     bu_out
bu_zero:
        clr.w   Y0
bu_out:
        move.w  Y0,X:(R2+8)
        rts

; int16_t mc_prechg_asm(mc_prechg_t *p, frac16 vdc)
; mc_prechg_t, word offsets: 0 vok, 1 dvmin, 2 vmin, 3 tmax, 4 tset, 5 st,
; 6 cnt, 7 vlast. Y0 vdc, Y1 dv, X0 cnt.
mc_prechg_asm:
        lsra    R2
        move.w  Y0,A
        move.w  X:(R2+7),B              ; vlast
        sub     B,A
        move.w  A,Y1                    ; dv, saturated
        move.w  Y0,X:(R2+7)
        move.w  X:(R2+6),X0             ; cnt
        cmp.w   #32767,X0
        bge     pc_sat
        add.w   #1,X0
pc_sat:
        move.w  X:(R2+5),A              ; st
        tst     A
        bne     pc_n0
        move.w  Y0,A
        move.w  X:(R2),B                ; vok
        cmp     B,A
        blt     pc_t0
        move.w  Y1,A
        move.w  X:(R2+1),B              ; dvmin
        cmp     B,A
        bge     pc_t0
        move.w  #1,X:(R2+5)
        clr.w   X0
        bra     pc_out
pc_t0:
        move.w  X0,A
        move.w  X:(R2+3),B              ; tmax
        cmp     B,A
        blt     pc_out
        move.w  #3,X:(R2+5)
        bra     pc_out
pc_n0:
        move.w  #1,B
        cmp     B,A
        bne     pc_n1
        move.w  X0,A
        move.w  X:(R2+4),B              ; tset
        cmp     B,A
        blt     pc_out
        move.w  #2,X:(R2+5)
        bra     pc_out
pc_n1:
        move.w  #2,B
        cmp     B,A
        bne     pc_out
        move.w  Y0,A
        move.w  X:(R2+2),B              ; vmin
        cmp     B,A
        bge     pc_out
        move.w  #0,X:(R2+5)
        clr.w   X0
pc_out:
        move.w  X0,X:(R2+6)
        clr.w   Y0
        move.w  X:(R2+5),A
        move.w  #1,B
        cmp     B,A
        blt     pc_ret
        move.w  #2,B
        cmp     B,A
        bgt     pc_ret
        move.w  #1,Y0
pc_ret:
        rts

; int16_t mc_qrv_asm(mc_qrv_t *q, int16_t treq, int16_t tdem, int16_t tring)
; mc_qrv_t, word offsets: 0 nmax, 1 h, 2 n, 3 toff (holds treq until the
; end). Valley times stay in the accumulators with half a tick in the low
; word when tring is odd, which leaves every comparison with an integer
; unchanged.
mc_qrv_asm:
        lsra    R2
        move.w  A1,X0                   ; tring
        move.w  Y0,X:(R2+3)             ; treq
        move.w  X0,B
        asr     B
        move.w  Y1,A
        add     A,B                     ; tv(1)
        move.w  Y0,A                    ; treq
        move.w  X:(R2),Y0               ; nmax
        move.w  #1,Y1                   ; k
qv_find:
        cmp.w   Y0,Y1
        bge     qv_found
        cmp     B,A
        ble     qv_found                ; tv(k) >= treq
        add     X0,B
        add.w   #1,Y1
        bra     qv_find
qv_found:
        move.w  X:(R2+2),A              ; n
        cmp     Y0,A
        ble     qv_nhi
        move.w  Y0,A
qv_nhi:
        tst     A
        bgt     qv_nlo
        move.w  #1,A
qv_nlo:
        move.w  A1,Y0                   ; n, clamped
        cmp.w   Y0,Y1
        bge     qv_store                ; k >= n: n = k
        move.w  Y0,X:(R2+2)
        tfr     B,A
        sub     Y1,Y0
        dec.w   Y0                      ; n - 1 - k
qv_up:
        tst.w   Y0
        beq     qv_cmp
        add     X0,A
        dec.w   Y0
        bra     qv_up
qv_cmp:
        move.w  X:(R2+3),Y0             ; treq
        sub     Y0,A
        move.w  X:(R2+1),Y0             ; h
        sub     Y0,A
        tst     A
        bge     qv_store                ; treq + h <= tv(n - 1): n = k
        add     Y0,A
        move.w  X:(R2+3),Y0
        add     Y0,A
        add     X0,A
        tfr     A,B                     ; tv(n)
        move.w  X:(R2+2),Y1             ; n
qv_store:
        move.w  Y1,X:(R2+2)
        move.w  B,Y0                    ; saturates at 32767
        move.w  Y0,X:(R2+3)
        rts

; int16_t mc_catch_asm(mc_catch_t *c, frac16 va, frac16 vb)
; mc_catch_t, word offsets: 0 emin, 1 sh, 2 ncnt, 3 st, 4 cnt, 5 th, 6 dth,
; 8 w32 (long). mc_atan2_asm leaves R2 and X0 alone; X0 holds big across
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
        jsr     mc_atan2_asm            ; th in Y0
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
; 7 f, 8 psid, 9 psiq, 10 iqmax, 11 id. mc_div_asm and mc_sqrt_asm leave R2
; alone; psid and psiq hold kf f / 2^16 and kf until they are known.
mc_mtpv_asm:
        lsra    R2
        move.w  Y0,Y1                   ; w
        move.w  X:(R2),Y0               ; vmax
        jsr     mc_div_asm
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
        jsr     mc_sqrt_asm             ; h
        move.w  X:(R2+1),A
        asr     A
        asr     A
        add     Y0,A
        move.w  A1,Y1                   ; (psi >> 2) + h
        move.w  X:(R2+8),Y0
        jsr     mc_div_asm
        move.w  Y0,A
        neg     A
        move.w  A1,Y0                   ; psid
        move.w  Y0,X:(R2+8)
        move.w  X:(R2+7),X0             ; f
        mpy     X0,X0,A
        mac     -Y0,Y0,A
        jsr     mc_sqrt_asm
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

; frac16 mc_framp_asm(mc_framp_t *r, frac16 target)
; mc_framp_t, word offsets: 0 tprev, 1 n, 2 reached, 4 imax, 6 incr,
; 8 state (longs). d / n in two 16-bit stages of restoring division,
; fr_div16, with the remainder in A1 and the quotient in A0.
mc_framp_asm:
        lsra    R2
        move.w  X:(R2),X0               ; tprev
        cmp.w   X0,Y0
        beq     fr_step
        move.w  Y0,X:(R2)
        move.w  Y0,A
        move.l  X:(R2+8),B              ; state
        sub     B,A
        abs     A                       ; d < 2^32
        move.w  A0,Y0                   ; low half
        move.w  A1,X0
        clr     A
        move.w  X0,A0                   ; high half, remainder 0
        move.w  X:(R2+1),X0             ; n
        dec.w   X0
        move.w  X0,B
        move.w  #$FFFF,B0               ; n 2^16 - 1
        bsr     fr_div16
        move.w  A0,Y1                   ; high quotient
        move.w  Y0,A0
        bsr     fr_div16
        move.w  A0,Y0                   ; low quotient
        move.w  A1,X0                   ; remainder
        clr     B
        move.w  Y1,B1
        move.w  Y0,B0
        tst.w   X0
        beq     fr_exact
        clr     A
        move.w  #1,A0
        add     A,B                     ; ceil
fr_exact:
        move.l  X:(R2+4),A              ; imax
        cmp     A,B
        ble     fr_keep
        tfr     A,B
fr_keep:
        move.l  B10,X:(R2+6)            ; incr
fr_step:
        move.w  X:(R2),A                ; target 2^16
        move.l  X:(R2+8),B              ; state
        cmp     A,B
        bge     fr_down
        sub     B,A                     ; target 2^16 - state
        move.l  X:(R2+6),B
        cmp     B,A
        ble     fr_hit
        move.l  X:(R2+8),A
        add     B,A
        bra     fr_store
fr_down:
        sub     A,B
        tfr     B,A                     ; state - target 2^16
        move.l  X:(R2+6),B
        cmp     B,A
        ble     fr_hit
        move.l  X:(R2+8),A
        sub     B,A
        bra     fr_store
fr_hit:
        move.w  X:(R2),A
fr_store:
        move.l  A10,X:(R2+8)
        move.w  #0,X:(R2+2)
        move.w  X:(R2),B
        cmp     A,B
        bne     fr_ret
        move.w  #1,X:(R2+2)
fr_ret:
        move.w  A1,Y0
        rts
fr_div16:
        move.w  #16,X0
fr_dloop:
        asl     A
        cmp     B,A
        ble     fr_dskip
        sub     B,A                     ; - n 2^16 + 1: quotient bit
fr_dskip:
        dec.w   X0
        bne     fr_dloop
        rts

; frac16 mc_scurve_asm(mc_scurve_t *c, frac16 target)
; mc_scurve_t, word offsets: 0 nmax, 1 n, 2 j, 4 a, 6 d, 8 v (longs).
; Works in the frame where e >= 0: A = e, B = a, X0 = n, Y1 = 1 when the
; signs were flipped; C sums the braking tests, D = j, R3 = target.
mc_scurve_asm:
        lsra    R2
        adda    #4,SP
        move.l  C10,X:(SP)
        move.l  D10,X:(SP-2)
        move.w  Y0,R3
        move.w  Y0,A
        move.l  X:(R2+8),B
        sub     B,A                     ; e = target 2^16 - v
        move.w  X:(R2+1),X0             ; n
        move.l  X:(R2+4),B              ; a
        move.l  X:(R2+2),D              ; j
        move.w  #0,Y1
        tst     A
        bge     scv_frame
        neg     A
        neg     B
        move.w  X0,Y0
        move.w  #0,X0
        sub     Y0,X0
        move.w  #1,Y1
scv_frame:
        tst.w   X0
        blt     scv_back
        move.w  X:(R2),Y0               ; nmax
        cmp.w   Y0,X0
        bge     scv_hold
        move.l  X:(R2+6),C
        add     B,C
        add     B,C
        add     D,C                     ; D + 2 a + j
        cmp     C,A
        blt     scv_hold
        move.l  X:(R2+6),C
        add     B,C                     ; D += old a
        move.l  C10,X:(R2+6)
        add     D,B
        add.w   #1,X0
        bra     scv_land
scv_back:
        add     D,B                     ; a += j, n += 1
        add.w   #1,X0
        move.l  X:(R2+6),C
        add     B,C                     ; D -= |new a|
        move.l  C10,X:(R2+6)
        bra     scv_land
scv_hold:
        move.l  X:(R2+6),C
        add     B,C                     ; D + a
        cmp     C,A
        bge     scv_land
        sub     D,B                     ; a -= j, n -= 1
        dec.w   X0
        move.l  X:(R2+6),C
        sub     B,C                     ; D -= new a
        move.l  C10,X:(R2+6)
scv_land:
        tst.w   X0
        blt     scv_move
        move.w  #1,Y0
        cmp.w   Y0,X0
        bgt     scv_move
        sub     B,A                     ; e - a
        cmp     D,A
        blt     scv_hit
scv_move:
        tst.w   Y1
        beq     scv_fwd
        neg     B
        move.w  X0,Y0
        move.w  #0,X0
        sub     Y0,X0
scv_fwd:
        move.w  X0,X:(R2+1)
        move.l  B10,X:(R2+4)
        move.l  X:(R2+8),A
        add     B,A
        sat     A,A
        move.l  A10,X:(R2+8)
        bra     scv_ret
scv_hit:
        move.w  #0,X:(R2+1)
        clr     B
        move.l  B10,X:(R2+4)
        move.l  B10,X:(R2+6)
        move.w  R3,Y0
        move.w  Y0,A
        move.l  A10,X:(R2+8)
scv_ret:
        move.w  A1,Y0
        move.l  X:(SP-2),D
        move.l  X:(SP),C
        suba    #4,SP
        rts

; frac16 mc_cog_asm(const mc_cog_t *c, uint16_t theta, frac16 e)
; mc_cog_t, word offsets: 0 n, 1 g, 2 tab (long, byte address). R0 =
; &tab[i], R1 = &tab[i1]; N keeps e. The interpolation is mc_lut1d's.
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

; frac16 mc_fir_asm(mc_fir_t *f, frac16 x)
; mc_fir_t, word offsets: 0 c (long), 2 buf (long), 4 n, 5 idx. R0 walks
; the delay line and R3 the coefficients (the second parallel read must
; use R3); A starts at half an output LSB, so the high word is rounded.
mc_fir_asm:
        lsra    R2
        move.w  X:(R2+4),Y1             ; n
        move.w  X:(R2+5),X0             ; idx
        tst.w   X0
        bgt     fi_dec
        move.w  Y1,X0
fi_dec:
        dec.w   X0
        move.w  X0,X:(R2+5)
        clr     A
        move.w  X0,A0
        move.l  X:(R2+2),B              ; buf, bytes
        asr     B
        add     A,B
        move.l  B10,R0                  ; &buf[idx], word address
        move.w  Y0,X:(R0)
        move.w  Y1,N
        move.w  Y0,X:(R0+N)
        move.l  X:(R2),R3
        lsra    R3                      ; c
        dec.w   Y1                      ; n - 1
        clr     A
        move.w  #$8000,A0
        move.w  X:(R0)+,Y0 X:(R3)+,X0
        rep     Y1
        mac     Y0,X0,A X:(R0)+,Y0 X:(R3)+,X0
        mac     Y0,X0,A
        move.w  A,Y0                    ; saturating
        rts

; frac16 mc_svm3l_asm(const mc_3ph_t *v, frac16 dnp, mc_3ph_t *u)
; w goes to u first and is read back from there; dnp stays in Y0 until
; the offset is built.
mc_svm3l_asm:
        lsra    R2
        lsra    R3
        move.w  X:(R2),A
        move.w  X:(R2+1),B
        cmp     B,A
        tlt     B,A
        move.w  X:(R2+2),B
        cmp     B,A
        tlt     B,A
        move.w  A1,Y1                   ; max v
        move.w  X:(R2),A
        move.w  X:(R2+1),B
        cmp     B,A
        tgt     B,A
        move.w  X:(R2+2),B
        cmp     B,A
        tgt     B,A                     ; min v
        move.w  Y1,B
        add     B,A
        asr     A
        move.w  #0,A0
        neg     A                       ; c1, up to 32768
        tfr     A,B
        move.w  X:(R2),X0
        add     X0,B
        move.w  B,X0                    ; saturating
        move.w  X0,X:(R3)
        tfr     A,B
        move.w  X:(R2+1),X0
        add     X0,B
        move.w  B,X0
        move.w  X0,X:(R3+1)
        tfr     A,B
        move.w  X:(R2+2),X0
        add     X0,B
        move.w  B,X0
        move.w  X0,X:(R3+2)
        move.w  X:(R3),X0
        bfclr   #$8000,X0
        move.w  X0,A                    ; max x
        move.w  X0,B                    ; min x
        move.w  X:(R3+1),X0
        bsr     s3_mm
        move.w  X:(R3+2),X0
        bsr     s3_mm
        add     B,A
        asr     A
        move.w  A1,X0
        move.w  #16384,A
        sub     X0,A                    ; c2
        add     Y0,A                    ; off = c2 + dnp
        move.w  X:(R3),B
        move.w  X:(R3+1),Y1
        cmp     Y1,B
        bge     s3_m1
        move.w  Y1,B
s3_m1:
        move.w  X:(R3+2),Y1
        cmp     Y1,B
        bge     s3_m2
        move.w  Y1,B
s3_m2:
        move.w  B1,Y1                   ; max w
        move.w  X:(R3),B
        move.w  X:(R3+1),X0
        cmp     X0,B
        ble     s3_n1
        move.w  X0,B
s3_n1:
        move.w  X:(R3+2),X0
        cmp     X0,B
        ble     s3_n2
        move.w  X0,B
s3_n2:
        move.w  B1,X0                   ; min w
        tfr     A,B
        add     Y1,B
        move.w  #32767,Y0
        cmp     Y0,B
        ble     s3_hi
        move.w  Y0,A
        sub     Y1,A                    ; 32767 - max w
s3_hi:
        tfr     A,B
        add     X0,B
        move.w  #-32768,Y0
        cmp     Y0,B
        bge     s3_lo
        move.w  Y0,A
        sub     X0,A                    ; -32768 - min w
s3_lo:
        move.w  X:(R3),B
        add     A,B
        move.w  B1,X0
        move.w  X0,X:(R3)
        move.w  X:(R3+1),B
        add     A,B
        move.w  B1,X0
        move.w  X0,X:(R3+1)
        move.w  X:(R3+2),B
        add     A,B
        move.w  B1,X0
        move.w  X0,X:(R3+2)
        move.w  A,Y0                    ; saturating
        rts
s3_mm:
        bfclr   #$8000,X0
        cmp     X0,A
        bge     s3_mm1
        move.w  X0,A
s3_mm1:
        cmp     X0,B
        ble     s3_mm2
        move.w  X0,B
s3_mm2:
        rts

; frac16 mc_refgen_asm(mc_refgen_t *g)
; mc_refgen_t, word offsets: 0 mode, 1 freq, 2 atgt, 3 arate, 4 offset,
; 5 duty, 6 p, 7 amp, 8 y1, 9 y2, 10 y3. Every waveform ends in rg_w with
; w in X0 (rg_sine for the sines: p in Y0, y in Y0).
mc_refgen_asm:
        lsra    R2
        move.w  X:(R2+7),A              ; amp
        move.w  X:(R2+2),B              ; atgt
        move.w  X:(R2+3),X0             ; arate
        cmp     B,A
        bge     rg_down
        add     X0,A
        cmp     B,A
        tgt     B,A
        bra     rg_amp
rg_down:
        sub     X0,A
        cmp     B,A
        tlt     B,A
rg_amp:
        move.w  A1,X0
        move.w  X0,X:(R2+7)
        move.w  X:(R2+6),Y0             ; p
        move.w  X:(R2),X0               ; mode
        cmp.w   #1,X0
        beq     rg_sin
        cmp.w   #2,X0
        beq     rg_sq
        cmp.w   #3,X0
        beq     rg_saw
        cmp.w   #4,X0
        beq     rg_tri
        cmp.w   #5,X0
        beq     rg_pul
        cmp.w   #6,X0
        beq     rg_3ph
        move.w  X:(R2+4),A              ; static: offset + amp
        move.w  X:(R2+7),X0
        add     X0,A
        move.w  A,Y0                    ; saturating
        bra     rg_out
rg_sin:
        bsr     rg_sine
        bra     rg_out
rg_sq:
        move.w  #32767,X0
        tst.w   Y0
        bge     rg_w
        move.w  #-32767,X0
        bra     rg_w
rg_saw:
        move.w  Y0,X0
        bfchg   #$8000,X0
        bra     rg_w
rg_tri:
        move.w  Y0,X0
        tst.w   X0
        bge     rg_t1
        not.w   X0                      ; 65535 - p
rg_t1:
        move.w  X0,A
        asl     A
        move.w  A1,X0                   ; 2 p mod 2^16
        bfchg   #$8000,X0
        bra     rg_w
rg_pul:
        move.w  X:(R2+5),A
        asl     A                       ; 2 duty
        clr     B
        move.w  Y0,B1                   ; p, unsigned
        clr.w   X0
        cmp     A,B
        bge     rg_w
        move.w  #32767,X0
rg_w:
        move.w  X:(R2+7),Y1             ; amp
        mpy     X0,Y1,A
        move.w  X:(R2+4),B              ; offset
        add     B,A
        move.w  A,Y0                    ; saturating
        bra     rg_out
rg_3ph:
        bsr     rg_sine
        move.w  Y0,X:(R2+8)
        move.w  X:(R2+6),Y0
        move.w  #21845,X0
        sub     X0,Y0
        bsr     rg_sine
        move.w  Y0,X:(R2+9)
        move.w  X:(R2+6),Y0
        move.w  #21845,X0
        add     X0,Y0
        bsr     rg_sine
        move.w  Y0,X:(R2+10)
        move.w  X:(R2+8),Y0
rg_out:
        move.w  Y0,X:(R2+8)
        move.w  X:(R2+6),X0
        move.w  X:(R2+1),Y1
        add     X0,Y1                   ; p + freq, wraps
        move.w  Y1,X:(R2+6)
        rts
rg_sine:
        jsr     sin_poly
        move.w  A,X0                    ; saturating
        move.w  X:(R2+7),Y1
        mpy     X0,Y1,A
        move.w  X:(R2+4),B
        add     B,A
        move.w  A,Y0
        rts

; frac16 mc_ipd_asm(const frac16 *ip)
; The harmonic sums are kept as value x 2^16 in A (cosine) and B (sine):
; at most 2^18 x 2^16, within the 36 bits. The sine sums come from MACs
; with +-28378 (2 k x, doubled by the fractional multiply), then one left
; shift and clearing the low word give floor(k x / 2^14) x 2^16.
; ip_ang leaves X0 alone (as mc_atan2_asm does); X0 holds ta across it.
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
        jsr     mc_atan2_asm
        rts

; int16_t mc_shed_asm(mc_shed_t *s, frac16 i, uint16_t *ph)
; mc_shed_t, word offsets: 0 nmax, 1 ion, 2 hyst, 3 dwell, 4 n, 5 cnt.
; The thresholds are built in A as value x 2^16 (n ion < 2^18, no
; overflow) and compared with i x 2^16 in B.
mc_shed_asm:
        lsra    R2
        lsra    R3
        move.w  X:(R2+4),X0             ; n
        move.w  X:(R2+1),Y1             ; ion
        clr     A
        rep     X0
        add     Y1,A                    ; n ion
        move.w  Y0,B                    ; i
        move.w  X:(R2),Y0               ; nmax
        cmp.w   Y0,X0
        bge     sh_down
        cmp     A,B
        ble     sh_down
        inc.w   X0
        clr.w   Y0
        bra     sh_store
sh_down:
        cmp.w   #1,X0
        ble     sh_rst
        sub     Y1,A
        move.w  X:(R2+2),Y0             ; hyst
        sub     Y0,A
        cmp     A,B
        bge     sh_rst
        move.w  X:(R2+5),Y0             ; cnt
        cmp.w   #32767,Y0
        bge     sh_sat
        inc.w   Y0
sh_sat:
        move.w  X:(R2+3),Y1             ; dwell
        cmp.w   Y1,Y0
        blt     sh_store
        dec.w   X0
sh_rst:
        clr.w   Y0
sh_store:
        move.w  X0,X:(R2+4)
        move.w  Y0,X:(R2+5)
        clr     A
        move.w  X0,A0
        move.l  A10,R1
        move.l  #mc_shed_tab,R0
        adda    R1,R0
        move.w  X:(R0),Y1               ; per
        clr.w   Y0
sh_act:
        move.w  Y0,X:(R3)+
        add     Y1,Y0
        dec.w   X0
        bne     sh_act
        move.w  X:(R2),Y0
        move.w  X:(R2+4),Y1
        sub     Y1,Y0                   ; nmax - n
        tst.w   Y0
        ble     sh_ret
sh_in:
        move.w  X0,X:(R3)+              ; X0 = 0
        dec.w   Y0
        bne     sh_in
sh_ret:
        move.w  X:(R2+4),Y0
        rts

; int16_t mc_srllc_asm(mc_srllc_t *s, uint16_t per, int16_t tbd, frac16 i)
; mc_srllc_t, word offsets: 0 tgt, 1 kup, 2 kdn, 3 tmin, 4 tdead, 5 ion,
; 6 ioff, 7 en, 8 ton. per is unsigned: loaded into B1 after clr B. The
; sums run in A x 2^16 with a zero low word, so the clamps are exact.
mc_srllc_asm:
        lsra    R2
        move.w  A1,X0                   ; i
        move.w  X:(R2+5),A              ; ion
        cmp     X0,A
        blt     sr_on
        move.w  X:(R2+6),A              ; ioff
        cmp     X0,A
        bgt     sr_off
        move.w  X:(R2+7),A
        tst     A
        beq     sr_idle
        bra     sr_run
sr_on:
        move.w  #1,X:(R2+7)
        bra     sr_run
sr_off:
        move.w  #0,X:(R2+7)
sr_idle:
        move.w  X:(R2+3),X0
        move.w  X0,X:(R2+8)
        clr.w   Y0
        rts
sr_run:
        clr     B
        move.w  Y0,B1                   ; per, unsigned
        asr     B
        move.w  #0,B0
        move.w  X:(R2+4),X0             ; tdead
        sub     X0,B                    ; tmax
        move.w  X:(R2+8),A              ; ton
        tst.w   Y1
        bge     sr_np
        move.w  X:(R2+2),X0             ; kdn
        sub     X0,A
        bra     sr_cl
sr_np:
        move.w  X:(R2),X0               ; tgt
        cmp.w   X0,Y1
        ble     sr_cl
        move.w  X:(R2+1),X0             ; kup
        add     X0,A
sr_cl:
        cmp     B,A
        ble     sr_lo
        tfr     B,A
sr_lo:
        move.w  X:(R2+3),B              ; tmin
        cmp     B,A
        bge     sr_st
        tfr     B,A
sr_st:
        move.w  A1,X:(R2+8)
        move.w  A1,Y0
        rts

; frac16 mc_pffd_asm(mc_pffd_t *p, frac16 vac, frac16 vbus, frac16 iref)
; mc_pffd_t, word offsets: 0 kff, 1 kl, 2 dmin, 3 dmax, 4 iprev, 5 dpi.
; The products floored by 2^15 are the fractional products with the low
; word cleared; mc_div_asm leaves R2 alone.
mc_pffd_asm:
        lsra    R2
        move.w  Y1,N                    ; vbus
        move.w  Y0,B
        abs     B                       ; |vac|, 36 bits
        move.w  A1,X0                   ; iref
        move.w  X:(R2+4),Y0             ; iprev
        move.w  X0,X:(R2+4)
        move.w  X0,A
        sub     Y0,A
        move.w  A,X0                    ; di, saturated
        move.w  X:(R2+1),Y0             ; kl
        mpy     X0,Y0,A
        move.w  #0,A0                   ; vL
        sub     A,B
        move.w  B,Y0                    ; sat(|vac| - vL)
        move.w  N,Y1
        jsr     mc_div_asm              ; r
        move.w  #32767,A
        sub     Y0,A
        move.w  A,X0                    ; dff, saturated
        move.w  X:(R2),Y0               ; kff
        mpy     X0,Y0,A
        move.w  #0,A0
        move.w  X:(R2+5),Y0             ; dpi
        add     Y0,A
        move.w  X:(R2+3),B              ; dmax
        cmp     B,A
        ble     pf_lo
        tfr     B,A
pf_lo:
        move.w  X:(R2+2),B              ; dmin
        cmp     B,A
        bge     pf_st
        tfr     B,A
pf_st:
        move.w  A1,Y0
        rts

; frac16 mc_pfccap_asm(mc_pfccap_t *c, frac16 vac, frac16 iref)
; mc_pfccap_t, word offsets: 0 kc, 1 sh, 2 vprev.
mc_pfccap_asm:
        lsra    R2
        move.w  X:(R2+2),X0             ; vprev
        move.w  Y0,X:(R2+2)
        move.w  Y0,A
        sub     X0,A
        move.w  A,X0                    ; d, saturated
        move.w  Y1,B
        asr16   B,B                     ; iref
        move.w  X:(R2),Y1               ; kc
        mpy     X0,Y1,A                 ; 2 kc d
        asr     A                       ; kc d (< 2^31)
        move.w  X:(R2+1),Y1             ; sh
        asrr.l  Y1,A                    ; ic (32 bits, floor)
        tst.w   Y0
        blt     pc_neg
        sub     A,B
        bra     pc_clamp
pc_neg:
        add     A,B
pc_clamp:
        clr     A
        cmp     A,B
        tlt     A,B                     ; >= 0
        move.w  #32767,A0
        cmp     A,B
        tgt     A,B                     ; <= 32767
        move.w  B0,Y0
        rts

; frac16 mc_pfcmcm_asm(const mc_pfcmcm_t *c, frac16 vin, frac16 vo, frac16 i)
; mc_pfcmcm_t, word offsets: 0 k, 1 sh. i arrives in A1. Frame: X:(SP) i,
; (SP-1) vin; dc in N (mc_div_asm and mc_sqrt_asm leave R2 and N alone).
mc_pfcmcm_asm:
        lsra    R2
        adda    #2,SP
        move.w  A1,X:(SP)               ; i
        move.w  Y0,X:(SP-1)             ; vin
        jsr     mc_div_asm              ; vin / vo
        move.w  #32767,A
        sub     Y0,A
        move.w  A1,N                    ; dc
        move.w  X:(SP),Y0               ; i
        move.w  X:(R2),Y1               ; k
        mpy     Y0,Y1,A
        move.w  A1,Y0                   ; g
        move.w  X:(SP-1),Y1             ; vin
        jsr     mc_div_asm              ; u = g / vin
        move.w  N,Y1
        mpy     Y0,Y1,A                 ; 2 u dc
        clr     B
        cmp     B,A
        tlt     B,A                     ; >= 0
        move.w  X:(R2+1),Y1             ; sh
        move.l  #2147483647,B
        rep     Y1
        asr     B                       ; (2^31 - 1) >> sh
        cmp     B,A
        bgt     mcm_sat
        rep     Y1
        asl     A
        bra     mcm_sqrt
mcm_sat:
        move.l  #2147483647,A
mcm_sqrt:
        jsr     mc_sqrt_asm             ; dd
        move.w  N,X0                    ; dc
        cmp.w   X0,Y0
        ble     mcm_done
        move.w  X0,Y0
mcm_done:
        suba    #2,SP
        rts

; int16_t mc_crm_asm(mc_crm_t *c, frac16 vin, frac16 vo)
; mc_crm_t, word offsets: 0 ton, 1 tzvs, 2 tmin, 3 tmax, 4 toff. The
; division is mc_div_asm's: 16 DIV steps on 2 n give floor(n / dv).
mc_crm_asm:
        lsra    R2
        move.w  Y1,A
        sub     Y0,A                    ; (vo - vin) << 16
        move.w  X:(R2),X0               ; ton
        mpy     X0,Y0,B                 ; 2 n
        move.w  #32767,Y0               ; q saturated
        tst     A
        ble     crm_q                   ; vo <= vin
        cmp     A,B
        bge     crm_q                   ; n >= dv 2^15
        move.w  A1,Y1                   ; dv
        sxt.l   B,B
        bfclr   #1,SR
        rep     #16
        div     Y1,B
        move.w  B0,Y0                   ; q
crm_q:
        move.w  Y0,A
        move.w  X:(R2+1),Y1             ; tzvs
        add     Y1,A
        move.w  A,Y0                    ; toff, saturated
        move.w  Y0,X:(R2+4)
        move.w  Y0,A
        add     X0,A                    ; (ton + toff) << 16
        move.w  X:(R2+3),B              ; tmax
        cmp     B,A
        tgt     B,A
        move.w  X:(R2+2),B              ; tmin
        cmp     B,A
        tlt     B,A
        move.w  A1,Y0
        rts

; frac16 mc_fsbb_asm(mc_fsbb_t *c, frac16 vin, frac16 vo)
; mc_fsbb_t, word offsets: 0 dmax, 1 dmin, 2 dboost. a and b are the high
; words of the fractional products (floor of the Q15 products).
mc_fsbb_asm:
        lsra    R2
        move.w  X:(R2+1),X0             ; dmin
        move.w  X0,X:(R2+2)             ; dboost for off / buck
        move.w  #32767,A
        sub     X0,A
        move.w  A1,X0                   ; 32767 - dmin
        mpy     X0,Y1,A                 ; 2 vo (32767 - dmin)
        move.w  X:(R2),X0               ; dmax
        mpy     X0,Y0,B                 ; 2 dmax vin
        tst.w   Y0
        ble     fsbb_off
        move.w  A1,X0                   ; a
        move.w  B1,A                    ; b
        cmp     X0,A
        blt     fsbb_boost
        move.w  Y0,Y1                   ; vin
        move.w  X0,Y0
        jsr     mc_div_asm              ; a / vin
        move.w  Y0,A
        clr     B
        cmp     B,A
        tlt     B,A                     ; >= 0
        move.w  A1,Y0
        rts
fsbb_boost:
        move.w  A1,Y0                   ; b (Y1 still vo)
        jsr     mc_div_asm              ; b / vo
        move.w  #32767,A
        sub     Y0,A
        move.w  A1,X:(R2+2)
        move.w  X:(R2),Y0               ; dmax
        rts
fsbb_off:
        move.w  #0,Y0
        rts

; frac16 mc_fcbal_asm(mc_fcbal_t *c, frac16 d, frac16 vfc, frac16 vo)
; mc_fcbal_t, word offsets: 0 kb, 1 sh, 2 dlim, 3 i, 4 db. vo arrives in
; A1. p is computed as an integer in A0 (2 kb e shifted right 1, then sh
; with ASRR.L on the 32-bit product).
mc_fcbal_asm:
        lsra    R2
        move.w  A1,B
        asr     B
        move.w  B1,B                    ; vo >> 1, low word cleared
        move.w  Y1,A
        sub     B,A
        move.w  A,X0                    ; e, saturated
        move.w  X:(R2),Y1               ; kb
        mpy     X0,Y1,A                 ; 2 kb e
        asr     A
        move.w  X:(R2+1),X0             ; sh
        asrr.l  X0,A
        clr     B
        move.w  X:(R2+2),B0             ; dlim
        cmp     B,A
        tgt     B,A
        neg     B
        cmp     B,A
        tlt     B,A
        move.w  X:(R2+3),X0             ; i
        tst.w   X0
        bge     fcb_pos
        neg     A
fcb_pos:
        move.w  A0,X0                   ; p
        clr     B
        move.w  Y0,A
        add     X0,A
        cmp     B,A
        tlt     B,A
        move.w  #32767,B
        cmp     B,A
        tgt     B,A
        move.w  A1,Y1                   ; da
        clr     B
        move.w  Y0,A
        sub     X0,A
        cmp     B,A
        tlt     B,A
        move.w  #32767,B
        cmp     B,A
        tgt     B,A
        move.w  A1,X:(R2+4)             ; db
        move.w  Y1,Y0
        rts

; int16_t mc_dtcv_asm(mc_dtcv_t *c, const mc_2ph_t *psi, frac16 ef, frac16 et)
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

; int16_t mc_srm_asm(mc_srm_t *c, const mc_3ph_t *i, frac16 theta, frac16 iref)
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
; mc_sincos_asm. The step shift keeps the low 16 bits of A1 (wraps).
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
        jsr     mc_sincos_asm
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

; int16_t mc_clllc_asm(mc_clllc_t *c, frac16 u, frac16 dir)
; mc_clllc_t, word offsets: 0 .. 4 forward (pmin, kf, ups, kps, psmax),
; 5 .. 9 reverse, 10 per, 11 ps, 12 act. R0 points at the set in use.
mc_clllc_asm:
        lsra    R2
        tfra    R2,R0
        clr.w   X0
        tst.w   Y1
        bge     cl_fwd
        adda    #5,R0
        move.w  #1,X0
cl_fwd:
        move.w  X0,X:(R2+12)            ; act
        move.w  Y0,A                    ; u
        move.w  X:(R0+2),B              ; ups
        sub     B,A                     ; e
        blt     cl_ps
        move.w  A,X0                    ; sat16(e)
        move.w  X:(R0+1),Y1             ; kf
        mpy     X0,Y1,B
        move.w  B1,B                    ; floor, low word cleared
        move.w  X:(R0),A                ; pmin
        add     B,A
        move.w  A,Y0                    ; per, saturated
        clr.w   X0                      ; ps
        bra     cl_out
cl_ps:
        neg     A
        move.w  A,X0                    ; sat16(-e)
        move.w  X:(R0+3),Y1             ; kps
        mpy     X0,Y1,B
        move.w  B1,X0
        move.w  X:(R0+4),Y1             ; psmax
        cmp.w   Y1,X0
        ble     cl_p1
        move.w  Y1,X0
cl_p1:
        move.w  X:(R0),Y0               ; per = pmin
cl_out:
        move.w  Y0,X:(R2+10)
        move.w  X0,X:(R2+11)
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

; frac16 mc_rzpwm_asm(mc_rzpwm_t *c, mc_3ph_t *d)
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

; frac16 mc_capmon_asm(mc_capmon_t *c, frac16 v, frac16 ic)
; mc_capmon_t, word offsets: 0 a, 2 b (long), 4 vp, 5 ip, 6 mu, 7 sh.
; Frame: X:(SP) e, (SP-1) d, (SP-2) s2, (SP-3) s1. d is shifted as an
; integer in A (|x| 2^sh < 2^31) and clamped.
mc_capmon_asm:
        lsra    R2
        adda    #4,SP
        move.w  X:(R2+4),X0             ; vp
        move.w  Y0,X:(R2+4)
        move.w  Y0,A
        sub     X0,A
        move.w  A,X0                    ; sat16(v - vp)
        move.w  X0,A
        asr16   A,A                     ; as an integer
        move.w  X:(R2+7),X0             ; sh
        rep     X0
        asl     A
        clr     B
        move.w  #32767,B0
        cmp     B,A
        tgt     B,A
        move.w  #-1,B
        move.w  #$8000,B0
        cmp     B,A
        tlt     B,A
        move.w  A0,X:(SP-1)             ; d
        move.w  X:(R2+5),X0             ; ip
        move.w  Y1,X:(R2+5)
        move.w  Y1,A
        sub     X0,A
        move.w  A,X:(SP-2)              ; s2, saturating
        move.w  Y1,B
        add     X0,B
        asr     B
        move.w  B1,X:(SP-3)             ; s1
        move.l  X:(R2),B                ; a, ah in B1
        move.w  X:(SP-3),Y0             ; s1
        mpy     Y0,B1,A
        move.l  X:(R2+2),B              ; b, bh in B1
        move.w  X:(SP-2),Y1             ; s2
        mac     Y1,B1,A
        move.w  A,X0                    ; p, saturated
        move.w  X:(SP-1),A              ; d
        sub     X0,A
        move.w  A,X0                    ; e, saturated
        move.w  X0,X:(SP)
        clr     A
        move.w  #$8000,A0
        move.w  X:(R2+6),B              ; mu
        mac     X0,B1,A                 ; 2 mu e + 2^15
        move.w  A1,X0                   ; g
        move.l  X:(R2),A
        mac     X0,Y0,A                 ; a + 2 g s1
        sat     A,A
        move.l  A10,X:(R2)
        move.l  X:(R2+2),A
        mac     X0,Y1,A                 ; b + 2 g s2
        sat     A,A
        move.l  A10,X:(R2+2)
        move.w  X:(SP),Y0
        suba    #4,SP
        rts

; int16_t mc_psr_asm(mc_psr_t *c, frac16 v)
; mc_psr_t, word offsets: 0 dth, 1 blank, 2 k, 3 vp, 4 vknee, 5 done.
mc_psr_asm:
        lsra    R2
        move.w  X:(R2+2),X0             ; k
        cmp.w   #32767,X0
        beq     psr_k
        inc.w   X0
psr_k:
        move.w  X0,X:(R2+2)
        move.w  X:(R2+5),Y1             ; done
        tst.w   Y1
        bne     psr_zero
        move.w  X:(R2+1),Y1             ; blank
        cmp.w   Y1,X0
        ble     psr_store
        move.w  X:(R2+3),A              ; vp
        sub     Y0,A                    ; vp - v, 36 bits
        move.w  X:(R2),X0               ; dth
        cmp     X0,A
        ble     psr_store
        move.w  X:(R2+3),X0
        move.w  X0,X:(R2+4)             ; vknee
        move.w  #1,Y0
        move.w  Y0,X:(R2+5)             ; done
        rts
psr_store:
        move.w  Y0,X:(R2+3)             ; vp
psr_zero:
        clr.w   Y0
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

; void mc_qi_ce_asm(mc_qi_t *c, int16_t ce, frac16 ia)
; frac16 mc_qi_asm(mc_qi_t *c, frac16 ia)
; mc_qi_t, word offsets: 0 ip (long), 2 kp, 3 ki, 4 kd, 5 sh, 6 mi,
; 7 mpid, 8 sv, 9 opmin, 10 opmax, 11 id, 12 ep, 13 op. The clamps run on
; the 36-bit accumulator against limit x 2^16, so A1 is the floor of the
; clamped value.
mc_qi_ce_asm:
        lsra    R2
        mpy     Y0,Y1,A                 ; 2 ia ce
        rep     #8
        asl     A                       ; A1 = floor(ia ce / 128)
        move.w  Y1,B
        add     B,A
        move.w  A,X0                    ; id, saturated
        move.w  X0,X:(R2+11)
        move.w  X0,A
        sub     Y1,A
        move.w  A,X0
        move.w  X0,X:(R2+12)            ; ep
        clr     A
        move.l  A10,X:(R2)              ; ip
        rts

mc_qi_asm:
        lsra    R2
        move.w  X:(R2+11),A             ; id
        sub     Y0,A
        move.w  A,Y0                    ; e, saturated
        move.w  Y0,A
        move.w  X:(R2+12),X0            ; ep
        sub     X0,A
        move.w  A,Y1                    ; de, saturated
        move.w  Y0,X:(R2+12)
        move.w  X:(R2+2),X0             ; kp
        mpy     X0,Y0,A
        move.w  X:(R2+4),X0             ; kd
        mac     X0,Y1,A
        sat     A,A
        move.w  X:(R2+5),Y1             ; sh
        tst.w   Y1
        beq     qi_p
qi_shift:
        asl     A
        sat     A,A
        dec.w   Y1
        bne     qi_shift
qi_p:
        move.w  A1,Y1                   ; v >> 16
        move.l  X:(R2),A                ; ip
        move.w  X:(R2+3),X0             ; ki
        mac     X0,Y0,A
        move.w  X:(R2+6),B              ; mi
        cmp     B,A
        tgt     B,A
        neg     B
        cmp     B,A
        tlt     B,A
        move.l  A10,X:(R2)              ; ip
        move.w  Y1,B
        add     B,A
        move.w  X:(R2+7),B              ; mpid
        cmp     B,A
        tgt     B,A
        neg     B
        cmp     B,A
        tlt     B,A
        move.w  A1,Y0                   ; pid
        move.w  X:(R2+13),A             ; op
        move.w  X:(R2+8),X0             ; sv
        mac     -X0,Y0,A
        move.w  X:(R2+10),B             ; opmax
        cmp     B,A
        tgt     B,A
        move.w  X:(R2+9),B              ; opmin
        cmp     B,A
        tlt     B,A
        move.w  A1,Y0
        move.w  Y0,X:(R2+13)            ; op
        rts

; frac16 mc_leddim_asm(const mc_leddim_t *c, frac16 b, frac16 *duty)
; mc_leddim_t, word offsets: 0 bt, 1 kd, 2 sd, 3 dmin, 4 ki, 5 si, 6 g.
mc_leddim_asm:
        lsra    R2
        lsra    R3
        tst.w   Y0
        bge     ld_pos
        clr.w   Y0
ld_pos:
        move.w  X:(R2+6),X0             ; g
        tst.w   X0
        beq     ld_lin
        mpy     Y0,Y0,A
        move.w  A1,Y0                   ; b^2
ld_lin:
        move.w  X:(R2),X0               ; bt
        cmp.w   X0,Y0
        blt     ld_pwm
        move.w  #32767,X0
        move.w  X0,X:(R3)
        rts
ld_pwm:
        move.w  X:(R2+1),X0             ; kd
        mpy     X0,Y0,A
        move.w  X:(R2+2),Y1             ; sd
        tst.w   Y1
        beq     ld_d
ld_sd:
        asl     A
        sat     A,A
        dec.w   Y1
        bne     ld_sd
ld_d:
        move.w  A1,X0                   ; d
        move.w  X:(R2+3),Y1             ; dmin
        cmp.w   Y1,X0
        blt     ld_deep
        move.w  X0,X:(R3)
        move.w  X:(R2),Y0               ; bt
        rts
ld_deep:
        move.w  Y1,X:(R3)
        move.w  X:(R2+4),X0             ; ki
        mpy     X0,Y0,A
        move.w  X:(R2+5),Y1             ; si
        tst.w   Y1
        beq     ld_i
ld_si:
        asl     A
        sat     A,A
        dec.w   Y1
        bne     ld_si
ld_i:
        move.w  A1,Y0
        rts

; int16_t mc_brown_asm(mc_brown_t *c, frac16 v)
; mc_brown_t, word offsets: 0 von, 1 voff, 2 nh, 3 vz, 4 vlow, 5 tdrop,
; 6 tmax, 7 pk, 8 vpk, 9 sgn, 10 cnt, 11 low, 12 hc, 13 ok.
mc_brown_asm:
        lsra    R2
        move.w  Y0,A
        abs     A
        move.w  A,X0                    ; a, saturated
        move.w  X:(R2+10),Y1            ; cnt
        cmp.w   #32767,Y1
        beq     br_cnt
        inc.w   Y1
br_cnt:
        move.w  Y1,X:(R2+10)
        move.w  X:(R2+7),Y1             ; pk
        cmp.w   Y1,X0
        ble     br_pk
        move.w  X0,X:(R2+7)
br_pk:
        move.w  X:(R2+9),B              ; s = sgn
        move.w  X:(R2+3),Y1             ; vz
        cmp.w   Y1,Y0
        ble     br_neg
        move.w  #1,B
        bra     br_s
br_neg:
        move.w  Y0,A
        add     Y1,A                    ; v + vz, 36 bits
        tst     A
        bge     br_s
        clr     B
br_s:
        move.w  X:(R2+9),Y1
        cmp.w   Y1,B
        beq     br_low
        move.w  B1,Y1
        move.w  Y1,X:(R2+9)             ; sgn
        move.w  X:(R2+7),Y1             ; vpk = pk
        move.w  Y1,X:(R2+8)
        clr     A
        move.w  A1,X:(R2+7)             ; pk
        move.w  A1,X:(R2+10)            ; cnt
        move.w  X:(R2+13),A             ; ok
        tst     A
        beq     br_in
        move.w  X:(R2+1),B              ; voff
        cmp.w   Y1,B
        bgt     br_hit                  ; vpk < voff
        bra     br_miss
br_in:
        move.w  X:(R2),B                ; von
        cmp.w   Y1,B
        ble     br_hit                  ; vpk >= von
br_miss:
        clr.w   Y1
        bra     br_hc
br_hit:
        move.w  X:(R2+12),Y1
        inc.w   Y1
        move.w  X:(R2+2),B              ; nh
        cmp.w   Y1,B
        bgt     br_hc
        bfchg   #1,X:(R2+13)            ; ok = !ok
        clr.w   Y1
br_hc:
        move.w  Y1,X:(R2+12)            ; hc
br_low:
        move.w  X:(R2+11),Y1            ; low
        move.w  X:(R2+4),B              ; vlow
        cmp.w   X0,B
        ble     br_lz                   ; a >= vlow
        cmp.w   #32767,Y1
        beq     br_ls
        inc.w   Y1
        bra     br_ls
br_lz:
        clr.w   Y1
br_ls:
        move.w  Y1,X:(R2+11)
        move.w  X:(R2+10),X0            ; cnt
        move.w  X:(R2+6),B              ; tmax
        cmp.w   X0,B
        bgt     br_ret
        clr.w   X0
        move.w  X0,X:(R2+13)            ; ok
        move.w  X0,X:(R2+12)            ; hc
br_ret:
        move.w  X:(R2+13),Y0            ; ok
        move.w  X:(R2+5),B              ; tdrop
        cmp.w   Y1,B
        bgt     br_out
        add.w   #2,Y0
br_out:
        rts

; int16_t mc_sync_asm(mc_sync_t *c, const frac16 *m)
; mc_sync_t, word offsets: 0 dv, 1 df, 2 dth, 3 n, 4 kth, 5 fmax, 6 cnt,
; 7 trim; m: 0 ug, 1 fg, 2 thg, 3 ui, 4 fi, 5 thi. The differences and
; their magnitudes run in 36 bits and saturate once on the move.
mc_sync_asm:
        lsra    R2
        lsra    R3
        move.w  X:(R3+2),Y0             ; thg
        move.w  X:(R3+5),X0             ; thi
        sub     X0,Y0                   ; eth, wraps
        move.w  X:(R2+4),X0             ; kth
        mpy     X0,Y0,A
        move.w  X:(R2+5),B              ; fmax
        cmp     B,A
        tgt     B,A
        neg     B
        cmp     B,A
        tlt     B,A
        move.w  A1,X0
        move.w  X0,X:(R2+7)             ; trim
        clr.w   Y1                      ; in = 0
        move.w  Y0,A
        abs     A
        move.w  A,Y0                    ; |eth|, saturated
        move.w  X:(R2+2),X0             ; dth
        cmp.w   X0,Y0
        bgt     sy_cnt
        move.w  X:(R3),A                ; ug
        move.w  X:(R3+3),X0             ; ui
        sub     X0,A
        abs     A
        move.w  A,Y0
        move.w  X:(R2),X0               ; dv
        cmp.w   X0,Y0
        bgt     sy_cnt
        move.w  X:(R3+1),A              ; fg
        move.w  X:(R3+4),X0             ; fi
        sub     X0,A
        abs     A
        move.w  A,Y0
        move.w  X:(R2+1),X0             ; df
        cmp.w   X0,Y0
        bgt     sy_cnt
        move.w  X:(R2+6),Y1             ; cnt
        cmp.w   #32767,Y1
        beq     sy_cnt
        inc.w   Y1
sy_cnt:
        move.w  Y1,X:(R2+6)             ; cnt
        clr.w   Y0
        move.w  X:(R2+3),X0             ; n
        cmp.w   X0,Y1
        blt     sy_out
        move.w  #1,Y0
sy_out:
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

; int16_t mc_hrduty_asm(mc_hrduty_t *c, frac16 duty)
; mc_hrduty_t, word offsets: 0 per, 1 cmin, 2 cmax, 3 ord, 4 e1, 5 e2.
; The accumulator holds 2 y: the products with X0 = 1 add 2 e1 and
; -2 e2, A1 is n and A0 >> 1 the new fraction.
mc_hrduty_asm:
        lsra    R2
        tst.w   Y0
        bge     hr_pos
        clr.w   Y0
hr_pos:
        move.w  X:(R2),X0               ; per
        mpy     X0,Y0,A                 ; 2 per duty
        move.w  X:(R2+4),Y1             ; e1
        move.w  #1,X0
        mac     X0,Y1,A
        move.w  X:(R2+3),Y0             ; ord
        tst.w   Y0
        beq     hr_q
        mac     X0,Y1,A
        move.w  X:(R2+5),Y0             ; e2
        mac     -X0,Y0,A
hr_q:
        move.w  X:(R2+2),B              ; cmax
        move.w  #$ffff,B0
        cmp     B,A
        bgt     hr_clamp                ; n > cmax
        move.w  X:(R2+1),B              ; cmin
        cmp     B,A
        blt     hr_clamp                ; n < cmin
        move.w  Y1,X:(R2+5)             ; e2 = e1
        move.w  A0,X0
        lsr.w   X0
        move.w  X0,X:(R2+4)             ; e1
        move.w  A1,Y0
        rts
hr_clamp:
        move.w  B1,Y0                   ; cmax or cmin
        clr.w   X0
        move.w  X0,X:(R2+4)
        move.w  X0,X:(R2+5)
        rts

; int16_t mc_rcmu_asm(mc_rcmu_t *c, frac16 i)
; mc_rcmu_t, word offsets: 0 m, 1 idx, 2 trip, 3 thr[4], 7 nt[4],
; 11 cnt[4], 15 ring[16].
mc_rcmu_asm:
        lsra    R2
        adda    #15,R2,R0               ; ring
        move.w  X:(R2),Y1               ; m
        inc.w   Y1
        move.w  #32767,A
rc_min:
        move.w  X:(R0)+,B
        cmp     B,A
        tgt     B,A                     ; ref = min
        dec.w   Y1
        bne     rc_min
        adda    #15,R2,R1
        move.w  X:(R2+1),X0             ; idx
        move.w  X0,N
        move.w  Y0,X:(R1+N)             ; ring[idx] = i
        inc.w   X0
        move.w  X:(R2),Y1
        and.w   Y1,X0
        move.w  X0,X:(R2+1)             ; idx
        move.w  Y0,B
        sub     A,B
        move.w  B,X0                    ; jump, saturated
        move.w  X:(R2+3),B               ; thr[0]
        cmp.w   X0,B
        bge     rc_z0
        move.w  X:(R2+11),Y1             ; cnt[0]
        cmp.w   #32767,Y1
        beq     rc_s0
        inc.w   Y1
        bra     rc_s0
rc_z0:
        clr.w   Y1
rc_s0:
        move.w  Y1,X:(R2+11)
        move.w  X:(R2+7),B               ; nt[0]
        cmp.w   Y1,B
        bgt     rc_n0
        bfset   #1,X:(R2+2)             ; trip
rc_n0:
        move.w  X:(R2+4),B              ; thr[1]
        cmp.w   X0,B
        bge     rc_z1
        move.w  X:(R2+12),Y1             ; cnt[1]
        cmp.w   #32767,Y1
        beq     rc_s1
        inc.w   Y1
        bra     rc_s1
rc_z1:
        clr.w   Y1
rc_s1:
        move.w  Y1,X:(R2+12)
        move.w  X:(R2+8),B              ; nt[1]
        cmp.w   Y1,B
        bgt     rc_n1
        bfset   #2,X:(R2+2)             ; trip
rc_n1:
        move.w  X:(R2+5),B              ; thr[2]
        cmp.w   X0,B
        bge     rc_z2
        move.w  X:(R2+13),Y1             ; cnt[2]
        cmp.w   #32767,Y1
        beq     rc_s2
        inc.w   Y1
        bra     rc_s2
rc_z2:
        clr.w   Y1
rc_s2:
        move.w  Y1,X:(R2+13)
        move.w  X:(R2+9),B              ; nt[2]
        cmp.w   Y1,B
        bgt     rc_n2
        bfset   #4,X:(R2+2)             ; trip
rc_n2:
        move.w  Y0,X0                   ; level 3 on i itself
        move.w  X:(R2+6),B              ; thr[3]
        cmp.w   X0,B
        bge     rc_z3
        move.w  X:(R2+14),Y1             ; cnt[3]
        cmp.w   #32767,Y1
        beq     rc_s3
        inc.w   Y1
        bra     rc_s3
rc_z3:
        clr.w   Y1
rc_s3:
        move.w  Y1,X:(R2+14)
        move.w  X:(R2+10),B              ; nt[3]
        cmp.w   Y1,B
        bgt     rc_n3
        bfset   #8,X:(R2+2)             ; trip
rc_n3:
        move.w  X:(R2+2),Y0             ; trip
        rts

; frac16 mc_riso_asm(const frac16 *v, int16_t rsh, frac16 *r)
; v: 0 V+1, 1 V-1, 2 V+2, 3 V-2. det2 waits on the stack between the two
; divisions; ri_div is a restoring division on the 36-bit accumulators
; (n < d 2^rsh <= 2^34, so 2 n never overflows).
mc_riso_asm:
        lsra    R2
        lsra    R3
        move.w  Y0,X0                   ; rsh
        move.w  X:(R2+1),Y0             ; V-1
        move.w  X:(R2+2),Y1             ; V+2
        mpy     Y0,Y1,A
        move.w  X:(R2),Y0               ; V+1
        move.w  X:(R2+3),Y1             ; V-2
        mac     -Y0,Y1,A                ; det2
        adda    #2,SP
        move.l  A10,X:(SP)
        move.w  X:(R2+1),B
        add     Y0,B
        move.w  B,Y0                    ; u1, saturated
        mpy     Y0,Y1,B                 ; 2 V-2 u1
        jsr     ri_div
        move.w  Y1,X:(R3)               ; Rp / Rs
        move.l  X:(SP),A
        move.w  X:(R2+2),B
        move.w  X:(R2+3),Y0
        add     Y0,B
        move.w  B,Y0                    ; u2, saturated
        move.w  X:(R2),Y1               ; V+1
        mpy     Y0,Y1,B                 ; 2 V+1 u2
        jsr     ri_div
        move.w  Y1,X:(R3+1)             ; Rn / Rs
        suba    #2,SP
        move.w  X:(R3),Y0
        cmp.w   Y1,Y0
        ble     ri_min
        move.w  Y1,Y0
ri_min:
        rts
; Y1 = q(A, B) with the shift in X0; uses Y0.
ri_div:
        clr.w   Y1
        tst     A
        ble     ri_out                  ; n <= 0
        rep     X0
        asl     B                       ; d 2^rsh
        cmp     B,A
        bge     ri_sat
        move.w  #15,Y0
ri_loop:
        asl     A
        lsl.w   Y1
        cmp     B,A
        blt     ri_next
        sub     B,A
        inc.w   Y1
ri_next:
        dec.w   Y0
        bne     ri_loop
ri_out:
        rts
ri_sat:
        move.w  #32767,Y1
        rts

; frac16 mc_hiccup_asm(mc_hiccup_t *c, frac16 i, frac16 vref)
; mc_hiccup_t, word offsets: 0 ilim, 1 nocp, 2 toff, 3 step, 4 nretry,
; 5 tok, 6 st, 7 cnt, 8 oc, 9 ntry, 10 ref.
mc_hiccup_asm:
        lsra    R2
        move.w  X:(R2+6),X0             ; st
        tst.w   X0
        beq     hc_run
        cmp.w   #1,X0
        bne     hc_zero                 ; latched
        move.w  X:(R2+7),X0             ; cnt
        inc.w   X0
        move.w  X:(R2+2),B              ; toff
        cmp.w   X0,B
        bgt     hc_off
        clr.w   X0
        move.w  X0,X:(R2+6)             ; st = 0
        move.w  X0,X:(R2+8)             ; oc
hc_off:
        move.w  X0,X:(R2+7)             ; cnt
        bra     hc_clr
hc_run:
        move.w  X:(R2),X0               ; ilim
        cmp.w   X0,Y0
        ble     hc_ok
        move.w  X:(R2+8),X0             ; oc
        inc.w   X0
        move.w  X0,X:(R2+8)
        move.w  X:(R2+1),B              ; nocp
        cmp.w   X0,B
        bgt     hc_ramp
        move.w  X:(R2+9),X0             ; ntry
        inc.w   X0
        move.w  X0,X:(R2+9)
        move.w  #1,Y0
        move.w  X:(R2+4),B              ; nretry
        cmp.w   X0,B
        bge     hc_st
        move.w  #2,Y0                   ; latch
hc_st:
        move.w  Y0,X:(R2+6)             ; st
        clr.w   X0
        move.w  X0,X:(R2+7)             ; cnt
        move.w  X0,X:(R2+8)             ; oc
hc_clr:
        clr.w   Y0
        move.w  Y0,X:(R2+10)            ; ref
        rts
hc_ok:
        clr.w   X0
        move.w  X0,X:(R2+8)             ; oc
hc_ramp:
        move.w  X:(R2+7),X0             ; cnt
        cmp.w   #32767,X0
        beq     hc_tok
        inc.w   X0
        move.w  X0,X:(R2+7)
hc_tok:
        move.w  X:(R2+5),B              ; tok
        cmp.w   X0,B
        bgt     hc_ref
        clr.w   Y0
        move.w  Y0,X:(R2+9)             ; ntry = 0
hc_ref:
        move.w  X:(R2+10),A             ; ref
        move.w  X:(R2+3),B              ; step
        add     B,A
        move.w  Y1,B                    ; vref
        cmp     B,A
        tgt     B,A
        move.w  A1,Y0
        move.w  Y0,X:(R2+10)
        rts
hc_zero:
        clr.w   Y0
        rts

; frac16 mc_lshare_asm(mc_lshare_t *c, frac16 iown, frac16 ibus)
; mc_lshare_t, word offsets: 0 t (long), 2 ki, 3 db, 4 tmin, 5 tmax,
; 6 ef, 7 nf, 8 cnt, 9 fault. The clamp runs on the 36-bit sum, tmax
; first and then tmin.
mc_lshare_asm:
        lsra    R2
        move.w  Y1,A
        sub     Y0,A
        move.w  A,Y0                    ; e, saturated
        move.w  Y0,A
        abs     A
        move.w  A,X0                    ; |e|, saturated
        move.w  X:(R2+8),Y1             ; cnt
        move.w  X:(R2+6),B              ; ef
        cmp.w   X0,B
        bge     ls_cz
        cmp.w   #32767,Y1
        beq     ls_cs
        inc.w   Y1
        bra     ls_cs
ls_cz:
        clr.w   Y1
ls_cs:
        move.w  Y1,X:(R2+8)
        move.w  X:(R2+7),B              ; nf
        cmp.w   Y1,B
        bgt     ls_db
        move.w  #1,Y1
        move.w  Y1,X:(R2+9)             ; fault
ls_db:
        move.w  X:(R2+3),B              ; db
        cmp.w   X0,B
        blt     ls_int
        clr.w   Y0
ls_int:
        move.l  X:(R2),A                ; t
        move.w  X:(R2+2),X0             ; ki
        mac     X0,Y0,A
        move.w  X:(R2+5),B              ; tmax
        cmp     B,A
        tgt     B,A
        move.w  X:(R2+4),B              ; tmin
        cmp     B,A
        tlt     B,A
        move.l  A10,X:(R2)
        move.w  A1,Y0
        rts

; int16_t mc_lvrt_asm(mc_lvrt_t *c, frac16 u, mc_dq_t *i)
; mc_lvrt_t, word offsets: 0 un, 1 db, 2 k, 3 sh, 4 imax, 5 rr, 6 ilim,
; 7 fault. The circle limit is mc_dqlimit_asm's on two pointers (lv_lim),
; so the fault branch can give q the priority.
mc_lvrt_asm:
        lsra    R2
        lsra    R3
        move.w  Y0,A
        move.w  X:(R2),B                ; un
        sub     B,A
        move.w  A,X0                    ; dv, saturated
        move.w  X0,A
        abs     A
        move.w  A,Y1                    ; |dv|, saturated
        move.w  X:(R2+1),B              ; db
        cmp.w   Y1,B
        bge     lv_ok
        move.w  X0,A
        tst     A
        blt     lv_neg
        sub     B,A                     ; e = dv - db
        bra     lv_e
lv_neg:
        add     B,A                     ; e = dv + db
lv_e:
        move.w  A1,Y0
        move.w  X:(R2+2),Y1             ; k
        mpy     Y0,Y1,A                 ; 2 k e
        move.w  X:(R2+3),Y1             ; sh
        tst.w   Y1
        ble     lv_sh0
lv_shl:
        asl     A
        sat     A,A
        dec.w   Y1
        bne     lv_shl
lv_sh0:
        move.w  X:(R3+1),B              ; q
        sub     A,B
        sat     B,B
        move.w  B1,Y0
        move.w  Y0,X:(R3+1)
        adda    #1,R3,R0                ; q first
        tfra    R3,R1
        move.w  X:(R2+4),Y0             ; imax
        jsr     lv_lim
        move.w  X:(R3),A
        abs     A                       ; |d| <= imax
        move.w  A1,Y0
        move.w  Y0,X:(R2+6)             ; ilim
        move.w  #1,Y0
        move.w  Y0,X:(R2+7)
        rts
lv_ok:
        move.w  X:(R2+6),A              ; ilim
        move.w  X:(R2+5),B              ; rr
        add     B,A
        move.w  X:(R2+4),B              ; imax
        cmp     B,A
        tgt     B,A
        move.w  A1,Y0
        move.w  Y0,X:(R2+6)
        tfr     A,B                     ; ilim
        move.w  X:(R3),A                ; d
        cmp     B,A
        tgt     B,A
        neg     B
        cmp     B,A
        tlt     B,A
        move.w  A1,Y0
        move.w  Y0,X:(R3)
        tfra    R3,R0                   ; d first
        adda    #1,R3,R1
        move.w  X:(R2+4),Y0             ; imax
        jsr     lv_lim
        clr.w   Y0
        move.w  Y0,X:(R2+7)
        rts
; X:(R0) clamped to [-Y0, Y0], then X:(R1) to +/- sqrt(Y0^2 - X:(R0)^2);
; uses A, B, X0, Y0, Y1 (mc_sqrt_asm leaves the R registers alone).
lv_lim:
        move.w  X:(R0),A
        move.w  Y0,B
        cmp     B,A
        tgt     B,A
        neg     B
        cmp     B,A
        tlt     B,A
        move.w  A1,Y1
        move.w  Y1,X:(R0)
        mpy     Y0,Y0,B                 ; 2 max^2
        mac     -Y1,Y1,B                ; 2 (max^2 - p^2), >= 0
        tfr     B,A
        jsr     mc_sqrt_asm             ; Y0 = limit
        move.w  X:(R1),A
        move.w  Y0,B
        cmp     B,A
        tgt     B,A
        neg     B
        cmp     B,A
        tlt     B,A
        move.w  A1,Y0
        move.w  Y0,X:(R1)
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

; void mc_apf_asm(mc_apf_t *c, const frac16 *x, mc_2ph_t *ic)
; mc_apf_t, word offsets: 0 pbar (long), 2 sh, 3 pdc, 4 p, 5 q, 6 d.
; pc and qc wait in ic; the numerators fit 32 bits (|qc| <= 32767), so
; one of them can wait on the stack while apf_dv divides the other.
mc_apf_asm:
        lsra    R2
        lsra    R3
        move.l  A10,R0
        lsra    R0
        move.w  X:(R3),X0               ; va
        move.w  X:(R3+1),Y0             ; vb
        move.w  X:(R3+2),Y1             ; ia
        mpy     X0,Y1,A
        mpy     Y0,Y1,B
        move.w  X:(R3+3),Y1             ; ib
        mac     Y0,Y1,A                 ; 2 (va ia + vb ib)
        mac     -X0,Y1,B                ; 2 (vb ia - va ib)
        move.w  A,Y1
        move.w  Y1,X:(R2+4)             ; p, saturated
        move.w  B,Y1
        move.w  Y1,X:(R2+5)             ; q
        mpy     X0,X0,A
        mac     Y0,Y0,A
        move.w  A,Y1
        move.w  Y1,X:(R2+6)             ; d
        move.w  X:(R2+4),A
        move.l  X:(R2),B                ; pbar
        sub     B,A
        move.w  X:(R2+2),Y1             ; sh
        rep     Y1
        asr     A
        add     B,A
        move.l  A10,X:(R2)
        move.w  A1,Y1
        move.w  Y1,B                    ; (pbar >> 16) 2^16
        move.w  X:(R2+3),A              ; pdc
        add     A,B
        move.w  X:(R2+4),A              ; p
        sub     A,B
        move.w  B,Y1                    ; pc, saturated
        move.w  Y1,X:(R0)
        move.w  X:(R2+5),B
        neg     B
        move.w  B,Y1                    ; qc = sat(-q)
        mpy     Y0,Y1,A                 ; 2 vb qc
        mpy     -X0,Y1,B                ; -2 va qc
        move.w  X:(R0),Y1               ; pc
        mac     X0,Y1,A                 ; 2 na
        mac     Y0,Y1,B                 ; 2 nb
        asr     A
        asr     B
        move.w  X:(R2+6),Y1             ; d
        adda    #2,SP
        move.l  A10,X:(SP)              ; na
        adda    #1,R0,R1
        jsr     apf_dv
        move.l  X:(SP),B
        suba    #2,SP
        tfra    R0,R1
        jsr     apf_dv
        rts
; X:(R1) = B / Y1 as mc_ripple's division (B = n, Q30); uses A, B, X0
apf_dv:
        clr.w   X0                      ; sign flag
        tst     B
        beq     apf_z
        bge     apf_pos
        neg     B                       ; m = |n|
        move.w  #1,X0
apf_pos:
        cmp.w   #2,Y1                   ; d < 2: saturate
        blt     apf_sat
        clr     A
        move.w  Y1,A1
        asr     A                       ; d << 15
        cmp     A,B
        bge     apf_sat
        sxt.l   B,B
        asl     B
        bfclr   #1,SR
        rep     #16
        div     Y1,B
        clr     A
        move.w  B0,A1                   ; q < 2^15
        bra     apf_sg
apf_sat:
        clr     A
        move.w  #$8000,A1               ; +32768
apf_sg:
        tst.w   X0
        beq     apf_st
        neg     A
apf_st:
        move.w  A,X:(R1)                ; saturating: +32768 -> 32767
        rts
apf_z:
        move.w  B,X:(R1)
        rts

; int16_t mc_triac_asm(mc_triac_t *t, frac16 v)
; mc_triac_t, word offsets: 0 vh, 1 tg, 2 step, 3 cref, 4 c, 5 sgn,
; 6 cnt, 7 thalf, 8 tfire, 9 g. The ramp and the gate window compare in
; 36 bits.
mc_triac_asm:
        lsra    R2
        move.w  X:(R2+6),X0             ; cnt
        cmp.w   #32767,X0
        beq     tr_c
        inc.w   X0
tr_c:
        move.w  X:(R2),B                ; vh
        move.w  X:(R2+5),A              ; sgn
        tst     A
        bne     tr_hi
        cmp.w   Y0,B
        bge     tr_gate                 ; v <= vh
        move.w  #1,X:(R2+5)
        bra     tr_zc
tr_hi:
        neg     B                       ; -vh
        cmp.w   Y0,B
        ble     tr_gate                 ; v >= -vh
        move.w  #0,X:(R2+5)
tr_zc:
        move.w  X0,X:(R2+7)             ; thalf = cnt
        move.w  X:(R2+4),Y0             ; c
        move.w  X:(R2+3),B              ; cref
        sub     Y0,B                    ; cref - c
        move.w  X:(R2+2),A              ; step
        cmp     A,B
        tgt     A,B
        neg     A
        cmp     A,B
        tlt     A,B
        add     Y0,B
        move.w  B,Y0                    ; c, saturated
        move.w  Y0,X:(R2+4)
        move.w  X:(R2+7),Y1             ; thalf
        move.w  #32767,X0
        mpy     X0,Y1,A
        mac     -Y0,Y1,A                ; 2 thalf (32767 - c)
        move.w  A,Y1                    ; saturated
        move.w  Y1,X:(R2+8)             ; tfire
        clr.w   X0                      ; cnt = 0
tr_gate:
        move.w  X0,X:(R2+6)
        clr.w   Y0
        move.w  X:(R2+8),A              ; tfire
        move.w  X0,B                    ; cnt
        cmp     A,B
        blt     tr_out
        move.w  X:(R2+1),Y1             ; tg
        add     Y1,A                    ; tfire + tg
        cmp     A,B
        bge     tr_out
        move.w  X:(R2+7),B              ; thalf
        cmp     A,B
        ble     tr_out
        move.w  #1,Y0
tr_out:
        move.w  Y0,X:(R2+9)
        rts

; uint16_t mc_cellbal_asm(mc_cellbal_t *c, const frac16 *v)
; mc_cellbal_t, word offsets: 0 thon, 1 thoff, 2 vlow, 3 n, 4 nmax,
; 5 mask, 6 nsel, 7 vmin. R0 walks the cells up to R1 = v + n, Y0 is the
; cell's bit, Y1 the wanted cells; the search keeps the best difference
; in B and its bit in N.
mc_cellbal_asm:
        lsra    R2
        lsra    R3
        moveu.w X:(R2+3),N              ; n
        tfra    R3,R1
        adda    N,R1                    ; end
        tfra    R3,R0
        move.w  X:(R0)+,A               ; vmin
cb_min:
        cmpa    R0,R1
        beq     cb_m
        move.w  X:(R0)+,B
        cmp     B,A
        tgt     B,A
        bra     cb_min
cb_m:
        move.w  A1,X0
        move.w  X0,X:(R2+7)             ; vmin
        clr.w   Y1                      ; wanted
        move.w  X:(R2+2),B              ; vlow
        cmp     B,A
        blt     cb_pick
        move.w  #1,Y0
        tfra    R3,R0
cb_w:
        move.w  X:(R0)+,A
        sub     X0,A                    ; v[k] - vmin
        move.w  X:(R2+5),B
        and.w   Y0,B                    ; bleeding now?
        beq     cb_on
        move.w  X:(R2+1),B              ; thoff
        bra     cb_t
cb_on:
        move.w  X:(R2),B                ; thon
cb_t:
        cmp     B,A
        ble     cb_wn
        or.w    Y0,Y1
cb_wn:
        lsl.w   Y0
        cmpa    R0,R1
        bne     cb_w
cb_pick:
        move.w  #0,X:(R2+5)
        move.w  #0,X:(R2+6)
cb_sel:
        tst.w   Y1
        beq     cb_done
        move.w  X:(R2+6),A              ; nsel
        move.w  X:(R2+4),B              ; nmax
        cmp     B,A
        bge     cb_done
        move.w  #$8000,B                ; best difference
        move.w  #1,Y0
        tfra    R3,R0
cb_s:
        move.w  Y1,A
        and.w   Y0,A
        beq     cb_sn
        move.w  X:(R0),A
        sub     X0,A
        cmp     B,A
        ble     cb_sn
        tfr     A,B
        moveu.w Y0,N                    ; best bit
cb_sn:
        adda    #1,R0
        lsl.w   Y0
        cmpa    R0,R1
        bne     cb_s
        move.w  N,Y0
        move.w  X:(R2+5),B
        or.w    Y0,B
        move.w  B1,X:(R2+5)             ; mask |= best
        move.w  Y0,A
        lsl.w   Y0
        or.w    Y0,A
        move.w  N,Y0
        lsr.w   Y0
        or.w    Y0,A                    ; best and its neighbours
        move.w  A1,Y0
        not.w   Y0
        and.w   Y0,Y1
        inc.w   X:(R2+6)
        bra     cb_sel
cb_done:
        move.w  X:(R2+5),Y0
        rts

; int16_t mc_hcc_asm(mc_hcc_t *c, frac16 iref, frac16 i)
; mc_hcc_t, word offsets: 0 hb, 1 hmin, 2 hmax, 3 k, 4 nwin, 5 ntgt,
; 6 n, 7 cnt, 8 s. The band update and its clamp run in 36 bits.
mc_hcc_asm:
        lsra    R2
        move.w  Y0,A
        sub     Y1,A
        move.w  A,X0                    ; e, saturated
        move.w  X:(R2),B                ; hb
        move.w  X:(R2+8),A              ; s
        tst     A
        bne     hcc_on
        cmp.w   X0,B
        bge     hcc_n                   ; e <= hb
        move.w  #1,X:(R2+8)
        move.w  X:(R2+7),Y0             ; cnt
        cmp.w   #32767,Y0
        beq     hcc_n
        inc.w   Y0
        move.w  Y0,X:(R2+7)
        bra     hcc_n
hcc_on:
        neg     B                       ; -hb
        cmp.w   X0,B
        ble     hcc_n                   ; e >= -hb
        move.w  #0,X:(R2+8)
hcc_n:
        move.w  X:(R2+6),Y0
        inc.w   Y0                      ; n + 1
        move.w  X:(R2+4),B              ; nwin
        cmp.w   Y0,B
        bgt     hcc_st
        move.w  X:(R2+7),A              ; cnt
        move.w  X:(R2+5),B              ; ntgt
        sub     B,A
        move.w  A,Y0                    ; cnt - ntgt, saturated
        move.w  X:(R2+3),Y1             ; k
        mpy     Y0,Y1,A
        move.w  X:(R2),B
        add     B,A                     ; hb 2^16 + 2 k d
        move.w  X:(R2+2),B              ; hmax
        cmp     B,A
        tgt     B,A
        move.w  X:(R2+1),B              ; hmin
        cmp     B,A
        tlt     B,A
        move.w  A1,Y0
        move.w  Y0,X:(R2)
        clr.w   Y0
        move.w  Y0,X:(R2+7)             ; cnt = 0, n = 0
hcc_st:
        move.w  Y0,X:(R2+6)
        move.w  X:(R2+8),Y0
        rts

; int16_t mc_vshift_asm(mc_vshift_t *c, int16_t p)
; mc_vshift_t, word offsets: 0 pref (long), 2 sh, 3 thr, 4 narm, 5 cnt,
; 6 dth, 7 trip. The shift is apf_dv's division of (p - pr) 2^16 by pr.
mc_vshift_asm:
        lsra    R2
        tst.w   Y0
        ble     vsh_lost
        cmp.w   #32767,Y0
        beq     vsh_lost
        move.w  X:(R2+5),A              ; cnt
        tst     A
        bne     vsh_run
        move.w  Y0,A
        move.l  A10,X:(R2)              ; pref = p 2^16
        move.w  #1,X:(R2+5)
        move.w  #0,X:(R2+6)
        bra     vsh_out
vsh_lost:
        move.w  #0,X:(R2+5)
        move.w  #0,X:(R2+6)
        bra     vsh_out
vsh_run:
        move.l  X:(R2),B
        move.w  B1,Y1                   ; pr
        move.w  Y0,B
        sub     Y1,B                    ; (p - pr) 2^16
        adda    #6,R2,R1
        jsr     apf_dv                  ; dth (keeps Y0, R2)
        move.w  X:(R2+5),A              ; cnt
        move.w  X:(R2+4),B              ; narm
        cmp     B,A
        blt     vsh_inc
        move.w  X:(R2+6),A
        abs     A
        move.w  X:(R2+3),B              ; thr
        cmp     B,A
        ble     vsh_inc
        move.w  #1,X:(R2+7)
vsh_inc:
        move.w  X:(R2+5),X0
        cmp.w   #32767,X0
        beq     vsh_f
        inc.w   X0
        move.w  X0,X:(R2+5)
vsh_f:
        move.w  Y0,A
        move.l  X:(R2),B                ; pref
        sub     B,A
        move.w  X:(R2+2),X0             ; sh
        rep     X0
        asr     A
        add     B,A
        move.l  A10,X:(R2)
vsh_out:
        move.w  X:(R2+7),Y0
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

; frac16 mc_coil_asm(mc_coil_t *c, int16_t cmd, frac16 vsup)
; mc_coil_t, word offsets: 0 vpull, 1 vhold, 2 vdip, 3 tpull, 4 st,
; 5 cnt. The duty is mc_div_asm(v, vsup) (vsup stays in Y1).
mc_coil_asm:
        lsra    R2
        tst.w   Y0
        bne     co_on
        move.w  #0,X:(R2+4)
        move.w  #0,X:(R2+5)
        clr.w   Y0
        rts
co_on:
        move.w  X:(R2+2),B              ; vdip
        cmp.w   Y1,B
        ble     co_ok                   ; vsup >= vdip
        move.w  #1,X:(R2+4)             ; a dip: pull in again
        move.w  #0,X:(R2+5)
        bra     co_p
co_ok:
        move.w  X:(R2+4),X0             ; st
        cmp.w   #2,X0
        beq     co_hold
        move.w  #1,X:(R2+4)
        move.w  X:(R2+5),X0             ; cnt
        cmp.w   #32767,X0
        beq     co_c
        inc.w   X0
        move.w  X0,X:(R2+5)
co_c:
        move.w  X:(R2+3),B              ; tpull
        cmp.w   X0,B
        bgt     co_p
        move.w  #2,X:(R2+4)
co_p:
        move.w  X:(R2),Y0               ; vpull
        jsr     mc_div_asm
        rts
co_hold:
        move.w  X:(R2+1),Y0             ; vhold
        jsr     mc_div_asm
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

; frac16 mc_dcir_asm(mc_dcir_t *c, frac16 v, frac16 i)
; mc_dcir_t, word offsets: 0 r (long), 2 dimin, 3 rmax, 4 sh, 5 vp, 6 ip,
; 7 n. The resistance is mc_div_asm(dv, di).
mc_dcir_asm:
        lsra    R2
        move.w  Y0,A
        move.w  X:(R2+5),B              ; vp
        sub     B,A
        move.w  Y0,X:(R2+5)
        move.w  A,X0                    ; dv, saturated
        move.w  Y1,A
        move.w  X:(R2+6),B              ; ip
        sub     B,A
        move.w  Y1,X:(R2+6)
        move.w  A,Y1                    ; di, saturated
        move.w  Y1,A
        abs     A
        move.w  X:(R2+2),B              ; dimin
        cmp     B,A
        blt     dci_out
        move.w  X0,Y0
        jsr     mc_div_asm              ; r1 (keeps R2)
        tst.w   Y0
        blt     dci_out
        move.w  X:(R2+3),B              ; rmax
        cmp.w   Y0,B
        blt     dci_out
        move.w  Y0,A
        move.l  X:(R2),B                ; r
        sub     B,A
        move.w  X:(R2+4),X0             ; sh
        rep     X0
        asr     A
        add     B,A
        move.l  A10,X:(R2)
        move.w  X:(R2+7),X0             ; n
        cmp.w   #32767,X0
        beq     dci_out
        inc.w   X0
        move.w  X0,X:(R2+7)
dci_out:
        move.l  X:(R2),A
        move.w  A1,Y0                   ; r >> 16
        rts

; frac16 mc_pi2_asm(mc_pi2_t *p, frac16 r, frac16 y)
; mc_pi2_t, word offsets: 0 kp, 1 ki, 2 sh, 3 upper, 4 lower, 5 b,
; 6 integ (long). As mc_pi_asm with ep in X0 and e in Y0; REP shifts the
; whole 36 bits like its loops.
mc_pi2_asm:
        lsra    R2
        move.w  X:(R2+5),X0             ; b
        mpy     Y0,X0,A                 ; 2 b r
        move.w  A,X0                    ; saturated (-1 * -1)
        move.w  X0,A
        sub     Y1,A
        move.w  A,X0                    ; ep, saturated
        move.w  Y0,A
        sub     Y1,A
        move.w  A,Y0                    ; e, saturated
        move.w  X:(R2+1),Y1             ; ki
        mpy     Y0,Y1,A
        move.w  X:(R2+2),Y1             ; sh
        rep     Y1
        asl     A
        move.l  X:(R2+6),B              ; integ
        add     A,B
        move.w  X:(R2+3),A              ; upper
        cmp     A,B
        tgt     A,B
        move.w  X:(R2+4),A              ; lower
        cmp     A,B
        tlt     A,B
        move.l  B10,X:(R2+6)
        move.w  X:(R2),Y1               ; kp
        mpy     X0,Y1,A                 ; 2 kp ep
        move.w  X:(R2+2),Y1
        rep     Y1
        asl     A
        add     B,A
        move.w  X:(R2+3),B
        cmp     B,A
        tgt     B,A
        move.w  X:(R2+4),B
        cmp     B,A
        tlt     B,A
        move.w  A1,Y0
        rts

; int16_t mc_epulse_asm(mc_epulse_t *c, frac16 p)
; mc_epulse_t, word offsets: 0 eq (long), 2 acc (long), 4 pcreep, 5 tw,
; 6 cnt, 7 out. p is added at bit 0 of the long sum.
mc_epulse_asm:
        lsra    R2
        move.w  Y0,A
        abs     A
        move.w  X:(R2+4),B              ; pcreep
        cmp     B,A
        ble     ep_nc                   ; no load
        move.l  X:(R2+2),A
        move.w  Y0,B
        asr16   B,B                     ; p at bit 0
        add     B,A
        move.l  A10,X:(R2+2)
ep_nc:
        move.l  X:(R2+2),A              ; acc
        move.l  X:(R2),B                ; eq
        cmp     B,A
        blt     ep_neg
        sub     B,A
        move.w  #1,Y0                   ; import
        bra     ep_fire
ep_neg:
        neg     B
        cmp     B,A
        bgt     ep_idle
        sub     B,A                     ; acc + eq
        move.w  #-1,Y0                  ; export
ep_fire:
        move.l  A10,X:(R2+2)
        move.w  Y0,X:(R2+7)
        move.w  X:(R2+5),X0
        move.w  X0,X:(R2+6)             ; cnt = tw
        rts
ep_idle:
        move.w  X:(R2+6),X0             ; cnt
        tst.w   X0
        ble     ep_out
        dec.w   X0
        bne     ep_st
        move.w  #0,X:(R2+7)
ep_st:
        move.w  X0,X:(R2+6)
ep_out:
        move.w  X:(R2+7),Y0
        rts

; frac16 mc_gscan_asm(mc_gscan_t *c, frac16 v, frac16 i, frac16 vtrk)
; mc_gscan_t, word offsets: 0 pbest (long), 2 vstart, 3 vstop, 4 vstep,
; 5 tper, 6 tcnt, 7 st, 8 vs, 9 vbest. vtrk arrives in A1.
mc_gscan_asm:
        lsra    R2
        move.w  A1,X0                   ; vtrk
        mpy     Y0,Y1,B                 ; 2 v i
        sat     B,B                     ; -1 * -1
        move.w  X:(R2+7),A              ; st
        tst     A
        bne     gs_scan
        move.w  X:(R2+6),Y0
        inc.w   Y0                      ; tcnt + 1
        move.w  X:(R2+5),A              ; tper
        cmp.w   Y0,A
        ble     gs_start
        move.w  Y0,X:(R2+6)
        move.w  X0,Y0                   ; vtrk
        rts
gs_start:
        move.w  #1,X:(R2+7)
        move.w  #0,X:(R2+6)
        move.l  B10,X:(R2)              ; pbest = p
        move.w  X0,X:(R2+9)             ; vbest = vtrk
        move.w  X:(R2+2),Y0             ; vstart
        move.w  Y0,X:(R2+8)
        rts
gs_scan:
        move.l  X:(R2),A                ; pbest
        cmp     A,B
        ble     gs_step
        move.l  B10,X:(R2)
        move.w  X:(R2+8),Y0
        move.w  Y0,X:(R2+9)             ; vbest = vs
gs_step:
        move.w  X:(R2+8),A
        move.w  X:(R2+4),B              ; vstep
        sub     B,A
        move.w  X:(R2+3),B              ; vstop
        cmp     B,A
        bge     gs_next
        move.w  #0,X:(R2+7)
        move.w  #0,X:(R2+6)
        move.w  X:(R2+9),Y0             ; vbest
        rts
gs_next:
        move.w  A1,Y0
        move.w  Y0,X:(R2+8)
        rts

; frac16 mc_jeita_asm(mc_jeita_t *c, frac16 t)
; mc_jeita_t, word offsets: 0 th[4], 4 h, 5 i[5], 10 v[5], 15 z, 16 vlim.
; z indexes the tables through N; the thresholds +- h compare in 36 bits.
mc_jeita_asm:
        lsra    R2
        move.w  X:(R2+15),X0            ; z
        move.w  X:(R2+4),Y1             ; h
        move.w  Y0,B                    ; t
jt_up:
        cmp.w   #4,X0
        bge     jt_dn
        moveu.w X0,N
        move.w  X:(R2+N),A              ; th[z]
        add     Y1,A
        cmp     A,B
        ble     jt_dn                   ; t <= th[z] + h
        inc.w   X0
        bra     jt_up
jt_dn:
        tst.w   X0
        ble     jt_out
        dec.w   X0
        moveu.w X0,N
        move.w  X:(R2+N),A              ; th[z - 1]
        sub     Y1,A
        cmp     A,B
        blt     jt_dn                   ; t < th[z - 1] - h: down
        inc.w   X0
jt_out:
        move.w  X0,X:(R2+15)
        moveu.w X0,N
        adda    #10,R2,R0
        move.w  X:(R0+N),Y0             ; v[z]
        move.w  Y0,X:(R2+16)
        adda    #5,R2,R0
        move.w  X:(R0+N),Y0             ; i[z]
        rts

; frac16 mc_wind_asm(mc_wind_t *c, frac16 w)
; mc_wind_t, word offsets: 0 wf (long), 2 shf, 3 wcut, 4 kopt, 5 sh,
; 6 wmax, 7 kw, 8 tmax. S and its shift stay within 36 bits for sh <= 2.
mc_wind_asm:
        lsra    R2
        move.w  Y0,A
        move.l  X:(R2),B                ; wf
        sub     B,A
        move.w  X:(R2+2),X0             ; shf
        rep     X0
        asr     A
        add     B,A
        move.l  A10,X:(R2)
        move.w  A1,Y0                   ; w1
        move.w  X:(R2+3),B              ; wcut
        cmp.w   Y0,B
        ble     wd_on
        clr.w   Y0
        rts
wd_on:
        mpy     Y0,Y0,A                 ; 2 w1^2
        move.w  A,X0                    ; w2, saturated
        move.w  X:(R2+4),Y1             ; kopt
        mpy     X0,Y1,A
        move.w  X:(R2+6),B              ; wmax
        cmp.w   Y0,B
        bge     wd_sh                   ; w1 <= wmax
        move.w  Y0,B
        move.w  X:(R2+6),X0
        sub     X0,B
        move.w  B,X0                    ; w1 - wmax, saturated
        move.w  X:(R2+7),Y1             ; kw
        mac     X0,Y1,A
wd_sh:
        move.w  X:(R2+5),X0             ; sh
        rep     X0
        asl     A
        move.w  X:(R2+8),B              ; tmax
        cmp     B,A
        tgt     B,A
        clr     B
        cmp     B,A
        tlt     B,A
        move.w  A1,Y0
        rts

; frac16 mc_chg_asm(mc_chg_t *c, frac16 v, frac16 i)
; mc_chg_t, word offsets: 0 vpre, 1 ipre, 2 ichg, 3 iterm, 4 vrch,
; 5 nterm, 6 tmax, 7 st, 8 cnt, 9 t.
mc_chg_asm:
        lsra    R2
        move.w  X:(R2+7),X0             ; st
        cmp.w   #2,X0
        bne     cg_n2
        move.w  X:(R2+4),B              ; vrch
        cmp.w   Y0,B
        ble     cg_zero                 ; v >= vrch: done
        move.w  #1,X:(R2+7)             ; recharge
        move.w  #0,X:(R2+8)
        move.w  #0,X:(R2+9)
        move.w  #1,X0
cg_n2:
        cmp.w   #3,X0
        beq     cg_zero
        move.w  X:(R2+9),X0             ; t
        cmp.w   #32767,X0
        beq     cg_t
        inc.w   X0
        move.w  X0,X:(R2+9)
cg_t:
        move.w  X:(R2+6),B              ; tmax
        cmp.w   X0,B
        bge     cg_ok
        move.w  #3,X:(R2+7)             ; timer fault
        bra     cg_zero
cg_ok:
        move.w  X:(R2),B                ; vpre
        move.w  X:(R2+7),X0
        tst.w   X0
        bne     cg_fast
        cmp.w   Y0,B
        bgt     cg_pre                  ; v < vpre
        move.w  #1,X:(R2+7)
        move.w  #0,X:(R2+8)
cg_fast:
        cmp.w   Y0,B
        ble     cg_cc                   ; v >= vpre
        move.w  #0,X:(R2+7)
cg_pre:
        move.w  X:(R2+1),Y0             ; ipre
        rts
cg_cc:
        move.w  X:(R2+3),B              ; iterm
        cmp.w   Y1,B
        ble     cg_rst                  ; i >= iterm
        move.w  X:(R2+8),X0
        inc.w   X0
        move.w  X0,X:(R2+8)
        move.w  X:(R2+5),B              ; nterm
        cmp.w   X0,B
        bgt     cg_ichg
        move.w  #2,X:(R2+7)             ; done
        bra     cg_zero
cg_rst:
        move.w  #0,X:(R2+8)
cg_ichg:
        move.w  X:(R2+2),Y0             ; ichg
        rts
cg_zero:
        clr.w   Y0
        rts

; void mc_pqref_asm(const mc_pqref_t *c, const mc_dq_t *v, mc_dq_t *i)
; mc_pqref_t, word offsets: 0 p, 1 q, 2 imax, 3 qprio. d stays in Y1 for
; both apf_dv divisions; lv_lim (of mc_lvrt_asm) limits with either
; priority.
mc_pqref_asm:
        lsra    R2
        lsra    R3
        move.l  A10,R0
        lsra    R0
        move.w  X:(R3),X0               ; vd
        move.w  X:(R3+1),Y0             ; vq
        mpy     X0,X0,A
        mac     Y0,Y0,A
        move.w  A,Y1                    ; d, saturated
        move.w  X:(R2),Y0               ; p
        mpy     X0,Y0,A                 ; 2 vd p
        move.w  X:(R3+1),X0             ; vq
        move.w  X:(R2+1),Y0             ; q
        mac     X0,Y0,A                 ; + 2 vq q
        asr     A
        tfr     A,B
        tfra    R0,R1
        jsr     apf_dv                  ; id
        move.w  X:(R3+1),X0             ; vq
        move.w  X:(R2),Y0               ; p
        mpy     X0,Y0,B
        move.w  X:(R3),X0               ; vd
        move.w  X:(R2+1),Y0             ; q
        mac     -X0,Y0,B                ; 2 (vq p - vd q)
        asr     B
        adda    #1,R0,R1
        jsr     apf_dv                  ; iq
        move.w  X:(R2+2),Y0             ; imax
        move.w  X:(R2+3),X0
        tst.w   X0
        beq     pq_dp
        tfra    R0,R3                   ; q first: swap R0, R1
        tfra    R1,R0
        tfra    R3,R1
        jsr     lv_lim
        rts
pq_dp:
        jsr     lv_lim                  ; d first (R0), then q (R1)
        rts

; frac16 mc_secres_asm(mc_secres_t *c, frac16 f, frac16 v)
; mc_secres_t, word offsets: 0 df (long), 2 dv (long), 4 fn, 5 vn, 6 kf,
; 7 kv, 8 lim, 9 en, 10 dvo. sres_int runs one integrator.
mc_secres_asm:
        lsra    R2
        move.w  X:(R2+9),X0             ; en
        tst.w   X0
        bne     sres_on
        clr     A
        move.l  A10,X:(R2)
        move.l  A10,X:(R2+2)
        bra     sres_out
sres_on:
        move.w  Y1,X0                   ; v
        move.w  Y0,B                    ; f
        move.w  X:(R2+4),A              ; fn
        move.w  X:(R2+6),Y1             ; kf
        tfra    R2,R0
        jsr     sres_int                ; df
        move.w  X0,B                    ; v
        move.w  X:(R2+5),A              ; vn
        move.w  X:(R2+7),Y1             ; kv
        adda    #2,R2,R0
        jsr     sres_int                ; dv
sres_out:
        move.l  X:(R2+2),A
        move.w  A1,Y0
        move.w  Y0,X:(R2+10)            ; dvo
        move.l  X:(R2),A
        move.w  A1,Y0                   ; df >> 16
        rts
; X:(R0) (long) += 2 Y1 sat16(A - B), clamped to +-lim 2^16; uses A, B,
; Y0, Y1.
sres_int:
        sub     B,A
        move.w  A,Y0                    ; error, saturated
        move.l  X:(R0),A
        mac     Y0,Y1,A
        move.w  X:(R2+8),B              ; lim
        cmp     B,A
        tgt     B,A
        neg     B
        cmp     B,A
        tlt     B,A
        move.l  A10,X:(R0)
        rts

; frac16 mc_pibc_asm(mc_pibc_t *p, frac16 e)
; mc_pibc_t, word offsets: 0 kp, 1 ki, 2 kb, 3 sh, 4 upper, 5 lower,
; 6 integ (long). B carries the cut-off part x, N the output.
mc_pibc_asm:
        lsra    R2
        move.w  X:(R2),Y1               ; kp
        mpy     Y0,Y1,A
        move.w  X:(R2+3),X0             ; sh
        rep     X0
        asl     A
        move.l  X:(R2+6),B
        add     B,A                     ; v
        move.w  X:(R2+4),B              ; upper
        sub     A,B
        blt     bc_hi                   ; v > upper
        move.w  X:(R2+5),B              ; lower
        sub     A,B
        bgt     bc_lo                   ; v < lower
        move.w  A1,X0                   ; u = v >> 16
        clr     B                       ; x = 0
        bra     bc_int
bc_hi:
        move.w  X:(R2+4),X0
        bra     bc_int
bc_lo:
        move.w  X:(R2+5),X0
bc_int:
        moveu.w X0,N                    ; u
        move.w  B,Y1                    ; x, saturated
        move.w  X:(R2+2),X0             ; kb
        move.l  X:(R2+6),A
        mac     X0,Y1,A                 ; integ + 2 kb x
        move.w  X:(R2+1),Y1             ; ki
        mpy     Y0,Y1,B
        move.w  X:(R2+3),X0
        rep     X0
        asl     B
        add     B,A
        move.w  #32767,B
        move.w  #$ffff,B0               ; 2^31 - 1
        cmp     B,A
        tgt     B,A
        move.w  #$8000,B                ; -2^31
        cmp     B,A
        tlt     B,A
        move.l  A10,X:(R2+6)
        move.w  N,Y0
        rts

; frac16 mc_vuf_asm(mc_vuf_t *c, const mc_2ph_t *pos, const mc_2ph_t *neg)
; mc_vuf_t, word offsets: 0 uf (long), 2 sh, 3 thr, 4 n, 5 cnt, 6 trip.
; mc_sqrt_asm and mc_div_asm keep R0, R2, R3 and N; mp waits in N.
mc_vuf_asm:
        lsra    R2
        lsra    R3
        move.l  A10,R0
        lsra    R0
        move.w  X:(R3),Y0
        move.w  X:(R3+1),Y1
        mpy     Y0,Y0,A
        mac     Y1,Y1,A
        move.w  #32767,B
        move.w  #$ffff,B0
        cmp     B,A
        tgt     B,A
        jsr     mc_sqrt_asm
        moveu.w Y0,N                    ; mp
        move.w  X:(R0),Y0
        move.w  X:(R0+1),Y1
        mpy     Y0,Y0,A
        mac     Y1,Y1,A
        move.w  #32767,B
        move.w  #$ffff,B0
        cmp     B,A
        tgt     B,A
        jsr     mc_sqrt_asm             ; Y0 = mn
        move.w  N,Y1
        jsr     mc_div_asm              ; Y0 = mn / mp
        move.w  Y0,A
        move.l  X:(R2),B                ; uf
        sub     B,A
        move.w  X:(R2+2),X0             ; sh
        rep     X0
        asr     A
        add     B,A
        move.l  A10,X:(R2)
        move.w  A1,Y0                   ; uf >> 16
        move.w  X:(R2+3),B              ; thr
        cmp.w   Y0,B
        blt     vu_over
        move.w  #0,X:(R2+5)
        rts
vu_over:
        move.w  X:(R2+5),X0             ; cnt
        cmp.w   #32767,X0
        beq     vu_c
        inc.w   X0
        move.w  X0,X:(R2+5)
vu_c:
        move.w  X:(R2+4),B              ; n
        cmp.w   X0,B
        bgt     vu_out
        move.w  #1,X:(R2+6)
vu_out:
        rts

; frac16 mc_scap_asm(mc_scap_t *c, frac16 v)
; mc_scap_t, word offsets: 0 vmin2, 1 k, 2 sh, 3 imax, 4 plim.
mc_scap_asm:
        lsra    R2
        mpy     Y0,Y0,A
        move.w  A,X0                    ; v2, saturated
        move.w  X0,A
        move.w  X:(R2),B                ; vmin2
        sub     B,A
        move.w  A,X0                    ; e, saturated
        move.w  X:(R2+1),Y1             ; k
        mpy     X0,Y1,A
        move.w  X:(R2+2),X0             ; sh
        rep     X0
        asl     A
        move.w  #32767,B
        move.w  #$ffff,B0
        cmp     B,A
        tgt     B,A
        clr     B
        cmp     B,A
        tlt     B,A
        move.w  A1,X0                   ; soe
        move.w  X:(R2+3),Y1             ; imax
        mpy     Y0,Y1,A
        move.w  A,Y1                    ; plim, saturated
        move.w  Y1,X:(R2+4)
        move.w  X0,Y0
        rts

; frac16 mc_lclad_asm(mc_lclad_t *a, frac16 uref, frac16 vc)
; mc_lclad_t, word offsets: 0 kc, 1 kd, 2 sh, 3 vprev, 4 icf (long).
; The Q12 products are the fractional products shifted left three times
; (36 bits); the filter difference runs in 36 bits like mc_ema.
mc_lclad_asm:
        lsra    R2
        move.w  X:(R2+3),X0             ; vprev
        move.w  Y1,X:(R2+3)
        move.w  Y1,A
        sub     X0,A
        move.w  A,X0                    ; dv, saturated
        move.w  X:(R2),Y1               ; kc
        mpy     X0,Y1,A
        asl     A
        asl     A
        asl     A
        move.w  A,X0                    ; icr, saturated
        move.l  X:(R2+4),B              ; icf
        move.w  X0,A
        sub     B,A
        move.w  X:(R2+2),X0             ; sh
        rep     X0
        asr     A                       ; all 36 bits
        add     B,A
        move.l  A10,X:(R2+4)
        move.w  A1,X0                   ; ic
        move.w  X:(R2+1),Y1             ; kd
        mpy     X0,Y1,A
        asl     A
        asl     A
        asl     A
        move.w  #0,A0
        move.w  Y0,B
        sub     A,B
        move.w  B,Y0                    ; u, saturated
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

; int16_t mc_mpc_asm(mc_mpc_t *m, frac16 ia, frac16 ib)
; mc_mpc_t, word offsets: 0 kv, 1 kr, 2 vdc, 3 ea, 4 eb, 5 ra, 6 rb, 7 v,
; 8 i1a, 9 i1b, 10 gd, 11 gh, 12 gs, 14 cost (long). The floored Q15
; products are the high words of the fractional products (kv, kr >= 0,
; so none is 2^31). R0, R1 hold ia, ib and then xa, xb; R3 the best
; vector; N the step c(v) of the running vector's beta axis.
mc_mpc_asm:
        lsra    R2
        move.w  Y0,R0
        move.w  Y1,R1
        move.w  X:(R2+2),Y0             ; vdc
        move.w  #21845,X0
        mpy     Y0,X0,A
        move.w  A1,Y0                   ; d
        move.w  X:(R2),X0               ; kv
        mpy     Y0,X0,A
        move.w  A1,X:(R2+10)            ; gd
        move.w  Y0,A
        asr     A
        move.w  A1,Y1                   ; h
        mpy     Y1,X0,A
        move.w  A1,X:(R2+11)            ; gh
        move.w  #28378,Y1
        mpy     Y0,Y1,A
        move.w  A1,Y1                   ; s
        mpy     Y1,X0,A
        move.w  A1,X:(R2+12)            ; gs
        move.w  X:(R2+7),X0
        bsr     mp_ab
        move.w  Y0,R3
        move.w  Y1,N
        move.w  R0,X0
        move.w  X:(R2+3),Y1
        bsr     mp_q
        move.w  R3,Y0
        add     Y0,A
        move.w  A,X0                    ; i1a, saturated
        move.w  X0,X:(R2+8)
        move.w  X:(R2+3),Y1
        bsr     mp_q
        move.w  X:(R2+5),B
        sub     A,B
        move.w  B,Y0                    ; xa, saturated
        move.w  Y0,R0
        move.w  R1,X0
        move.w  X:(R2+4),Y1
        bsr     mp_q
        move.w  N,Y0
        add     Y0,A
        move.w  A,X0                    ; i1b
        move.w  X0,X:(R2+9)
        move.w  X:(R2+4),Y1
        bsr     mp_q
        move.w  X:(R2+6),B
        sub     A,B
        move.w  B,Y0                    ; xb
        move.w  Y0,R1
; the seven candidates unrolled: |xa - ca| + |xb - cb|, a step -g as + g
        move.w  R0,A
        abs     A
        move.w  R1,B
        abs     B
        add     B,A
        asr16   A,A                     ; cost(0)
        move.l  A10,X:(R2+14)
        clr.w   X0
        move.w  X0,R3
        move.w  R0,A
        move.w  X:(R2+10),Y0
        sub     Y0,A
        abs     A
        move.w  R1,B
        abs     B
        add     B,A
        asr16   A,A                     ; cost(1)
        move.l  X:(R2+14),B
        cmp     B,A
        bge     mp_s1
        move.l  A10,X:(R2+14)
        move.w  #1,X0
        move.w  X0,R3
mp_s1:
        move.w  R0,A
        move.w  X:(R2+11),Y0
        sub     Y0,A
        abs     A
        move.w  R1,B
        move.w  X:(R2+12),Y1
        sub     Y1,B
        abs     B
        add     B,A
        asr16   A,A                     ; cost(2)
        move.l  X:(R2+14),B
        cmp     B,A
        bge     mp_s2
        move.l  A10,X:(R2+14)
        move.w  #2,X0
        move.w  X0,R3
mp_s2:
        move.w  R0,A
        move.w  X:(R2+11),Y0
        add     Y0,A
        abs     A
        move.w  R1,B
        move.w  X:(R2+12),Y1
        sub     Y1,B
        abs     B
        add     B,A
        asr16   A,A                     ; cost(3)
        move.l  X:(R2+14),B
        cmp     B,A
        bge     mp_s3
        move.l  A10,X:(R2+14)
        move.w  #3,X0
        move.w  X0,R3
mp_s3:
        move.w  R0,A
        move.w  X:(R2+10),Y0
        add     Y0,A
        abs     A
        move.w  R1,B
        abs     B
        add     B,A
        asr16   A,A                     ; cost(4)
        move.l  X:(R2+14),B
        cmp     B,A
        bge     mp_s4
        move.l  A10,X:(R2+14)
        move.w  #4,X0
        move.w  X0,R3
mp_s4:
        move.w  R0,A
        move.w  X:(R2+11),Y0
        add     Y0,A
        abs     A
        move.w  R1,B
        move.w  X:(R2+12),Y1
        add     Y1,B
        abs     B
        add     B,A
        asr16   A,A                     ; cost(5)
        move.l  X:(R2+14),B
        cmp     B,A
        bge     mp_s5
        move.l  A10,X:(R2+14)
        move.w  #5,X0
        move.w  X0,R3
mp_s5:
        move.w  R0,A
        move.w  X:(R2+11),Y0
        sub     Y0,A
        abs     A
        move.w  R1,B
        move.w  X:(R2+12),Y1
        add     Y1,B
        abs     B
        add     B,A
        asr16   A,A                     ; cost(6)
        move.l  X:(R2+14),B
        cmp     B,A
        bge     mp_s6
        move.l  A10,X:(R2+14)
        move.w  #6,X0
        move.w  X0,R3
mp_s6:
        move.w  R3,Y0
        move.w  Y0,X:(R2+7)
        rts
; Y0, Y1 = vector step of vector X0 (0..6); uses A.
mp_ab:
        clr.w   Y0
        clr.w   Y1
        tst.w   X0
        beq     mpc_ret
        cmp.w   #1,X0
        bne     mp_n4
        move.w  X:(R2+10),Y0
        rts
mp_n4:
        cmp.w   #4,X0
        bne     mp_n2
        move.w  X:(R2+10),A
        neg     A
        move.w  A1,Y0
        rts
mp_n2:
        move.w  X:(R2+11),Y0
        move.w  X:(R2+12),Y1
        cmp.w   #2,X0
        beq     mpc_ret
        cmp.w   #6,X0
        beq     mp_negb
        move.w  Y0,A
        neg     A
        move.w  A1,Y0
        cmp.w   #3,X0
        beq     mpc_ret
mp_negb:
        move.w  Y1,A
        neg     A
        move.w  A1,Y1
mpc_ret:
        rts
; A = (x - floor(kr x / 2^15) - floor(kv e / 2^15)) 2^16, x in X0, e in
; Y1; uses Y0, B.
mp_q:
        move.w  X:(R2+1),Y0             ; kr
        mpy     X0,Y0,B
        move.w  #0,B0
        move.w  X0,A
        sub     B,A
        move.w  X:(R2),Y0               ; kv
        mpy     Y1,Y0,B
        move.w  #0,B0
        sub     B,A
        rts

; frac16 mc_soc_asm(mc_soc_t *s, frac16 i, frac16 v)
; mc_soc_t, word offsets: 0 k, 1 irest, 2 nrest, 3 cnt, 4 kocv, 5 n,
; 6 tab (long, bytes), 8 soc (long). mc_lut1d_asm leaves R0 and N alone:
; R0 holds s, N holds v.
mc_soc_asm:
        lsra    R2
        tfra    R2,R0
        move.w  Y1,N                    ; v
        move.w  X:(R0),X0               ; k
        mpy     Y0,X0,A                 ; 2 k i, 36 bits
        move.l  X:(R0+8),B
        add     B,A
        bsr     so_clamp
        move.l  A10,X:(R0+8)
        move.w  Y0,A
        abs     A
        move.w  X:(R0+1),B              ; irest
        cmp     B,A
        bge     so_move
        move.w  X:(R0+3),X0             ; cnt
        cmp.w   #32767,X0
        bge     so_cnt
        inc.w   X0
        bra     so_cnt
so_move:
        clr.w   X0
so_cnt:
        move.w  X0,X:(R0+3)
        move.w  X:(R0+2),Y1             ; nrest
        cmp.w   Y1,X0
        blt     so_ret
        move.w  N,Y0
        move.w  X:(R0+5),Y1             ; n
        move.l  X:(R0+6),R2
        jsr     mc_lut1d_asm            ; so
        move.w  Y0,A
        move.l  X:(R0+8),B
        move.w  B1,B
        sub     B,A
        move.w  A,X0                    ; e, saturated
        move.w  X:(R0+4),Y0             ; kocv
        mpy     X0,Y0,A
        move.l  X:(R0+8),B
        add     B,A
        bsr     so_clamp
        move.l  A10,X:(R0+8)
so_ret:
        move.l  X:(R0+8),A
        move.w  A1,Y0
        rts
; A = clamp(A, 0, 2^31 - 1); uses B.
so_clamp:
        tst     A
        bge     so_pos
        clr     A
        rts
so_pos:
        move.l  #$7fffffff,B
        cmp     B,A
        ble     so_cr
        tfr     B,A
so_cr:
        rts

; frac16 mc_sinc_asm(mc_sinc_t *f, uint16_t bits)
; mc_sinc_t, word offsets: 0 ndec, 1 sh, 2 cnt, 3 y, 4 off, 6 i1, 8 i2,
; 10 i3, 12 d1, 14 d2, 16 d3 (longs). The integrators sit in A, B, C:
; their sums are mod 2^36 there, and the low 32 bits are the C's mod 2^32
; ones. lsl.w moves each bit into the carry and adc Y,A (Y = 0) adds it.
mc_sinc_asm:
        lsra    R2
        adda    #2,SP
        move.l  C10,X:(SP)
        move.w  Y0,X0                   ; bits
        clr.w   Y0
        clr.w   Y1
        move.l  X:(R2+6),A              ; i1
        move.l  X:(R2+8),B              ; i2
        move.l  X:(R2+10),C             ; i3
        lsl.w   X0
        adc     Y,A
        add     A,B
        add     B,C
        lsl.w   X0
        adc     Y,A
        add     A,B
        add     B,C
        lsl.w   X0
        adc     Y,A
        add     A,B
        add     B,C
        lsl.w   X0
        adc     Y,A
        add     A,B
        add     B,C
        lsl.w   X0
        adc     Y,A
        add     A,B
        add     B,C
        lsl.w   X0
        adc     Y,A
        add     A,B
        add     B,C
        lsl.w   X0
        adc     Y,A
        add     A,B
        add     B,C
        lsl.w   X0
        adc     Y,A
        add     A,B
        add     B,C
        lsl.w   X0
        adc     Y,A
        add     A,B
        add     B,C
        lsl.w   X0
        adc     Y,A
        add     A,B
        add     B,C
        lsl.w   X0
        adc     Y,A
        add     A,B
        add     B,C
        lsl.w   X0
        adc     Y,A
        add     A,B
        add     B,C
        lsl.w   X0
        adc     Y,A
        add     A,B
        add     B,C
        lsl.w   X0
        adc     Y,A
        add     A,B
        add     B,C
        lsl.w   X0
        adc     Y,A
        add     A,B
        add     B,C
        lsl.w   X0
        adc     Y,A
        add     A,B
        add     B,C
        move.l  A10,X:(R2+6)
        move.l  B10,X:(R2+8)
        move.l  C10,X:(R2+10)
        move.w  X:(R2+2),X0
        inc.w   X0                      ; ++cnt
        move.w  X:(R2),Y0               ; ndec
        cmp.w   Y0,X0
        blt     sn_hold
        move.w  #0,X:(R2+2)
        move.l  X:(R2+12),A
        move.l  C10,X:(R2+12)           ; d1 = i3
        sub     A,C                     ; c1
        move.l  X:(R2+14),A
        move.l  C10,X:(R2+14)           ; d2 = c1
        sub     A,C                     ; c2
        move.l  X:(R2+16),A
        move.l  C10,X:(R2+16)           ; d3 = c2
        sub     A,C                     ; c3
        move.l  X:(R2+4),A
        sub     A,C                     ; c3 - off
        sxt.l   C,A                     ; as int32
        asll.l  #8,A
        move.w  X:(R2+1),Y0             ; sh
        asrr.l  Y0,A
        move.l  #32767,B
        cmp     B,A
        ble     sn_lo
        tfr     B,A
sn_lo:  move.l  #-32768,B
        cmp     B,A
        bge     sn_out
        tfr     B,A
sn_out: move.w  A0,Y0
        move.w  Y0,X:(R2+3)
        move.l  X:(SP),C
        suba    #2,SP
        rts
sn_hold:
        move.w  X0,X:(R2+2)
        move.w  X:(R2+3),Y0             ; y
        move.l  X:(SP),C
        suba    #2,SP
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

; uint16_t mc_ophase_asm(mc_ophase_t *o, const mc_3ph_t *i)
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

; int16_t mc_ofs_asm(mc_ofs_t *o, const mc_3ph_t *raw, mc_3ph_t *out)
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
        jsr     mc_atan2_asm            ; keeps R2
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
        jsr     mc_div_asm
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
        jsr     mc_div_asm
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

; frac16 mc_keid_asm(mc_keid_t *k, const mc_dq_t *v, const mc_dq_t *i, frac16 w)
; mc_keid_t, word offsets: 0 rs, 1 ld, 2 lq, 3 nskip, 4 sh, 5 cnt,
; 6 done, 7 psi, 8 sd, 10 sq, 12 sw (longs). k in R2, v in R3, i in A
; (to R1), w in Y0. psi holds the mean w across mc_sqrt_asm, which with
; mc_div_asm leaves R2 alone.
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
        jsr     mc_sqrt_asm
        move.w  X:(R2+7),A
        abs     A
        move.w  A,Y1                    ; min(|aw|, 32767)
        jsr     mc_div_asm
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

; frac16 mc_jid_asm(mc_jid_t *j, frac16 w)
; Y0 holds ph from the counter update on; mc_div_asm leaves R2 alone.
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
        jsr     mc_div_asm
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

; frac16 mc_tj_asm(mc_tj_t *s, frac16 i)
; Word offsets: 0 vce0, 1 r, 2 ksw, 3 tc, 4..7 rth, 8..11 a, 12 tj, 13 p,
; 14..21 t (longs). tj_stage: one Foster stage, rth at R0 (a at R0+4),
; t at R1, p in Y0; steps R0 and R1 on; uses A, B, X0, Y1.
mc_tj_asm:
        lsra    R2
        move.w  Y0,A
        abs     A
        move.w  A,X0                    ; ia, saturated
        mpy     X0,X0,A
        move.w  A1,Y1                   ; i2
        move.w  X:(R2),Y0               ; vce0
        mpy     Y0,X0,A
        move.w  X:(R2+1),Y0             ; r
        mac     Y0,Y1,A
        move.w  A,Y1                    ; conduction, saturated
        move.w  X:(R2+2),Y0             ; ksw
        mpy     Y0,X0,B
        move.w  B1,Y0                   ; switching
        move.w  Y1,A
        add     Y0,A
        move.w  A,Y0                    ; p, saturated
        move.w  Y0,X:(R2+13)
        adda    #4,R2,R0
        adda    #14,R2,R1
        bsr     tj_stage
        bsr     tj_stage
        bsr     tj_stage
        bsr     tj_stage
        move.w  X:(R2+3),A              ; tc
        move.w  X:(R2+15),X0
        add     X0,A
        move.w  X:(R2+17),X0
        add     X0,A
        move.w  X:(R2+19),X0
        add     X0,A
        move.w  X:(R2+21),X0
        add     X0,A
        move.w  A,Y0                    ; tj, saturated
        move.w  Y0,X:(R2+12)
        rts
tj_stage:
        move.w  X:(R0),X0               ; rth
        mpy     X0,Y0,A
        move.w  A,Y1                    ; target, saturated
        move.l  X:(R1),B                ; t
        move.w  Y1,A
        move.w  B1,X0
        sub     X0,A
        move.w  A,Y1                    ; d, saturated
        move.w  X:(R0+4),X0             ; a
        mac     X0,Y1,B
        sat     B,B
        move.l  B10,X:(R1)
        adda    #1,R0
        adda    #2,R1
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
