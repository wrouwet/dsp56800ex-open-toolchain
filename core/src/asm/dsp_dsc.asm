; dsp56800ex core library in 56800EX assembly: bit-exact with src/c (see
; include/dsp.h for the arithmetic). Calling convention of the LLVM
; toolchain: pointers in R2, R3, then A10 (as byte addresses: lsra makes
; word addresses), a frac16 argument in Y0, a frac16 result in Y0. C10,
; D10, R4, R5 are callee-saved; A, B, X0, Y0, Y1, R0-R3 are free.
;
; MPY/MAC give 2 * a * b exactly in a 36-bit accumulator; a move of the
; whole accumulator (A, not A1) to a 16-bit destination saturates, which
; is the C model's shift-and-saturate of the Q30 sum.

        .text

; void dsp_clarke_asm(const dsp_3ph_t *in, dsp_2ph_t *out)
dsp_clarke_asm:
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

; void dsp_clarke_inv_asm(const dsp_2ph_t *in, dsp_3ph_t *out)
dsp_clarke_inv_asm:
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

; void dsp_park_asm(const dsp_2ph_t *in, const dsp_sincos_t *sc, dsp_dq_t *out)
dsp_park_asm:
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

; void dsp_park_inv_asm(const dsp_dq_t *in, const dsp_sincos_t *sc, dsp_2ph_t *out)
dsp_park_inv_asm:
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

; void dsp_sincos_asm(frac16 angle, dsp_sincos_t *out)
dsp_sincos_asm:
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

; void dsp_svm_asm(const dsp_2ph_t *in, dsp_3ph_t *duty)
dsp_svm_asm:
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

; frac16 dsp_svm_ovm_asm(const dsp_2ph_t *in, dsp_3ph_t *duty)
dsp_svm_ovm_asm:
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

; frac16 dsp_pi_asm(dsp_pi_t *p, frac16 err)
; dsp_pi_t, word offsets: 0 kp, 1 ki, 2 sh, 3 upper, 4 lower, 6 integ.
dsp_pi_asm:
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

; frac16 dsp_iir1_asm(dsp_iir1_t *f, frac16 x)
; dsp_iir1_t, word offsets: 0 b0, 1 b1, 2 a1, 3 x1, 4 y1 (coefficients Q14).
dsp_iir1_asm:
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

; frac16 dsp_ramp_asm(dsp_ramp_t *r, frac16 target)
; dsp_ramp_t, word offsets: 0 state, 1 up, 2 down.
dsp_ramp_asm:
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

; frac16 dsp_foldback_asm(const dsp_foldback_t *f, frac16 x)
; dsp_foldback_t, word offsets: 0 x0, 1 g, 2 sh, 3 lim, 4 omin.
dsp_foldback_asm:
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

; frac16 dsp_ema_asm(dsp_ema_t *f, frac16 x)
; dsp_ema_t, word offsets: 0 acc (long), 2 sh.
dsp_ema_asm:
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

; frac16 dsp_mavg_asm(dsp_mavg_t *f, frac16 x)
; dsp_mavg_t, word offsets: 0 sum (long), 2 buf (long, byte address), 4 sh,
; 5 idx.
dsp_mavg_asm:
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

; frac16 dsp_df22_asm(dsp_df22_t *f, frac16 x)
; dsp_df22_t, word offsets: 0 b0, 1 b1, 2 b2, 3 a1, 4 a2, 5 upper, 6 lower,
; 7 x1, 8 x2, 9 y1, 10 y2 (coefficients Q14). Each state word moves along
; right after its product is taken.
dsp_df22_asm:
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

; frac16 dsp_df23_asm(dsp_df23_t *f, frac16 x)
; dsp_df23_t, word offsets: 0 b0, 1 b1, 2 b2, 3 b3, 4 a1, 5 a2, 6 a3,
; 7 upper, 8 lower, 9 x1, 10 x2, 11 x3, 12 y1, 13 y2, 14 y3. Seven
; products of at most 2^31 each fit the 36-bit accumulator, also after ASL.
dsp_df23_asm:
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

; frac16 dsp_sqrt_asm(frac32 x)
; Restoring square root, one result bit per step: MPY gives 2 t^2, and
; 2 t^2 <= x is t^2 <= floor(x / 2), which is sqrt in Q15 of a Q31 x.
; Uses A, B, X0, Y0, Y1.
dsp_sqrt_asm:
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

; void dsp_dqlimit_asm(dsp_dq_t *v, frac16 max)
; d clamped to [-max, max], then q to +/- sqrt(max^2 - d^2) through
; dsp_sqrt_asm (which leaves R2 alone).
dsp_dqlimit_asm:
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
        jsr     dsp_sqrt_asm             ; Y0 = q limit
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

; void dsp_ripple_asm(const dsp_2ph_t *in, frac16 mod, frac16 udc, dsp_2ph_t *out)
; Per component: m = |in * mod| (Q30), q = m / udc with the DIV iteration
; (core manual 5.3.4.2: needs m < udc * 2^15 and 2 <= udc < 2^15, else the
; result saturates), then the sign. A saturated result is +32768 in A,
; which the saturating store makes 32767, or negated -32768.
dsp_ripple_asm:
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

; frac16 dsp_pid_asm(dsp_pid_t *p, frac16 err)
; dsp_pid_t, word offsets: 0 kp, 1 ki, 2 kd, 3 c, 4 sh, 5 upper, 6 lower,
; 7 e1, 8 d1, 10 integ. Integrator as in dsp_pi_asm; the derivative is
; c d1 + kd e - kd e1 in one MAC chain (no 17-bit e - e1), saturated.
dsp_pid_asm:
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

; frac16 dsp_spll3_asm(dsp_spll3_t *s, frac16 alpha, frac16 beta)
; Word offsets: 0 pi (dsp_pi_t), 8 theta, 9 wff, 10 w, 11 sin, 12 cos.
; The struct's byte address stays in R4 (saved) across dsp_sincos_asm and
; dsp_pi_asm; alpha and beta wait on the stack.
dsp_spll3_asm:
        adda    #4,SP
        move.l  R4,X:(SP)
        move.w  Y0,X:(SP-2)             ; alpha
        move.w  Y1,X:(SP-3)             ; beta
        tfra    R2,R4
        tfra    R4,R0
        lsra    R0
        move.w  X:(R0+8),Y0             ; theta
        adda    #22,R4,R2               ; &s->sc, bytes
        jsr     dsp_sincos_asm
        tfra    R4,R0
        lsra    R0
        move.w  X:(R0+11),X0            ; sin
        move.w  X:(SP-2),Y0             ; alpha
        mpy     -Y0,X0,A                ; -alpha sin
        move.w  X:(R0+12),X0            ; cos
        move.w  X:(SP-3),Y1             ; beta
        mac     X0,Y1,A                 ; q = beta cos - alpha sin
        move.w  A,Y0                    ; saturated, as dsp_park
        tfra    R4,R2                   ; &s->pi
        jsr     dsp_pi_asm               ; Y0 = PI output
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

; frac16 dsp_spll1_asm(dsp_spll1_t *s, frac16 v)
; Word offsets: 0 pi, 8 theta, 9 wff, 10 w, 11 sin, 12 cos, 13 k,
; 14 al (long), 16 be (long).
dsp_spll1_asm:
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
        jsr     dsp_sincos_asm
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
        jsr     dsp_pi_asm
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

; frac16 dsp_dbeat_asm(dsp_dbeat_t *c, frac16 iref, frac16 i, frac16 e)
; iref in Y0, i in Y1, e in A1; iref waits in R0.
dsp_dbeat_asm:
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

; frac16 dsp_adrc_asm(dsp_adrc_t *a, frac16 r, frac16 y)
; r in Y0 (kept in R3), y in Y1.
dsp_adrc_asm:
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

; frac16 dsp_fal_asm(const dsp_fal_t *c, frac16 e)
; e in Y0, kept in R3 for the sign; the tables are the C file's.
dsp_fal_asm:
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
        move.l  #dsp_log2_tab-64,R0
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
        move.l  #dsp_exp2_tab,R0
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

; frac16 dsp_atan2_asm(frac16 y, frac16 x)
; y in Y0, x in Y1. A = x, B = y (Q29), C = angle (Q31), D scratch; the
; table dsp_atan_tab is the C file's. Frame: X:(SP) x, (SP-2) C, (SP-4) D.
dsp_atan2_asm:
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
        move.l  #dsp_atan_tab*2,R0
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

; frac16 dsp_asin_asm(frac16 x)
; x is kept on the stack across dsp_sqrt_asm.
dsp_asin_asm:
        adda    #2,SP
        move.w  Y0,X:(SP)
        mpy     Y0,Y0,A                 ; 2 x^2
        move.l  #$7fffffff,B
        sub     A,B                     ; >= -1
        tfr     B,A
        jsr     dsp_sqrt_asm             ; Y0 = cos
        move.w  Y0,Y1
        move.w  X:(SP),Y0
        jsr     dsp_atan2_asm
        suba    #2,SP
        rts

; void dsp_svm_dpwm_asm(const dsp_2ph_t *in, int16_t mode, dsp_3ph_t *duty)
; Phase voltages as in dsp_svm_asm (Y0, Y1, X0), offset in B (up to 17
; bits, aligned as a word in B1). Frame: X:(SP) C, X:(SP-2) mode.
dsp_svm_dpwm_asm:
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

; frac16 dsp_anf_asm(dsp_anf_t *f, frac16 x)
; dsp_anf_t, word offsets: 0 rho, 1 rho2, 2 mu, 3 x1, 4 x2, 5 y1, 6 y2,
; 8 A (long, a in the high word). N keeps x, Y1 keeps y.
dsp_anf_asm:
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

; void dsp_notch_asm(frac16 w0, frac16 r, dsp_df22_t *f)
; dsp_sincos_asm writes sin and cos to f->b1 and f->b2 first.
dsp_notch_asm:
        adda    #4,SP
        move.l  R4,X:(SP)
        move.w  Y1,X:(SP-2)             ; r
        tfra    R2,R4
        adda    #2,R4,R2                ; &f->b1, bytes
        jsr     dsp_sincos_asm           ; Y0 = w0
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

; frac16 dsp_npbal_asm(const dsp_npbal_t *c, dsp_3ph_t *d, const dsp_3ph_t *i, frac16 dv)
; c in R2, d in R3, i in A (to R1), dv in Y0. B = s 2^16; A = v0 2^16,
; then X0 = max(d), Y0 = min(d) for the limits.
dsp_npbal_asm:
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

; int16_t dsp_minpulse_asm(dsp_minp_t *m, dsp_3ph_t *duty)
; m in R2, duty in R3. mp_one: X0 = dmin, Y1 = h, R2 + 1 -> e[k],
; R3 -> duty[k]; R1 counts the changed phases. x = duty + e can pass
; 32767, so it is compared in the accumulator.
dsp_minpulse_asm:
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

; frac16 dsp_lut1d_asm(const frac16 *tab, frac16 x, int16_t n)
; tab in R2, x in Y0, n in Y1. (t1 - t0) f is computed as
; (t1 - t0) fs + (t1 - t0) 2^15 with fs = f - 2^15 signed.
dsp_lut1d_asm:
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

; frac16 dsp_lut2d_asm(const dsp_lut2d_t *l, frac16 x, frac16 y)
; dsp_lut2d_t, word offsets: 0 tab (long, byte address), 2 nx, 3 ny.
; Scratch: X:(SP) fy (signed), X:(SP-1) iy w, then r0.
dsp_lut2d_asm:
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
        mac     -Y1,Y0,A                ; Y0 = f - 2^15 (as in dsp_lut1d_asm)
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

; frac16 dsp_integ_asm(dsp_integ_t *g, frac16 x)
; Word offsets: 0 acc, 2 x1, 3 k.
dsp_integ_asm:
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

; void dsp_goertzel_asm(dsp_goertzel_t *g, frac16 x)
; dsp_goertzel_t, word offsets: 0 s1, 2 s2, 4 c, 6 sn (longs), 8 sh.
dsp_goertzel_asm:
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

; void dsp_goertzel_get_asm(const dsp_goertzel_t *g, dsp_2ph_t *out)
dsp_goertzel_get_asm:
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

; frac16 dsp_pr_asm(dsp_pr_t *p, frac16 e)
; Word offsets: 0 v1 (long), 2 v2 (long), 4 kp, 5 krt, 6 wt, 7 lim.
; m(x) = floor(wt x / 2^15) = 2 wt xh + floor(2 wt xl / 2^16): MPYSU with
; the low word unsigned, shifted down, then MAC with the high word.
dsp_pr_asm:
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

; frac16 dsp_div_asm(frac16 x, frac16 y)
; |x| 2^15 / |y| with the DIV recipe of ripple_one (|x| < |y| < 2^15,
; |y| >= 2); X0 bit 0 = sign of the result.
dsp_div_asm:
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

; frac16 dsp_speedpr_asm(dsp_speedpr_t *s, uint16_t cap, int16_t edge)
; dsp_speedpr_t, word offsets: 0 k (long), 2 prev, 3 stall, 4 w.
dsp_speedpr_asm:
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

; int16_t dsp_zcd_asm(dsp_zcd_t *z, frac16 x)
; x in Y0, the previous sample in Y1; q(period) by dsp_speedpr_asm's sp_q.
dsp_zcd_asm:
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

; int16_t dsp_dither_asm(dsp_dither_t *d, frac16 duty)
; duty kept in R3. A collects pnom 2^16 + 2^15 + 2 tri tspan + 2 lfsr rspan.
dsp_dither_asm:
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

; void dsp_dsogi_asm(dsp_dsogi_t *d, frac16 alpha, frac16 beta)
; alpha in Y0, beta in Y1 (kept in R3). dsg_one: one SOGI step on the
; states at word address R0 (al, be), v in Y0, k in Y1, wt in X0; returns
; f in Y0, q in Y1; uses A, B.
dsp_dsogi_asm:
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

; frac16 dsp_fll_asm(dsp_fll_t *s, frac16 v)
; Word offsets: 0 k, 1 g, 2 amin, 3 wmin, 4 wmax, 5 wff, 6 w, 7 f, 8 q,
; 9 sh, 10 al, 12 be, 14 wi (longs). The SOGI step is dsg_one
; (dsp_dsogi); d and then e wait in R1.
dsp_fll_asm:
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
        jsr     dsp_div_asm              ; keeps R2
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

; frac16 dsp_rc_asm(dsp_rc_t *r, frac16 *buf, frac16 e)
; dsp_rc_t, word offsets: 0 len, 1 m, 2 qg, 3 kr, 4 k, 5 u (holds e first).
; Indexes in Y0, stepped by rc_inc (X0 = len).
dsp_rc_asm:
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

; frac16 dsp_framp_asm(dsp_framp_t *r, frac16 target)
; dsp_framp_t, word offsets: 0 tprev, 1 n, 2 reached, 4 imax, 6 incr,
; 8 state (longs). d / n in two 16-bit stages of restoring division,
; fr_div16, with the remainder in A1 and the quotient in A0.
dsp_framp_asm:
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

; frac16 dsp_scurve_asm(dsp_scurve_t *c, frac16 target)
; dsp_scurve_t, word offsets: 0 nmax, 1 n, 2 j, 4 a, 6 d, 8 v (longs).
; Works in the frame where e >= 0: A = e, B = a, X0 = n, Y1 = 1 when the
; signs were flipped; C sums the braking tests, D = j, R3 = target.
dsp_scurve_asm:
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

; frac16 dsp_fir_asm(dsp_fir_t *f, frac16 x)
; dsp_fir_t, word offsets: 0 c (long), 2 buf (long), 4 n, 5 idx. R0 walks
; the delay line and R3 the coefficients (the second parallel read must
; use R3); A starts at half an output LSB, so the high word is rounded.
dsp_fir_asm:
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

; frac16 dsp_svm3l_asm(const dsp_3ph_t *v, frac16 dnp, dsp_3ph_t *u)
; w goes to u first and is read back from there; dnp stays in Y0 until
; the offset is built.
dsp_svm3l_asm:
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

; frac16 dsp_refgen_asm(dsp_refgen_t *g)
; dsp_refgen_t, word offsets: 0 mode, 1 freq, 2 atgt, 3 arate, 4 offset,
; 5 duty, 6 p, 7 amp, 8 y1, 9 y2, 10 y3. Every waveform ends in rg_w with
; w in X0 (rg_sine for the sines: p in Y0, y in Y0).
dsp_refgen_asm:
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

; frac16 dsp_capmon_asm(dsp_capmon_t *c, frac16 v, frac16 ic)
; dsp_capmon_t, word offsets: 0 a, 2 b (long), 4 vp, 5 ip, 6 mu, 7 sh.
; Frame: X:(SP) e, (SP-1) d, (SP-2) s2, (SP-3) s1. d is shifted as an
; integer in A (|x| 2^sh < 2^31) and clamped.
dsp_capmon_asm:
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

; int16_t dsp_hcc_asm(dsp_hcc_t *c, frac16 iref, frac16 i)
; dsp_hcc_t, word offsets: 0 hb, 1 hmin, 2 hmax, 3 k, 4 nwin, 5 ntgt,
; 6 n, 7 cnt, 8 s. The band update and its clamp run in 36 bits.
dsp_hcc_asm:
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

; frac16 dsp_pi2_asm(dsp_pi2_t *p, frac16 r, frac16 y)
; dsp_pi2_t, word offsets: 0 kp, 1 ki, 2 sh, 3 upper, 4 lower, 5 b,
; 6 integ (long). As dsp_pi_asm with ep in X0 and e in Y0; REP shifts the
; whole 36 bits like its loops.
dsp_pi2_asm:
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

; frac16 dsp_pibc_asm(dsp_pibc_t *p, frac16 e)
; dsp_pibc_t, word offsets: 0 kp, 1 ki, 2 kb, 3 sh, 4 upper, 5 lower,
; 6 integ (long). B carries the cut-off part x, N the output.
dsp_pibc_asm:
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

; int16_t dsp_mpc_asm(dsp_mpc_t *m, frac16 ia, frac16 ib)
; dsp_mpc_t, word offsets: 0 kv, 1 kr, 2 vdc, 3 ea, 4 eb, 5 ra, 6 rb, 7 v,
; 8 i1a, 9 i1b, 10 gd, 11 gh, 12 gs, 14 cost (long). The floored Q15
; products are the high words of the fractional products (kv, kr >= 0,
; so none is 2^31). R0, R1 hold ia, ib and then xa, xb; R3 the best
; vector; N the step c(v) of the running vector's beta axis.
dsp_mpc_asm:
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

; frac16 dsp_sinc_asm(dsp_sinc_t *f, uint16_t bits)
; dsp_sinc_t, word offsets: 0 ndec, 1 sh, 2 cnt, 3 y, 4 off, 6 i1, 8 i2,
; 10 i3, 12 d1, 14 d2, 16 d3 (longs). The integrators sit in A, B, C:
; their sums are mod 2^36 there, and the low 32 bits are the C's mod 2^32
; ones. lsl.w moves each bit into the carry and adc Y,A (Y = 0) adds it.
dsp_sinc_asm:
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

; frac16 dsp_tj_asm(dsp_tj_t *s, frac16 i)
; Word offsets: 0 vce0, 1 r, 2 ksw, 3 tc, 4..7 rth, 8..11 a, 12 tj, 13 p,
; 14..21 t (longs). tj_stage: one Foster stage, rth at R0 (a at R0+4),
; t at R1, p in Y0; steps R0 and R1 on; uses A, B, X0, Y1.
dsp_tj_asm:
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

; frac16 dsp_median_asm(dsp_median_t *m, frac16 x)
; dsp_median_t, word offsets: 0 buf (long), 2 srt (long), 4 n, 5 idx.
; x in Y0 (and at bit 16 of A for the compares), old in Y1, i in X0;
; R1 walks srt.
dsp_median_asm:
        lsra    R2
        move.l  X:(R2),R0
        lsra    R0                      ; buf
        move.w  X:(R2+5),X0
        move.w  X0,N                    ; idx
        move.w  X:(R0+N),Y1             ; old
        move.w  Y0,X:(R0+N)             ; buf[idx] = x
        move.w  X:(R2+5),A
        move.w  #1,B
        add     B,A
        move.w  X:(R2+4),B              ; n
        cmp     B,A
        blt     med_idx
        clr     A
med_idx:
        move.w  A1,X:(R2+5)             ; idx + 1, mod n
        move.l  X:(R2+2),R1
        lsra    R1                      ; srt
        move.w  #-1,X0
med_find:
        inc.w   X0
        move.w  X:(R1)+,A
        cmp     Y1,A
        bne     med_find                ; X0 = i, R1 = &s[i + 1]
        move.w  Y0,A                    ; x
        move.w  Y1,B
        cmp     B,A
        ble     med_down
        move.w  X:(R2+4),B
        sub     X0,B
        move.w  B,Y1
        dec.w   Y1                      ; n - 1 - i
med_up:
        tst.w   Y1
        beq     med_put1
        move.w  X:(R1)+,B               ; s[i + 1]
        cmp     A,B
        bge     med_put2
        move.w  B,X:(R1-2)              ; s[i] = s[i + 1], i + 1
        dec.w   Y1
        bra     med_up
med_down:
        move.w  X:(R1)-,B
        move.w  X:(R1)-,B               ; R1 = &s[i - 1]
med_dn:
        tst.w   X0
        beq     med_put0
        move.w  X:(R1)-,B               ; s[i - 1]
        cmp     A,B
        ble     med_put3
        move.w  B,X:(R1+2)              ; s[i] = s[i - 1], i - 1
        dec.w   X0
        bra     med_dn
med_put0:
        move.w  Y0,X:(R1+1)
        bra     med_ret
med_put1:
        move.w  Y0,X:(R1-1)
        bra     med_ret
med_put2:
        move.w  Y0,X:(R1-2)
        bra     med_ret
med_put3:
        move.w  Y0,X:(R1+2)
med_ret:
        move.l  X:(R2+2),R1
        lsra    R1
        move.w  X:(R2+4),X0
        lsr.w   X0
        move.w  X0,N
        move.w  X:(R1+N),Y0             ; srt[n >> 1]
        rts
