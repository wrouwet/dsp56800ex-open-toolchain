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
