; flib in DSP56800EF assembly (EFPU): bit-exact with src/c, which does the
; same operations in the same order (see include/flib.h). Assemble with
; dsc-as --cpu=56800ef.
;
; Calling convention of the LLVM toolchain: pointers in R2, R3, then A10
; (byte addresses: lsra makes word addresses); float arguments in A10,
; B10 (as 32-bit patterns), a 16-bit count in Y0; a float result in A10.
; C10, D10, R4, R5 are callee-saved; F0-F7 are all free.
;
; EFPU stores only have the X:(Rn+offset) form; loads also (Rn)+, (Rn)-.
;
; No branches inside DO loops: on the 56800EX chip such loops lost
; iterations or hung (toolchain docs/hardware-findings.md 14); a loop with
; branches counts in software (dec.w, bne).
;
; FSMADD Fa,Fb,Fd is Fd = Fa * Fb + Fd with the product rounded first,
; which is what C's a * b + c compiles to. c - a * b is a product and a
; subtraction here (FSNMSUB would give -0 where C gives +0).

        .text

; float dsp_dot_f32_asm(const float *x, const float *y, int16_t n)
dsp_dot_f32_asm:
        move.l  #0,A
        fspld   A10,F0                  ; s = 0
        tst.w   Y0
        ble     .dot_done
        lsra    R2
        lsra    R3
        do      Y0,.dot_end
        fsmld.l X:(R2)+,F1
        fsmld.l X:(R3)+,F2
        fsmadd  F1,F2,F0                ; s = x * y + s
.dot_end:
.dot_done:
        fspst   F0,A10
        rts

; void dsp_fir_f32_asm(dsp_fir_f32_t *f, const float *in, float *out, int16_t n)
; f: h (words 0-1), z (2-3), taps (4)
dsp_fir_f32_asm:
        tst.w   Y0
        ble     .fir_done
        lsra    R2
        lsra    R3
        move.l  A10,N
        lsra    N                       ; out
        move.w  X:(R2+4),Y1
        dec.w   Y1                      ; m = taps - 1
.fir_top:                               ; (a software loop: branches inside)
        move.l  X:(R2),R0
        lsra    R0                      ; h
        move.l  X:(R2+2),R1
        lsra    R1                      ; z
        fsmld.l X:(R3)+,F1              ; x
        fsmld.l X:(R0)+,F2
        fsmul   F2,F1,F0                ; s = h0 * x
        tst.w   Y1
        beq     .fir_store
        do      Y1,.fir_mac
        fsmld.l X:(R0)+,F2
        fsmld.l X:(R1)+,F3
        fsmadd  F2,F3,F0                ; s = h[j+1] * z[j] + s
.fir_mac:
        ; R1 = &z[m]: shift z[m-1..1] = z[m-2..0], then z[0] = x
        adda    #-2,R1,R1               ; &z[m-1]
        move.w  Y1,X0
        dec.w   X0
        tst.w   X0
        beq     .fir_z0
        do      X0,.fir_shift
        move.l  X:(R1-2),A
        move.l  A10,X:(R1)-
.fir_shift:
.fir_z0:
        fsmst.l F1,X:(R1+0)
.fir_store:
        fsmst.l F0,X:(N+0)
        adda    #2,N
        dec.w   Y0
        bne     .fir_top
.fir_done:
        rts

; void dsp_biquad_f32_asm(dsp_biquad_f32_t *s, const float *in, float *out, int16_t n)
; s: coef (words 0-1), state (2-3), sections (4)
dsp_biquad_f32_asm:
        tst.w   Y0
        ble     .bq_done
        lsra    R2
        lsra    R3
        move.l  A10,N
        lsra    N                       ; out
        move.w  X:(R2+4),Y1             ; sections
        do      Y0,.bq_end
        move.l  X:(R2),R0
        lsra    R0                      ; coef
        move.l  X:(R2+2),R1
        lsra    R1                      ; state
        fsmld.l X:(R3)+,F1              ; x
        do      Y1,.bq_sec
        fsmld.l X:(R0)+,F2              ; b0
        fsmld.l X:(R1),F3               ; z1
        fsmadd  F2,F1,F3                ; y = b0 x + z1
        fsmld.l X:(R0)+,F2              ; b1
        fsmld.l X:(R1+2),F4             ; z2
        fsmadd  F2,F1,F4                ; b1 x + z2
        fsmld.l X:(R0)+,F5              ; b2
        fsmld.l X:(R0)+,F2              ; a1
        fsmul   F2,F3,F6
        fssub   F4,F6,F4                ; z1 = b1 x + z2 - a1 y
        fsmst.l F4,X:(R1+0)
        adda    #2,R1
        fsmul   F5,F1,F4                ; b2 x
        fsmld.l X:(R0)+,F2              ; a2
        fsmul   F2,F3,F6
        fssub   F4,F6,F4                ; z2 = b2 x - a2 y
        fsmst.l F4,X:(R1+0)
        adda    #2,R1
        fsfld   F3,F1                   ; x = y
.bq_sec:
        fsmst.l F1,X:(N+0)
        adda    #2,N
.bq_end:
.bq_done:
        rts

; float dsp_lpf1_f32_asm(float *y, float k, float x)
dsp_lpf1_f32_asm:
        lsra    R2
        fspld   A10,F0                  ; k
        fspld   B10,F1                  ; x
        fsmld.l X:(R2),F2               ; y
        fssub   F1,F2,F1                ; d = x - y
        fsmadd  F0,F1,F2                ; y = k d + y
        fsmst.l F2,X:(R2+0)
        fspst   F2,A10
        rts

; void dsp_sincos_f32_asm(float theta, f32_sincos_t *out)
; fold to -pi/2 .. pi/2, then the Taylor polynomials of src/c/math.c
dsp_sincos_f32_asm:
        lsra    R2
        fspld   A10,F0                  ; x = theta
        move.l  #$3f800000,B
        fspld   B10,F7                  ; cs = 1
        move.l  #$3fc90fdb,B
        fspld   B10,F1                  ; pi/2
        fscmpgt F0,F1
        beq     .sc_notpos              ; x <= pi/2
        move.l  #$40490fdb,B
        fspld   B10,F1
        fssub   F1,F0,F0                ; x = pi - x
        fsneg   F7,F7                   ; cs = -1
        bra     .sc_poly
.sc_notpos:
        fsneg   F1,F1                   ; -pi/2
        fscmplt F0,F1
        bge     .sc_poly                ; x >= -pi/2
        move.l  #$c0490fdb,B
        fspld   B10,F1
        fssub   F1,F0,F0                ; x = -pi - x
        fsneg   F7,F7
.sc_poly:
        fsmul   F0,F0,F1                ; x2
        ; s = ((((S11 x2 + S9) x2 + S7) x2 + S5) x2 + S3) x2; s = s x + x
        move.l  #$b2d7322b,B
        fspld   B10,F3                  ; S11
        move.l  #$3638ef1d,B
        fspld   B10,F2                  ; S9
        fsmadd  F3,F1,F2
        move.l  #$b9500d01,B
        fspld   B10,F3                  ; S7
        fsmadd  F2,F1,F3
        move.l  #$3c088889,B
        fspld   B10,F2                  ; S5
        fsmadd  F3,F1,F2
        move.l  #$be2aaaab,B
        fspld   B10,F3                  ; S3
        fsmadd  F2,F1,F3
        fsmul   F3,F1,F3
        fsfld   F0,F2
        fsmadd  F3,F0,F2                ; sin
        fsmst.l F2,X:(R2+0)
        ; c = (((((C12 x2 + C10) x2 + C8) x2 + C6) x2 + C4) x2 + C2) x2 + 1
        move.l  #$310f76c8,B
        fspld   B10,F3                  ; C12
        move.l  #$b493f27e,B
        fspld   B10,F2                  ; C10
        fsmadd  F3,F1,F2
        move.l  #$37d00d01,B
        fspld   B10,F3                  ; C8
        fsmadd  F2,F1,F3
        move.l  #$bab60b61,B
        fspld   B10,F2                  ; C6
        fsmadd  F3,F1,F2
        move.l  #$3d2aaaab,B
        fspld   B10,F3                  ; C4
        fsmadd  F2,F1,F3
        move.l  #$bf000000,B
        fspld   B10,F2                  ; C2
        fsmadd  F3,F1,F2
        move.l  #$3f800000,B
        fspld   B10,F3
        fsmadd  F2,F1,F3                ; c
        fsmul   F3,F7,F3                ; cos = c cs
        fsmst.l F3,X:(R2+2)
        rts

; void mc_clarke_f32_asm(const f32_3ph_t *in, f32_2ph_t *out)
mc_clarke_f32_asm:
        lsra    R2
        lsra    R3
        fsmld.l X:(R2),F0               ; a
        fsmld.l X:(R2+2),F1             ; b
        fsadd   F1,F1,F1                ; t = b + b
        fsadd   F0,F1,F1                ; t = a + t
        move.l  #$3f13cd3a,A
        fspld   A10,F2                  ; 1/sqrt 3
        fsmul   F1,F2,F1
        fsmst.l F0,X:(R3+0)
        fsmst.l F1,X:(R3+2)
        rts

; void mc_park_f32_asm(const f32_2ph_t *in, const f32_sincos_t *sc, f32_dq_t *out)
mc_park_f32_asm:
        lsra    R2
        lsra    R3
        move.l  A10,R0
        lsra    R0
        fsmld.l X:(R2),F0               ; alpha
        fsmld.l X:(R2+2),F1             ; beta
        fsmld.l X:(R3),F2               ; sin
        fsmld.l X:(R3+2),F3             ; cos
        fsmul   F0,F3,F4                ; d = alpha cos
        fsmadd  F1,F2,F4                ; d = beta sin + d
        fsmul   F1,F3,F5                ; q = beta cos
        fsmul   F0,F2,F6
        fssub   F5,F6,F5                ; q = q - alpha sin
        fsmst.l F4,X:(R0+0)
        fsmst.l F5,X:(R0+2)
        rts

; void mc_park_inv_f32_asm(const f32_dq_t *in, const f32_sincos_t *sc, f32_2ph_t *out)
mc_park_inv_f32_asm:
        lsra    R2
        lsra    R3
        move.l  A10,R0
        lsra    R0
        fsmld.l X:(R2),F0               ; d
        fsmld.l X:(R2+2),F1             ; q
        fsmld.l X:(R3),F2               ; sin
        fsmld.l X:(R3+2),F3             ; cos
        fsmul   F0,F3,F4                ; a = d cos
        fsmul   F1,F2,F6
        fssub   F4,F6,F4                ; a = a - q sin
        fsmul   F0,F2,F5                ; b = d sin
        fsmadd  F1,F3,F5                ; b = q cos + b
        fsmst.l F4,X:(R0+0)
        fsmst.l F5,X:(R0+2)
        rts

; void mc_svm_f32_asm(const f32_2ph_t *v, f32_3ph_t *duty)
mc_svm_f32_asm:
        lsra    R2
        lsra    R3
        fsmld.l X:(R2),F0               ; va = alpha
        move.l  #$bf000000,A
        fspld   A10,F7                  ; -0.5
        fsmul   F7,F0,F1                ; h = -0.5 va
        fsmld.l X:(R2+2),F2             ; beta
        move.l  #$3f5db3d7,A
        fspld   A10,F3                  ; sqrt3 / 2
        fsmul   F3,F2,F3                ; s
        fsadd   F1,F3,F2                ; vb = h + s
        fssub   F1,F3,F1                ; vc = h - s
        fsmax   F0,F2,F3
        fsmax   F3,F1,F3                ; mx
        fsmin   F0,F2,F4
        fsmin   F4,F1,F4                ; mn
        fsadd   F3,F4,F3                ; off = mx + mn
        fsneg   F7,F6                   ; 0.5
        fsmul   F3,F6,F3
        fssub   F6,F3,F3                ; off = 0.5 - off 0.5
        move.l  #0,A
        fspld   A10,F5                  ; 0
        move.l  #$3f800000,A
        fspld   A10,F4                  ; 1
        fsadd   F0,F3,F0
        fsmax   F0,F5,F0
        fsmin   F0,F4,F0
        fsmst.l F0,X:(R3+0)
        fsadd   F2,F3,F2
        fsmax   F2,F5,F2
        fsmin   F2,F4,F2
        fsmst.l F2,X:(R3+2)
        fsadd   F1,F3,F1
        fsmax   F1,F5,F1
        fsmin   F1,F4,F1
        fsmst.l F1,X:(R3+4)
        rts

; float mc_pi_f32_asm(mc_pi_f32_t *c, float e)
; c: kp (0), ki (2), lo (4), hi (6), i (8)
mc_pi_f32_asm:
        lsra    R2
        fspld   A10,F0                  ; e
        fsmld.l X:(R2+2),F1             ; ki
        fsmld.l X:(R2+8),F2             ; i
        fsmadd  F1,F0,F2                ; i = ki e + i
        fsmld.l X:(R2+4),F3             ; lo
        fsmld.l X:(R2+6),F4             ; hi
        fsmax   F2,F3,F2
        fsmin   F2,F4,F2
        fsmst.l F2,X:(R2+8)
        fsmld.l X:(R2),F1               ; kp
        fsmadd  F1,F0,F2                ; u = kp e + i
        fsmax   F2,F3,F2
        fsmin   F2,F4,F2
        fspst   F2,A10
        rts

; float pc_2p2z_f32_asm(pc_2p2z_f32_t *c, float e)
; c: b0 b1 b2 a1 a2 (0..8), lo (10), hi (12), e1 (14), e2 (16), u1 (18), u2 (20)
pc_2p2z_f32_asm:
        lsra    R2
        fspld   A10,F0                  ; e
        fsmld.l X:(R2),F1
        fsmul   F1,F0,F2                ; u = b0 e
        fsmld.l X:(R2+2),F1
        fsmld.l X:(R2+14),F3            ; e1
        fsmadd  F1,F3,F2                ; u = b1 e1 + u
        fsmld.l X:(R2+4),F1
        fsmld.l X:(R2+16),F4            ; e2
        fsmadd  F1,F4,F2                ; u = b2 e2 + u
        fsmld.l X:(R2+6),F1
        fsmld.l X:(R2+18),F5            ; u1
        fsmul   F1,F5,F6
        fssub   F2,F6,F2                ; u = u - a1 u1
        fsmld.l X:(R2+8),F1
        fsmld.l X:(R2+20),F6            ; u2
        fsmul   F1,F6,F6
        fssub   F2,F6,F2                ; u = u - a2 u2
        fsmld.l X:(R2+10),F1
        fsmax   F2,F1,F2
        fsmld.l X:(R2+12),F1
        fsmin   F2,F1,F2                ; clamp
        fsmst.l F3,X:(R2+16)            ; e2 = e1
        fsmst.l F0,X:(R2+14)            ; e1 = e
        fsmst.l F5,X:(R2+20)            ; u2 = u1
        fsmst.l F2,X:(R2+18)            ; u1 = u
        fspst   F2,A10
        rts

; float dsp_pid_f32_asm(dsp_pid_f32_t *p, float e)
; p: kp (0), ki (2), kd (4), c (6), lo (8), hi (10), i (12), d (14), e1 (16)
dsp_pid_f32_asm:
        lsra    R2
        fspld   A10,F0                  ; e
        fsmld.l X:(R2+2),F1             ; ki
        fsmld.l X:(R2+12),F2            ; i
        fsmadd  F1,F0,F2                ; i = ki e + i
        fsmld.l X:(R2+8),F3             ; lo
        fsmld.l X:(R2+10),F4            ; hi
        fsmax   F2,F3,F2
        fsmin   F2,F4,F2
        fsmst.l F2,X:(R2+12)
        fsmld.l X:(R2+16),F1            ; e1
        fssub   F0,F1,F1                ; dd = e - e1
        fsmst.l F0,X:(R2+16)
        fsmld.l X:(R2+6),F5             ; c
        fsmld.l X:(R2+14),F6            ; d
        fsmul   F5,F6,F6                ; d = c d
        fsmld.l X:(R2+4),F5             ; kd
        fsmadd  F5,F1,F6                ; d = kd dd + d
        fsmst.l F6,X:(R2+14)
        fsmld.l X:(R2+0),F5             ; kp
        fsmadd  F5,F0,F2                ; u = kp e + i
        fsadd   F2,F6,F2                ; u = u + d
        fsmax   F2,F3,F2
        fsmin   F2,F4,F2
        fspst   F2,A10
        rts

; float mc_mtpa_f32_asm(float k, float iq)
mc_mtpa_f32_asm:
        fspld   A10,F0                  ; k
        fspld   B10,F1                  ; iq
        fsmul   F0,F0,F2                ; t = k k
        fsmadd  F1,F1,F2                ; t = iq iq + t (>= +0)
        fssqrt  F2,F2
        fssub   F0,F2,F0                ; k - sqrt t
        fspst   F0,A10
        rts

; float mc_fw_f32_asm(mc_fw_f32_t *f, const f32_dq_t *u)
; f: pi (words 0-9), ulim (10). Ends in mc_pi_f32_asm(&f->pi, ulim - |u|).
mc_fw_f32_asm:
        lsra    R3
        fsmld.l X:(R3+0),F0             ; u.d
        fsmld.l X:(R3+2),F1             ; u.q
        fsmul   F0,F0,F2
        fsmadd  F1,F1,F2                ; |u|^2
        fssqrt  F2,F2
        tfra    R2,R0
        lsra    R0
        fsmld.l X:(R0+10),F3            ; ulim
        fssub   F3,F2,F3
        fspst   F3,A10                  ; e
        bra     mc_pi_f32_asm

; float dsp_goertzel_f32_asm(const float *x, int16_t n, float coef)
dsp_goertzel_f32_asm:
        fspld   A10,F0                  ; coef
        move.l  #0,A
        fspld   A10,F1                  ; s1
        fspld   A10,F2                  ; s2
        tst.w   Y0
        ble     .gz_end
        lsra    R2
        do      Y0,.gz_loop
        fsmld.l X:(R2)+,F3              ; x
        fsmadd  F0,F1,F3                ; s = coef s1 + x
        fssub   F3,F2,F3                ; s = s - s2
        fsfld   F1,F2                   ; s2 = s1
        fsfld   F3,F1                   ; s1 = s
.gz_loop:
.gz_end:
        fsmul   F1,F1,F3                ; p = s1 s1
        fsmadd  F2,F2,F3                ; p = s2 s2 + p
        fsmul   F0,F1,F4                ; c = coef s1
        fsmul   F4,F2,F4
        fssub   F3,F4,F3                ; p - c s2
        fspst   F3,A10
        rts

; float dsp_lms_f32_asm(dsp_lms_f32_t *s, float x, float d)
; s: w (words 0-1), z (2-3), taps (4), mu (6). The history shift runs
; forward with the previous value in F2 (the same as C's backward copy).
dsp_lms_f32_asm:
        lsra    R2
        fspld   A10,F2                  ; x: goes into z[0]
        fspld   B10,F1                  ; d
        move.l  X:(R2+2),R1
        lsra    R1                      ; z
        move.l  X:(R2),R3
        lsra    R3                      ; w
        move.w  X:(R2+4),Y0             ; taps
        tfra    R1,R0
        do      Y0,.lms_shift
        fsmld.l X:(R0),F3
        fsmst.l F2,X:(R0+0)
        adda    #2,R0
        fsfld   F3,F2
.lms_shift:
        move.l  #0,A
        fspld   A10,F6                  ; y
        tfra    R1,R0
        tfra    R3,N
        do      Y0,.lms_fir
        fsmld.l X:(R3)+,F4              ; w
        fsmld.l X:(R0)+,F5              ; z
        fsmadd  F4,F5,F6                ; y = w z + y
.lms_fir:
        fssub   F1,F6,F1                ; e = d - y
        fsmld.l X:(R2+6),F7
        fsmul   F7,F1,F7                ; g = mu e
        tfra    R1,R0
        tfra    N,R3
        do      Y0,.lms_upd
        fsmld.l X:(R0)+,F4              ; z
        fsmld.l X:(R3),F5               ; w
        fsmadd  F7,F4,F5                ; w = g z + w
        fsmst.l F5,X:(R3+0)
        adda    #2,R3
.lms_upd:
        fspst   F1,A10
        rts

; float pc_3p3z_f32_asm(pc_3p3z_f32_t *c, float e)
; c: b0..b3 a1..a3 (0..12), lo (14), hi (16), e1 e2 e3 (18..22), u1 u2 u3 (24..28)
pc_3p3z_f32_asm:
        lsra    R2
        fspld   A10,F0                  ; e
        fsmld.l X:(R2+0),F1
        fsmul   F1,F0,F2                ; u = b0 e
        fsmld.l X:(R2+2),F1
        fsmld.l X:(R2+18),F3            ; e1
        fsmadd  F1,F3,F2
        fsmld.l X:(R2+4),F1
        fsmld.l X:(R2+20),F4            ; e2
        fsmadd  F1,F4,F2
        fsmld.l X:(R2+6),F1
        fsmld.l X:(R2+22),F5            ; e3
        fsmadd  F1,F5,F2
        fsmld.l X:(R2+8),F1
        fsmld.l X:(R2+24),F5            ; u1
        fsmul   F1,F5,F6
        fssub   F2,F6,F2                ; u - a1 u1
        fsmld.l X:(R2+10),F1
        fsmld.l X:(R2+26),F6            ; u2
        fsmul   F1,F6,F7
        fssub   F2,F7,F2                ; u - a2 u2
        fsmld.l X:(R2+12),F1
        fsmld.l X:(R2+28),F7            ; u3
        fsmul   F1,F7,F7
        fssub   F2,F7,F2                ; u - a3 u3
        fsmld.l X:(R2+14),F1
        fsmax   F2,F1,F2
        fsmld.l X:(R2+16),F1
        fsmin   F2,F1,F2                ; clamp
        fsmst.l F4,X:(R2+22)            ; e3 = e2
        fsmst.l F3,X:(R2+20)            ; e2 = e1
        fsmst.l F0,X:(R2+18)            ; e1 = e
        fsmst.l F6,X:(R2+28)            ; u3 = u2
        fsmst.l F5,X:(R2+26)            ; u2 = u1
        fsmst.l F2,X:(R2+24)            ; u1 = u
        fspst   F2,A10
        rts

; float pc_rms_f32_asm(float *ms, float k, float x)
pc_rms_f32_asm:
        lsra    R2
        fspld   A10,F0                  ; k
        fspld   B10,F1                  ; x
        fsmul   F1,F1,F1                ; sq = x x
        fsmld.l X:(R2),F2               ; ms
        fssub   F1,F2,F1                ; d = sq - ms
        fsmadd  F0,F1,F2                ; ms = k d + ms (>= 0)
        fsmst.l F2,X:(R2+0)
        fssqrt  F2,F2
        fspst   F2,A10
        rts

; void mc_pll_f32_asm(mc_pll_f32_t *p, const f32_2ph_t *v)
; p: pi (kp 0, ki 2, lo 4, hi 6, i 8), theta (10), w (12)
mc_pll_f32_asm:
        lsra    R2
        lsra    R3
        fsmld.l X:(R2+10),F0            ; theta
        jsr     .pll_sincos             ; F2 sin, F3 cos
        fsmld.l X:(R3+2),F4             ; beta
        fsmul   F4,F3,F5                ; err = beta cos
        fsmld.l X:(R3),F4               ; alpha
        fsmul   F4,F2,F6
        fssub   F5,F6,F0                ; err = err - alpha sin
        fsmld.l X:(R2+2),F1             ; ki
        fsmld.l X:(R2+8),F2             ; i
        fsmadd  F1,F0,F2                ; i = ki e + i
        fsmld.l X:(R2+4),F3             ; lo
        fsmld.l X:(R2+6),F4             ; hi
        fsmax   F2,F3,F2
        fsmin   F2,F4,F2
        fsmst.l F2,X:(R2+8)
        fsmld.l X:(R2),F1               ; kp
        fsmadd  F1,F0,F2                ; w = kp e + i
        fsmax   F2,F3,F2
        fsmin   F2,F4,F2
        fsmst.l F2,X:(R2+12)
        fsmld.l X:(R2+10),F0
        fsadd   F0,F2,F0                ; th = theta + w
        move.l  #$40490fdb,B
        fspld   B10,F1                  ; pi
        fscmpgt F0,F1
        beq     .pll_neg                ; th <= pi
        move.l  #$40c90fdb,B
        fspld   B10,F1
        fssub   F0,F1,F0                ; th - 2 pi
        bra     .pll_st
.pll_neg:
        fsneg   F1,F1
        fscmplt F0,F1
        bge     .pll_st                 ; th >= -pi
        move.l  #$40c90fdb,B
        fspld   B10,F1
        fsadd   F0,F1,F0                ; th + 2 pi
.pll_st:
        fsmst.l F0,X:(R2+10)
        rts

; x in F0 -> sin in F2, cos in F3 (dsp_sincos_f32_asm without the
; stores); F1, F4, F5, F7, B are clobbered
.pll_sincos:
        move.l  #$3f800000,B
        fspld   B10,F7                  ; cs = 1
        move.l  #$3fc90fdb,B
        fspld   B10,F1                  ; pi/2
        fscmpgt F0,F1
        beq     .ps_notpos              ; x <= pi/2
        move.l  #$40490fdb,B
        fspld   B10,F1
        fssub   F1,F0,F0                ; x = pi - x
        fsneg   F7,F7                   ; cs = -1
        bra     .ps_poly
.ps_notpos:
        fsneg   F1,F1                   ; -pi/2
        fscmplt F0,F1
        bge     .ps_poly                ; x >= -pi/2
        move.l  #$c0490fdb,B
        fspld   B10,F1
        fssub   F1,F0,F0                ; x = -pi - x
        fsneg   F7,F7
.ps_poly:
        fsmul   F0,F0,F1                ; x2
        ; s = ((((S11 x2 + S9) x2 + S7) x2 + S5) x2 + S3) x2; s = s x + x
        move.l  #$b2d7322b,B
        fspld   B10,F3                  ; S11
        move.l  #$3638ef1d,B
        fspld   B10,F2                  ; S9
        fsmadd  F3,F1,F2
        move.l  #$b9500d01,B
        fspld   B10,F3                  ; S7
        fsmadd  F2,F1,F3
        move.l  #$3c088889,B
        fspld   B10,F2                  ; S5
        fsmadd  F3,F1,F2
        move.l  #$be2aaaab,B
        fspld   B10,F3                  ; S3
        fsmadd  F2,F1,F3
        fsmul   F3,F1,F3
        fsfld   F0,F2
        fsmadd  F3,F0,F2                ; sin
        ; c = (((((C12 x2 + C10) x2 + C8) x2 + C6) x2 + C4) x2 + C2) x2 + 1
        move.l  #$310f76c8,B
        fspld   B10,F5                  ; C12
        move.l  #$b493f27e,B
        fspld   B10,F4                  ; C10
        fsmadd  F5,F1,F4
        move.l  #$37d00d01,B
        fspld   B10,F5                  ; C8
        fsmadd  F4,F1,F5
        move.l  #$bab60b61,B
        fspld   B10,F4                  ; C6
        fsmadd  F5,F1,F4
        move.l  #$3d2aaaab,B
        fspld   B10,F5                  ; C4
        fsmadd  F4,F1,F5
        move.l  #$bf000000,B
        fspld   B10,F4                  ; C2
        fsmadd  F5,F1,F4
        move.l  #$3f800000,B
        fspld   B10,F5
        fsmadd  F4,F1,F5                ; c
        fsmul   F5,F7,F3                ; cos = c cs
        rts

; float dsp_atan2_f32_asm(float y, float x)
; the fold and series of src/c/math.c; the series as fused multiply-adds
; with the constants negated where C subtracts (the same rounding)
dsp_atan2_f32_asm:
        fspld   A10,F0                  ; y
        fspld   B10,F1                  ; x
        clr     A
        fspld   A10,F7                  ; 0
        fsfld   F0,F2
        fscmplt F0,F7
        bge     .at_ay
        fsneg   F0,F2                   ; ay = -y
.at_ay:
        fsfld   F1,F3
        fscmplt F1,F7
        bge     .at_ax
        fsneg   F1,F3                   ; ax = -x
.at_ax:
        fscmpeq F3,F7
        bne     .at_go
        fscmpeq F2,F7
        bne     .at_go
        rts                             ; atan2(0, 0) = 0 (A is 0)
.at_go:
        move.w  #0,Y1                   ; swap
        fscmpgt F2,F3
        beq     .at_noswap              ; ay <= ax
        move.w  #1,Y1
        fsdiv   F3,F2,F4                ; z = ax / ay
        bra     .at_z
.at_noswap:
        fsdiv   F2,F3,F4                ; z = ay / ax
.at_z:
        fsfld   F7,F6                   ; base = 0
        move.l  #$3ed413cd,A
        fspld   A10,F5                  ; tan(pi/8)
        fscmpgt F4,F5
        beq     .at_poly
        move.l  #$3f800000,A
        fspld   A10,F5                  ; 1
        fssub   F4,F5,F2                ; z - 1
        fsadd   F4,F5,F3                ; z + 1
        fsdiv   F2,F3,F4
        move.l  #$3f490fdb,A
        fspld   A10,F6                  ; base = pi/4
.at_poly:
        fsmul   F4,F4,F5                ; z2
        move.l  #$bd888889,A
        fspld   A10,F2                  ; -1/15
        move.l  #$3d9d89d9,A
        fspld   A10,F3                  ; 1/13
        fsmadd  F2,F5,F3
        move.l  #$bdba2e8c,A
        fspld   A10,F2                  ; -1/11
        fsmadd  F3,F5,F2
        move.l  #$3de38e39,A
        fspld   A10,F3                  ; 1/9
        fsmadd  F2,F5,F3
        move.l  #$be124925,A
        fspld   A10,F2                  ; -1/7
        fsmadd  F3,F5,F2
        move.l  #$3e4ccccd,A
        fspld   A10,F3                  ; 1/5
        fsmadd  F2,F5,F3
        move.l  #$beaaaaab,A
        fspld   A10,F2                  ; -1/3
        fsmadd  F3,F5,F2
        fsmul   F2,F5,F2                ; p = p z2
        fsfld   F4,F3
        fsmadd  F2,F4,F3                ; a = p z + z
        fsadd   F6,F3,F3                ; a = base + a
        tst.w   Y1
        beq     .at_x
        move.l  #$3fc90fdb,A
        fspld   A10,F2
        fssub   F2,F3,F3                ; a = pi/2 - a
.at_x:
        fscmplt F1,F7
        bge     .at_y
        move.l  #$40490fdb,A
        fspld   A10,F2
        fssub   F2,F3,F3                ; a = pi - a
.at_y:
        fscmplt F0,F7
        bge     .at_ret
        fsneg   F3,F3
.at_ret:
        fspst   F3,A10
        rts

; float mc_bemf_f32_asm(mc_bemf_f32_t *o)
; o: pid (0), piq (10), ki (20), ku (22), w (24), i (26), u (30), iest (34),
; e (38); ends in dsp_atan2_f32_asm(-e.d, e.q)
mc_bemf_f32_asm:
        lsra    R2
        fsmld.l X:(R2+34),F6            ; iest.d
        fsmld.l X:(R2+26),F0
        fssub   F6,F0,F0                ; iest.d - i.d
        fsmld.l X:(R2+2),F1          ; pid.ki
        fsmld.l X:(R2+8),F2          ; pid.i
        fsmadd  F1,F0,F2                ; i = ki e + i
        fsmld.l X:(R2+4),F3          ; lo
        fsmld.l X:(R2+6),F4          ; hi
        fsmax   F2,F3,F2
        fsmin   F2,F4,F2
        fsmst.l F2,X:(R2+8)
        fsmld.l X:(R2+0),F1           ; kp
        fsmadd  F1,F0,F2                ; kp e + i
        fsmax   F2,F3,F2
        fsmin   F2,F4,F2
        fsmst.l F2,X:(R2+38)            ; e.d
        fsfld   F2,F5
        fsmld.l X:(R2+36),F7            ; iest.q
        fsmld.l X:(R2+28),F0
        fssub   F7,F0,F0                ; iest.q - i.q
        fsmld.l X:(R2+12),F1          ; piq.ki
        fsmld.l X:(R2+18),F2          ; piq.i
        fsmadd  F1,F0,F2                ; i = ki e + i
        fsmld.l X:(R2+14),F3          ; lo
        fsmld.l X:(R2+16),F4          ; hi
        fsmax   F2,F3,F2
        fsmin   F2,F4,F2
        fsmst.l F2,X:(R2+18)
        fsmld.l X:(R2+10),F1           ; kp
        fsmadd  F1,F0,F2                ; kp e + i
        fsmax   F2,F3,F2
        fsmin   F2,F4,F2
        fsmst.l F2,X:(R2+40)            ; e.q
        fsmld.l X:(R2+20),F0            ; ki
        fsmld.l X:(R2+22),F1            ; ku
        fsmul   F0,F6,F3                ; d = ki iest.d
        fsmld.l X:(R2+30),F4
        fssub   F4,F5,F4                ; u.d - e.d
        fsmadd  F1,F4,F3                ; d = ku (u.d - e.d) + d
        fsmld.l X:(R2+24),F4            ; w
        fsmadd  F4,F7,F3                ; d = w iest.q + d
        fsmul   F0,F7,F0                ; q = ki iest.q
        fsmld.l X:(R2+32),F7
        fssub   F7,F2,F7                ; u.q - e.q
        fsmadd  F1,F7,F0                ; q = ku (u.q - e.q) + q
        fsmul   F4,F6,F4
        fssub   F0,F4,F0                ; q = q - w iest.d
        fsmst.l F3,X:(R2+34)
        fsmst.l F0,X:(R2+36)
        fsneg   F5,F5
        fspst   F5,A10                  ; y = -e.d
        fspst   F2,B10                  ; x = e.q
        jmp     dsp_atan2_f32_asm

; float pc_mppt_po_f32_asm(pc_mppt_f32_t *m, float v, float i)
; m: vref (0), step (2), vmin (4), vmax (6), pprev (8), vprev (10)
pc_mppt_po_f32_asm:
        lsra    R2
        fspld   A10,F0                  ; v
        fspld   B10,F1                  ; i
        fsmul   F0,F1,F1                ; p = v i
        fsmld.l X:(R2+8),F2
        fssub   F1,F2,F2                ; dp = p - pprev
        fsmld.l X:(R2+10),F3
        fssub   F0,F3,F3                ; dv = v - vprev
        fsmst.l F1,X:(R2+8)
        fsmst.l F0,X:(R2+10)
        fsmld.l X:(R2),F4               ; vref
        clr     A
        fspld   A10,F7                  ; 0
        fscmpeq F2,F7
        beq     .mp_clamp               ; dp == 0: hold
        move.w  #0,Y0
        fscmpgt F2,F7
        beq     .mp_dv
        move.w  #1,Y0                   ; dp > 0
.mp_dv:
        move.w  #0,Y1
        fscmpgt F3,F7
        beq     .mp_dir
        move.w  #1,Y1                   ; dv > 0
.mp_dir:
        fsmld.l X:(R2+2),F5             ; step
        cmp.w   Y0,Y1
        bne     .mp_down
        fsadd   F4,F5,F4                ; vref + step
        bra     .mp_clamp
.mp_down:
        fssub   F4,F5,F4                ; vref - step
.mp_clamp:
        fsmld.l X:(R2+4),F5
        fsmax   F4,F5,F4
        fsmld.l X:(R2+6),F5
        fsmin   F4,F5,F4
        fsmst.l F4,X:(R2)
        fspst   F4,A10
        rts

; float mc_smo_f32_asm(mc_smo_f32_t *o, const f32_2ph_t *v, const f32_2ph_t *i)
; o: kv (0), kr (2), k (4), phi (6), kf (8), iest (10), z (14), e (18).
; One axis per call of .smo_ax: R1 = o (+2 for beta), R3 = &v, R0 = &i
; of that axis; returns e in F0, keeps F7.
mc_smo_f32_asm:
        lsra    R2
        lsra    R3
        move.l  A10,R0
        lsra    R0
        tfra    R2,R1
        jsr     .smo_ax
        fsfld   F0,F7                   ; ea
        adda    #2,R2,R1
        adda    #2,R3
        adda    #2,R0
        jsr     .smo_ax                 ; eb
        fsneg   F7,F7
        fspst   F7,A10                  ; y = -ea
        fspst   F0,B10                  ; x = eb
        jmp     dsp_atan2_f32_asm
.smo_ax:
        fsmld.l X:(R1+10),F0            ; iest
        fsmld.l X:(R0),F1               ; i
        fssub   F0,F1,F1                ; d = iest - i
        fsmld.l X:(R2+6),F2             ; phi
        fsdiv   F1,F2,F1                ; r = d / phi
        move.l  #$bf800000,B
        fspld   B10,F2                  ; -1
        fsmax   F1,F2,F1
        fsneg   F2,F2                   ; 1
        fsmin   F1,F2,F1
        fsmld.l X:(R2+4),F2             ; k
        fsmul   F2,F1,F1                ; zz = k r
        fsmld.l X:(R3),F2               ; v
        fssub   F2,F1,F2                ; v - zz
        fsmld.l X:(R2),F3               ; kv
        fsmul   F3,F2,F2                ; n
        fsmld.l X:(R2+2),F3             ; kr
        fsmul   F3,F0,F3                ; m = kr iest
        fsadd   F0,F2,F0                ; iest + n
        fssub   F0,F3,F0                ; - m
        fsmst.l F0,X:(R1+10)
        fsmst.l F1,X:(R1+14)            ; z = zz
        fsmld.l X:(R1+18),F0            ; e
        fssub   F1,F0,F2                ; zz - e
        fsmld.l X:(R2+8),F3             ; kf
        fsmadd  F3,F2,F0                ; e = kf (zz - e) + e
        fsmst.l F0,X:(R1+18)
        rts

; ---- the CORDIC engine (src/c/cordic.c) ----
; Both write CDC last with SRTZ clear: a CZ write starts nothing.

; void dsp_sincos_crd_f32_asm(float theta, f32_sincos_t *out)
; rotate (1/Kn, 0) by theta / pi in Q5.27, folded to -1/2 .. 1/2
dsp_sincos_crd_f32_asm:
        lsra    R2
        fspld   A10,F0                  ; theta
        move.l  #$4c22f983,A
        fspld   A10,F1                  ; 2^27 / pi
        fsmul   F0,F1,F0
        fsctsiz F0,F0
        fspst   F0,B10                  ; z
        move.l  #$04DBA76D,A
        crdpld  A10,CX                  ; 1 / Kn
        clr     A
        crdpld  A10,CY
        move.w  #0,Y1                   ; cos sign
        move.l  #$04000000,A            ; 1/2
        cmp.l   A,B
        ble     .scc_notpos
        asl     A
        sub     B,A                     ; z = 1 - z
        tfr     A,B
        move.w  #1,Y1
        bra     .scc_run
.scc_notpos:
        neg     A
        cmp.l   A,B
        bge     .scc_run
        asl     A
        sub     B,A                     ; z = -1 - z
        tfr     A,B
        move.w  #1,Y1
.scc_run:
        crdpld  B10,CZ
        move.l  #$1801,A                ; rotation, 24 iterations, start
        crdpld  A10,CDC
        move.l  #$32000000,A
        fspld   A10,F2                  ; 2^-27
        crdpst  CY,A10                  ; waits for the run
        fspld   A10,F0
        fscfsi  F0,F0
        fsmul   F0,F2,F0
        crdpst  CX,A10
        tst.w   Y1
        beq     .scc_cos
        neg     A
.scc_cos:
        fspld   A10,F1
        fscfsi  F1,F1
        fsmul   F1,F2,F1
        fsmst.l F0,X:(R2+0)
        fsmst.l F1,X:(R2+2)
        rts

; float dsp_atan2_crd_f32_asm(float y, float x, float *mag)
; scale by a power of 2 to the larger in 0.5 .. 1, Q5.27, fold the left
; half plane, then a vectoring run
dsp_atan2_crd_f32_asm:
        fspld   A10,F0                  ; y
        fspld   B10,F1                  ; x
        fsabs   F0,F2
        fsabs   F1,F3
        fsmax   F2,F3,F2
        fspst   F2,A10
        move.l  #$7F800000,B
        and.l   B,A                     ; m: the larger exponent field
        tst.l   A
        beq     .ac_zero
        move.l  #$7E800000,B
        sub     A,B
        fspld   B10,F2                  ; s = 2^(126 - e)
        move.l  #$00800000,B
        add     B,A
        fspld   A10,F7                  ; 1 / s
        move.l  #$4d000000,A
        fspld   A10,F3                  ; 2^27
        fsmul   F0,F2,F0
        fsmul   F1,F2,F1
        fsmul   F0,F3,F0
        fsmul   F1,F3,F1
        fsctsiz F0,F0
        fsctsiz F1,F1
        fspst   F0,B10                  ; cy
        fspst   F1,A10                  ; cx
        crdpld  B10,CY
        move.w  #0,Y1                   ; right half plane
        tst.l   A
        bge     .ac_right
        neg     A                       ; atan2(y, -x) = +-pi - atan2(y, x)
        move.w  #1,Y1
        tst.l   B
        bge     .ac_right
        move.w  #-1,Y1
.ac_right:
        crdpld  A10,CX
        clr     A
        crdpld  A10,CZ
        move.l  #$3801,A                ; vectoring, 24 iterations, start
        crdpld  A10,CDC
        move.l  #$32c90fdb,A
        fspld   A10,F5                  ; pi / 2^27
        crdpst  CZ,A10                  ; waits for the run
        tst.w   Y1
        beq     .ac_angle
        neg     A
        move.l  #$08000000,B
        tst.w   Y1
        bgt     .ac_add
        neg     B
.ac_add:
        add     B,A
.ac_angle:
        fspld   A10,F0
        fscfsi  F0,F0
        fsmul   F0,F5,F0
        move.l  R2,B
        tst.l   B
        beq     .ac_ret
        lsra    R2
        crdpst  CX,B10
        fspld   B10,F1
        fscfsi  F1,F1
        move.l  #$319b74ee,B
        fspld   B10,F2                  ; 1 / (Kn 2^27)
        fsmul   F1,F2,F1
        fsmul   F1,F7,F1
        fsmst.l F1,X:(R2+0)
.ac_ret:
        fspst   F0,A10
        rts
.ac_zero:
        move.l  R2,B                    ; A = 0: the result and *mag
        tst.l   B
        beq     .ac_ret0
        lsra    R2
        move.l  A10,X:(R2)
.ac_ret0:
        rts
