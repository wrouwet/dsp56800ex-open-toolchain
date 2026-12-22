; flib filters, batch 2, in DSP56800EF assembly (EFPU), bit-exact with
; src/c/filter2.c. Conventions as in flib_ef.asm.

        .text

; void dsp_biquad1_f32_asm(dsp_biquad1_f32_t *s, const float *in, float *out, int16_t n)
; s: coef (words 0-1), state (2-3), sections (4); per section c0..c4 and
; x1 x2 y1 y2. y = c0 x + c1 x1 + c2 x2 - c3 y1 - c4 y2.
dsp_biquad1_f32_asm:
        tst.w   Y0
        ble     .bq1_done
        lsra    R2
        lsra    R3
        move.l  A10,N
        lsra    N                       ; out
        move.w  X:(R2+4),Y1             ; sections
.bq1_top:                               ; (a software loop: branches inside)
        move.l  X:(R2),R0
        lsra    R0                      ; coef
        move.l  X:(R2+2),R1
        lsra    R1                      ; state
        fsmld.l X:(R3)+,F0              ; x
        tst.w   Y1
        beq     .bq1_store
        do      Y1,.bq1_sec
        fsmld.l X:(R0)+,F1              ; c0
        fsmul   F1,F0,F2                ; y = c0 x
        fsmld.l X:(R0)+,F1              ; c1
        fsmld.l X:(R1+0),F3             ; x1
        fsmadd  F1,F3,F2                ; y = c1 x1 + y
        fsmld.l X:(R0)+,F1              ; c2
        fsmld.l X:(R1+2),F4             ; x2
        fsmadd  F1,F4,F2                ; y = c2 x2 + y
        fsmld.l X:(R0)+,F1              ; c3
        fsmld.l X:(R1+4),F4             ; y1
        fsmul   F1,F4,F5                ; t = c3 y1
        fssub   F2,F5,F2                ; y = y - t
        fsmld.l X:(R0)+,F1              ; c4
        fsmld.l X:(R1+6),F5             ; y2
        fsmul   F1,F5,F5                ; t = c4 y2
        fssub   F2,F5,F2                ; y = y - t
        fsmst.l F3,X:(R1+2)             ; x2 = x1
        fsmst.l F0,X:(R1+0)             ; x1 = x
        fsmst.l F4,X:(R1+6)             ; y2 = y1
        fsmst.l F2,X:(R1+4)             ; y1 = y
        fsfld   F2,F0                   ; x = y
        adda    #8,R1
.bq1_sec:
.bq1_store:
        fsmst.l F0,X:(N+0)
        adda    #2,N
        dec.w   Y0
        bne     .bq1_top
.bq1_done:
        rts

; void dsp_conv_f32_asm(const float *a, int16_t na, const float *b, int16_t nb, float *y)
; a in R2, b in R3, y in A10, na in Y0, nb in Y1. y[k] = sum a[i] b[k-i],
; i = max(0, k-nb+1) .. min(k, na-1), in increasing i.
dsp_conv_f32_asm:
        lsra    R2
        lsra    R3
        move.l  A10,N
        lsra    N                       ; y
        move.w  Y0,B
        add     Y1,B
        dec.w   B                       ; outputs: na + nb - 1
        tst.w   B
        ble     .cv_done
        move.w  #0,X0                   ; k
        adda    #2,SP
        move.w  B1,X:(SP)               ; outputs left (a software loop:
.cv_top:                                ; branches inside)
        ; i0 = max(0, k - nb + 1), i1 = min(k, na - 1); C and D are the
        ; caller's (callee-saved): only A, B, X0 and the R registers here
        move.w  X0,A
        sub     Y1,A
        inc.w   A                       ; k - nb + 1
        tst.w   A
        bge     .cv_i0
        move.w  #0,A                    ; all of A (clr.w would keep A2)
.cv_i0:
        moveu.w A1,R0                   ; i0
        move.w  X0,B
        sub     A,B                     ; k - i0
        moveu.w B1,R1
        move.w  Y0,B
        dec.w   B                       ; na - 1
        cmp.w   X0,B
        ble     .cv_i1
        move.w  X0,B                    ; k
.cv_i1:
        sub     A,B
        inc.w   B                       ; count = i1 - i0 + 1 (>= 1)
        ; &a[i0], &b[k - i0]
        asla    R0,R0                   ; 2 i0
        adda    R2,R0
        asla    R1,R1
        adda    R3,R1
        move.l  #0,A
        fspld   A10,F0                  ; s = 0
        do      B1,.cv_mac
        fsmld.l X:(R0)+,F1
        fsmld.l X:(R1)-,F2
        fsmadd  F1,F2,F0                ; s = a b + s
.cv_mac:
        fsmst.l F0,X:(N+0)
        adda    #2,N
        inc.w   X0
        dec.w   X:(SP)
        bne     .cv_top
        suba    #2,SP
.cv_done:
        rts
