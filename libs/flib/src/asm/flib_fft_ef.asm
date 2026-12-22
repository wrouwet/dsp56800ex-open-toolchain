; flib FFT stages in DSP56800EF assembly (EFPU), bit-exact with the
; butterfly loops of src/c/fft.c (dsp_cfft_f32_asm in src/c/fft_ef.c does
; the bit reversal and the inverse's 1/n around them).
;
; void flib_cfft_stages_ef(float *x, const float *tw, int16_t n, int16_t inverse)
; x in R2, tw in R3, n in Y0, inverse in Y1. Per stage: groups of 2 half
; points; in each, half butterflies with the twiddle stride n / (2 half).
; Registers: R0 p, R1 q (= p + 4 half words), R3 twiddle, R4 4 half (words),
; R5 group start, N twiddle stride (words), X0 half, Y0 groups, D1 inverse.

        .text

flib_cfft_stages_ef:
        adda    #10,SP
        move.l  C10,X:(SP)
        move.l  D10,X:(SP-2)
        move.l  R4,X:(SP-4)
        move.l  R5,X:(SP-6)
        lsra    R2                      ; x (words)
        lsra    R3
        move.l  R3,C
        move.l  C10,X:(SP-8)            ; tw base (words)
        move.w  Y1,D                    ; inverse
        move.w  Y0,B
        asr     B
        move.w  B1,Y0                   ; groups = n / 2
        move.w  #1,X0                   ; half = 1
.cf_stage:
        tst.w   Y0
        beq     .cf_out
        moveu.w Y0,N
        asla    N,N
        asla    N,N                     ; twiddle stride: 4 groups words
        moveu.w X0,R4
        asla    R4,R4
        asla    R4,R4                   ; 4 half
        tfra    R2,R5                   ; first group
        tst.w   D
        bne     .cf_inv
        do      Y0,.cf_fgrp
        tfra    R5,R0
        tfra    R5,R1
        adda    R4,R1
        move.l  X:(SP-8),R3
        do      X0,.cf_fbfly
        fsmld.l X:(R3+0),F0             ; c
        fsmld.l X:(R3+2),F1             ; s
        fsmld.l X:(R1+0),F2             ; xr
        fsmld.l X:(R1+2),F3             ; xi
        fsmul   F3,F1,F4                ; t = xi s
        fsmadd  F2,F0,F4                ; vr = xr c + t
        fsmul   F2,F1,F5                ; u = xr s
        fsmul   F3,F0,F6                ; xi c
        fssub   F6,F5,F6                ; vi = xi c - u
        fsmld.l X:(R0+0),F2             ; ur
        fsmld.l X:(R0+2),F3             ; ui
        fsadd   F2,F4,F5
        fsadd   F3,F6,F7
        fssub   F2,F4,F2
        fssub   F3,F6,F3
        fsmst.l F5,X:(R0+0)             ; ur + vr
        fsmst.l F7,X:(R0+2)             ; ui + vi
        fsmst.l F2,X:(R1+0)             ; ur - vr
        fsmst.l F3,X:(R1+2)             ; ui - vi
        adda    #4,R0
        adda    #4,R1
        adda    N,R3
.cf_fbfly:
        adda    R4,R5
        adda    R4,R5                   ; next group: 8 half words on
.cf_fgrp:
        bra     .cf_next
.cf_inv:
        do      Y0,.cf_igrp
        tfra    R5,R0
        tfra    R5,R1
        adda    R4,R1
        move.l  X:(SP-8),R3
        do      X0,.cf_ibfly
        fsmld.l X:(R3+0),F0             ; c
        fsmld.l X:(R3+2),F1             ; s
        fsmld.l X:(R1+0),F2             ; xr
        fsmld.l X:(R1+2),F3             ; xi
        fsmul   F3,F1,F5                ; t = xi s
        fsmul   F2,F0,F4                ; xr c
        fssub   F4,F5,F4                ; vr = xr c - t
        fsmul   F2,F1,F5                ; u = xr s
        fsmadd  F3,F0,F5                ; vi = xi c + u
        fsmld.l X:(R0+0),F2             ; ur
        fsmld.l X:(R0+2),F3             ; ui
        fsadd   F2,F4,F6
        fsadd   F3,F5,F7
        fssub   F2,F4,F2
        fssub   F3,F5,F3
        fsmst.l F6,X:(R0+0)
        fsmst.l F7,X:(R0+2)
        fsmst.l F2,X:(R1+0)
        fsmst.l F3,X:(R1+2)
        adda    #4,R0
        adda    #4,R1
        adda    N,R3
.cf_ibfly:
        adda    R4,R5
        adda    R4,R5
.cf_igrp:
.cf_next:
        move.w  X0,B
        asl     B
        move.w  B1,X0                   ; half *= 2
        move.w  Y0,B
        asr     B
        move.w  B1,Y0                   ; groups /= 2
        bra     .cf_stage
.cf_out:
        move.l  X:(SP),C
        move.l  X:(SP-2),D
        move.l  X:(SP-4),R4
        move.l  X:(SP-6),R5
        suba    #10,SP
        rts
