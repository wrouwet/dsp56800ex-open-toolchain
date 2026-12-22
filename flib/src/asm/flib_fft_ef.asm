; flib FFT stages in DSP56800EF assembly (EFPU), bit-exact with
; dsp_cfft_f32 (src/c/fft.c); dsp_cfft_f32_asm in src/c/fft_ef.c does the
; bit reversal and the inverse's 1/n around them.
;
; void flib_cfft_stages_ef(float *x, const float *tw, int16_t n,
;                          int16_t inverse, int16_t odd)
; x in R2, tw in R3, n in Y0, inverse in Y1, odd (log2 n odd) in A1.
; The first stage (W = 1) is radix 2 on pairs when log2 n is odd, else
; radix 4 on quads; then radix-4 stages of groups of 4 blocks of h points.
; A radix-4 butterfly is 51 EFPU instructions and nothing else: the data
; loads post-increment R0 .. R3 (blocks 0 .. 3) and the stores go behind
; them; the twiddles (W^j, W^3j, W^2j per butterfly, dsp_cfft_init_f32's
; order) come through R4. It fits the 8 F registers by computing W^j c
; and W^3j d first (t2 = c + d, t3 = c - d), then W^2j b in the other four
; (the cosine loaded twice), then the outputs a part at a time.
; Registers in the stages: R5 the stage's twiddles, N 4 h (words), X0 h,
; Y0 groups, D1 inverse; x (words) at X:(SP-6).

        .text

flib_cfft_stages_ef:
        adda    #8,SP
        move.l  D10,X:(SP)
        move.l  R4,X:(SP-2)
        move.l  R5,X:(SP-4)
        lsra    R2                      ; x (words)
        lsra    R3
        move.l  R2,X:(SP-6)
        tfra    R3,R5
        move.w  Y1,D                    ; inverse
        tfra    R2,R0
        move.w  Y0,B
        asr     B
        tst.w   A
        beq     .cf_quads
        move.w  B1,X0                   ; n / 2 pairs
        do      X0,.cf_pairs
        fsmld.l X:(R0)+,F0              ; ar
        fsmld.l X:(R0)+,F1              ; ai
        fsmld.l X:(R0)+,F2              ; br
        fsmld.l X:(R0)+,F3              ; bi
        fsadd   F0,F2,F4
        fssub   F0,F2,F0
        fsadd   F1,F3,F5
        fssub   F1,F3,F1
        fsmst.l F4,X:(R0-8)
        fsmst.l F5,X:(R0-6)
        fsmst.l F0,X:(R0-4)
        fsmst.l F1,X:(R0-2)
.cf_pairs:
        asr     B
        asr     B
        move.w  B1,Y0                   ; groups n / 8
        move.w  #2,X0                   ; h
        bra     .cf_stage
.cf_quads:
        asr     B
        move.w  B1,X0                   ; n / 4 quads
        tst.w   D
        bne     .cf_iquads
        do      X0,.cf_fquad
        fsmld.l X:(R0+8),F0             ; cr
        fsmld.l X:(R0+12),F1            ; dr
        fsadd   F0,F1,F2                ; t2r
        fssub   F0,F1,F1                ; t3r
        fsmld.l X:(R0+10),F0            ; ci
        fsmld.l X:(R0+14),F3            ; di
        fsadd   F0,F3,F4                ; t2i
        fssub   F0,F3,F3                ; t3i
        fsmld.l X:(R0+0),F0             ; ar
        fsmld.l X:(R0+4),F5             ; br
        fsadd   F0,F5,F6                ; t0r
        fssub   F0,F5,F0                ; t1r
        fsadd   F6,F2,F5
        fssub   F6,F2,F6
        fsmst.l F5,X:(R0+0)             ; t0r + t2r
        fsmst.l F6,X:(R0+8)             ; t0r - t2r
        fsadd   F0,F3,F5
        fssub   F0,F3,F0
        fsmst.l F5,X:(R0+4)            ; t1r + t3i
        fsmst.l F0,X:(R0+12)            ; t1r - t3i
        fsmld.l X:(R0+2),F0             ; ai
        fsmld.l X:(R0+6),F5             ; bi
        fsadd   F0,F5,F6                ; t0i
        fssub   F0,F5,F0                ; t1i
        fsadd   F6,F4,F5
        fssub   F6,F4,F6
        fsmst.l F5,X:(R0+2)             ; t0i + t2i
        fsmst.l F6,X:(R0+10)            ; t0i - t2i
        fssub   F0,F1,F5
        fsadd   F0,F1,F0
        fsmst.l F5,X:(R0+6)            ; t1i - t3r
        fsmst.l F0,X:(R0+14)            ; t1i + t3r
        adda    #16,R0,R0
.cf_fquad:
        bra     .cf_quads_done
.cf_iquads:
        do      X0,.cf_iquad
        fsmld.l X:(R0+8),F0             ; cr
        fsmld.l X:(R0+12),F1            ; dr
        fsadd   F0,F1,F2                ; t2r
        fssub   F0,F1,F1                ; t3r
        fsmld.l X:(R0+10),F0            ; ci
        fsmld.l X:(R0+14),F3            ; di
        fsadd   F0,F3,F4                ; t2i
        fssub   F0,F3,F3                ; t3i
        fsmld.l X:(R0+0),F0             ; ar
        fsmld.l X:(R0+4),F5             ; br
        fsadd   F0,F5,F6                ; t0r
        fssub   F0,F5,F0                ; t1r
        fsadd   F6,F2,F5
        fssub   F6,F2,F6
        fsmst.l F5,X:(R0+0)             ; t0r + t2r
        fsmst.l F6,X:(R0+8)             ; t0r - t2r
        fsadd   F0,F3,F5
        fssub   F0,F3,F0
        fsmst.l F5,X:(R0+12)            ; t1r + t3i
        fsmst.l F0,X:(R0+4)            ; t1r - t3i
        fsmld.l X:(R0+2),F0             ; ai
        fsmld.l X:(R0+6),F5             ; bi
        fsadd   F0,F5,F6                ; t0i
        fssub   F0,F5,F0                ; t1i
        fsadd   F6,F4,F5
        fssub   F6,F4,F6
        fsmst.l F5,X:(R0+2)             ; t0i + t2i
        fsmst.l F6,X:(R0+10)            ; t0i - t2i
        fssub   F0,F1,F5
        fsadd   F0,F1,F0
        fsmst.l F5,X:(R0+14)            ; t1i - t3r
        fsmst.l F0,X:(R0+6)            ; t1i + t3r
        adda    #16,R0,R0
.cf_iquad:
.cf_quads_done:
        asr     B
        asr     B
        move.w  B1,Y0                   ; groups n / 16
        move.w  #4,X0                   ; h
.cf_stage:
        tst.w   Y0
        beq     .cf_out
        moveu.w X0,N
        asla    N,N
        asla    N,N                     ; 4 h words: one block
        move.l  X:(SP-6),R3             ; first group
        tfra    R5,R4
        tst.w   D
        bne     .cf_istage
        do      Y0,.cf_fgrp
        tfra    R3,R0                   ; blocks 0 .. 3 of the group
        tfra    R3,R1
        adda    N,R1
        tfra    R1,R2
        adda    N,R2
        tfra    R2,R3
        adda    N,R3
        do      X0,.cf_fbfly
        fsmld.l X:(R2)+,F0              ; c = W^j (block 2)
        fsmld.l X:(R2)+,F1
        fsmld.l X:(R4)+,F2
        fsmld.l X:(R4)+,F3
        fsmul   F0,F2,F4
        fsmadd  F1,F3,F4                ; xi s + xr c
        fsmul   F0,F3,F5
        fsmsub  F1,F2,F5                ; xi c - xr s
        fsmld.l X:(R3)+,F0              ; d = W^3j (block 3)
        fsmld.l X:(R3)+,F1
        fsmld.l X:(R4)+,F2
        fsmld.l X:(R4)+,F3
        fsmul   F0,F2,F6
        fsmadd  F1,F3,F6                ; xi s + xr c
        fsmul   F0,F3,F7
        fsmsub  F1,F2,F7                ; xi c - xr s
        fsadd   F4,F6,F0                ; t2r
        fssub   F4,F6,F2                ; t3r
        fsadd   F5,F7,F1                ; t2i
        fssub   F5,F7,F3                ; t3i
        fsmld.l X:(R1)+,F4              ; b = W^2j (block 1) in F4-F7:
        fsmld.l X:(R4)+,F5              ; the cosine loaded twice
        fsmul   F4,F5,F7                ; xr c
        fsmld.l X:(R4)+,F6
        fsmul   F4,F6,F5                ; xr s
        fsmld.l X:(R1)+,F4              ; xi
        fsmadd  F4,F6,F7                ; br = xi s + xr c
        fsmld.l X:(R4-4),F6
        fsmsub  F4,F6,F5                ; bi = xi c - xr s
        fsmld.l X:(R0)+,F4              ; ar
        fsadd   F4,F7,F6                ; t0r
        fssub   F4,F7,F4                ; t1r
        fsadd   F6,F0,F7
        fssub   F6,F0,F6
        fsmst.l F7,X:(R0-2)             ; t0r + t2r
        fsmst.l F6,X:(R2-4)             ; t0r - t2r
        fsadd   F4,F3,F7
        fssub   F4,F3,F4
        fsmst.l F7,X:(R1-4)             ; t1r + t3i
        fsmst.l F4,X:(R3-4)             ; t1r - t3i
        fsmld.l X:(R0)+,F4              ; ai
        fsadd   F4,F5,F6                ; t0i
        fssub   F4,F5,F4                ; t1i
        fsadd   F6,F1,F7
        fssub   F6,F1,F6
        fsmst.l F7,X:(R0-2)             ; t0i + t2i
        fsmst.l F6,X:(R2-2)             ; t0i - t2i
        fssub   F4,F2,F7
        fsadd   F4,F2,F4
        fsmst.l F7,X:(R1-2)             ; t1i - t3r
        fsmst.l F4,X:(R3-2)             ; t1i + t3r
.cf_fbfly:
        tfra    R5,R4                   ; the stage's twiddles again
.cf_fgrp:
        bra     .cf_next
.cf_istage:
        do      Y0,.cf_igrp
        tfra    R3,R0                   ; blocks 0 .. 3 of the group
        tfra    R3,R1
        adda    N,R1
        tfra    R1,R2
        adda    N,R2
        tfra    R2,R3
        adda    N,R3
        do      X0,.cf_ibfly
        fsmld.l X:(R2)+,F0              ; c = W^j (block 2)
        fsmld.l X:(R2)+,F1
        fsmld.l X:(R4)+,F2
        fsmld.l X:(R4)+,F3
        fsmul   F0,F2,F4
        fsnmsub F1,F3,F4                ; -(xi s - xr c)
        fsmul   F0,F3,F5
        fsmadd  F1,F2,F5                ; xi c + xr s
        fsmld.l X:(R3)+,F0              ; d = W^3j (block 3)
        fsmld.l X:(R3)+,F1
        fsmld.l X:(R4)+,F2
        fsmld.l X:(R4)+,F3
        fsmul   F0,F2,F6
        fsnmsub F1,F3,F6                ; -(xi s - xr c)
        fsmul   F0,F3,F7
        fsmadd  F1,F2,F7                ; xi c + xr s
        fsadd   F4,F6,F0                ; t2r
        fssub   F4,F6,F2                ; t3r
        fsadd   F5,F7,F1                ; t2i
        fssub   F5,F7,F3                ; t3i
        fsmld.l X:(R1)+,F4              ; b = W^2j (block 1) in F4-F7:
        fsmld.l X:(R4)+,F5              ; the cosine loaded twice
        fsmul   F4,F5,F7                ; xr c
        fsmld.l X:(R4)+,F6
        fsmul   F4,F6,F5                ; xr s
        fsmld.l X:(R1)+,F4              ; xi
        fsnmsub F4,F6,F7                ; br = -(xi s - xr c)
        fsmld.l X:(R4-4),F6
        fsmadd  F4,F6,F5                ; bi = xi c + xr s
        fsmld.l X:(R0)+,F4              ; ar
        fsadd   F4,F7,F6                ; t0r
        fssub   F4,F7,F4                ; t1r
        fsadd   F6,F0,F7
        fssub   F6,F0,F6
        fsmst.l F7,X:(R0-2)             ; t0r + t2r
        fsmst.l F6,X:(R2-4)             ; t0r - t2r
        fsadd   F4,F3,F7
        fssub   F4,F3,F4
        fsmst.l F7,X:(R3-4)             ; t1r + t3i
        fsmst.l F4,X:(R1-4)             ; t1r - t3i
        fsmld.l X:(R0)+,F4              ; ai
        fsadd   F4,F5,F6                ; t0i
        fssub   F4,F5,F4                ; t1i
        fsadd   F6,F1,F7
        fssub   F6,F1,F6
        fsmst.l F7,X:(R0-2)             ; t0i + t2i
        fsmst.l F6,X:(R2-2)             ; t0i - t2i
        fssub   F4,F2,F7
        fsadd   F4,F2,F4
        fsmst.l F7,X:(R3-2)             ; t1i - t3r
        fsmst.l F4,X:(R1-2)             ; t1i + t3r
.cf_ibfly:
        tfra    R5,R4                   ; the stage's twiddles again
.cf_igrp:
.cf_next:
        adda    N,R5                    ; past the stage's 6 h floats
        adda    N,R5
        adda    N,R5
        move.w  X0,B
        asl     B
        asl     B
        move.w  B1,X0                   ; h *= 4
        move.w  Y0,B
        asr     B
        asr     B
        move.w  B1,Y0                   ; groups /= 4
        bra     .cf_stage
.cf_out:
        move.l  X:(SP),D
        move.l  X:(SP-2),R4
        move.l  X:(SP-4),R5
        suba    #8,SP
        rts

; void dsp_bitrev_f32_asm(float *x, int16_t n): dsp_bitrev_f32's
; permutation. x in R2, n in Y0. For i = 0 .. n - 2: R0 = x + 4 i, A1 = 4 j
; (j: i bit-reversed, by the reverse carry of dsp_bitrev_f32), R1 = x + 4 j;
; points i < j are swapped as two 32-bit moves each.
dsp_bitrev_f32_asm:
        adda    #2,SP
        move.l  C10,X:(SP)
        lsra    R2
        tfra    R2,R0
        move.w  Y0,B
        asl     B
        move.w  B1,Y1                   ; 2 n words: j's top bit
        dec.w   Y0                      ; n - 1 points
        move.w  #0,A
.br_top:                                ; (a software loop: branches inside)
        tfra    R2,R1
        moveu.w A1,N
        adda    N,R1                    ; x + 4 j
        cmpa    R1,R0
        bcc     .br_rc                  ; i >= j
        move.l  X:(R0),B
        move.l  X:(R1),C
        move.l  B10,X:(R1)
        move.l  C10,X:(R0)
        move.l  X:(R0+2),B
        move.l  X:(R1+2),C
        move.l  B10,X:(R1+2)
        move.l  C10,X:(R0+2)
.br_rc:
        move.w  Y1,B                    ; m
.br_bit:
        cmp     B,A
        blt     .br_add                 ; j < m
        sub     B,A
        asr     B
        bra     .br_bit
.br_add:
        add     B,A
        adda    #4,R0
        dec.w   Y0
        bne     .br_top
        move.l  X:(SP),C
        suba    #2,SP
        rts

; void flib_rfft_split_ef(float *x, const float *sp, int16_t n2, int16_t inverse):
; dsp_rfft_f32's split for the pairs k, N - k, k = 1 .. N/2 - 1 (N = n2 >= 4;
; flib_rfft_split_f32 does bins 0 and N/2). x in R2, sp in R3, N in Y0,
; inverse in Y1. R0 = bin k (loads post-increment, stores behind), R1 =
; bin N - k (down 4 words a pair), R3 the split's cos, sin; F7 = 0.5.
flib_rfft_split_ef:
        lsra    R2
        lsra    R3
        adda    #4,R2,R0                ; bin 1
        adda    #4,R3                   ; cos, sin of bin 1
        moveu.w Y0,N
        asla    N,N
        asla    N,N                     ; 4 N words
        tfra    R2,R1
        adda    N,R1
        adda    #-4,R1,R1               ; bin N - 1
        move.w  #$3F00,A                ; 0.5f
        fspld   A10,F7
        move.w  Y0,B
        asr     B
        dec.w   B
        move.w  B1,X0                   ; N/2 - 1 pairs
        tst.w   Y1
        bne     .rs_inv
        do      X0,.rs_fwd
        fsmld.l X:(R0)+,F0              ; ar
        fsmld.l X:(R0)+,F1              ; ai
        fsmld.l X:(R1+0),F2             ; br
        fsmld.l X:(R1+2),F3             ; bi
        fsadd   F0,F2,F4                ; er
        fssub   F0,F2,F0                ; or
        fssub   F1,F3,F5                ; ei
        fsadd   F1,F3,F1                ; oi
        fsmul   F4,F7,F4                ; (all halved)
        fsmul   F5,F7,F5
        fsmul   F0,F7,F0
        fsmul   F1,F7,F1
        fsmld.l X:(R3)+,F2              ; c
        fsmld.l X:(R3)+,F3              ; s
        fsmul   F3,F0,F6
        fsmsub  F2,F1,F6                ; r = c oi - s or
        fsmul   F2,F0,F2
        fsmadd  F3,F1,F2                ; v = s oi + c or
        fsadd   F4,F6,F0                ; er + r
        fssub   F4,F6,F4                ; er - r
        fssub   F5,F2,F1                ; ei - v
        fsneg   F5,F5
        fssub   F5,F2,F5                ; -ei - v
        fsmst.l F0,X:(R0-4)
        fsmst.l F1,X:(R0-2)
        fsmst.l F4,X:(R1+0)
        fsmst.l F5,X:(R1+2)
        adda    #-4,R1,R1
.rs_fwd:
        rts
.rs_inv:
        do      X0,.rs_iend
        fsmld.l X:(R0)+,F0              ; ar
        fsmld.l X:(R0)+,F1              ; ai
        fsmld.l X:(R1+0),F2             ; br
        fsmld.l X:(R1+2),F3             ; bi
        fsadd   F0,F2,F4                ; er
        fssub   F0,F2,F0                ; dr
        fssub   F1,F3,F5                ; ei
        fsadd   F1,F3,F1                ; di
        fsmul   F4,F7,F4                ; (all halved)
        fsmul   F5,F7,F5
        fsmul   F0,F7,F0
        fsmul   F1,F7,F1
        fsmld.l X:(R3)+,F2              ; c
        fsmld.l X:(R3)+,F3              ; s
        fsmul   F3,F0,F6
        fsmadd  F2,F1,F6
        fsneg   F6,F6                   ; or = -(s dr + c di)
        fsmul   F3,F1,F1
        fsmsub  F2,F0,F1                ; oi = c dr - s di
        fsadd   F4,F6,F0                ; er + or
        fssub   F4,F6,F4                ; er - or
        fsadd   F5,F1,F2                ; ei + oi
        fssub   F1,F5,F5                ; oi - ei
        fsmst.l F0,X:(R0-4)
        fsmst.l F2,X:(R0-2)
        fsmst.l F4,X:(R1+0)
        fsmst.l F5,X:(R1+2)
        adda    #-4,R1,R1
.rs_iend:
        rts
