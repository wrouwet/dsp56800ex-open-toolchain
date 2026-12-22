; flib matrices in DSP56800EF assembly (EFPU), bit-exact with
; src/c/matrix.c. Conventions as in flib_ef.asm; a third 16-bit argument
; arrives in B1.

        .text

; void dsp_mat_mult_f32_asm(const float *a, const float *b, float *y,
;                           int16_t r, int16_t n, int16_t c)
; a in R2, b in R3, y in A10, r in Y0, n in Y1, c in B1 (n, c >= 1).
; y[i][j] = sum a[i][k] b[k][j], k increasing. Rows in a software loop,
; columns and the inner product in DO loops (two hardware levels).
dsp_mat_mult_f32_asm:
        adda    #4,SP
        move.l  R4,X:(SP)
        move.l  R5,X:(SP-2)
        lsra    R2                      ; a row
        lsra    R3                      ; b
        move.l  A10,N
        lsra    N                       ; y
        moveu.w B1,R4
        asla    R4,R4                   ; b's row stride: 2 c words
        move.w  B1,X0                   ; columns
        move.w  Y0,B                    ; rows left
.mm_row:
        tst.w   B
        ble     .mm_out
        tfra    R3,R5                   ; column start
        do      X0,.mm_col
        tfra    R2,R0
        tfra    R5,R1
        move.l  #0,A
        fspld   A10,F0                  ; s = 0
        do      Y1,.mm_k
        fsmld.l X:(R0)+,F1              ; a[i][k]
        fsmld.l X:(R1+0),F2             ; b[k][j]
        adda    R4,R1
        fsmadd  F1,F2,F0                ; s = a b + s
.mm_k:
        fsmst.l F0,X:(N+0)
        adda    #2,N
        adda    #2,R5
.mm_col:
        tfra    R0,R2                   ; the next row of a (R0 ran over this one)
        dec.w   B
        bra     .mm_row
.mm_out:
        move.l  X:(SP),R4
        move.l  X:(SP-2),R5
        suba    #4,SP
        rts
