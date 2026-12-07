; N through memory with MOVE.L (tests/c/t_nmove.c). Each returns in A.
        .text
        .globl n_store_sp, n_load_sp, n_store_abs, n_load_abs, n_copy_r0
; A = the long that MOVE.L N,X:(SP-2) stores, N = Y0 (zero-extended)
n_store_sp:
        moveu.w Y0,N
        adda #4,SP,SP
        move.l #0,A
        move.l A10,X:(SP-2)
        move.l N,X:(SP-2)
        move.w X:(SP-3),A0
        move.w X:(SP-2),A1
        suba #4,SP
        rts
; A = N after MOVE.L X:(SP-2),N of the long in A (read back with TFRA)
n_load_sp:
        adda #4,SP,SP
        move.w A0,X:(SP-3)
        move.w A1,X:(SP-2)
        move.l X:(SP-2),N
        tfra N,R0
        move.l R0,A
        suba #4,SP
        rts
; the same through an absolute address
n_store_abs:
        moveu.w Y0,N
        move.l #0,A
        move.l A10,X:nbuf
        move.l N,X:nbuf
        move.l X:nbuf,A
        rts
n_load_abs:
        move.l A10,X:nbuf
        move.l X:nbuf,N
        tfra N,R0
        move.l R0,A
        rts
; A = N after MOVEU.W Y0,N, through R0 (no memory)
n_copy_r0:
        moveu.w Y0,N
        tfra N,R0
        move.l R0,A
        rts
        .bss
        .p2align 1
nbuf:   .zero 4
