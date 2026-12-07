; setjmp/longjmp for the C calling convention: C10, D10, R4 and R5 are the
; registers a function must preserve; SP and the two-word return frame that
; jsr pushed (PC and SR, at X:(SP-1) and X:(SP)) complete the context. The
; frame is saved too because later calls overwrite that stack area.
;
; jmp_buf (include/setjmp.h) is 6 longs, at word offsets 0 C10, 2 D10,
; 4 R4, 6 R5, 8 SP, 10 the return frame. The jmp_buf pointer arrives in R2
; as a byte address; longjmp's value in Y0.

        .text
setjmp:
        tfra R2,R0
        lsra R0                         ; word address
        move.l C10,X:(R0)
        move.l D10,X:(R0+2)
        move.l R4,X:(R0+4)
        move.l R5,X:(R0+6)
        tfra SP,R1
        move.l R1,X:(R0+8)
        move.l X:(SP),A                 ; return frame: X:(SP-1), X:(SP)
        move.l A10,X:(R0+10)
        move.w #0,Y0
        rts

longjmp:
        tfra R2,R0
        lsra R0
        move.l X:(R0),C
        move.l X:(R0+2),D
        move.l X:(R0+4),R4
        move.l X:(R0+6),R5
        move.l X:(R0+8),R1
        move.l X:(R0+10),A
        tfra R1,SP
        move.l A10,X:(SP)               ; setjmp's return frame again
        tst.w Y0
        bne longjmp_ret
        move.w #1,Y0                    ; longjmp(env, 0) returns 1
longjmp_ret:
        rts
