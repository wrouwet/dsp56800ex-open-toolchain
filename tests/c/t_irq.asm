; PIT0 roll-over (vector 95): save what C code may clobber, call the C
; handler, restore, RTI. The C convention preserves C10, D10, R4, R5 itself.
; A long at X:(SP-k) takes the words SP-k-1 (low) and SP-k (high), so N at
; X:(SP-14) ends at SP-15 and X0 goes below it (X0 at SP-15 overwrote N's
; low word: harmless until interrupted code kept an index in N).
        .text
__vec_95:
        adda #18,SP,SP                  ; even frame keeps SP odd
        move.l A10,X:(SP)
        move.l B10,X:(SP-2)
        move.l Y,X:(SP-4)
        move.l R0,X:(SP-6)
        move.l R1,X:(SP-8)
        move.l R2,X:(SP-10)
        move.l R3,X:(SP-12)
        move.l N,X:(SP-14)
        move.w X0,X:(SP-16)
        jsr pit0_handler
        move.w X:(SP-16),X0
        move.l X:(SP-14),N
        move.l X:(SP-12),R3
        move.l X:(SP-10),R2
        move.l X:(SP-8),R1
        move.l X:(SP-6),R0
        move.l X:(SP-4),Y
        move.l X:(SP-2),B
        move.l X:(SP),A
        suba #18,SP
        rti
