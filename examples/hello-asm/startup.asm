; Startup for MC56F83789: vector table, flash configuration field, core init.
; Follows the layout of NXP's MC56F83789_Internal_PFlash_LDM.cmd and the core
; setup in MC56F83xxx_init.asm.

        .include "../../include/mc56f83789.inc"

STACK_TOP = $0800               ; X RAM; stack grows up

; --- Vector table, P:0000-P:00DF (112 vectors of 2 words) ---
        .org $0000
        jmp reset               ; 0: reset
        jmp reset               ; 1: COP reset
        .rept 110
        jsr unexpected_irq
        .endr

; --- Flash configuration field, P:0200-P:0207 ---
; Backdoor key, protection, FSEC, FOPT. FSEC (low byte of P:0206) must keep
; SEC = 10b or the chip comes up secured.
        .org $0200
        .word $ffff, $ffff, $ffff, $ffff
        .word $ffff, $ffff, $ff7e, $ffff

; --- Code ---
        .org $0208
reset:
        bfclr #COP_CTRL_CEN,X:COP_CTRL          ; watchdog off
        bfset #SR_I_MASK,SR                     ; interrupts masked
        bfset #OMR_NL,OMR
        nop
        nop
        bfclr #OMR_CM|OMR_XP|OMR_R|OMR_SA|OMR_EX,OMR
        moveu.w #$ffff,M01                      ; linear addressing
        move.l #STACK_TOP,SP
        jmp main

; Any interrupt we didn't expect: stop in the debugger.
unexpected_irq:
        debughlt
        bra unexpected_irq
