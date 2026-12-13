; C startup for MC56F83789: vector table, flash configuration field, core
; init, .data copy, .bss clear, then main().
;
; dsc-as places initialized data (.data, .rodata) in program memory at
; __data_load; it is copied to X:__data_start. Code of `dsc-as --ram` files
; is stored after it (__ramtext_load) and copied to X:__ramtext_x, which is
; P:$60000 + __ramtext_x in program space. The stack grows up from __end
; (after .bss and that code); SP is kept odd so long words on the stack are
; aligned.

        .include "../include/mc56f83789.inc"

        .text
; --- Vector table, P:0000-P:00DF ---
        .org $0000
        jmp reset               ; 0: reset
        jmp reset               ; 1: COP reset
        jsr __vec_2
        jsr __vec_3
        jsr __vec_4
        jsr __vec_5
        jsr __vec_6
        jsr __vec_7
        jsr __vec_8
        jsr __vec_9
        jsr __vec_10
        jsr __vec_11
        jsr __vec_12
        jsr __vec_13
        jsr __vec_14
        jsr __vec_15
        jsr __vec_16
        jsr __vec_17
        jsr __vec_18
        jsr __vec_19
        jsr __vec_20
        jsr __vec_21
        jsr __vec_22
        jsr __vec_23
        jsr __vec_24
        jsr __vec_25
        jsr __vec_26
        jsr __vec_27
        jsr __vec_28
        jsr __vec_29
        jsr __vec_30
        jsr __vec_31
        jsr __vec_32
        jsr __vec_33
        jsr __vec_34
        jsr __vec_35
        jsr __vec_36
        jsr __vec_37
        jsr __vec_38
        jsr __vec_39
        jsr __vec_40
        jsr __vec_41
        jsr __vec_42
        jsr __vec_43
        jsr __vec_44
        jsr __vec_45
        jsr __vec_46
        jsr __vec_47
        jsr __vec_48
        jsr __vec_49
        jsr __vec_50
        jsr __vec_51
        jsr __vec_52
        jsr __vec_53
        jsr __vec_54
        jsr __vec_55
        jsr __vec_56
        jsr __vec_57
        jsr __vec_58
        jsr __vec_59
        jsr __vec_60
        jsr __vec_61
        jsr __vec_62
        jsr __vec_63
        jsr __vec_64
        jsr __vec_65
        jsr __vec_66
        jsr __vec_67
        jsr __vec_68
        jsr __vec_69
        jsr __vec_70
        jsr __vec_71
        jsr __vec_72
        jsr __vec_73
        jsr __vec_74
        jsr __vec_75
        jsr __vec_76
        jsr __vec_77
        jsr __vec_78
        jsr __vec_79
        jsr __vec_80
        jsr __vec_81
        jsr __vec_82
        jsr __vec_83
        jsr __vec_84
        jsr __vec_85
        jsr __vec_86
        jsr __vec_87
        jsr __vec_88
        jsr __vec_89
        jsr __vec_90
        jsr __vec_91
        jsr __vec_92
        jsr __vec_93
        jsr __vec_94
        jsr __vec_95
        jsr __vec_96
        jsr __vec_97
        jsr __vec_98
        jsr __vec_99
        jsr __vec_100
        jsr __vec_101
        jsr __vec_102
        jsr __vec_103
        jsr __vec_104
        jsr __vec_105
        jsr __vec_106
        jsr __vec_107
        jsr __vec_108
        jsr __vec_109
        jsr __vec_110
        jsr __vec_111

; --- Flash configuration field, P:0200-P:0207 (FSEC must keep SEC = 10b) ---
        .org $0200
        .word $ffff, $ffff, $ffff, $ffff
        .word $ffff, $ffff, $ff7e, $ffff

        .org $0208
reset:
        bfclr #COP_CTRL_CEN,X:COP_CTRL          ; watchdog off
        bfset #SR_I_MASK,SR                     ; interrupts masked
        ; NXP's init sets OMR.NL here; that marks a nested DO loop as active
        ; and made the first DO + ENDDO overflow the hardware stack on the
        ; chip (examples/nop-tests t19). NL is 0 after reset; leave it.
        bfclr #OMR_CM|OMR_XP|OMR_SA|OMR_EX,OMR
        ; Round half up (two's-complement rounding) in MPY32/MAC32/MACR/RND:
        ; MPY32 then equals C's (int32_t)(((int64_t)a * b + (1 << 30)) >> 31),
        ; which the compiler maps onto it (tests/c/t_frac32.c measures both
        ; modes). NXP's startup clears R (convergent rounding).
        bfset #OMR_R,OMR
        moveu.w #$ffff,M01                      ; linear addressing

        move.l #__data_load,R0                  ; copy .data / .rodata
        move.l #__data_start,R1
        move.w #__data_words,Y1
copy_data:
        tst.w Y1
        beq copy_ram_init
        move.w P:(R0)+,Y0
        move.w Y0,X:(R1)+
        dec.w Y1
        bra copy_data

copy_ram_init:                                  ; code that runs from program RAM
        move.l #__ramtext_load,R0               ; (dsc-as --ram): its copy in flash
        move.l #__ramtext_x,R1                  ; to X:__ramtext_x = P:$60000 + that
        move.w #__ramtext_words,Y1
copy_ram:
        tst.w Y1
        beq clear_bss
        move.w P:(R0)+,Y0
        move.w Y0,X:(R1)+
        dec.w Y1
        bra copy_ram

clear_bss:
        move.l #__bss_start,R1
        move.w #__bss_words,Y1
clear_loop:
        tst.w Y1
        beq start
        clr.w X:(R1)+
        dec.w Y1
        bra clear_loop

start:
        move.l #__end|1,SP
        jsr main
done:
        debughlt
        bra done

; Vectors 2..111 call __vec_N. Define one in a program (normally an
; assembly wrapper that saves registers, calls a C handler and ends with
; RTI) to take that interrupt; the weak defaults stop in the debugger.
        .weak __vec_2
__vec_2 = unexpected_irq
        .weak __vec_3
__vec_3 = unexpected_irq
        .weak __vec_4
__vec_4 = unexpected_irq
        .weak __vec_5
__vec_5 = unexpected_irq
        .weak __vec_6
__vec_6 = unexpected_irq
        .weak __vec_7
__vec_7 = unexpected_irq
        .weak __vec_8
__vec_8 = unexpected_irq
        .weak __vec_9
__vec_9 = unexpected_irq
        .weak __vec_10
__vec_10 = unexpected_irq
        .weak __vec_11
__vec_11 = unexpected_irq
        .weak __vec_12
__vec_12 = unexpected_irq
        .weak __vec_13
__vec_13 = unexpected_irq
        .weak __vec_14
__vec_14 = unexpected_irq
        .weak __vec_15
__vec_15 = unexpected_irq
        .weak __vec_16
__vec_16 = unexpected_irq
        .weak __vec_17
__vec_17 = unexpected_irq
        .weak __vec_18
__vec_18 = unexpected_irq
        .weak __vec_19
__vec_19 = unexpected_irq
        .weak __vec_20
__vec_20 = unexpected_irq
        .weak __vec_21
__vec_21 = unexpected_irq
        .weak __vec_22
__vec_22 = unexpected_irq
        .weak __vec_23
__vec_23 = unexpected_irq
        .weak __vec_24
__vec_24 = unexpected_irq
        .weak __vec_25
__vec_25 = unexpected_irq
        .weak __vec_26
__vec_26 = unexpected_irq
        .weak __vec_27
__vec_27 = unexpected_irq
        .weak __vec_28
__vec_28 = unexpected_irq
        .weak __vec_29
__vec_29 = unexpected_irq
        .weak __vec_30
__vec_30 = unexpected_irq
        .weak __vec_31
__vec_31 = unexpected_irq
        .weak __vec_32
__vec_32 = unexpected_irq
        .weak __vec_33
__vec_33 = unexpected_irq
        .weak __vec_34
__vec_34 = unexpected_irq
        .weak __vec_35
__vec_35 = unexpected_irq
        .weak __vec_36
__vec_36 = unexpected_irq
        .weak __vec_37
__vec_37 = unexpected_irq
        .weak __vec_38
__vec_38 = unexpected_irq
        .weak __vec_39
__vec_39 = unexpected_irq
        .weak __vec_40
__vec_40 = unexpected_irq
        .weak __vec_41
__vec_41 = unexpected_irq
        .weak __vec_42
__vec_42 = unexpected_irq
        .weak __vec_43
__vec_43 = unexpected_irq
        .weak __vec_44
__vec_44 = unexpected_irq
        .weak __vec_45
__vec_45 = unexpected_irq
        .weak __vec_46
__vec_46 = unexpected_irq
        .weak __vec_47
__vec_47 = unexpected_irq
        .weak __vec_48
__vec_48 = unexpected_irq
        .weak __vec_49
__vec_49 = unexpected_irq
        .weak __vec_50
__vec_50 = unexpected_irq
        .weak __vec_51
__vec_51 = unexpected_irq
        .weak __vec_52
__vec_52 = unexpected_irq
        .weak __vec_53
__vec_53 = unexpected_irq
        .weak __vec_54
__vec_54 = unexpected_irq
        .weak __vec_55
__vec_55 = unexpected_irq
        .weak __vec_56
__vec_56 = unexpected_irq
        .weak __vec_57
__vec_57 = unexpected_irq
        .weak __vec_58
__vec_58 = unexpected_irq
        .weak __vec_59
__vec_59 = unexpected_irq
        .weak __vec_60
__vec_60 = unexpected_irq
        .weak __vec_61
__vec_61 = unexpected_irq
        .weak __vec_62
__vec_62 = unexpected_irq
        .weak __vec_63
__vec_63 = unexpected_irq
        .weak __vec_64
__vec_64 = unexpected_irq
        .weak __vec_65
__vec_65 = unexpected_irq
        .weak __vec_66
__vec_66 = unexpected_irq
        .weak __vec_67
__vec_67 = unexpected_irq
        .weak __vec_68
__vec_68 = unexpected_irq
        .weak __vec_69
__vec_69 = unexpected_irq
        .weak __vec_70
__vec_70 = unexpected_irq
        .weak __vec_71
__vec_71 = unexpected_irq
        .weak __vec_72
__vec_72 = unexpected_irq
        .weak __vec_73
__vec_73 = unexpected_irq
        .weak __vec_74
__vec_74 = unexpected_irq
        .weak __vec_75
__vec_75 = unexpected_irq
        .weak __vec_76
__vec_76 = unexpected_irq
        .weak __vec_77
__vec_77 = unexpected_irq
        .weak __vec_78
__vec_78 = unexpected_irq
        .weak __vec_79
__vec_79 = unexpected_irq
        .weak __vec_80
__vec_80 = unexpected_irq
        .weak __vec_81
__vec_81 = unexpected_irq
        .weak __vec_82
__vec_82 = unexpected_irq
        .weak __vec_83
__vec_83 = unexpected_irq
        .weak __vec_84
__vec_84 = unexpected_irq
        .weak __vec_85
__vec_85 = unexpected_irq
        .weak __vec_86
__vec_86 = unexpected_irq
        .weak __vec_87
__vec_87 = unexpected_irq
        .weak __vec_88
__vec_88 = unexpected_irq
        .weak __vec_89
__vec_89 = unexpected_irq
        .weak __vec_90
__vec_90 = unexpected_irq
        .weak __vec_91
__vec_91 = unexpected_irq
        .weak __vec_92
__vec_92 = unexpected_irq
        .weak __vec_93
__vec_93 = unexpected_irq
        .weak __vec_94
__vec_94 = unexpected_irq
        .weak __vec_95
__vec_95 = unexpected_irq
        .weak __vec_96
__vec_96 = unexpected_irq
        .weak __vec_97
__vec_97 = unexpected_irq
        .weak __vec_98
__vec_98 = unexpected_irq
        .weak __vec_99
__vec_99 = unexpected_irq
        .weak __vec_100
__vec_100 = unexpected_irq
        .weak __vec_101
__vec_101 = unexpected_irq
        .weak __vec_102
__vec_102 = unexpected_irq
        .weak __vec_103
__vec_103 = unexpected_irq
        .weak __vec_104
__vec_104 = unexpected_irq
        .weak __vec_105
__vec_105 = unexpected_irq
        .weak __vec_106
__vec_106 = unexpected_irq
        .weak __vec_107
__vec_107 = unexpected_irq
        .weak __vec_108
__vec_108 = unexpected_irq
        .weak __vec_109
__vec_109 = unexpected_irq
        .weak __vec_110
__vec_110 = unexpected_irq
        .weak __vec_111
__vec_111 = unexpected_irq

; Interrupt masking for runtime/atomic.c.
; __dsc_irq_save: Y0 = SR, then mask interrupts (level 3).
        .globl  __dsc_irq_save
__dsc_irq_save:
        move.w  SR,Y0
        bfset   #SR_I_MASK,SR
        nop
        nop
        rts
; __dsc_irq_restore: put back the interrupt mask bits of Y0 (a value from
; __dsc_irq_save); the rest of SR is left as it is.
        .globl  __dsc_irq_restore
__dsc_irq_restore:
        move.w  SR,Y1
        bfclr   #SR_I_MASK,Y1
        bfclr   #~SR_I_MASK&$ffff,Y0
        or.w    Y0,Y1
        moveu.w Y1,SR
        rts

; Any interrupt we didn't expect: stop in the debugger.
unexpected_irq:
        debughlt
        bra unexpected_irq
