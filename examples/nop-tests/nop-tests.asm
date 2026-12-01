; Do the conservative pipeline NOPs that dsc-as inserts (tools/isa/hazards.py)
; matter on the chip? Results in docs/hardware-findings.md.
;
; Build twice: with the NOPs (dsc-as) and without (dsc-as --no-hazard-nops).
; Each test uses the result of the instruction that gets a NOP right away and
; stores what it saw in X:RES+n; run both with
;   dsc-probe run IMAGE 0x1ff 0xd0e5 0x200 26
; and compare. Required NOPs (manual 10.4.2/10.4.3)
; are written out explicitly so they stay in both builds.

        .include "../../include/mc56f83789.inc"

RES     = $0200                 ; results, one word each
DONE    = $01FF                 ; $D0E5 when all tests ran
SCRATCH = $0300
LOOPS   = 1000

        .org $0000
        jmp reset
        jmp reset
        jsr irq_2
        jsr irq_3
        jsr irq_4
        jsr irq_5
        jsr irq_6
        jsr irq_7
        jsr irq_8
        jsr irq_9
        jsr irq_10
        jsr irq_11
        jsr irq_12
        jsr irq_13
        jsr irq_14
        jsr irq_15
        jsr irq_16
        jsr irq_17
        jsr irq_18
        jsr irq_19
        jsr irq_20
        jsr irq_21
        jsr irq_22
        jsr irq_23
        jsr irq_24
        jsr irq_25
        jsr irq_26
        jsr irq_27
        jsr irq_28
        jsr irq_29
        jsr irq_30
        jsr irq_31
        jsr irq_32
        jsr irq_33
        jsr irq_34
        jsr irq_35
        jsr irq_36
        jsr irq_37
        jsr irq_38
        jsr irq_39
        jsr irq_40
        jsr irq_41
        jsr irq_42
        jsr irq_43
        jsr irq_44
        jsr irq_45
        jsr irq_46
        jsr irq_47
        jsr irq_48
        jsr irq_49
        jsr irq_50
        jsr irq_51
        jsr irq_52
        jsr irq_53
        jsr irq_54
        jsr irq_55
        jsr irq_56
        jsr irq_57
        jsr irq_58
        jsr irq_59
        jsr irq_60
        jsr irq_61
        jsr irq_62
        jsr irq_63
        jsr irq_64
        jsr irq_65
        jsr irq_66
        jsr irq_67
        jsr irq_68
        jsr irq_69
        jsr irq_70
        jsr irq_71
        jsr irq_72
        jsr irq_73
        jsr irq_74
        jsr irq_75
        jsr irq_76
        jsr irq_77
        jsr irq_78
        jsr irq_79
        jsr irq_80
        jsr irq_81
        jsr irq_82
        jsr irq_83
        jsr irq_84
        jsr irq_85
        jsr irq_86
        jsr irq_87
        jsr irq_88
        jsr irq_89
        jsr irq_90
        jsr irq_91
        jsr irq_92
        jsr irq_93
        jsr irq_94
        jsr irq_95
        jsr irq_96
        jsr irq_97
        jsr irq_98
        jsr irq_99
        jsr irq_100
        jsr irq_101
        jsr irq_102
        jsr irq_103
        jsr irq_104
        jsr irq_105
        jsr irq_106
        jsr irq_107
        jsr irq_108
        jsr irq_109
        jsr irq_110
        jsr irq_111

        .org $0200
        .word $ffff, $ffff, $ffff, $ffff
        .word $ffff, $ffff, $ff7e, $ffff

        .org $0208
reset:
        bfclr #COP_CTRL_CEN,X:COP_CTRL
        bfset #SR_I_MASK,SR
        ; NXP's init sets OMR.NL here; that marks a nested DO loop as active
        ; and made the first DO + ENDDO overflow the hardware stack on the
        ; chip (examples/nop-tests t19). NL is 0 after reset; leave it.
        bfclr #OMR_CM|OMR_XP|OMR_R|OMR_SA|OMR_EX,OMR
        moveu.w #$ffff,M01
        nop
        nop
        move.l #$0801,SP
        move.w #0,X:DONE
        move.w #0,X:DONE-1
        ; PIT0 free-running on the bus clock, for cycle counts.
        bfset #PCE2_PIT0,X:SIM_PCE2
        move.w #$ffff,X:PIT0_BASE+PIT_MOD
        move.w #PIT_CTRL_CNT_EN,X:PIT0_BASE+PIT_CTRL

; --- A1: multiply result used as the next multiply's source ---
t1:     move.w #$4000,Y0                ; 0.5
        move.w #$2000,X0                ; 0.25
        clr A
        clr B
        mpy Y0,X0,A                     ; A1 = $1000 (0.125)
        mpy A1,X0,B                     ; B1 = $0200, or 0 if A1 were stale
        move.w B1,X:RES+0

t2:     move.w #$1000,A
        mac Y0,X0,A                     ; A1 = $2000
        mpy A1,Y0,B                     ; B1 = $1000 ($0800 if stale)
        move.w B1,X:RES+1

t3:     move.w #3,Y0
        move.w #5,X0
        move.w #1,Y1
        impy.w Y0,X0,Y1                 ; Y1 = 15
        impy.w Y1,X0,A                  ; A1 = 75 (5 if stale)
        move.w A1,X:RES+2

t4:     move.w #1,Y1
        move.w #2,Y0
        asll.w Y1,Y0,Y1                 ; Y1 = 4
        asll.w Y1,Y0,A                  ; A1 = 16 (4 if stale)
        move.w A1,X:RES+3

; --- A2: conditional branch right after a two-stage instruction ---
t5:     move.w #$0100,Y0
        move.w #4,X0
        move.w #0,Y1
        tst.w Y1                        ; Z = 1
        asrr.w Y0,X0,A                  ; A1 = $0010, Z = 0
        bne t5_taken                    ; should be taken
        move.w #2,X:RES+4
        bra t6
t5_taken:
        move.w #1,X:RES+4

t6:     move.w #0,Y0
        move.w #7,X0
        move.w #1,Y1
        tst.w Y1                        ; Z = 0
        impy.w Y0,X0,Y1                 ; Y1 = 0, Z = 1
        beq t6_taken                    ; should be taken
        move.w #2,X:RES+5
        bra t7
t6_taken:
        move.w #1,X:RES+5

t7:     move.l #SCRATCH,R0
        move.w #1,Y1
        cmp.w #2,Y1                     ; C = 1 (borrow)
        tfr X0,A  A,X:(R0)+             ; TFR leaves the condition codes
        bcc t7_taken                    ; should not be taken
        move.w #1,X:RES+6
        bra t8
t7_taken:
        move.w #2,X:RES+6

; --- A3: Jcc right after Jcc ---
t8:     move.w #3,Y1
        cmp.w #2,Y1                     ; C = 0
        jcc t8_a                        ; taken
        jcs t8_b
        move.w #3,X:RES+7
        bra t9
t8_a:   move.w #1,X:RES+7
        bra t9
t8_b:   move.w #2,X:RES+7

t9:     move.w #1,Y1
        cmp.w #2,Y1                     ; C = 1
        jcc t9_a                        ; not taken
        jcs t9_b                        ; taken
        move.w #3,X:RES+8
        bra t10
t9_a:   move.w #1,X:RES+8
        bra t10
t9_b:   move.w #2,X:RES+8

; --- A4: Tcc with an R0,R1 transfer, then Tcc ---
t10:    move.w #$1111,A
        move.w #$2222,B
        move.l #$000333,R0
        move.l #$000444,R1
        move.w #3,Y1
        cmp.w #2,Y1                     ; C = 0, result > 0
        tcc B,A  R0,R1                  ; A = $2222, R1 = $333
        tle A,B  R0,R1                  ; not le: unchanged
        move.w A1,X:RES+9
        move.w B1,X:RES+10
        move.l R1,A
        move.w A0,X:RES+11

t11:    move.w #$1111,A
        move.w #$2222,B
        move.l #$000333,R0
        move.l #$000444,R1
        move.w #1,Y1
        cmp.w #2,Y1                     ; C = 1, result < 0
        tcc B,A  R0,R1                  ; not taken
        tle A,B  R0,R1                  ; le: B = $1111, R1 = $333
        move.w A1,X:RES+12
        move.w B1,X:RES+13
        move.l R1,A
        move.w A0,X:RES+14

; --- A5: LA written, then used ---
t12:    move.w #$1234,X:SCRATCH+1
        moveu.w X:SCRATCH+1,LA
        move.w LA,X0                    ; $1234
        move.w X0,X:RES+15
        clr.w LA
        bfset #$00f0,LA
        move.w LA,Y0                    ; $00f0
        move.w Y0,X:RES+16

; --- A1 timing: same chains in a loop, PIT0 counts ---
t13:    move.w X:PIT0_BASE+PIT_CNTR,X0
        move.w X0,X:SCRATCH+2
        move.w #LOOPS,C
        move.w #$4000,Y0
        move.w #$2000,X0
t13_loop:
        mpy Y0,X0,A
        mpy A1,X0,B
        dec.w C
        bne t13_loop
        move.w X:PIT0_BASE+PIT_CNTR,Y1
        move.w X:SCRATCH+2,X0
        sub X0,Y1
        move.w Y1,X:RES+17              ; bus clocks for LOOPS iterations

t14:    move.w X:PIT0_BASE+PIT_CNTR,X0
        move.w X0,X:SCRATCH+2
        move.w #LOOPS,C
        move.w #3,Y0
        move.w #5,X0
t14_loop:
        impy.w Y0,X0,Y1
        impy.w Y1,X0,A
        dec.w C
        bne t14_loop
        move.w X:PIT0_BASE+PIT_CNTR,Y1
        move.w X:SCRATCH+2,X0
        sub X0,Y1
        move.w Y1,X:RES+18

t15:    move.w X:PIT0_BASE+PIT_CNTR,X0          ; A2: two-stage -> Bcc
        move.w X0,X:SCRATCH+2
        move.w #LOOPS,C
        move.w #3,Y0
        move.w #5,X0
t15_loop:
        impy.w Y0,X0,Y1
        bne t15_next
t15_next:
        dec.w C
        bne t15_loop
        move.w X:PIT0_BASE+PIT_CNTR,Y1
        move.w X:SCRATCH+2,X0
        sub X0,Y1
        move.w Y1,X:RES+19

t16:    move.w X:PIT0_BASE+PIT_CNTR,X0          ; A3: Jcc -> Jcc
        move.w X0,X:SCRATCH+2
        move.w #LOOPS,C
        move.w #3,Y1
        cmp.w #2,Y1                             ; C = 0
t16_loop:
        jcs t16_never
        jcs t16_never
        dec.w C
        bne t16_loop
        move.w X:PIT0_BASE+PIT_CNTR,Y1
        move.w X:SCRATCH+2,X0
        sub X0,Y1
        move.w Y1,X:RES+20

t17:    move.w X:PIT0_BASE+PIT_CNTR,X0          ; A4: Tcc R0,R1 -> Tcc
        move.w X0,X:SCRATCH+2
        move.w #LOOPS,C
t17_loop:
        tcc B,A  R0,R1
        tcc B,A
        dec.w C
        bne t17_loop
        move.w X:PIT0_BASE+PIT_CNTR,Y1
        move.w X:SCRATCH+2,X0
        sub X0,Y1
        move.w Y1,X:RES+21

t18:    move.w X:PIT0_BASE+PIT_CNTR,X0          ; A5: LA load -> LA read
        move.w X0,X:SCRATCH+2
        move.w #LOOPS,C
t18_loop:
        moveu.w X:SCRATCH+1,LA
        move.w LA,X0
        dec.w C
        bne t18_loop
        move.w X:PIT0_BASE+PIT_CNTR,Y1
        move.w X:SCRATCH+2,X0
        sub X0,Y1
        move.w Y1,X:RES+22

; --- A5: ENDDO (immediate loop exit, manual example 8-8), then more loops ---
t19:    move.w #0,X0
        move.w #3,Y1
        do #10,t19_lend
        inc.w X0
        cmp.w X0,Y1
        bne t19_over                    ; keep looping until X0 = 3
        enddo
        bra t19_lend
t19_over:
        nop
        nop
t19_lend:
        move.w X0,X:RES+23              ; 3
        move.w #0,Y0
        do #5,t19_l2
        inc.w Y0
        nop
t19_l2:
        move.w Y0,X:RES+24              ; 5
        move.w LC,X:RES+25

        move.w #$D0E5,X:DONE
done:   debughlt
        bra done

irq_2:  move.w #2,X:DONE-1
        bra unexpected_irq
irq_3:  move.w #3,X:DONE-1
        bra unexpected_irq
irq_4:  move.w #4,X:DONE-1
        bra unexpected_irq
irq_5:  move.w #5,X:DONE-1
        bra unexpected_irq
irq_6:  move.w #6,X:DONE-1
        bra unexpected_irq
irq_7:  move.w #7,X:DONE-1
        bra unexpected_irq
irq_8:  move.w #8,X:DONE-1
        bra unexpected_irq
irq_9:  move.w #9,X:DONE-1
        bra unexpected_irq
irq_10:  move.w #10,X:DONE-1
        bra unexpected_irq
irq_11:  move.w #11,X:DONE-1
        bra unexpected_irq
irq_12:  move.w #12,X:DONE-1
        bra unexpected_irq
irq_13:  move.w #13,X:DONE-1
        bra unexpected_irq
irq_14:  move.w #14,X:DONE-1
        bra unexpected_irq
irq_15:  move.w #15,X:DONE-1
        bra unexpected_irq
irq_16:  move.w #16,X:DONE-1
        bra unexpected_irq
irq_17:  move.w #17,X:DONE-1
        bra unexpected_irq
irq_18:  move.w #18,X:DONE-1
        bra unexpected_irq
irq_19:  move.w #19,X:DONE-1
        bra unexpected_irq
irq_20:  move.w #20,X:DONE-1
        bra unexpected_irq
irq_21:  move.w #21,X:DONE-1
        bra unexpected_irq
irq_22:  move.w #22,X:DONE-1
        bra unexpected_irq
irq_23:  move.w #23,X:DONE-1
        bra unexpected_irq
irq_24:  move.w #24,X:DONE-1
        bra unexpected_irq
irq_25:  move.w #25,X:DONE-1
        bra unexpected_irq
irq_26:  move.w #26,X:DONE-1
        bra unexpected_irq
irq_27:  move.w #27,X:DONE-1
        bra unexpected_irq
irq_28:  move.w #28,X:DONE-1
        bra unexpected_irq
irq_29:  move.w #29,X:DONE-1
        bra unexpected_irq
irq_30:  move.w #30,X:DONE-1
        bra unexpected_irq
irq_31:  move.w #31,X:DONE-1
        bra unexpected_irq
irq_32:  move.w #32,X:DONE-1
        bra unexpected_irq
irq_33:  move.w #33,X:DONE-1
        bra unexpected_irq
irq_34:  move.w #34,X:DONE-1
        bra unexpected_irq
irq_35:  move.w #35,X:DONE-1
        bra unexpected_irq
irq_36:  move.w #36,X:DONE-1
        bra unexpected_irq
irq_37:  move.w #37,X:DONE-1
        bra unexpected_irq
irq_38:  move.w #38,X:DONE-1
        bra unexpected_irq
irq_39:  move.w #39,X:DONE-1
        bra unexpected_irq
irq_40:  move.w #40,X:DONE-1
        bra unexpected_irq
irq_41:  move.w #41,X:DONE-1
        bra unexpected_irq
irq_42:  move.w #42,X:DONE-1
        bra unexpected_irq
irq_43:  move.w #43,X:DONE-1
        bra unexpected_irq
irq_44:  move.w #44,X:DONE-1
        bra unexpected_irq
irq_45:  move.w #45,X:DONE-1
        bra unexpected_irq
irq_46:  move.w #46,X:DONE-1
        bra unexpected_irq
irq_47:  move.w #47,X:DONE-1
        bra unexpected_irq
irq_48:  move.w #48,X:DONE-1
        bra unexpected_irq
irq_49:  move.w #49,X:DONE-1
        bra unexpected_irq
irq_50:  move.w #50,X:DONE-1
        bra unexpected_irq
irq_51:  move.w #51,X:DONE-1
        bra unexpected_irq
irq_52:  move.w #52,X:DONE-1
        bra unexpected_irq
irq_53:  move.w #53,X:DONE-1
        bra unexpected_irq
irq_54:  move.w #54,X:DONE-1
        bra unexpected_irq
irq_55:  move.w #55,X:DONE-1
        bra unexpected_irq
irq_56:  move.w #56,X:DONE-1
        bra unexpected_irq
irq_57:  move.w #57,X:DONE-1
        bra unexpected_irq
irq_58:  move.w #58,X:DONE-1
        bra unexpected_irq
irq_59:  move.w #59,X:DONE-1
        bra unexpected_irq
irq_60:  move.w #60,X:DONE-1
        bra unexpected_irq
irq_61:  move.w #61,X:DONE-1
        bra unexpected_irq
irq_62:  move.w #62,X:DONE-1
        bra unexpected_irq
irq_63:  move.w #63,X:DONE-1
        bra unexpected_irq
irq_64:  move.w #64,X:DONE-1
        bra unexpected_irq
irq_65:  move.w #65,X:DONE-1
        bra unexpected_irq
irq_66:  move.w #66,X:DONE-1
        bra unexpected_irq
irq_67:  move.w #67,X:DONE-1
        bra unexpected_irq
irq_68:  move.w #68,X:DONE-1
        bra unexpected_irq
irq_69:  move.w #69,X:DONE-1
        bra unexpected_irq
irq_70:  move.w #70,X:DONE-1
        bra unexpected_irq
irq_71:  move.w #71,X:DONE-1
        bra unexpected_irq
irq_72:  move.w #72,X:DONE-1
        bra unexpected_irq
irq_73:  move.w #73,X:DONE-1
        bra unexpected_irq
irq_74:  move.w #74,X:DONE-1
        bra unexpected_irq
irq_75:  move.w #75,X:DONE-1
        bra unexpected_irq
irq_76:  move.w #76,X:DONE-1
        bra unexpected_irq
irq_77:  move.w #77,X:DONE-1
        bra unexpected_irq
irq_78:  move.w #78,X:DONE-1
        bra unexpected_irq
irq_79:  move.w #79,X:DONE-1
        bra unexpected_irq
irq_80:  move.w #80,X:DONE-1
        bra unexpected_irq
irq_81:  move.w #81,X:DONE-1
        bra unexpected_irq
irq_82:  move.w #82,X:DONE-1
        bra unexpected_irq
irq_83:  move.w #83,X:DONE-1
        bra unexpected_irq
irq_84:  move.w #84,X:DONE-1
        bra unexpected_irq
irq_85:  move.w #85,X:DONE-1
        bra unexpected_irq
irq_86:  move.w #86,X:DONE-1
        bra unexpected_irq
irq_87:  move.w #87,X:DONE-1
        bra unexpected_irq
irq_88:  move.w #88,X:DONE-1
        bra unexpected_irq
irq_89:  move.w #89,X:DONE-1
        bra unexpected_irq
irq_90:  move.w #90,X:DONE-1
        bra unexpected_irq
irq_91:  move.w #91,X:DONE-1
        bra unexpected_irq
irq_92:  move.w #92,X:DONE-1
        bra unexpected_irq
irq_93:  move.w #93,X:DONE-1
        bra unexpected_irq
irq_94:  move.w #94,X:DONE-1
        bra unexpected_irq
irq_95:  move.w #95,X:DONE-1
        bra unexpected_irq
irq_96:  move.w #96,X:DONE-1
        bra unexpected_irq
irq_97:  move.w #97,X:DONE-1
        bra unexpected_irq
irq_98:  move.w #98,X:DONE-1
        bra unexpected_irq
irq_99:  move.w #99,X:DONE-1
        bra unexpected_irq
irq_100:  move.w #100,X:DONE-1
        bra unexpected_irq
irq_101:  move.w #101,X:DONE-1
        bra unexpected_irq
irq_102:  move.w #102,X:DONE-1
        bra unexpected_irq
irq_103:  move.w #103,X:DONE-1
        bra unexpected_irq
irq_104:  move.w #104,X:DONE-1
        bra unexpected_irq
irq_105:  move.w #105,X:DONE-1
        bra unexpected_irq
irq_106:  move.w #106,X:DONE-1
        bra unexpected_irq
irq_107:  move.w #107,X:DONE-1
        bra unexpected_irq
irq_108:  move.w #108,X:DONE-1
        bra unexpected_irq
irq_109:  move.w #109,X:DONE-1
        bra unexpected_irq
irq_110:  move.w #110,X:DONE-1
        bra unexpected_irq
irq_111:  move.w #111,X:DONE-1
        bra unexpected_irq
t16_never:
        move.w #$bad,X:RES+24
        bra unexpected_irq
unexpected_irq:
        debughlt
        bra unexpected_irq
