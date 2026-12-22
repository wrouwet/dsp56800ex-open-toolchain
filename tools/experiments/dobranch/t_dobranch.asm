; Branches inside a DO loop (docs/hardware-findings.md 14): a conditional
; branch (or BRAD) taken to a target k words before the loop's last word
; (LA - k), every iteration (take) or every other one (alt, altd for BRAD).
; Each counts its iterations: Y0 = count in, Y0 = iterations out. All
; one-word instructions; the branch skips three NOPs. A runaway loop stops
; after 200 iterations (ENDDO at the top of the body).
        .text
v_take0:
        move.w  #0,Y1
        do      Y0,v_take0_e
        inc.w   Y1
        cmp.w   #200,Y1
        blt     v_take0_g
        enddo
        bra     v_take0_e
v_take0_g:
        nop
        tst.w   Y1
        bne     v_take0_t
        nop
        nop
        nop
v_take0_t:
        nop
v_take0_e:
        move.w  Y1,Y0
        rts
v_take1:
        move.w  #0,Y1
        do      Y0,v_take1_e
        inc.w   Y1
        cmp.w   #200,Y1
        blt     v_take1_g
        enddo
        bra     v_take1_e
v_take1_g:
        nop
        tst.w   Y1
        bne     v_take1_t
        nop
        nop
        nop
v_take1_t:
        nop
        nop
v_take1_e:
        move.w  Y1,Y0
        rts
v_take2:
        move.w  #0,Y1
        do      Y0,v_take2_e
        inc.w   Y1
        cmp.w   #200,Y1
        blt     v_take2_g
        enddo
        bra     v_take2_e
v_take2_g:
        nop
        tst.w   Y1
        bne     v_take2_t
        nop
        nop
        nop
v_take2_t:
        nop
        nop
        nop
v_take2_e:
        move.w  Y1,Y0
        rts
v_take3:
        move.w  #0,Y1
        do      Y0,v_take3_e
        inc.w   Y1
        cmp.w   #200,Y1
        blt     v_take3_g
        enddo
        bra     v_take3_e
v_take3_g:
        nop
        tst.w   Y1
        bne     v_take3_t
        nop
        nop
        nop
v_take3_t:
        nop
        nop
        nop
        nop
v_take3_e:
        move.w  Y1,Y0
        rts
v_take4:
        move.w  #0,Y1
        do      Y0,v_take4_e
        inc.w   Y1
        cmp.w   #200,Y1
        blt     v_take4_g
        enddo
        bra     v_take4_e
v_take4_g:
        nop
        tst.w   Y1
        bne     v_take4_t
        nop
        nop
        nop
v_take4_t:
        nop
        nop
        nop
        nop
        nop
v_take4_e:
        move.w  Y1,Y0
        rts
v_alt0:
        move.w  #0,Y1
        do      Y0,v_alt0_e
        inc.w   Y1
        cmp.w   #200,Y1
        blt     v_alt0_g
        enddo
        bra     v_alt0_e
v_alt0_g:
        nop
        bftsth  #1,Y1
        bcs     v_alt0_t
        nop
        nop
        nop
v_alt0_t:
        nop
v_alt0_e:
        move.w  Y1,Y0
        rts
v_alt1:
        move.w  #0,Y1
        do      Y0,v_alt1_e
        inc.w   Y1
        cmp.w   #200,Y1
        blt     v_alt1_g
        enddo
        bra     v_alt1_e
v_alt1_g:
        nop
        bftsth  #1,Y1
        bcs     v_alt1_t
        nop
        nop
        nop
v_alt1_t:
        nop
        nop
v_alt1_e:
        move.w  Y1,Y0
        rts
v_alt2:
        move.w  #0,Y1
        do      Y0,v_alt2_e
        inc.w   Y1
        cmp.w   #200,Y1
        blt     v_alt2_g
        enddo
        bra     v_alt2_e
v_alt2_g:
        nop
        bftsth  #1,Y1
        bcs     v_alt2_t
        nop
        nop
        nop
v_alt2_t:
        nop
        nop
        nop
v_alt2_e:
        move.w  Y1,Y0
        rts
v_alt3:
        move.w  #0,Y1
        do      Y0,v_alt3_e
        inc.w   Y1
        cmp.w   #200,Y1
        blt     v_alt3_g
        enddo
        bra     v_alt3_e
v_alt3_g:
        nop
        bftsth  #1,Y1
        bcs     v_alt3_t
        nop
        nop
        nop
v_alt3_t:
        nop
        nop
        nop
        nop
v_alt3_e:
        move.w  Y1,Y0
        rts
v_alt4:
        move.w  #0,Y1
        do      Y0,v_alt4_e
        inc.w   Y1
        cmp.w   #200,Y1
        blt     v_alt4_g
        enddo
        bra     v_alt4_e
v_alt4_g:
        nop
        bftsth  #1,Y1
        bcs     v_alt4_t
        nop
        nop
        nop
v_alt4_t:
        nop
        nop
        nop
        nop
        nop
v_alt4_e:
        move.w  Y1,Y0
        rts
v_alt5:
        move.w  #0,Y1
        do      Y0,v_alt5_e
        inc.w   Y1
        cmp.w   #200,Y1
        blt     v_alt5_g
        enddo
        bra     v_alt5_e
v_alt5_g:
        nop
        bftsth  #1,Y1
        bcs     v_alt5_t
        nop
        nop
        nop
v_alt5_t:
        nop
        nop
        nop
        nop
        nop
        nop
v_alt5_e:
        move.w  Y1,Y0
        rts
v_altd1:
        move.w  #0,Y1
        do      Y0,v_altd1_e
        inc.w   Y1
        cmp.w   #200,Y1
        blt     v_altd1_g
        enddo
        bra     v_altd1_e
v_altd1_g:
        nop
        bftsth  #1,Y1
        bcc     v_altd1_s
        brad    v_altd1_t
        nop
        nop
v_altd1_s:
        nop
        nop
        nop
v_altd1_t:
        nop
        nop
v_altd1_e:
        move.w  Y1,Y0
        rts
v_altd2:
        move.w  #0,Y1
        do      Y0,v_altd2_e
        inc.w   Y1
        cmp.w   #200,Y1
        blt     v_altd2_g
        enddo
        bra     v_altd2_e
v_altd2_g:
        nop
        bftsth  #1,Y1
        bcc     v_altd2_s
        brad    v_altd2_t
        nop
        nop
v_altd2_s:
        nop
        nop
        nop
v_altd2_t:
        nop
        nop
        nop
v_altd2_e:
        move.w  Y1,Y0
        rts
v_altd3:
        move.w  #0,Y1
        do      Y0,v_altd3_e
        inc.w   Y1
        cmp.w   #200,Y1
        blt     v_altd3_g
        enddo
        bra     v_altd3_e
v_altd3_g:
        nop
        bftsth  #1,Y1
        bcc     v_altd3_s
        brad    v_altd3_t
        nop
        nop
v_altd3_s:
        nop
        nop
        nop
v_altd3_t:
        nop
        nop
        nop
        nop
v_altd3_e:
        move.w  Y1,Y0
        rts
v_altd4:
        move.w  #0,Y1
        do      Y0,v_altd4_e
        inc.w   Y1
        cmp.w   #200,Y1
        blt     v_altd4_g
        enddo
        bra     v_altd4_e
v_altd4_g:
        nop
        bftsth  #1,Y1
        bcc     v_altd4_s
        brad    v_altd4_t
        nop
        nop
v_altd4_s:
        nop
        nop
        nop
v_altd4_t:
        nop
        nop
        nop
        nop
        nop
v_altd4_e:
        move.w  Y1,Y0
        rts
