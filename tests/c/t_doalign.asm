; DO loops entered shortly after a conditional branch (docs/hardware-findings.md
; 13): a DO within two instructions of a not-taken Bcc skips its body on the
; chip unless dsc-as separates them (tools/isa/hazards.py). A 2-word body
; (inc.w Y1, nop); Y0 = count in, Y0 = iterations out.
        .text
v_blt_do:
        move.w  #0,Y1
        cmp.w   #1,Y0
        blt     v_blt_do_e
        do      Y0,v_blt_do_e
        inc.w   Y1
        nop
v_blt_do_e:
        move.w  Y1,Y0
        rts
v_blt_nop:
        move.w  #0,Y1
        cmp.w   #1,Y0
        blt     v_blt_nop_e
        nop
        do      Y0,v_blt_nop_e
        inc.w   Y1
        nop
v_blt_nop_e:
        move.w  Y1,Y0
        rts
v_blt_asra:
        move.w  #0,Y1
        cmp.w   #1,Y0
        blt     v_blt_asra_e
        asra    R2
        do      Y0,v_blt_asra_e
        inc.w   Y1
        nop
v_blt_asra_e:
        move.w  Y1,Y0
        rts
v_beq_asra:
        move.w  #0,Y1
        tst.w   Y0
        beq     v_beq_asra_e
        asra    R2
        do      Y0,v_beq_asra_e
        inc.w   Y1
        nop
v_beq_asra_e:
        move.w  Y1,Y0
        rts
v_blt_asra_nop:
        move.w  #0,Y1
        cmp.w   #1,Y0
        blt     v_blt_asra_nop_e
        asra    R2
        nop
        do      Y0,v_blt_asra_nop_e
        inc.w   Y1
        nop
v_blt_asra_nop_e:
        move.w  Y1,Y0
        rts
v_asra:
        move.w  #0,Y1
        asra    R2
        do      Y0,v_asra_e
        inc.w   Y1
        nop
v_asra_e:
        move.w  Y1,Y0
        rts
