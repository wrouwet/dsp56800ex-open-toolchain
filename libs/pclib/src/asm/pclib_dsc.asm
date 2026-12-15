; dsp56800ex power control library in 56800EX assembly: bit-exact with src/c (see
; include/pclib.h for the arithmetic). Calling convention of the LLVM
; toolchain: pointers in R2, R3, then A10 (as byte addresses: lsra makes
; word addresses), a frac16 argument in Y0, a frac16 result in Y0. C10,
; D10, R4, R5 are callee-saved; A, B, X0, Y0, Y1, R0-R3 are free.
;
; MPY/MAC give 2 * a * b exactly in a 36-bit accumulator; a move of the
; whole accumulator (A, not A1) to a 16-bit destination saturates, which
; is the C model's shift-and-saturate of the Q30 sum.

        .text

; void pc_pmeas_asm(pc_pmeas_t *m, frac16 v, frac16 i)
; pc_pmeas_t, word offsets: 0 vv, 2 ii, 4 vi, 6 sh. Each average:
; x = a b in Q30 (MPY, then ASR: exact), acc += (x - acc) >> sh with the
; 36-bit difference shifted one bit at a time (it can need 33 bits).
pc_pmeas_asm:
        lsra    R2
        tfra    R2,R3
        adda    #6,R3                   ; &m->sh
        mpy     Y0,Y0,B                 ; v^2
        jsr     pmeas_avg
        adda    #2,R2
        mpy     Y1,Y1,B                 ; i^2
        jsr     pmeas_avg
        adda    #2,R2
        mpy     Y0,Y1,B                 ; v i
        jsr     pmeas_avg
        rts
; B = 2 x; R2 points at the accumulator (vv, ii or vi), R3 at sh.
pmeas_avg:
        asr     B                       ; x, Q30
        move.l  X:(R2),A                ; acc
        sub     A,B                     ; x - acc
        move.w  X:(R3),X0               ; sh (R3 = &m->sh, set below)
        tst.w   X0
        beq     pmeas_add
pmeas_shift:
        asr     B
        dec.w   X0
        bne     pmeas_shift
pmeas_add:
        add     B,A
        move.l  A10,X:(R2)
        rts

; void pc_pmeas_get_asm(const pc_pmeas_t *m, pc_power_t *out)
; rms = dsp_sqrt_asm(2 ms): the 36-bit 2 ms (up to 2^31) gives the same
; result as the saturated Q31 value would; P = vi in Q15 (saturating move).
pc_pmeas_get_asm:
        lsra    R2
        lsra    R3
        move.l  X:(R2),A                ; vv
        asl     A
        jsr     dsp_sqrt_asm
        move.w  Y0,X:(R3)               ; vrms
        move.l  X:(R2+2),A              ; ii
        asl     A
        jsr     dsp_sqrt_asm
        move.w  Y0,X:(R3+1)             ; irms
        move.l  X:(R2+4),A              ; vi, Q30
        asl     A
        move.w  A,Y0                    ; Q15, saturated
        move.w  Y0,X:(R3+2)             ; p
        rts

; int16_t pc_thd_asm(pc_thd_t *t, frac16 x, const dsp_sincos_t *sc)
; Word offsets: 0 m, 1 k, 2 sa, 4 sb, 6 sq (longs), 8 frms, 9 rms, 10 thd.
; r(v) = dsp_sqrt_asm(sat32(2 v)): ASL, then SAT to 32 bits. dsp_sqrt_asm
; and dsp_div_asm leave R0-R5 alone; sq - f2 waits on the stack.
pc_thd_asm:
        lsra    R2
        lsra    R3
        move.w  X:(R2),X0               ; m
        move.w  X:(R3),Y1               ; sin
        mpy     Y0,Y1,B
        asr     B                       ; x sin (Q30, fits 32 bits)
        asrr.l  X0,B                    ; >> m
        move.l  X:(R2+2),A
        add     A,B
        move.l  B10,X:(R2+2)            ; sa
        move.w  X:(R3+1),Y1             ; cos
        mpy     Y0,Y1,B
        asr     B
        asrr.l  X0,B
        move.l  X:(R2+4),A
        add     A,B
        move.l  B10,X:(R2+4)            ; sb
        mpy     Y0,Y0,B
        asr     B
        asrr.l  X0,B
        move.l  X:(R2+6),A
        add     A,B
        move.l  B10,X:(R2+6)            ; sq
        move.w  X:(R2+1),B
        inc.w   B                       ; k + 1
        move.w  #1,Y1
        asll.w  X0,Y1                   ; n = 2^m
        cmp     Y1,B
        bge     thd_end
        move.w  B1,X:(R2+1)
        move.w  #0,Y0
        rts
thd_end:
        move.w  #0,X0
        move.w  X0,X:(R2+1)             ; k = 0
        adda    #2,SP
        move.l  C10,X:(SP)
        move.l  X:(R2+2),A              ; sa
        move.l  X:(R2+4),C              ; sb
        mpy32   A,A,B
        mac32   C,C,B                   ; rounded Q31 squares (OMR.R set)
        move.l  X:(SP),C
        suba    #2,SP
        asl     B
        asl     B
        tfr     B,A                     ; f2 = 4 (sa^2 + sb^2)
        move.l  X:(R2+6),B
        sub     A,B                     ; sq - f2
        tst     B
        bge     thd_h2
        clr     B
thd_h2:
        adda    #2,SP
        move.l  B10,X:(SP)              ; h2
        asl     A
        sat     A,A
        jsr     dsp_sqrt_asm
        move.w  Y0,X:(R2+8)             ; frms
        move.l  X:(R2+6),A
        asl     A
        sat     A,A
        jsr     dsp_sqrt_asm
        move.w  Y0,X:(R2+9)             ; rms
        move.l  X:(SP),A
        suba    #2,SP
        asl     A
        sat     A,A
        jsr     dsp_sqrt_asm            ; harmonic rms
        move.w  X:(R2+8),Y1
        jsr     dsp_div_asm
        move.w  Y0,X:(R2+10)            ; thd
        clr     A
        move.l  A10,X:(R2+2)
        move.l  A10,X:(R2+4)
        move.l  A10,X:(R2+6)
        move.w  #1,Y0
        rts
; frac16 pc_mppt_po_asm(pc_mppt_t *m, frac16 v, frac16 i)
; pc_mppt_t, word offsets: 0 vref, 1 step, 2 vmin, 3 vmax, 4 pprev, 5 vprev.
pc_mppt_po_asm:
        lsra    R2
        mpy     Y0,Y1,A                 ; 2 v i
        move.w  A,X0                    ; p, saturated
        move.w  X0,A
        move.w  X:(R2+4),B              ; pprev
        move.w  X0,X:(R2+4)             ; pprev = p
        cmp     B,A
        beq     po_clamp                ; same power: no step
        move.w  X:(R2+1),B              ; step (moves leave the flags)
        bgt     po_rose
        neg     B
po_rose:
        move.w  Y0,A                    ; v
        move.w  X:(R2+5),X0             ; vprev
        cmp     X0,A
        bgt     po_vup
        neg     B
po_vup:
        move.w  X:(R2),A                ; vref
        add     B,A
        bra     po_limit
po_clamp:
        move.w  X:(R2),A
po_limit:
        move.w  X:(R2+3),B              ; vmax
        cmp     B,A
        tgt     B,A
        move.w  X:(R2+2),B              ; vmin
        cmp     B,A
        tlt     B,A
        move.w  A1,Y1
        move.w  Y1,X:(R2)
        move.w  Y0,X:(R2+5)             ; vprev = v
        move.w  Y1,Y0
        rts

; frac16 pc_mppt_ic_asm(pc_mppt_t *m, frac16 v, frac16 i)
; Word offsets: 0 vref, 1 step, 2 vmin, 3 vmax, 4 iprev, 5 vprev.
; A = 2 S = 4 i v - 2 iprev v - 2 i vprev (at most 2^33: fits 36 bits).
pc_mppt_ic_asm:
        lsra    R2
        move.w  X:(R2+5),X0             ; vprev
        move.w  Y0,A
        cmp     X0,A
        bne     ic_dv
        move.w  Y1,A                    ; dV = 0: follow dI
        move.w  X:(R2+4),X0             ; iprev
        cmp     X0,A
        beq     ic_hold
        move.w  X:(R2+1),B              ; step
        bgt     ic_step
        neg     B
        bra     ic_step
ic_dv:
        mpy     Y0,Y1,A                 ; 2 v i
        asl     A                       ; 4 v i
        move.w  X:(R2+4),X0             ; iprev
        mac     -X0,Y0,A                ; - 2 iprev v
        move.w  X:(R2+5),X0             ; vprev
        mac     -X0,Y1,A                ; - 2 i vprev
        move.w  Y0,B
        cmp     X0,B                    ; sign of dV
        bgt     ic_sign
        neg     A
ic_sign:
        tst     A
        beq     ic_hold
        move.w  X:(R2+1),B              ; step (moves leave the flags)
        bgt     ic_step
        neg     B
ic_step:
        move.w  X:(R2),A                ; vref
        add     B,A
        bra     ic_limit
ic_hold:
        move.w  X:(R2),A
ic_limit:
        move.w  X:(R2+3),B              ; vmax
        cmp     B,A
        tgt     B,A
        move.w  X:(R2+2),B              ; vmin
        cmp     B,A
        tlt     B,A
        move.w  A1,X0
        move.w  X0,X:(R2)
        move.w  Y1,X:(R2+4)             ; iprev = i
        move.w  Y0,X:(R2+5)             ; vprev = v
        move.w  X0,Y0
        rts

; frac16 pc_vimp_asm(const pc_vimp_t *z, const dsp_dq_t *i, dsp_dq_t *v)
; pc_vimp_t, word offsets: 0 rv, 1 xv, 2 ith, 3 kr, 4 kx. dsp_sqrt_asm
; leaves the R registers alone; mag is kept on the stack.
pc_vimp_asm:
        lsra    R2
        lsra    R3
        move.l  A10,R1
        lsra    R1
        move.w  X:(R3),Y0               ; id
        move.w  X:(R3+1),Y1             ; iq
        mpy     Y0,Y0,A
        mac     Y1,Y1,A                 ; 2 (id^2 + iq^2)
        sat     A,A
        jsr     dsp_sqrt_asm             ; Y0 = mag
        adda    #2,SP
        move.w  Y0,X:(SP)
        move.w  Y0,A
        move.w  X:(R2+2),X0             ; ith
        sub     X0,A
        clr     B
        cmp     B,A
        tlt     B,A
        move.w  A1,X0                   ; e
        move.w  X:(R2),A                ; rv
        move.w  X:(R2+3),Y0             ; kr
        mac     Y0,X0,A
        move.w  A,Y1                    ; r, saturated
        move.w  X:(R2+1),B              ; xv
        move.w  X:(R2+4),Y0             ; kx
        mac     Y0,X0,B
        move.w  B,Y0                    ; x, saturated
        move.w  X:(R3),X0               ; id
        move.w  X:(R1),A                ; vd
        mac     -Y1,X0,A
        move.w  X:(R1+1),B              ; vq
        mac     -Y0,X0,B
        move.w  X:(R3+1),X0             ; iq
        mac     Y0,X0,A
        mac     -Y1,X0,B
        move.w  A,X0
        move.w  X0,X:(R1)
        move.w  B,X0
        move.w  X0,X:(R1+1)
        move.w  X:(SP),Y0               ; mag
        suba    #2,SP
        rts

; int16_t pc_llc_asm(pc_llc_t *c, frac16 u)
pc_llc_asm:
        lsra    R2
        move.w  X:(R2+4),Y1             ; en
        tst.w   Y1
        beq     ll_off
        move.w  X:(R2+2),X0             ; uoff
        cmp.w   X0,Y0
        bge     ll_run
        move.w  #0,Y1
        bra     ll_store
ll_off:
        move.w  X:(R2+3),X0             ; uon
        cmp.w   X0,Y0
        ble     ll_run
        move.w  #1,Y1
ll_store:
        move.w  Y1,X:(R2+4)
ll_run:
        move.w  #0,A
        tst.w   Y0
        tgt     Y0,A                    ; max(u, 0)
        move.w  X:(R2+1),Y0             ; pspan
        mpy     Y0,A1,A
        move.w  X:(R2),Y0               ; pmin
        add     A,Y0
        move.w  Y0,X:(R2+5)             ; period
        move.w  Y1,Y0
        rts

; int16_t pc_psfb_asm(pc_psfb_t *p, frac16 u, frac16 il)
; u in Y0, il in Y1; phase kept in R3, max(il, 0) in X0.
pc_psfb_asm:
        lsra    R2
        move.w  #0,A
        tst.w   Y0
        tgt     Y0,A
        move.w  A1,X0                   ; max(u, 0)
        move.w  X:(R2+1),Y0             ; phspan
        mpy     Y0,X0,A
        move.w  X:(R2),Y0               ; phmin
        add     A,Y0
        move.w  Y0,X:(R2+9)             ; phase
        move.w  Y0,R3
        move.w  #0,A
        tst.w   Y1
        tgt     Y1,A
        move.w  A1,X0                   ; max(il, 0)
        move.w  X:(R2+3),Y0             ; das
        mpy     Y0,X0,A
        move.w  X:(R2+2),Y0             ; dal
        add     A,Y0
        move.w  Y0,X:(R2+10)            ; dta
        move.w  X:(R2+5),Y0             ; dbs
        mpy     Y0,X0,A
        move.w  X:(R2+4),Y0             ; dbl
        add     A,Y0
        move.w  Y0,X:(R2+11)            ; dtb
        move.w  X:(R2+8),Y1             ; sren
        tst.w   Y1
        beq     ps_off
        move.w  X:(R2+6),Y0             ; sroff
        cmp.w   Y0,X0
        bge     ps_done
        move.w  #0,Y1
        bra     ps_store
ps_off:
        move.w  X:(R2+7),Y0             ; sron
        cmp.w   Y0,X0
        ble     ps_done
        move.w  #1,Y1
ps_store:
        move.w  Y1,X:(R2+8)
ps_done:
        move.w  R3,Y0
        rts

; void pc_ilbal_asm(pc_ilbal_t *c)
pc_ilbal_asm:
        lsra    R2
        move.w  X:(R2),X0               ; ln
        move.w  #1,Y0
        asll.w  X0,Y0                   ; n
        adda    #5,R2,R0                ; i[]
        move.w  Y0,Y1
        clr     A
il_sum:
        move.w  X:(R0)+,B
        add     B,A
        dec.w   Y1
        bne     il_sum
        rep     X0
        asr     A                       ; all 36 bits
        move.w  A1,X:(R2+13)            ; avg
        adda    #5,R2,R0
        adda    #9,R2,R1                ; dk[]
il_loop:
        move.w  X:(R2+13),A
        move.w  X:(R0)+,B
        sub     B,A
        move.w  A,X0                    ; e, saturated
        move.w  X:(R2+1),Y1             ; kb
        mpy     X0,Y1,A
        move.w  X:(R2+2),X0             ; sh
        rep     X0
        asl     A
        move.w  X:(R2+4),B              ; d
        add     B,A
        move.w  X:(R2+3),B              ; dmax
        cmp     B,A
        tgt     B,A
        clr     B
        cmp     B,A
        tlt     B,A
        move.w  A1,X:(R1)+
        dec.w   Y0
        bne     il_loop
        rts

; frac16 pc_ttpfc_asm(pc_ttpfc_t *t, frac16 vac, frac16 d)
; pc_ttpfc_t, word offsets: 0 vth, 1 step, 2 pol, 3 lim.
pc_ttpfc_asm:
        lsra    R2
        move.w  X:(R2+2),X0             ; p = pol
        move.w  Y0,A                    ; vac << 16
        move.w  X:(R2),B
        asr     B
        clr.w   B0                      ; (vth >> 1) << 16
        tst.w   X0
        beq     tt_zero
        blt     tt_neg
        cmp     B,A                     ; +1: vac < vth >> 1 ?
        bge     tt_keep
        bra     tt_off
tt_neg: neg     B                       ; -1: vac > -(vth >> 1) ?
        cmp     B,A
        ble     tt_keep
tt_off: move.w  #0,X0
tt_zero:
        move.w  X:(R2),B                ; vth << 16
        cmp     B,A
        ble     tt_z2
        move.w  #1,X0
        bra     tt_keep
tt_z2:  neg     B
        cmp     B,A
        bge     tt_keep
        move.w  #-1,X0
tt_keep:
        move.w  X:(R2+2),Y0
        cmp.w   X0,Y0
        beq     tt_same
        move.w  X0,X:(R2+2)
        move.w  #0,X:(R2+3)
tt_same:
        tst.w   X0
        beq     tt_ret0
        move.w  X:(R2+3),A              ; lim << 16
        move.w  X:(R2+1),Y0
        add     Y0,A                    ; lim + step
        move.w  A,Y0                    ; saturated
        move.w  Y0,X:(R2+3)
        move.w  Y1,A                    ; d
        move.w  Y0,B
        cmp     B,A
        tgt     B,A                     ; min(d, lim)
        tst     A
        bge     tt_pos
        clr     A
tt_pos: tst.w   X0
        blt     tt_ret
        move.w  #32767,B
        sub     A,B
        move.w  B1,Y0
        rts
tt_ret: move.w  A1,Y0
        rts
tt_ret0:
        move.w  #0,Y0
        rts

; frac16 pc_pfc_iref_asm(frac16 vpi, frac16 vin, frac16 vrms)
; vpi in Y0, vin in Y1, vrms in A. vin goes through ripple_one in a stack
; slot (in place).
pc_pfc_iref_asm:
        adda    #2,SP
        move.w  Y1,X:(SP)               ; vin
        move.w  A1,X0                   ; vrms
        mpy     X0,X0,A
        move.w  A1,Y1                   ; den = vrms^2 / 2^15
        tfra    SP,R2
        tfra    SP,R3
        jsr     ripple_one              ; mod = vpi (Y0)
        move.w  X:(SP),Y0
        suba    #2,SP
        rts

; frac16 pc_dab_phase_asm(frac16 p)
pc_dab_phase_asm:
        adda    #2,SP
        move.w  Y0,X:(SP)               ; p
        move.w  Y0,B
        abs     B                       ; |p| << 16
        clr     A
        move.w  #$4000,A1
        asl     A                       ; 2^31
        sub     B,A                     ; (1 - |p|) in Q31
        move.l  #2147483647,B
        cmp     B,A
        tgt     B,A
        jsr     dsp_sqrt_asm             ; Y0 = s
        clr     A
        move.w  #$4000,A1
        asl     A                       ; 32768 << 16
        move.w  Y0,B
        sub     B,A
        asr     A                       ; (32768 - s) / 2
        move.w  A1,Y0
        move.w  X:(SP),X0
        tst.w   X0
        bge     dab_done
        move.w  Y0,A
        neg     A
        move.w  A1,Y0
dab_done:
        suba    #2,SP
        rts

; frac16 pc_dabeps_asm(frac16 *d1, frac16 p, frac16 m)
; Frame: X:(SP) p, (SP-1) a, (SP-2) d1, (SP-3) q. dsp_sqrt_asm and
; dsp_div_asm leave R2 alone.
pc_dabeps_asm:
        lsra    R2
        adda    #4,SP
        move.w  Y0,X:(SP)               ; p
        move.w  Y0,B
        abs     B
        move.w  B,X0                    ; a, saturated
        move.w  X0,X:(SP-1)
        clr     A
        move.w  #$4000,A1
        asl     A                       ; 32768 << 16
        sub     Y1,A
        move.w  A1,Y0                   ; d1 = 32768 - m
        mpy     Y0,Y0,A                 ; 2 d1^2
        move.w  X0,B
        add     B,A                     ; + 65536 a
        clr     B
        move.w  #$4000,B1
        asl     B                       ; 2^31
        cmp     B,A
        ble     eps_d1
        move.w  X0,A
        sub     A,B                     ; (32768 - a) 65536
        tfr     B,A
        jsr     dsp_sqrt_asm             ; d1 = sqrt(1 - a)
eps_d1:
        move.w  Y0,X:(R2)
        move.w  Y0,X:(SP-2)
        clr     A
        move.w  #$4000,A1
        asl     A
        sub     Y0,A
        move.w  A1,X0                   ; q = 32768 - d1
        move.w  X0,X:(SP-3)
        mpy     Y0,X0,A                 ; A1 = e
        move.w  A1,X0
        move.w  X0,A
        asl     A                       ; 2 e << 16
        move.w  X:(SP-1),B              ; a << 16
        cmp     A,B
        blt     eps_light
        mpy     Y0,Y0,B                 ; 2 d1^2
        clr     A
        move.w  #$4000,A1
        asl     A                       ; 2^31
        sub     B,A
        move.w  X:(SP-1),B
        sub     B,A                     ; - 65536 a
        move.l  #2147483647,B
        cmp     B,A
        tgt     B,A
        jsr     dsp_sqrt_asm             ; s
        clr     A
        move.w  #$4000,A1
        asl     A
        move.w  X:(SP-2),B              ; d1
        add     B,A
        move.w  Y0,B
        sub     B,A
        asr     A                       ; (32768 + d1 - s) / 2
        move.w  A1,Y0
        bra     eps_sign
eps_light:
        add     B,A                     ; (a + 2 e) << 16
        asr     A
        asr     A
        move.w  A1,Y0                   ; floor((a + 2 e) / 4)
        move.w  X:(SP-3),Y1             ; q
        jsr     dsp_div_asm
eps_sign:
        move.w  X:(SP),X0
        tst.w   X0
        bge     eps_done
        move.w  Y0,A
        neg     A
        move.w  A1,Y0
eps_done:
        suba    #4,SP
        rts

; void pc_droop_asm(pc_droop_t *d, frac16 p, frac16 q)
; Word offsets: 0 pf, 2 qf, 4 f0, 5 v0, 6 kp, 7 kq, 8 sh, 9 f, 10 v.
; droop_one: R2 = d (words), R0 = d + axis (words), R3 = &pf or &qf, input
; in Y0.
pc_droop_asm:
        lsra    R2
        tfra    R2,R0
        tfra    R2,R3
        jsr     droop_one
        move.w  Y1,Y0
        adda    #1,R2,R0
        adda    #2,R2,R3
        jsr     droop_one
        rts

droop_one:
        move.l  X:(R3),A                ; acc
        move.w  Y0,B                    ; x << 16
        sub     A,B
        move.w  X:(R2+8),X0             ; sh
        tst.w   X0
        beq     droop_add
droop_shift:
        asr     B
        dec.w   X0
        bne     droop_shift
droop_add:
        add     B,A
        move.l  A10,X:(R3)
        move.w  A1,Y0                   ; filtered value, upper word
        move.w  X:(R0+4),A              ; f0 / v0
        move.w  X:(R0+6),X0             ; kp / kq
        mac     -Y0,X0,A
        move.w  A,X:(R0+9)              ; f / v, saturated
        rts

; frac16 pc_vienna_asm(const dsp_3ph_t *v, const dsp_3ph_t *i, frac16 v0, dsp_3ph_t *d)
pc_vienna_asm:
        lsra    R2
        lsra    R3
        move.l  A10,R1
        lsra    R1
        move.w  X:(R2),A                ; max
        tfr     A,B                     ; min
        move.w  X:(R2+1),X0
        cmp     X0,A
        bge     vn_mx1
        move.w  X0,A
vn_mx1:
        cmp     X0,B
        ble     vn_mn1
        move.w  X0,B
vn_mn1:
        move.w  X:(R2+2),X0
        cmp     X0,A
        bge     vn_mx2
        move.w  X0,A
vn_mx2:
        cmp     X0,B
        ble     vn_mn2
        move.w  X0,B
vn_mn2:
        add     B,A
        asr     A
        move.w  #0,A0                   ; floor((max + min) / 2)
        move.w  Y0,B
        sub     A,B
        move.w  B,Y0                    ; vz, saturated
        move.w  X:(R2+0),A
        add     Y0,A
        move.w  A,X0                    ; u, saturated
        move.w  X0,B
        abs     B
        move.w  #32767,A
        sub     B,A
        clr     B
        cmp     B,A
        tlt     B,A                     ; 32767 - |u|, >= 0
        move.w  X:(R3+0),Y1           ; i
        eor.w   Y1,X0                   ; sign bit set: u, i disagree
        move.w  #32767,B
        tst.w   X0
        tlt     B,A
        move.w  A1,X:(R1+0)
        move.w  X:(R2+1),A
        add     Y0,A
        move.w  A,X0                    ; u, saturated
        move.w  X0,B
        abs     B
        move.w  #32767,A
        sub     B,A
        clr     B
        cmp     B,A
        tlt     B,A                     ; 32767 - |u|, >= 0
        move.w  X:(R3+1),Y1           ; i
        eor.w   Y1,X0                   ; sign bit set: u, i disagree
        move.w  #32767,B
        tst.w   X0
        tlt     B,A
        move.w  A1,X:(R1+1)
        move.w  X:(R2+2),A
        add     Y0,A
        move.w  A,X0                    ; u, saturated
        move.w  X0,B
        abs     B
        move.w  #32767,A
        sub     B,A
        clr     B
        cmp     B,A
        tlt     B,A                     ; 32767 - |u|, >= 0
        move.w  X:(R3+2),Y1           ; i
        eor.w   Y1,X0                   ; sign bit set: u, i disagree
        move.w  #32767,B
        tst.w   X0
        tlt     B,A
        move.w  A1,X:(R1+2)
        move.w  X:(R1),X0
        move.w  X:(R3),Y1
        mpy     X0,Y1,A
        move.w  X:(R1+1),X0
        move.w  X:(R3+1),Y1
        mac     X0,Y1,A
        move.w  X:(R1+2),X0
        move.w  X:(R3+2),Y1
        mac     X0,Y1,A
        move.w  A,Y0                    ; inp, saturated
        rts

; frac16 pc_cccv_asm(pc_cccv_t *c, frac16 ev, frac16 ei)
; Word offsets: 0 piv, 8 pii (integ at 6 and 14). R4 keeps c (bytes); ei
; and uv in the frame at X:(SP-2), X:(SP-3).
pc_cccv_asm:
        adda    #4,SP
        move.l  R4,X:(SP)
        move.w  Y1,X:(SP-2)             ; ei
        tfra    R2,R4
        jsr     dsp_pi_asm               ; uv
        move.w  Y0,X:(SP-3)
        move.w  X:(SP-2),Y0
        adda    #16,R4,R2               ; &c->pii, bytes
        jsr     dsp_pi_asm               ; ui in Y0
        tfra    R4,R0
        lsra    R0
        move.w  X:(SP-3),A              ; uv
        move.w  Y0,B                    ; ui
        cmp     B,A
        blt     cv_v
        move.l  B10,X:(R0+6)            ; piv.integ = ui << 16
        bra     cv_done
cv_v:
        move.l  A10,X:(R0+14)           ; pii.integ = uv << 16
        move.w  A1,Y0
cv_done:
        move.l  X:(SP),R4
        suba    #4,SP
        rts

; int16_t pc_gprot_asm(pc_gprot_t *p, frac16 v, frac16 f)
; f kept in R3; trip collects in Y0. gp_over / gp_under: one limit at R0
; (word address) for x in X0, bit in Y1; use A, B.
pc_gprot_asm:
        lsra    R2
        move.w  Y1,R3                   ; f
        move.w  Y0,X0                   ; v
        move.w  X:(R2+24),Y0            ; trip
        tfra    R2,R0
        move.w  #1,Y1
        bsr     gp_over
        adda    #3,R2,R0
        move.w  #2,Y1
        bsr     gp_over
        adda    #6,R2,R0
        move.w  #4,Y1
        bsr     gp_under
        adda    #9,R2,R0
        move.w  #8,Y1
        bsr     gp_under
        move.w  R3,X0                   ; f
        adda    #12,R2,R0
        move.w  #16,Y1
        bsr     gp_over
        adda    #15,R2,R0
        move.w  #32,Y1
        bsr     gp_over
        adda    #18,R2,R0
        move.w  #64,Y1
        bsr     gp_under
        adda    #21,R2,R0
        move.w  #128,Y1
        bsr     gp_under
        move.w  Y0,X:(R2+24)
        rts
gp_over:
        move.w  X:(R0),B                ; thr
        move.w  X0,A
        cmp     B,A
        bgt     gp_out
        bra     gp_in
gp_under:
        move.w  X:(R0),B
        move.w  X0,A
        cmp     B,A
        blt     gp_out
gp_in:
        move.w  #0,B
        move.w  B1,X:(R0+2)             ; cnt = 0
        rts
gp_out:
        move.w  X:(R0+2),A
        move.w  #1,B
        add     B,A
        move.w  A,B                     ; saturated: stays at 32767
        move.w  B1,X:(R0+2)
        move.w  X:(R0+1),A              ; time
        cmp     A,B
        blt     gp_ret
        or.w    Y1,Y0
gp_ret:
        rts

; frac16 pc_gcurve_asm(pc_gcurve_t *g, frac16 x)
; pc_gcurve_t, word offsets: 0 x0 .. 3 x3, 4 y0 .. 7 y3, 8 sh, 10 acc
; (long). R0 points at breakpoint k (dsp_div_asm leaves R0 alone).
pc_gcurve_asm:
        lsra    R2
        tfra    R2,R0
        move.w  X:(R2),X0
        cmp.w   X0,Y0
        bgt     gc_above
        move.w  X:(R2+4),Y0             ; y0
        bra     gc_filt
gc_above:
        move.w  X:(R2+3),X0
        cmp.w   X0,Y0
        blt     gc_in
        move.w  X:(R2+7),Y0             ; y3
        bra     gc_filt
gc_in:
        move.w  X:(R2+1),X0
        cmp.w   X0,Y0
        blt     gc_seg
        adda    #1,R0
        move.w  X:(R2+2),X0
        cmp.w   X0,Y0
        blt     gc_seg
        adda    #1,R0
gc_seg:
        move.w  Y0,A
        move.w  X:(R0),X0               ; xk
        sub     X0,A
        move.w  A,Y0                    ; x - xk, saturated
        move.w  X:(R0+1),A
        sub     X0,A
        move.w  A,Y1                    ; xk+1 - xk, saturated
        jsr     dsp_div_asm              ; f
        move.w  X:(R0+4),X0             ; yk
        move.w  X:(R0+5),A
        sub     X0,A
        move.w  A,Y1                    ; dy, saturated
        mpy     Y0,Y1,A                 ; A1 = floor(dy f / 2^15)
        add     X0,A
        move.w  A,Y0                    ; q, saturated
gc_filt:
        move.w  Y0,B
        move.l  X:(R2+10),A             ; acc
        sub     A,B
        move.w  X:(R2+8),Y1             ; sh
        rep     Y1
        asr     B
        add     B,A
        move.l  A10,X:(R2+10)
        move.w  A1,Y0
        rts

; frac16 pc_pcmc_asm(pc_pcmc_t *c, frac16 iref, frac16 i0)
; pc_pcmc_t, word offsets: 0 m1, 1 m2, 2 ka, 3 dmin, 4 dmax, 5 d, 6 ipk,
; 7 inext (holds i0 across the division).
pc_pcmc_asm:
        lsra    R2
        move.w  Y1,X:(R2+7)             ; i0
        move.w  Y0,A
        sub     Y1,A
        sat     A,A                     ; iref - i0
        move.w  X:(R2+2),X0             ; ka
        move.w  X:(R2+1),Y1             ; m2
        mpy     X0,Y1,B
        move.w  B1,B                    ; ma
        move.w  X:(R2),X0               ; m1
        add     X0,B
        sat     B,B                     ; m1 + ma
        move.w  A1,Y0
        move.w  B1,Y1
        jsr     dsp_div_asm
        move.w  X:(R2+3),X0             ; dmin
        cmp.w   X0,Y0
        bge     pc_lo
        move.w  X0,Y0
pc_lo:
        move.w  X:(R2+4),X0             ; dmax
        cmp.w   X0,Y0
        ble     pc_hi
        move.w  X0,Y0
pc_hi:
        move.w  Y0,X:(R2+5)             ; d
        move.w  X:(R2+7),A              ; i0 2^16
        move.w  X:(R2),X0
        mac     X0,Y0,A                 ; + 2 m1 d
        move.w  A,X:(R2+6)              ; ipk, saturating
        move.w  X:(R2+1),X0
        mac     X0,Y0,A                 ; + 2 m2 d
        sub     X0,A                    ; - m2 2^16
        move.w  A,X:(R2+7)              ; inext, saturating
        rts

; frac16 pc_sms_asm(pc_sms_t *s, frac16 theta, frac16 f)
; pc_sms_t, word offsets: 0 fg, 1 kf, 2 sh, 3 thm, 4 x, 5 dth (holds theta
; across sin_poly).
pc_sms_asm:
        lsra    R2
        move.w  Y0,X:(R2+5)             ; theta
        move.w  Y1,A
        move.w  X:(R2),X0               ; fg
        sub     X0,A
        sat     A,A                     ; e
        move.w  A1,Y0
        move.w  X:(R2+1),X0             ; kf
        mpy     X0,Y0,A                 ; 2 kf e
        move.w  X:(R2+2),Y1             ; sh
        tst.w   Y1
        beq     sm_out
sm_shift:
        asl     A
        sat     A,A
        dec.w   Y1
        bne     sm_shift
sm_out:
        move.w  A1,Y0                   ; v >> 16
        cmp.w   #16384,Y0
        ble     sm_hi
        move.w  #16384,Y0
sm_hi:
        cmp.w   #-16384,Y0
        bge     sm_lo
        move.w  #-16384,Y0
sm_lo:
        move.w  Y0,X:(R2+4)             ; x
        jsr     sin_poly
        sat     A,A
        move.w  A1,Y0                   ; sin(pi x)
        move.w  X:(R2+3),X0             ; thm
        mpy     X0,Y0,A
        move.w  A1,Y1                   ; dth
        move.w  X:(R2+5),Y0             ; theta
        move.w  Y1,X:(R2+5)
        add     Y1,Y0                   ; wraps
        rts

; frac16 pc_vsg_asm(pc_vsg_t *g, frac16 p, frac16 q)
; pc_vsg_t, word offsets: 0 pref, 1 qref, 2 kj, 3 kd, 4 kq, 5 e0, 6 wg,
; 7 sh, 8 e, 10 dw32 (long), 12 th32 (long).
pc_vsg_asm:
        lsra    R2
        move.w  X:(R2+1),A              ; qref
        sub     Y1,A
        sat     A,A
        move.w  A1,Y1                   ; qref - q
        move.w  X:(R2+4),X0             ; kq
        move.w  X:(R2+5),B              ; e0 2^16
        mac     X0,Y1,B
        move.w  B,X:(R2+8)              ; e, saturating
        move.w  X:(R2),A                ; pref
        sub     Y0,A
        sat     A,A
        move.w  A1,X0
        move.w  X0,A                    ; a 2^16 (low word 0 after a saturation)
        move.l  X:(R2+10),B             ; dw32
        move.w  B1,Y0                   ; dwh
        move.w  X:(R2+3),X0             ; kd
        mac     -X0,Y0,A
        sat     A,A
        move.w  A1,Y0                   ; t
        move.w  X:(R2+2),X0             ; kj
        mac     X0,Y0,B
        sat     B,B
        move.l  B10,X:(R2+10)           ; dw32
        move.w  X:(R2+7),Y0             ; sh
        rep     Y0
        asr     B                       ; dw32 >> sh
        move.l  X:(R2+12),A             ; th32
        add     B,A
        move.w  X:(R2+6),X0             ; wg
        add     X0,A
        move.l  A10,X:(R2+12)           ; wraps
        move.w  A1,Y0                   ; theta
        rts

; frac16 pc_burst_asm(pc_burst_t *b, frac16 u)
; pc_burst_t, word offsets: 0 uoff, 1 uon, 2 umin, 3 minon, 4 minoff, 5 en,
; 6 cnt, 7 nb, 8 d.
pc_burst_asm:
        lsra    R2
        move.w  X:(R2+6),Y1             ; cnt
        cmp.w   #32767,Y1
        bge     bu_sat
        add.w   #1,Y1
bu_sat:
        move.w  X:(R2+5),X0             ; en
        tst.w   X0
        beq     bu_off
        move.w  X:(R2),X0               ; uoff
        cmp.w   X0,Y0
        bge     bu_keep
        move.w  X:(R2+3),X0             ; minon
        cmp.w   X0,Y1
        blt     bu_keep
        move.w  #0,X:(R2+5)
        clr.w   Y1
        bra     bu_keep
bu_off:
        move.w  X:(R2+1),X0             ; uon
        cmp.w   X0,Y0
        ble     bu_keep
        move.w  X:(R2+4),X0             ; minoff
        cmp.w   X0,Y1
        blt     bu_keep
        move.w  #1,X:(R2+5)
        clr.w   Y1
        move.w  X:(R2+7),X0
        add.w   #1,X0                   ; nb, wraps
        move.w  X0,X:(R2+7)
bu_keep:
        move.w  Y1,X:(R2+6)
        move.w  X:(R2+5),X0
        tst.w   X0
        beq     bu_zero
        move.w  X:(R2+2),X0             ; umin
        cmp.w   X0,Y0
        bgt     bu_out
        move.w  X0,Y0
        bra     bu_out
bu_zero:
        clr.w   Y0
bu_out:
        move.w  Y0,X:(R2+8)
        rts

; int16_t pc_prechg_asm(pc_prechg_t *p, frac16 vdc)
; pc_prechg_t, word offsets: 0 vok, 1 dvmin, 2 vmin, 3 tmax, 4 tset, 5 st,
; 6 cnt, 7 vlast. Y0 vdc, Y1 dv, X0 cnt.
pc_prechg_asm:
        lsra    R2
        move.w  Y0,A
        move.w  X:(R2+7),B              ; vlast
        sub     B,A
        move.w  A,Y1                    ; dv, saturated
        move.w  Y0,X:(R2+7)
        move.w  X:(R2+6),X0             ; cnt
        cmp.w   #32767,X0
        bge     pc_sat
        add.w   #1,X0
pc_sat:
        move.w  X:(R2+5),A              ; st
        tst     A
        bne     pc_n0
        move.w  Y0,A
        move.w  X:(R2),B                ; vok
        cmp     B,A
        blt     pc_t0
        move.w  Y1,A
        move.w  X:(R2+1),B              ; dvmin
        cmp     B,A
        bge     pc_t0
        move.w  #1,X:(R2+5)
        clr.w   X0
        bra     pc_out
pc_t0:
        move.w  X0,A
        move.w  X:(R2+3),B              ; tmax
        cmp     B,A
        blt     pc_out
        move.w  #3,X:(R2+5)
        bra     pc_out
pc_n0:
        move.w  #1,B
        cmp     B,A
        bne     pc_n1
        move.w  X0,A
        move.w  X:(R2+4),B              ; tset
        cmp     B,A
        blt     pc_out
        move.w  #2,X:(R2+5)
        bra     pc_out
pc_n1:
        move.w  #2,B
        cmp     B,A
        bne     pc_out
        move.w  Y0,A
        move.w  X:(R2+2),B              ; vmin
        cmp     B,A
        bge     pc_out
        move.w  #0,X:(R2+5)
        clr.w   X0
pc_out:
        move.w  X0,X:(R2+6)
        clr.w   Y0
        move.w  X:(R2+5),A
        move.w  #1,B
        cmp     B,A
        blt     pc_ret
        move.w  #2,B
        cmp     B,A
        bgt     pc_ret
        move.w  #1,Y0
pc_ret:
        rts

; int16_t pc_qrv_asm(pc_qrv_t *q, int16_t treq, int16_t tdem, int16_t tring)
; pc_qrv_t, word offsets: 0 nmax, 1 h, 2 n, 3 toff (holds treq until the
; end). Valley times stay in the accumulators with half a tick in the low
; word when tring is odd, which leaves every comparison with an integer
; unchanged.
pc_qrv_asm:
        lsra    R2
        move.w  A1,X0                   ; tring
        move.w  Y0,X:(R2+3)             ; treq
        move.w  X0,B
        asr     B
        move.w  Y1,A
        add     A,B                     ; tv(1)
        move.w  Y0,A                    ; treq
        move.w  X:(R2),Y0               ; nmax
        move.w  #1,Y1                   ; k
qv_find:
        cmp.w   Y0,Y1
        bge     qv_found
        cmp     B,A
        ble     qv_found                ; tv(k) >= treq
        add     X0,B
        add.w   #1,Y1
        bra     qv_find
qv_found:
        move.w  X:(R2+2),A              ; n
        cmp     Y0,A
        ble     qv_nhi
        move.w  Y0,A
qv_nhi:
        tst     A
        bgt     qv_nlo
        move.w  #1,A
qv_nlo:
        move.w  A1,Y0                   ; n, clamped
        cmp.w   Y0,Y1
        bge     qv_store                ; k >= n: n = k
        move.w  Y0,X:(R2+2)
        tfr     B,A
        sub     Y1,Y0
        dec.w   Y0                      ; n - 1 - k
qv_up:
        tst.w   Y0
        beq     qv_cmp
        add     X0,A
        dec.w   Y0
        bra     qv_up
qv_cmp:
        move.w  X:(R2+3),Y0             ; treq
        sub     Y0,A
        move.w  X:(R2+1),Y0             ; h
        sub     Y0,A
        tst     A
        bge     qv_store                ; treq + h <= tv(n - 1): n = k
        add     Y0,A
        move.w  X:(R2+3),Y0
        add     Y0,A
        add     X0,A
        tfr     A,B                     ; tv(n)
        move.w  X:(R2+2),Y1             ; n
qv_store:
        move.w  Y1,X:(R2+2)
        move.w  B,Y0                    ; saturates at 32767
        move.w  Y0,X:(R2+3)
        rts

; int16_t pc_shed_asm(pc_shed_t *s, frac16 i, uint16_t *ph)
; pc_shed_t, word offsets: 0 nmax, 1 ion, 2 hyst, 3 dwell, 4 n, 5 cnt.
; The thresholds are built in A as value x 2^16 (n ion < 2^18, no
; overflow) and compared with i x 2^16 in B.
pc_shed_asm:
        lsra    R2
        lsra    R3
        move.w  X:(R2+4),X0             ; n
        move.w  X:(R2+1),Y1             ; ion
        clr     A
        rep     X0
        add     Y1,A                    ; n ion
        move.w  Y0,B                    ; i
        move.w  X:(R2),Y0               ; nmax
        cmp.w   Y0,X0
        bge     sh_down
        cmp     A,B
        ble     sh_down
        inc.w   X0
        clr.w   Y0
        bra     sh_store
sh_down:
        cmp.w   #1,X0
        ble     sh_rst
        sub     Y1,A
        move.w  X:(R2+2),Y0             ; hyst
        sub     Y0,A
        cmp     A,B
        bge     sh_rst
        move.w  X:(R2+5),Y0             ; cnt
        cmp.w   #32767,Y0
        bge     sh_sat
        inc.w   Y0
sh_sat:
        move.w  X:(R2+3),Y1             ; dwell
        cmp.w   Y1,Y0
        blt     sh_store
        dec.w   X0
sh_rst:
        clr.w   Y0
sh_store:
        move.w  X0,X:(R2+4)
        move.w  Y0,X:(R2+5)
        clr     A
        move.w  X0,A0
        move.l  A10,R1
        move.l  #pc_shed_tab,R0
        adda    R1,R0
        move.w  X:(R0),Y1               ; per
        clr.w   Y0
sh_act:
        move.w  Y0,X:(R3)+
        add     Y1,Y0
        dec.w   X0
        bne     sh_act
        move.w  X:(R2),Y0
        move.w  X:(R2+4),Y1
        sub     Y1,Y0                   ; nmax - n
        tst.w   Y0
        ble     sh_ret
sh_in:
        move.w  X0,X:(R3)+              ; X0 = 0
        dec.w   Y0
        bne     sh_in
sh_ret:
        move.w  X:(R2+4),Y0
        rts

; int16_t pc_srllc_asm(pc_srllc_t *s, uint16_t per, int16_t tbd, frac16 i)
; pc_srllc_t, word offsets: 0 tgt, 1 kup, 2 kdn, 3 tmin, 4 tdead, 5 ion,
; 6 ioff, 7 en, 8 ton. per is unsigned: loaded into B1 after clr B. The
; sums run in A x 2^16 with a zero low word, so the clamps are exact.
pc_srllc_asm:
        lsra    R2
        move.w  A1,X0                   ; i
        move.w  X:(R2+5),A              ; ion
        cmp     X0,A
        blt     sr_on
        move.w  X:(R2+6),A              ; ioff
        cmp     X0,A
        bgt     sr_off
        move.w  X:(R2+7),A
        tst     A
        beq     sr_idle
        bra     sr_run
sr_on:
        move.w  #1,X:(R2+7)
        bra     sr_run
sr_off:
        move.w  #0,X:(R2+7)
sr_idle:
        move.w  X:(R2+3),X0
        move.w  X0,X:(R2+8)
        clr.w   Y0
        rts
sr_run:
        clr     B
        move.w  Y0,B1                   ; per, unsigned
        asr     B
        move.w  #0,B0
        move.w  X:(R2+4),X0             ; tdead
        sub     X0,B                    ; tmax
        move.w  X:(R2+8),A              ; ton
        tst.w   Y1
        bge     sr_np
        move.w  X:(R2+2),X0             ; kdn
        sub     X0,A
        bra     sr_cl
sr_np:
        move.w  X:(R2),X0               ; tgt
        cmp.w   X0,Y1
        ble     sr_cl
        move.w  X:(R2+1),X0             ; kup
        add     X0,A
sr_cl:
        cmp     B,A
        ble     sr_lo
        tfr     B,A
sr_lo:
        move.w  X:(R2+3),B              ; tmin
        cmp     B,A
        bge     sr_st
        tfr     B,A
sr_st:
        move.w  A1,X:(R2+8)
        move.w  A1,Y0
        rts

; frac16 pc_pffd_asm(pc_pffd_t *p, frac16 vac, frac16 vbus, frac16 iref)
; pc_pffd_t, word offsets: 0 kff, 1 kl, 2 dmin, 3 dmax, 4 iprev, 5 dpi.
; The products floored by 2^15 are the fractional products with the low
; word cleared; dsp_div_asm leaves R2 alone.
pc_pffd_asm:
        lsra    R2
        move.w  Y1,N                    ; vbus
        move.w  Y0,B
        abs     B                       ; |vac|, 36 bits
        move.w  A1,X0                   ; iref
        move.w  X:(R2+4),Y0             ; iprev
        move.w  X0,X:(R2+4)
        move.w  X0,A
        sub     Y0,A
        move.w  A,X0                    ; di, saturated
        move.w  X:(R2+1),Y0             ; kl
        mpy     X0,Y0,A
        move.w  #0,A0                   ; vL
        sub     A,B
        move.w  B,Y0                    ; sat(|vac| - vL)
        move.w  N,Y1
        jsr     dsp_div_asm              ; r
        move.w  #32767,A
        sub     Y0,A
        move.w  A,X0                    ; dff, saturated
        move.w  X:(R2),Y0               ; kff
        mpy     X0,Y0,A
        move.w  #0,A0
        move.w  X:(R2+5),Y0             ; dpi
        add     Y0,A
        move.w  X:(R2+3),B              ; dmax
        cmp     B,A
        ble     pf_lo
        tfr     B,A
pf_lo:
        move.w  X:(R2+2),B              ; dmin
        cmp     B,A
        bge     pf_st
        tfr     B,A
pf_st:
        move.w  A1,Y0
        rts

; frac16 pc_pfccap_asm(pc_pfccap_t *c, frac16 vac, frac16 iref)
; pc_pfccap_t, word offsets: 0 kc, 1 sh, 2 vprev.
pc_pfccap_asm:
        lsra    R2
        move.w  X:(R2+2),X0             ; vprev
        move.w  Y0,X:(R2+2)
        move.w  Y0,A
        sub     X0,A
        move.w  A,X0                    ; d, saturated
        move.w  Y1,B
        asr16   B,B                     ; iref
        move.w  X:(R2),Y1               ; kc
        mpy     X0,Y1,A                 ; 2 kc d
        asr     A                       ; kc d (< 2^31)
        move.w  X:(R2+1),Y1             ; sh
        asrr.l  Y1,A                    ; ic (32 bits, floor)
        tst.w   Y0
        blt     pc_neg
        sub     A,B
        bra     pc_clamp
pc_neg:
        add     A,B
pc_clamp:
        clr     A
        cmp     A,B
        tlt     A,B                     ; >= 0
        move.w  #32767,A0
        cmp     A,B
        tgt     A,B                     ; <= 32767
        move.w  B0,Y0
        rts

; frac16 pc_pfcmcm_asm(const pc_pfcmcm_t *c, frac16 vin, frac16 vo, frac16 i)
; pc_pfcmcm_t, word offsets: 0 k, 1 sh. i arrives in A1. Frame: X:(SP) i,
; (SP-1) vin; dc in N (dsp_div_asm and dsp_sqrt_asm leave R2 and N alone).
pc_pfcmcm_asm:
        lsra    R2
        adda    #2,SP
        move.w  A1,X:(SP)               ; i
        move.w  Y0,X:(SP-1)             ; vin
        jsr     dsp_div_asm              ; vin / vo
        move.w  #32767,A
        sub     Y0,A
        move.w  A1,N                    ; dc
        move.w  X:(SP),Y0               ; i
        move.w  X:(R2),Y1               ; k
        mpy     Y0,Y1,A
        move.w  A1,Y0                   ; g
        move.w  X:(SP-1),Y1             ; vin
        jsr     dsp_div_asm              ; u = g / vin
        move.w  N,Y1
        mpy     Y0,Y1,A                 ; 2 u dc
        clr     B
        cmp     B,A
        tlt     B,A                     ; >= 0
        move.w  X:(R2+1),Y1             ; sh
        move.l  #2147483647,B
        rep     Y1
        asr     B                       ; (2^31 - 1) >> sh
        cmp     B,A
        bgt     mcm_sat
        rep     Y1
        asl     A
        bra     mcm_sqrt
mcm_sat:
        move.l  #2147483647,A
mcm_sqrt:
        jsr     dsp_sqrt_asm             ; dd
        move.w  N,X0                    ; dc
        cmp.w   X0,Y0
        ble     mcm_done
        move.w  X0,Y0
mcm_done:
        suba    #2,SP
        rts

; int16_t pc_crm_asm(pc_crm_t *c, frac16 vin, frac16 vo)
; pc_crm_t, word offsets: 0 ton, 1 tzvs, 2 tmin, 3 tmax, 4 toff. The
; division is dsp_div_asm's: 16 DIV steps on 2 n give floor(n / dv).
pc_crm_asm:
        lsra    R2
        move.w  Y1,A
        sub     Y0,A                    ; (vo - vin) << 16
        move.w  X:(R2),X0               ; ton
        mpy     X0,Y0,B                 ; 2 n
        move.w  #32767,Y0               ; q saturated
        tst     A
        ble     crm_q                   ; vo <= vin
        cmp     A,B
        bge     crm_q                   ; n >= dv 2^15
        move.w  A1,Y1                   ; dv
        sxt.l   B,B
        bfclr   #1,SR
        rep     #16
        div     Y1,B
        move.w  B0,Y0                   ; q
crm_q:
        move.w  Y0,A
        move.w  X:(R2+1),Y1             ; tzvs
        add     Y1,A
        move.w  A,Y0                    ; toff, saturated
        move.w  Y0,X:(R2+4)
        move.w  Y0,A
        add     X0,A                    ; (ton + toff) << 16
        move.w  X:(R2+3),B              ; tmax
        cmp     B,A
        tgt     B,A
        move.w  X:(R2+2),B              ; tmin
        cmp     B,A
        tlt     B,A
        move.w  A1,Y0
        rts

; frac16 pc_fsbb_asm(pc_fsbb_t *c, frac16 vin, frac16 vo)
; pc_fsbb_t, word offsets: 0 dmax, 1 dmin, 2 dboost. a and b are the high
; words of the fractional products (floor of the Q15 products).
pc_fsbb_asm:
        lsra    R2
        move.w  X:(R2+1),X0             ; dmin
        move.w  X0,X:(R2+2)             ; dboost for off / buck
        move.w  #32767,A
        sub     X0,A
        move.w  A1,X0                   ; 32767 - dmin
        mpy     X0,Y1,A                 ; 2 vo (32767 - dmin)
        move.w  X:(R2),X0               ; dmax
        mpy     X0,Y0,B                 ; 2 dmax vin
        tst.w   Y0
        ble     fsbb_off
        move.w  A1,X0                   ; a
        move.w  B1,A                    ; b
        cmp     X0,A
        blt     fsbb_boost
        move.w  Y0,Y1                   ; vin
        move.w  X0,Y0
        jsr     dsp_div_asm              ; a / vin
        move.w  Y0,A
        clr     B
        cmp     B,A
        tlt     B,A                     ; >= 0
        move.w  A1,Y0
        rts
fsbb_boost:
        move.w  A1,Y0                   ; b (Y1 still vo)
        jsr     dsp_div_asm              ; b / vo
        move.w  #32767,A
        sub     Y0,A
        move.w  A1,X:(R2+2)
        move.w  X:(R2),Y0               ; dmax
        rts
fsbb_off:
        move.w  #0,Y0
        rts

; frac16 pc_fcbal_asm(pc_fcbal_t *c, frac16 d, frac16 vfc, frac16 vo)
; pc_fcbal_t, word offsets: 0 kb, 1 sh, 2 dlim, 3 i, 4 db. vo arrives in
; A1. p is computed as an integer in A0 (2 kb e shifted right 1, then sh
; with ASRR.L on the 32-bit product).
pc_fcbal_asm:
        lsra    R2
        move.w  A1,B
        asr     B
        move.w  B1,B                    ; vo >> 1, low word cleared
        move.w  Y1,A
        sub     B,A
        move.w  A,X0                    ; e, saturated
        move.w  X:(R2),Y1               ; kb
        mpy     X0,Y1,A                 ; 2 kb e
        asr     A
        move.w  X:(R2+1),X0             ; sh
        asrr.l  X0,A
        clr     B
        move.w  X:(R2+2),B0             ; dlim
        cmp     B,A
        tgt     B,A
        neg     B
        cmp     B,A
        tlt     B,A
        move.w  X:(R2+3),X0             ; i
        tst.w   X0
        bge     fcb_pos
        neg     A
fcb_pos:
        move.w  A0,X0                   ; p
        clr     B
        move.w  Y0,A
        add     X0,A
        cmp     B,A
        tlt     B,A
        move.w  #32767,B
        cmp     B,A
        tgt     B,A
        move.w  A1,Y1                   ; da
        clr     B
        move.w  Y0,A
        sub     X0,A
        cmp     B,A
        tlt     B,A
        move.w  #32767,B
        cmp     B,A
        tgt     B,A
        move.w  A1,X:(R2+4)             ; db
        move.w  Y1,Y0
        rts

; int16_t pc_clllc_asm(pc_clllc_t *c, frac16 u, frac16 dir)
; pc_clllc_t, word offsets: 0 .. 4 forward (pmin, kf, ups, kps, psmax),
; 5 .. 9 reverse, 10 per, 11 ps, 12 act. R0 points at the set in use.
pc_clllc_asm:
        lsra    R2
        tfra    R2,R0
        clr.w   X0
        tst.w   Y1
        bge     cl_fwd
        adda    #5,R0
        move.w  #1,X0
cl_fwd:
        move.w  X0,X:(R2+12)            ; act
        move.w  Y0,A                    ; u
        move.w  X:(R0+2),B              ; ups
        sub     B,A                     ; e
        blt     cl_ps
        move.w  A,X0                    ; sat16(e)
        move.w  X:(R0+1),Y1             ; kf
        mpy     X0,Y1,B
        move.w  B1,B                    ; floor, low word cleared
        move.w  X:(R0),A                ; pmin
        add     B,A
        move.w  A,Y0                    ; per, saturated
        clr.w   X0                      ; ps
        bra     cl_out
cl_ps:
        neg     A
        move.w  A,X0                    ; sat16(-e)
        move.w  X:(R0+3),Y1             ; kps
        mpy     X0,Y1,B
        move.w  B1,X0
        move.w  X:(R0+4),Y1             ; psmax
        cmp.w   Y1,X0
        ble     cl_p1
        move.w  Y1,X0
cl_p1:
        move.w  X:(R0),Y0               ; per = pmin
cl_out:
        move.w  Y0,X:(R2+10)
        move.w  X0,X:(R2+11)
        rts

; int16_t pc_psr_asm(pc_psr_t *c, frac16 v)
; pc_psr_t, word offsets: 0 dth, 1 blank, 2 k, 3 vp, 4 vknee, 5 done.
pc_psr_asm:
        lsra    R2
        move.w  X:(R2+2),X0             ; k
        cmp.w   #32767,X0
        beq     psr_k
        inc.w   X0
psr_k:
        move.w  X0,X:(R2+2)
        move.w  X:(R2+5),Y1             ; done
        tst.w   Y1
        bne     psr_zero
        move.w  X:(R2+1),Y1             ; blank
        cmp.w   Y1,X0
        ble     psr_store
        move.w  X:(R2+3),A              ; vp
        sub     Y0,A                    ; vp - v, 36 bits
        move.w  X:(R2),X0               ; dth
        cmp     X0,A
        ble     psr_store
        move.w  X:(R2+3),X0
        move.w  X0,X:(R2+4)             ; vknee
        move.w  #1,Y0
        move.w  Y0,X:(R2+5)             ; done
        rts
psr_store:
        move.w  Y0,X:(R2+3)             ; vp
psr_zero:
        clr.w   Y0
        rts

; void pc_qi_ce_asm(pc_qi_t *c, int16_t ce, frac16 ia)
; frac16 pc_qi_asm(pc_qi_t *c, frac16 ia)
; pc_qi_t, word offsets: 0 ip (long), 2 kp, 3 ki, 4 kd, 5 sh, 6 mi,
; 7 mpid, 8 sv, 9 opmin, 10 opmax, 11 id, 12 ep, 13 op. The clamps run on
; the 36-bit accumulator against limit x 2^16, so A1 is the floor of the
; clamped value.
pc_qi_ce_asm:
        lsra    R2
        mpy     Y0,Y1,A                 ; 2 ia ce
        rep     #8
        asl     A                       ; A1 = floor(ia ce / 128)
        move.w  Y1,B
        add     B,A
        move.w  A,X0                    ; id, saturated
        move.w  X0,X:(R2+11)
        move.w  X0,A
        sub     Y1,A
        move.w  A,X0
        move.w  X0,X:(R2+12)            ; ep
        clr     A
        move.l  A10,X:(R2)              ; ip
        rts

pc_qi_asm:
        lsra    R2
        move.w  X:(R2+11),A             ; id
        sub     Y0,A
        move.w  A,Y0                    ; e, saturated
        move.w  Y0,A
        move.w  X:(R2+12),X0            ; ep
        sub     X0,A
        move.w  A,Y1                    ; de, saturated
        move.w  Y0,X:(R2+12)
        move.w  X:(R2+2),X0             ; kp
        mpy     X0,Y0,A
        move.w  X:(R2+4),X0             ; kd
        mac     X0,Y1,A
        sat     A,A
        move.w  X:(R2+5),Y1             ; sh
        tst.w   Y1
        beq     qi_p
qi_shift:
        asl     A
        sat     A,A
        dec.w   Y1
        bne     qi_shift
qi_p:
        move.w  A1,Y1                   ; v >> 16
        move.l  X:(R2),A                ; ip
        move.w  X:(R2+3),X0             ; ki
        mac     X0,Y0,A
        move.w  X:(R2+6),B              ; mi
        cmp     B,A
        tgt     B,A
        neg     B
        cmp     B,A
        tlt     B,A
        move.l  A10,X:(R2)              ; ip
        move.w  Y1,B
        add     B,A
        move.w  X:(R2+7),B              ; mpid
        cmp     B,A
        tgt     B,A
        neg     B
        cmp     B,A
        tlt     B,A
        move.w  A1,Y0                   ; pid
        move.w  X:(R2+13),A             ; op
        move.w  X:(R2+8),X0             ; sv
        mac     -X0,Y0,A
        move.w  X:(R2+10),B             ; opmax
        cmp     B,A
        tgt     B,A
        move.w  X:(R2+9),B              ; opmin
        cmp     B,A
        tlt     B,A
        move.w  A1,Y0
        move.w  Y0,X:(R2+13)            ; op
        rts

; frac16 pc_leddim_asm(const pc_leddim_t *c, frac16 b, frac16 *duty)
; pc_leddim_t, word offsets: 0 bt, 1 kd, 2 sd, 3 dmin, 4 ki, 5 si, 6 g.
pc_leddim_asm:
        lsra    R2
        lsra    R3
        tst.w   Y0
        bge     ld_pos
        clr.w   Y0
ld_pos:
        move.w  X:(R2+6),X0             ; g
        tst.w   X0
        beq     ld_lin
        mpy     Y0,Y0,A
        move.w  A1,Y0                   ; b^2
ld_lin:
        move.w  X:(R2),X0               ; bt
        cmp.w   X0,Y0
        blt     ld_pwm
        move.w  #32767,X0
        move.w  X0,X:(R3)
        rts
ld_pwm:
        move.w  X:(R2+1),X0             ; kd
        mpy     X0,Y0,A
        move.w  X:(R2+2),Y1             ; sd
        tst.w   Y1
        beq     ld_d
ld_sd:
        asl     A
        sat     A,A
        dec.w   Y1
        bne     ld_sd
ld_d:
        move.w  A1,X0                   ; d
        move.w  X:(R2+3),Y1             ; dmin
        cmp.w   Y1,X0
        blt     ld_deep
        move.w  X0,X:(R3)
        move.w  X:(R2),Y0               ; bt
        rts
ld_deep:
        move.w  Y1,X:(R3)
        move.w  X:(R2+4),X0             ; ki
        mpy     X0,Y0,A
        move.w  X:(R2+5),Y1             ; si
        tst.w   Y1
        beq     ld_i
ld_si:
        asl     A
        sat     A,A
        dec.w   Y1
        bne     ld_si
ld_i:
        move.w  A1,Y0
        rts

; int16_t pc_brown_asm(pc_brown_t *c, frac16 v)
; pc_brown_t, word offsets: 0 von, 1 voff, 2 nh, 3 vz, 4 vlow, 5 tdrop,
; 6 tmax, 7 pk, 8 vpk, 9 sgn, 10 cnt, 11 low, 12 hc, 13 ok.
pc_brown_asm:
        lsra    R2
        move.w  Y0,A
        abs     A
        move.w  A,X0                    ; a, saturated
        move.w  X:(R2+10),Y1            ; cnt
        cmp.w   #32767,Y1
        beq     br_cnt
        inc.w   Y1
br_cnt:
        move.w  Y1,X:(R2+10)
        move.w  X:(R2+7),Y1             ; pk
        cmp.w   Y1,X0
        ble     br_pk
        move.w  X0,X:(R2+7)
br_pk:
        move.w  X:(R2+9),B              ; s = sgn
        move.w  X:(R2+3),Y1             ; vz
        cmp.w   Y1,Y0
        ble     br_neg
        move.w  #1,B
        bra     br_s
br_neg:
        move.w  Y0,A
        add     Y1,A                    ; v + vz, 36 bits
        tst     A
        bge     br_s
        clr     B
br_s:
        move.w  X:(R2+9),Y1
        cmp.w   Y1,B
        beq     br_low
        move.w  B1,Y1
        move.w  Y1,X:(R2+9)             ; sgn
        move.w  X:(R2+7),Y1             ; vpk = pk
        move.w  Y1,X:(R2+8)
        clr     A
        move.w  A1,X:(R2+7)             ; pk
        move.w  A1,X:(R2+10)            ; cnt
        move.w  X:(R2+13),A             ; ok
        tst     A
        beq     br_in
        move.w  X:(R2+1),B              ; voff
        cmp.w   Y1,B
        bgt     br_hit                  ; vpk < voff
        bra     br_miss
br_in:
        move.w  X:(R2),B                ; von
        cmp.w   Y1,B
        ble     br_hit                  ; vpk >= von
br_miss:
        clr.w   Y1
        bra     br_hc
br_hit:
        move.w  X:(R2+12),Y1
        inc.w   Y1
        move.w  X:(R2+2),B              ; nh
        cmp.w   Y1,B
        bgt     br_hc
        bfchg   #1,X:(R2+13)            ; ok = !ok
        clr.w   Y1
br_hc:
        move.w  Y1,X:(R2+12)            ; hc
br_low:
        move.w  X:(R2+11),Y1            ; low
        move.w  X:(R2+4),B              ; vlow
        cmp.w   X0,B
        ble     br_lz                   ; a >= vlow
        cmp.w   #32767,Y1
        beq     br_ls
        inc.w   Y1
        bra     br_ls
br_lz:
        clr.w   Y1
br_ls:
        move.w  Y1,X:(R2+11)
        move.w  X:(R2+10),X0            ; cnt
        move.w  X:(R2+6),B              ; tmax
        cmp.w   X0,B
        bgt     br_ret
        clr.w   X0
        move.w  X0,X:(R2+13)            ; ok
        move.w  X0,X:(R2+12)            ; hc
br_ret:
        move.w  X:(R2+13),Y0            ; ok
        move.w  X:(R2+5),B              ; tdrop
        cmp.w   Y1,B
        bgt     br_out
        add.w   #2,Y0
br_out:
        rts

; int16_t pc_sync_asm(pc_sync_t *c, const frac16 *m)
; pc_sync_t, word offsets: 0 dv, 1 df, 2 dth, 3 n, 4 kth, 5 fmax, 6 cnt,
; 7 trim; m: 0 ug, 1 fg, 2 thg, 3 ui, 4 fi, 5 thi. The differences and
; their magnitudes run in 36 bits and saturate once on the move.
pc_sync_asm:
        lsra    R2
        lsra    R3
        move.w  X:(R3+2),Y0             ; thg
        move.w  X:(R3+5),X0             ; thi
        sub     X0,Y0                   ; eth, wraps
        move.w  X:(R2+4),X0             ; kth
        mpy     X0,Y0,A
        move.w  X:(R2+5),B              ; fmax
        cmp     B,A
        tgt     B,A
        neg     B
        cmp     B,A
        tlt     B,A
        move.w  A1,X0
        move.w  X0,X:(R2+7)             ; trim
        clr.w   Y1                      ; in = 0
        move.w  Y0,A
        abs     A
        move.w  A,Y0                    ; |eth|, saturated
        move.w  X:(R2+2),X0             ; dth
        cmp.w   X0,Y0
        bgt     sy_cnt
        move.w  X:(R3),A                ; ug
        move.w  X:(R3+3),X0             ; ui
        sub     X0,A
        abs     A
        move.w  A,Y0
        move.w  X:(R2),X0               ; dv
        cmp.w   X0,Y0
        bgt     sy_cnt
        move.w  X:(R3+1),A              ; fg
        move.w  X:(R3+4),X0             ; fi
        sub     X0,A
        abs     A
        move.w  A,Y0
        move.w  X:(R2+1),X0             ; df
        cmp.w   X0,Y0
        bgt     sy_cnt
        move.w  X:(R2+6),Y1             ; cnt
        cmp.w   #32767,Y1
        beq     sy_cnt
        inc.w   Y1
sy_cnt:
        move.w  Y1,X:(R2+6)             ; cnt
        clr.w   Y0
        move.w  X:(R2+3),X0             ; n
        cmp.w   X0,Y1
        blt     sy_out
        move.w  #1,Y0
sy_out:
        rts

; int16_t pc_hrduty_asm(pc_hrduty_t *c, frac16 duty)
; pc_hrduty_t, word offsets: 0 per, 1 cmin, 2 cmax, 3 ord, 4 e1, 5 e2.
; The accumulator holds 2 y: the products with X0 = 1 add 2 e1 and
; -2 e2, A1 is n and A0 >> 1 the new fraction.
pc_hrduty_asm:
        lsra    R2
        tst.w   Y0
        bge     hr_pos
        clr.w   Y0
hr_pos:
        move.w  X:(R2),X0               ; per
        mpy     X0,Y0,A                 ; 2 per duty
        move.w  X:(R2+4),Y1             ; e1
        move.w  #1,X0
        mac     X0,Y1,A
        move.w  X:(R2+3),Y0             ; ord
        tst.w   Y0
        beq     hr_q
        mac     X0,Y1,A
        move.w  X:(R2+5),Y0             ; e2
        mac     -X0,Y0,A
hr_q:
        move.w  X:(R2+2),B              ; cmax
        move.w  #$ffff,B0
        cmp     B,A
        bgt     hr_clamp                ; n > cmax
        move.w  X:(R2+1),B              ; cmin
        cmp     B,A
        blt     hr_clamp                ; n < cmin
        move.w  Y1,X:(R2+5)             ; e2 = e1
        move.w  A0,X0
        lsr.w   X0
        move.w  X0,X:(R2+4)             ; e1
        move.w  A1,Y0
        rts
hr_clamp:
        move.w  B1,Y0                   ; cmax or cmin
        clr.w   X0
        move.w  X0,X:(R2+4)
        move.w  X0,X:(R2+5)
        rts

; int16_t pc_rcmu_asm(pc_rcmu_t *c, frac16 i)
; pc_rcmu_t, word offsets: 0 m, 1 idx, 2 trip, 3 thr[4], 7 nt[4],
; 11 cnt[4], 15 ring[16].
pc_rcmu_asm:
        lsra    R2
        adda    #15,R2,R0               ; ring
        move.w  X:(R2),Y1               ; m
        inc.w   Y1
        move.w  #32767,A
rc_min:
        move.w  X:(R0)+,B
        cmp     B,A
        tgt     B,A                     ; ref = min
        dec.w   Y1
        bne     rc_min
        adda    #15,R2,R1
        move.w  X:(R2+1),X0             ; idx
        move.w  X0,N
        move.w  Y0,X:(R1+N)             ; ring[idx] = i
        inc.w   X0
        move.w  X:(R2),Y1
        and.w   Y1,X0
        move.w  X0,X:(R2+1)             ; idx
        move.w  Y0,B
        sub     A,B
        move.w  B,X0                    ; jump, saturated
        move.w  X:(R2+3),B               ; thr[0]
        cmp.w   X0,B
        bge     rc_z0
        move.w  X:(R2+11),Y1             ; cnt[0]
        cmp.w   #32767,Y1
        beq     rc_s0
        inc.w   Y1
        bra     rc_s0
rc_z0:
        clr.w   Y1
rc_s0:
        move.w  Y1,X:(R2+11)
        move.w  X:(R2+7),B               ; nt[0]
        cmp.w   Y1,B
        bgt     rc_n0
        bfset   #1,X:(R2+2)             ; trip
rc_n0:
        move.w  X:(R2+4),B              ; thr[1]
        cmp.w   X0,B
        bge     rc_z1
        move.w  X:(R2+12),Y1             ; cnt[1]
        cmp.w   #32767,Y1
        beq     rc_s1
        inc.w   Y1
        bra     rc_s1
rc_z1:
        clr.w   Y1
rc_s1:
        move.w  Y1,X:(R2+12)
        move.w  X:(R2+8),B              ; nt[1]
        cmp.w   Y1,B
        bgt     rc_n1
        bfset   #2,X:(R2+2)             ; trip
rc_n1:
        move.w  X:(R2+5),B              ; thr[2]
        cmp.w   X0,B
        bge     rc_z2
        move.w  X:(R2+13),Y1             ; cnt[2]
        cmp.w   #32767,Y1
        beq     rc_s2
        inc.w   Y1
        bra     rc_s2
rc_z2:
        clr.w   Y1
rc_s2:
        move.w  Y1,X:(R2+13)
        move.w  X:(R2+9),B              ; nt[2]
        cmp.w   Y1,B
        bgt     rc_n2
        bfset   #4,X:(R2+2)             ; trip
rc_n2:
        move.w  Y0,X0                   ; level 3 on i itself
        move.w  X:(R2+6),B              ; thr[3]
        cmp.w   X0,B
        bge     rc_z3
        move.w  X:(R2+14),Y1             ; cnt[3]
        cmp.w   #32767,Y1
        beq     rc_s3
        inc.w   Y1
        bra     rc_s3
rc_z3:
        clr.w   Y1
rc_s3:
        move.w  Y1,X:(R2+14)
        move.w  X:(R2+10),B              ; nt[3]
        cmp.w   Y1,B
        bgt     rc_n3
        bfset   #8,X:(R2+2)             ; trip
rc_n3:
        move.w  X:(R2+2),Y0             ; trip
        rts

; frac16 pc_riso_asm(const frac16 *v, int16_t rsh, frac16 *r)
; v: 0 V+1, 1 V-1, 2 V+2, 3 V-2. det2 waits on the stack between the two
; divisions; ri_div is a restoring division on the 36-bit accumulators
; (n < d 2^rsh <= 2^34, so 2 n never overflows).
pc_riso_asm:
        lsra    R2
        lsra    R3
        move.w  Y0,X0                   ; rsh
        move.w  X:(R2+1),Y0             ; V-1
        move.w  X:(R2+2),Y1             ; V+2
        mpy     Y0,Y1,A
        move.w  X:(R2),Y0               ; V+1
        move.w  X:(R2+3),Y1             ; V-2
        mac     -Y0,Y1,A                ; det2
        adda    #2,SP
        move.l  A10,X:(SP)
        move.w  X:(R2+1),B
        add     Y0,B
        move.w  B,Y0                    ; u1, saturated
        mpy     Y0,Y1,B                 ; 2 V-2 u1
        jsr     ri_div
        move.w  Y1,X:(R3)               ; Rp / Rs
        move.l  X:(SP),A
        move.w  X:(R2+2),B
        move.w  X:(R2+3),Y0
        add     Y0,B
        move.w  B,Y0                    ; u2, saturated
        move.w  X:(R2),Y1               ; V+1
        mpy     Y0,Y1,B                 ; 2 V+1 u2
        jsr     ri_div
        move.w  Y1,X:(R3+1)             ; Rn / Rs
        suba    #2,SP
        move.w  X:(R3),Y0
        cmp.w   Y1,Y0
        ble     ri_min
        move.w  Y1,Y0
ri_min:
        rts
; Y1 = q(A, B) with the shift in X0; uses Y0.
ri_div:
        clr.w   Y1
        tst     A
        ble     ri_out                  ; n <= 0
        rep     X0
        asl     B                       ; d 2^rsh
        cmp     B,A
        bge     ri_sat
        move.w  #15,Y0
ri_loop:
        asl     A
        lsl.w   Y1
        cmp     B,A
        blt     ri_next
        sub     B,A
        inc.w   Y1
ri_next:
        dec.w   Y0
        bne     ri_loop
ri_out:
        rts
ri_sat:
        move.w  #32767,Y1
        rts

; frac16 pc_hiccup_asm(pc_hiccup_t *c, frac16 i, frac16 vref)
; pc_hiccup_t, word offsets: 0 ilim, 1 nocp, 2 toff, 3 step, 4 nretry,
; 5 tok, 6 st, 7 cnt, 8 oc, 9 ntry, 10 ref.
pc_hiccup_asm:
        lsra    R2
        move.w  X:(R2+6),X0             ; st
        tst.w   X0
        beq     hc_run
        cmp.w   #1,X0
        bne     hc_zero                 ; latched
        move.w  X:(R2+7),X0             ; cnt
        inc.w   X0
        move.w  X:(R2+2),B              ; toff
        cmp.w   X0,B
        bgt     hc_off
        clr.w   X0
        move.w  X0,X:(R2+6)             ; st = 0
        move.w  X0,X:(R2+8)             ; oc
hc_off:
        move.w  X0,X:(R2+7)             ; cnt
        bra     hc_clr
hc_run:
        move.w  X:(R2),X0               ; ilim
        cmp.w   X0,Y0
        ble     hc_ok
        move.w  X:(R2+8),X0             ; oc
        inc.w   X0
        move.w  X0,X:(R2+8)
        move.w  X:(R2+1),B              ; nocp
        cmp.w   X0,B
        bgt     hc_ramp
        move.w  X:(R2+9),X0             ; ntry
        inc.w   X0
        move.w  X0,X:(R2+9)
        move.w  #1,Y0
        move.w  X:(R2+4),B              ; nretry
        cmp.w   X0,B
        bge     hc_st
        move.w  #2,Y0                   ; latch
hc_st:
        move.w  Y0,X:(R2+6)             ; st
        clr.w   X0
        move.w  X0,X:(R2+7)             ; cnt
        move.w  X0,X:(R2+8)             ; oc
hc_clr:
        clr.w   Y0
        move.w  Y0,X:(R2+10)            ; ref
        rts
hc_ok:
        clr.w   X0
        move.w  X0,X:(R2+8)             ; oc
hc_ramp:
        move.w  X:(R2+7),X0             ; cnt
        cmp.w   #32767,X0
        beq     hc_tok
        inc.w   X0
        move.w  X0,X:(R2+7)
hc_tok:
        move.w  X:(R2+5),B              ; tok
        cmp.w   X0,B
        bgt     hc_ref
        clr.w   Y0
        move.w  Y0,X:(R2+9)             ; ntry = 0
hc_ref:
        move.w  X:(R2+10),A             ; ref
        move.w  X:(R2+3),B              ; step
        add     B,A
        move.w  Y1,B                    ; vref
        cmp     B,A
        tgt     B,A
        move.w  A1,Y0
        move.w  Y0,X:(R2+10)
        rts
hc_zero:
        clr.w   Y0
        rts

; frac16 pc_lshare_asm(pc_lshare_t *c, frac16 iown, frac16 ibus)
; pc_lshare_t, word offsets: 0 t (long), 2 ki, 3 db, 4 tmin, 5 tmax,
; 6 ef, 7 nf, 8 cnt, 9 fault. The clamp runs on the 36-bit sum, tmax
; first and then tmin.
pc_lshare_asm:
        lsra    R2
        move.w  Y1,A
        sub     Y0,A
        move.w  A,Y0                    ; e, saturated
        move.w  Y0,A
        abs     A
        move.w  A,X0                    ; |e|, saturated
        move.w  X:(R2+8),Y1             ; cnt
        move.w  X:(R2+6),B              ; ef
        cmp.w   X0,B
        bge     ls_cz
        cmp.w   #32767,Y1
        beq     ls_cs
        inc.w   Y1
        bra     ls_cs
ls_cz:
        clr.w   Y1
ls_cs:
        move.w  Y1,X:(R2+8)
        move.w  X:(R2+7),B              ; nf
        cmp.w   Y1,B
        bgt     ls_db
        move.w  #1,Y1
        move.w  Y1,X:(R2+9)             ; fault
ls_db:
        move.w  X:(R2+3),B              ; db
        cmp.w   X0,B
        blt     ls_int
        clr.w   Y0
ls_int:
        move.l  X:(R2),A                ; t
        move.w  X:(R2+2),X0             ; ki
        mac     X0,Y0,A
        move.w  X:(R2+5),B              ; tmax
        cmp     B,A
        tgt     B,A
        move.w  X:(R2+4),B              ; tmin
        cmp     B,A
        tlt     B,A
        move.l  A10,X:(R2)
        move.w  A1,Y0
        rts

; int16_t pc_lvrt_asm(pc_lvrt_t *c, frac16 u, dsp_dq_t *i)
; pc_lvrt_t, word offsets: 0 un, 1 db, 2 k, 3 sh, 4 imax, 5 rr, 6 ilim,
; 7 fault. The circle limit is dsp_dqlimit_asm's on two pointers (lv_lim),
; so the fault branch can give q the priority.
pc_lvrt_asm:
        lsra    R2
        lsra    R3
        move.w  Y0,A
        move.w  X:(R2),B                ; un
        sub     B,A
        move.w  A,X0                    ; dv, saturated
        move.w  X0,A
        abs     A
        move.w  A,Y1                    ; |dv|, saturated
        move.w  X:(R2+1),B              ; db
        cmp.w   Y1,B
        bge     lv_ok
        move.w  X0,A
        tst     A
        blt     lv_neg
        sub     B,A                     ; e = dv - db
        bra     lv_e
lv_neg:
        add     B,A                     ; e = dv + db
lv_e:
        move.w  A1,Y0
        move.w  X:(R2+2),Y1             ; k
        mpy     Y0,Y1,A                 ; 2 k e
        move.w  X:(R2+3),Y1             ; sh
        tst.w   Y1
        ble     lv_sh0
lv_shl:
        asl     A
        sat     A,A
        dec.w   Y1
        bne     lv_shl
lv_sh0:
        move.w  X:(R3+1),B              ; q
        sub     A,B
        sat     B,B
        move.w  B1,Y0
        move.w  Y0,X:(R3+1)
        adda    #1,R3,R0                ; q first
        tfra    R3,R1
        move.w  X:(R2+4),Y0             ; imax
        jsr     lv_lim
        move.w  X:(R3),A
        abs     A                       ; |d| <= imax
        move.w  A1,Y0
        move.w  Y0,X:(R2+6)             ; ilim
        move.w  #1,Y0
        move.w  Y0,X:(R2+7)
        rts
lv_ok:
        move.w  X:(R2+6),A              ; ilim
        move.w  X:(R2+5),B              ; rr
        add     B,A
        move.w  X:(R2+4),B              ; imax
        cmp     B,A
        tgt     B,A
        move.w  A1,Y0
        move.w  Y0,X:(R2+6)
        tfr     A,B                     ; ilim
        move.w  X:(R3),A                ; d
        cmp     B,A
        tgt     B,A
        neg     B
        cmp     B,A
        tlt     B,A
        move.w  A1,Y0
        move.w  Y0,X:(R3)
        tfra    R3,R0                   ; d first
        adda    #1,R3,R1
        move.w  X:(R2+4),Y0             ; imax
        jsr     lv_lim
        clr.w   Y0
        move.w  Y0,X:(R2+7)
        rts
; X:(R0) clamped to [-Y0, Y0], then X:(R1) to +/- sqrt(Y0^2 - X:(R0)^2);
; uses A, B, X0, Y0, Y1 (dsp_sqrt_asm leaves the R registers alone).
lv_lim:
        move.w  X:(R0),A
        move.w  Y0,B
        cmp     B,A
        tgt     B,A
        neg     B
        cmp     B,A
        tlt     B,A
        move.w  A1,Y1
        move.w  Y1,X:(R0)
        mpy     Y0,Y0,B                 ; 2 max^2
        mac     -Y1,Y1,B                ; 2 (max^2 - p^2), >= 0
        tfr     B,A
        jsr     dsp_sqrt_asm             ; Y0 = limit
        move.w  X:(R1),A
        move.w  Y0,B
        cmp     B,A
        tgt     B,A
        neg     B
        cmp     B,A
        tlt     B,A
        move.w  A1,Y0
        move.w  Y0,X:(R1)
        rts

; void pc_apf_asm(pc_apf_t *c, const frac16 *x, dsp_2ph_t *ic)
; pc_apf_t, word offsets: 0 pbar (long), 2 sh, 3 pdc, 4 p, 5 q, 6 d.
; pc and qc wait in ic; the numerators fit 32 bits (|qc| <= 32767), so
; one of them can wait on the stack while apf_dv divides the other.
pc_apf_asm:
        lsra    R2
        lsra    R3
        move.l  A10,R0
        lsra    R0
        move.w  X:(R3),X0               ; va
        move.w  X:(R3+1),Y0             ; vb
        move.w  X:(R3+2),Y1             ; ia
        mpy     X0,Y1,A
        mpy     Y0,Y1,B
        move.w  X:(R3+3),Y1             ; ib
        mac     Y0,Y1,A                 ; 2 (va ia + vb ib)
        mac     -X0,Y1,B                ; 2 (vb ia - va ib)
        move.w  A,Y1
        move.w  Y1,X:(R2+4)             ; p, saturated
        move.w  B,Y1
        move.w  Y1,X:(R2+5)             ; q
        mpy     X0,X0,A
        mac     Y0,Y0,A
        move.w  A,Y1
        move.w  Y1,X:(R2+6)             ; d
        move.w  X:(R2+4),A
        move.l  X:(R2),B                ; pbar
        sub     B,A
        move.w  X:(R2+2),Y1             ; sh
        rep     Y1
        asr     A
        add     B,A
        move.l  A10,X:(R2)
        move.w  A1,Y1
        move.w  Y1,B                    ; (pbar >> 16) 2^16
        move.w  X:(R2+3),A              ; pdc
        add     A,B
        move.w  X:(R2+4),A              ; p
        sub     A,B
        move.w  B,Y1                    ; pc, saturated
        move.w  Y1,X:(R0)
        move.w  X:(R2+5),B
        neg     B
        move.w  B,Y1                    ; qc = sat(-q)
        mpy     Y0,Y1,A                 ; 2 vb qc
        mpy     -X0,Y1,B                ; -2 va qc
        move.w  X:(R0),Y1               ; pc
        mac     X0,Y1,A                 ; 2 na
        mac     Y0,Y1,B                 ; 2 nb
        asr     A
        asr     B
        move.w  X:(R2+6),Y1             ; d
        adda    #2,SP
        move.l  A10,X:(SP)              ; na
        adda    #1,R0,R1
        jsr     apf_dv
        move.l  X:(SP),B
        suba    #2,SP
        tfra    R0,R1
        jsr     apf_dv
        rts
; X:(R1) = B / Y1 as dsp_ripple's division (B = n, Q30); uses A, B, X0
apf_dv:
        clr.w   X0                      ; sign flag
        tst     B
        beq     apf_z
        bge     apf_pos
        neg     B                       ; m = |n|
        move.w  #1,X0
apf_pos:
        cmp.w   #2,Y1                   ; d < 2: saturate
        blt     apf_sat
        clr     A
        move.w  Y1,A1
        asr     A                       ; d << 15
        cmp     A,B
        bge     apf_sat
        sxt.l   B,B
        asl     B
        bfclr   #1,SR
        rep     #16
        div     Y1,B
        clr     A
        move.w  B0,A1                   ; q < 2^15
        bra     apf_sg
apf_sat:
        clr     A
        move.w  #$8000,A1               ; +32768
apf_sg:
        tst.w   X0
        beq     apf_st
        neg     A
apf_st:
        move.w  A,X:(R1)                ; saturating: +32768 -> 32767
        rts
apf_z:
        move.w  B,X:(R1)
        rts

; int16_t pc_triac_asm(pc_triac_t *t, frac16 v)
; pc_triac_t, word offsets: 0 vh, 1 tg, 2 step, 3 cref, 4 c, 5 sgn,
; 6 cnt, 7 thalf, 8 tfire, 9 g. The ramp and the gate window compare in
; 36 bits.
pc_triac_asm:
        lsra    R2
        move.w  X:(R2+6),X0             ; cnt
        cmp.w   #32767,X0
        beq     tr_c
        inc.w   X0
tr_c:
        move.w  X:(R2),B                ; vh
        move.w  X:(R2+5),A              ; sgn
        tst     A
        bne     tr_hi
        cmp.w   Y0,B
        bge     tr_gate                 ; v <= vh
        move.w  #1,X:(R2+5)
        bra     tr_zc
tr_hi:
        neg     B                       ; -vh
        cmp.w   Y0,B
        ble     tr_gate                 ; v >= -vh
        move.w  #0,X:(R2+5)
tr_zc:
        move.w  X0,X:(R2+7)             ; thalf = cnt
        move.w  X:(R2+4),Y0             ; c
        move.w  X:(R2+3),B              ; cref
        sub     Y0,B                    ; cref - c
        move.w  X:(R2+2),A              ; step
        cmp     A,B
        tgt     A,B
        neg     A
        cmp     A,B
        tlt     A,B
        add     Y0,B
        move.w  B,Y0                    ; c, saturated
        move.w  Y0,X:(R2+4)
        move.w  X:(R2+7),Y1             ; thalf
        move.w  #32767,X0
        mpy     X0,Y1,A
        mac     -Y0,Y1,A                ; 2 thalf (32767 - c)
        move.w  A,Y1                    ; saturated
        move.w  Y1,X:(R2+8)             ; tfire
        clr.w   X0                      ; cnt = 0
tr_gate:
        move.w  X0,X:(R2+6)
        clr.w   Y0
        move.w  X:(R2+8),A              ; tfire
        move.w  X0,B                    ; cnt
        cmp     A,B
        blt     tr_out
        move.w  X:(R2+1),Y1             ; tg
        add     Y1,A                    ; tfire + tg
        cmp     A,B
        bge     tr_out
        move.w  X:(R2+7),B              ; thalf
        cmp     A,B
        ble     tr_out
        move.w  #1,Y0
tr_out:
        move.w  Y0,X:(R2+9)
        rts

; uint16_t pc_cellbal_asm(pc_cellbal_t *c, const frac16 *v)
; pc_cellbal_t, word offsets: 0 thon, 1 thoff, 2 vlow, 3 n, 4 nmax,
; 5 mask, 6 nsel, 7 vmin. R0 walks the cells up to R1 = v + n, Y0 is the
; cell's bit, Y1 the wanted cells; the search keeps the best difference
; in B and its bit in N.
pc_cellbal_asm:
        lsra    R2
        lsra    R3
        moveu.w X:(R2+3),N              ; n
        tfra    R3,R1
        adda    N,R1                    ; end
        tfra    R3,R0
        move.w  X:(R0)+,A               ; vmin
cb_min:
        cmpa    R0,R1
        beq     cb_m
        move.w  X:(R0)+,B
        cmp     B,A
        tgt     B,A
        bra     cb_min
cb_m:
        move.w  A1,X0
        move.w  X0,X:(R2+7)             ; vmin
        clr.w   Y1                      ; wanted
        move.w  X:(R2+2),B              ; vlow
        cmp     B,A
        blt     cb_pick
        move.w  #1,Y0
        tfra    R3,R0
cb_w:
        move.w  X:(R0)+,A
        sub     X0,A                    ; v[k] - vmin
        move.w  X:(R2+5),B
        and.w   Y0,B                    ; bleeding now?
        beq     cb_on
        move.w  X:(R2+1),B              ; thoff
        bra     cb_t
cb_on:
        move.w  X:(R2),B                ; thon
cb_t:
        cmp     B,A
        ble     cb_wn
        or.w    Y0,Y1
cb_wn:
        lsl.w   Y0
        cmpa    R0,R1
        bne     cb_w
cb_pick:
        move.w  #0,X:(R2+5)
        move.w  #0,X:(R2+6)
cb_sel:
        tst.w   Y1
        beq     cb_done
        move.w  X:(R2+6),A              ; nsel
        move.w  X:(R2+4),B              ; nmax
        cmp     B,A
        bge     cb_done
        move.w  #$8000,B                ; best difference
        move.w  #1,Y0
        tfra    R3,R0
cb_s:
        move.w  Y1,A
        and.w   Y0,A
        beq     cb_sn
        move.w  X:(R0),A
        sub     X0,A
        cmp     B,A
        ble     cb_sn
        tfr     A,B
        moveu.w Y0,N                    ; best bit
cb_sn:
        adda    #1,R0
        lsl.w   Y0
        cmpa    R0,R1
        bne     cb_s
        move.w  N,Y0
        move.w  X:(R2+5),B
        or.w    Y0,B
        move.w  B1,X:(R2+5)             ; mask |= best
        move.w  Y0,A
        lsl.w   Y0
        or.w    Y0,A
        move.w  N,Y0
        lsr.w   Y0
        or.w    Y0,A                    ; best and its neighbours
        move.w  A1,Y0
        not.w   Y0
        and.w   Y0,Y1
        inc.w   X:(R2+6)
        bra     cb_sel
cb_done:
        move.w  X:(R2+5),Y0
        rts

; int16_t pc_vshift_asm(pc_vshift_t *c, int16_t p)
; pc_vshift_t, word offsets: 0 pref (long), 2 sh, 3 thr, 4 narm, 5 cnt,
; 6 dth, 7 trip. The shift is apf_dv's division of (p - pr) 2^16 by pr.
pc_vshift_asm:
        lsra    R2
        tst.w   Y0
        ble     vsh_lost
        cmp.w   #32767,Y0
        beq     vsh_lost
        move.w  X:(R2+5),A              ; cnt
        tst     A
        bne     vsh_run
        move.w  Y0,A
        move.l  A10,X:(R2)              ; pref = p 2^16
        move.w  #1,X:(R2+5)
        move.w  #0,X:(R2+6)
        bra     vsh_out
vsh_lost:
        move.w  #0,X:(R2+5)
        move.w  #0,X:(R2+6)
        bra     vsh_out
vsh_run:
        move.l  X:(R2),B
        move.w  B1,Y1                   ; pr
        move.w  Y0,B
        sub     Y1,B                    ; (p - pr) 2^16
        adda    #6,R2,R1
        jsr     apf_dv                  ; dth (keeps Y0, R2)
        move.w  X:(R2+5),A              ; cnt
        move.w  X:(R2+4),B              ; narm
        cmp     B,A
        blt     vsh_inc
        move.w  X:(R2+6),A
        abs     A
        move.w  X:(R2+3),B              ; thr
        cmp     B,A
        ble     vsh_inc
        move.w  #1,X:(R2+7)
vsh_inc:
        move.w  X:(R2+5),X0
        cmp.w   #32767,X0
        beq     vsh_f
        inc.w   X0
        move.w  X0,X:(R2+5)
vsh_f:
        move.w  Y0,A
        move.l  X:(R2),B                ; pref
        sub     B,A
        move.w  X:(R2+2),X0             ; sh
        rep     X0
        asr     A
        add     B,A
        move.l  A10,X:(R2)
vsh_out:
        move.w  X:(R2+7),Y0
        rts

; frac16 pc_coil_asm(pc_coil_t *c, int16_t cmd, frac16 vsup)
; pc_coil_t, word offsets: 0 vpull, 1 vhold, 2 vdip, 3 tpull, 4 st,
; 5 cnt. The duty is dsp_div_asm(v, vsup) (vsup stays in Y1).
pc_coil_asm:
        lsra    R2
        tst.w   Y0
        bne     co_on
        move.w  #0,X:(R2+4)
        move.w  #0,X:(R2+5)
        clr.w   Y0
        rts
co_on:
        move.w  X:(R2+2),B              ; vdip
        cmp.w   Y1,B
        ble     co_ok                   ; vsup >= vdip
        move.w  #1,X:(R2+4)             ; a dip: pull in again
        move.w  #0,X:(R2+5)
        bra     co_p
co_ok:
        move.w  X:(R2+4),X0             ; st
        cmp.w   #2,X0
        beq     co_hold
        move.w  #1,X:(R2+4)
        move.w  X:(R2+5),X0             ; cnt
        cmp.w   #32767,X0
        beq     co_c
        inc.w   X0
        move.w  X0,X:(R2+5)
co_c:
        move.w  X:(R2+3),B              ; tpull
        cmp.w   X0,B
        bgt     co_p
        move.w  #2,X:(R2+4)
co_p:
        move.w  X:(R2),Y0               ; vpull
        jsr     dsp_div_asm
        rts
co_hold:
        move.w  X:(R2+1),Y0             ; vhold
        jsr     dsp_div_asm
        rts

; frac16 pc_dcir_asm(pc_dcir_t *c, frac16 v, frac16 i)
; pc_dcir_t, word offsets: 0 r (long), 2 dimin, 3 rmax, 4 sh, 5 vp, 6 ip,
; 7 n. The resistance is dsp_div_asm(dv, di).
pc_dcir_asm:
        lsra    R2
        move.w  Y0,A
        move.w  X:(R2+5),B              ; vp
        sub     B,A
        move.w  Y0,X:(R2+5)
        move.w  A,X0                    ; dv, saturated
        move.w  Y1,A
        move.w  X:(R2+6),B              ; ip
        sub     B,A
        move.w  Y1,X:(R2+6)
        move.w  A,Y1                    ; di, saturated
        move.w  Y1,A
        abs     A
        move.w  X:(R2+2),B              ; dimin
        cmp     B,A
        blt     dci_out
        move.w  X0,Y0
        jsr     dsp_div_asm              ; r1 (keeps R2)
        tst.w   Y0
        blt     dci_out
        move.w  X:(R2+3),B              ; rmax
        cmp.w   Y0,B
        blt     dci_out
        move.w  Y0,A
        move.l  X:(R2),B                ; r
        sub     B,A
        move.w  X:(R2+4),X0             ; sh
        rep     X0
        asr     A
        add     B,A
        move.l  A10,X:(R2)
        move.w  X:(R2+7),X0             ; n
        cmp.w   #32767,X0
        beq     dci_out
        inc.w   X0
        move.w  X0,X:(R2+7)
dci_out:
        move.l  X:(R2),A
        move.w  A1,Y0                   ; r >> 16
        rts

; int16_t pc_epulse_asm(pc_epulse_t *c, frac16 p)
; pc_epulse_t, word offsets: 0 eq (long), 2 acc (long), 4 pcreep, 5 tw,
; 6 cnt, 7 out. p is added at bit 0 of the long sum.
pc_epulse_asm:
        lsra    R2
        move.w  Y0,A
        abs     A
        move.w  X:(R2+4),B              ; pcreep
        cmp     B,A
        ble     ep_nc                   ; no load
        move.l  X:(R2+2),A
        move.w  Y0,B
        asr16   B,B                     ; p at bit 0
        add     B,A
        move.l  A10,X:(R2+2)
ep_nc:
        move.l  X:(R2+2),A              ; acc
        move.l  X:(R2),B                ; eq
        cmp     B,A
        blt     ep_neg
        sub     B,A
        move.w  #1,Y0                   ; import
        bra     ep_fire
ep_neg:
        neg     B
        cmp     B,A
        bgt     ep_idle
        sub     B,A                     ; acc + eq
        move.w  #-1,Y0                  ; export
ep_fire:
        move.l  A10,X:(R2+2)
        move.w  Y0,X:(R2+7)
        move.w  X:(R2+5),X0
        move.w  X0,X:(R2+6)             ; cnt = tw
        rts
ep_idle:
        move.w  X:(R2+6),X0             ; cnt
        tst.w   X0
        ble     ep_out
        dec.w   X0
        bne     ep_st
        move.w  #0,X:(R2+7)
ep_st:
        move.w  X0,X:(R2+6)
ep_out:
        move.w  X:(R2+7),Y0
        rts

; frac16 pc_gscan_asm(pc_gscan_t *c, frac16 v, frac16 i, frac16 vtrk)
; pc_gscan_t, word offsets: 0 pbest (long), 2 vstart, 3 vstop, 4 vstep,
; 5 tper, 6 tcnt, 7 st, 8 vs, 9 vbest. vtrk arrives in A1.
pc_gscan_asm:
        lsra    R2
        move.w  A1,X0                   ; vtrk
        mpy     Y0,Y1,B                 ; 2 v i
        sat     B,B                     ; -1 * -1
        move.w  X:(R2+7),A              ; st
        tst     A
        bne     gs_scan
        move.w  X:(R2+6),Y0
        inc.w   Y0                      ; tcnt + 1
        move.w  X:(R2+5),A              ; tper
        cmp.w   Y0,A
        ble     gs_start
        move.w  Y0,X:(R2+6)
        move.w  X0,Y0                   ; vtrk
        rts
gs_start:
        move.w  #1,X:(R2+7)
        move.w  #0,X:(R2+6)
        move.l  B10,X:(R2)              ; pbest = p
        move.w  X0,X:(R2+9)             ; vbest = vtrk
        move.w  X:(R2+2),Y0             ; vstart
        move.w  Y0,X:(R2+8)
        rts
gs_scan:
        move.l  X:(R2),A                ; pbest
        cmp     A,B
        ble     gs_step
        move.l  B10,X:(R2)
        move.w  X:(R2+8),Y0
        move.w  Y0,X:(R2+9)             ; vbest = vs
gs_step:
        move.w  X:(R2+8),A
        move.w  X:(R2+4),B              ; vstep
        sub     B,A
        move.w  X:(R2+3),B              ; vstop
        cmp     B,A
        bge     gs_next
        move.w  #0,X:(R2+7)
        move.w  #0,X:(R2+6)
        move.w  X:(R2+9),Y0             ; vbest
        rts
gs_next:
        move.w  A1,Y0
        move.w  Y0,X:(R2+8)
        rts

; frac16 pc_jeita_asm(pc_jeita_t *c, frac16 t)
; pc_jeita_t, word offsets: 0 th[4], 4 h, 5 i[5], 10 v[5], 15 z, 16 vlim.
; z indexes the tables through N; the thresholds +- h compare in 36 bits.
pc_jeita_asm:
        lsra    R2
        move.w  X:(R2+15),X0            ; z
        move.w  X:(R2+4),Y1             ; h
        move.w  Y0,B                    ; t
jt_up:
        cmp.w   #4,X0
        bge     jt_dn
        moveu.w X0,N
        move.w  X:(R2+N),A              ; th[z]
        add     Y1,A
        cmp     A,B
        ble     jt_dn                   ; t <= th[z] + h
        inc.w   X0
        bra     jt_up
jt_dn:
        tst.w   X0
        ble     jt_out
        dec.w   X0
        moveu.w X0,N
        move.w  X:(R2+N),A              ; th[z - 1]
        sub     Y1,A
        cmp     A,B
        blt     jt_dn                   ; t < th[z - 1] - h: down
        inc.w   X0
jt_out:
        move.w  X0,X:(R2+15)
        moveu.w X0,N
        adda    #10,R2,R0
        move.w  X:(R0+N),Y0             ; v[z]
        move.w  Y0,X:(R2+16)
        adda    #5,R2,R0
        move.w  X:(R0+N),Y0             ; i[z]
        rts

; frac16 pc_wind_asm(pc_wind_t *c, frac16 w)
; pc_wind_t, word offsets: 0 wf (long), 2 shf, 3 wcut, 4 kopt, 5 sh,
; 6 wmax, 7 kw, 8 tmax. S and its shift stay within 36 bits for sh <= 2.
pc_wind_asm:
        lsra    R2
        move.w  Y0,A
        move.l  X:(R2),B                ; wf
        sub     B,A
        move.w  X:(R2+2),X0             ; shf
        rep     X0
        asr     A
        add     B,A
        move.l  A10,X:(R2)
        move.w  A1,Y0                   ; w1
        move.w  X:(R2+3),B              ; wcut
        cmp.w   Y0,B
        ble     wd_on
        clr.w   Y0
        rts
wd_on:
        mpy     Y0,Y0,A                 ; 2 w1^2
        move.w  A,X0                    ; w2, saturated
        move.w  X:(R2+4),Y1             ; kopt
        mpy     X0,Y1,A
        move.w  X:(R2+6),B              ; wmax
        cmp.w   Y0,B
        bge     wd_sh                   ; w1 <= wmax
        move.w  Y0,B
        move.w  X:(R2+6),X0
        sub     X0,B
        move.w  B,X0                    ; w1 - wmax, saturated
        move.w  X:(R2+7),Y1             ; kw
        mac     X0,Y1,A
wd_sh:
        move.w  X:(R2+5),X0             ; sh
        rep     X0
        asl     A
        move.w  X:(R2+8),B              ; tmax
        cmp     B,A
        tgt     B,A
        clr     B
        cmp     B,A
        tlt     B,A
        move.w  A1,Y0
        rts

; frac16 pc_chg_asm(pc_chg_t *c, frac16 v, frac16 i)
; pc_chg_t, word offsets: 0 vpre, 1 ipre, 2 ichg, 3 iterm, 4 vrch,
; 5 nterm, 6 tmax, 7 st, 8 cnt, 9 t.
pc_chg_asm:
        lsra    R2
        move.w  X:(R2+7),X0             ; st
        cmp.w   #2,X0
        bne     cg_n2
        move.w  X:(R2+4),B              ; vrch
        cmp.w   Y0,B
        ble     cg_zero                 ; v >= vrch: done
        move.w  #1,X:(R2+7)             ; recharge
        move.w  #0,X:(R2+8)
        move.w  #0,X:(R2+9)
        move.w  #1,X0
cg_n2:
        cmp.w   #3,X0
        beq     cg_zero
        move.w  X:(R2+9),X0             ; t
        cmp.w   #32767,X0
        beq     cg_t
        inc.w   X0
        move.w  X0,X:(R2+9)
cg_t:
        move.w  X:(R2+6),B              ; tmax
        cmp.w   X0,B
        bge     cg_ok
        move.w  #3,X:(R2+7)             ; timer fault
        bra     cg_zero
cg_ok:
        move.w  X:(R2),B                ; vpre
        move.w  X:(R2+7),X0
        tst.w   X0
        bne     cg_fast
        cmp.w   Y0,B
        bgt     cg_pre                  ; v < vpre
        move.w  #1,X:(R2+7)
        move.w  #0,X:(R2+8)
cg_fast:
        cmp.w   Y0,B
        ble     cg_cc                   ; v >= vpre
        move.w  #0,X:(R2+7)
cg_pre:
        move.w  X:(R2+1),Y0             ; ipre
        rts
cg_cc:
        move.w  X:(R2+3),B              ; iterm
        cmp.w   Y1,B
        ble     cg_rst                  ; i >= iterm
        move.w  X:(R2+8),X0
        inc.w   X0
        move.w  X0,X:(R2+8)
        move.w  X:(R2+5),B              ; nterm
        cmp.w   X0,B
        bgt     cg_ichg
        move.w  #2,X:(R2+7)             ; done
        bra     cg_zero
cg_rst:
        move.w  #0,X:(R2+8)
cg_ichg:
        move.w  X:(R2+2),Y0             ; ichg
        rts
cg_zero:
        clr.w   Y0
        rts

; void pc_pqref_asm(const pc_pqref_t *c, const dsp_dq_t *v, dsp_dq_t *i)
; pc_pqref_t, word offsets: 0 p, 1 q, 2 imax, 3 qprio. d stays in Y1 for
; both apf_dv divisions; lv_lim (of pc_lvrt_asm) limits with either
; priority.
pc_pqref_asm:
        lsra    R2
        lsra    R3
        move.l  A10,R0
        lsra    R0
        move.w  X:(R3),X0               ; vd
        move.w  X:(R3+1),Y0             ; vq
        mpy     X0,X0,A
        mac     Y0,Y0,A
        move.w  A,Y1                    ; d, saturated
        move.w  X:(R2),Y0               ; p
        mpy     X0,Y0,A                 ; 2 vd p
        move.w  X:(R3+1),X0             ; vq
        move.w  X:(R2+1),Y0             ; q
        mac     X0,Y0,A                 ; + 2 vq q
        asr     A
        tfr     A,B
        tfra    R0,R1
        jsr     apf_dv                  ; id
        move.w  X:(R3+1),X0             ; vq
        move.w  X:(R2),Y0               ; p
        mpy     X0,Y0,B
        move.w  X:(R3),X0               ; vd
        move.w  X:(R2+1),Y0             ; q
        mac     -X0,Y0,B                ; 2 (vq p - vd q)
        asr     B
        adda    #1,R0,R1
        jsr     apf_dv                  ; iq
        move.w  X:(R2+2),Y0             ; imax
        move.w  X:(R2+3),X0
        tst.w   X0
        beq     pq_dp
        tfra    R0,R3                   ; q first: swap R0, R1
        tfra    R1,R0
        tfra    R3,R1
        jsr     lv_lim
        rts
pq_dp:
        jsr     lv_lim                  ; d first (R0), then q (R1)
        rts

; frac16 pc_secres_asm(pc_secres_t *c, frac16 f, frac16 v)
; pc_secres_t, word offsets: 0 df (long), 2 dv (long), 4 fn, 5 vn, 6 kf,
; 7 kv, 8 lim, 9 en, 10 dvo. sres_int runs one integrator.
pc_secres_asm:
        lsra    R2
        move.w  X:(R2+9),X0             ; en
        tst.w   X0
        bne     sres_on
        clr     A
        move.l  A10,X:(R2)
        move.l  A10,X:(R2+2)
        bra     sres_out
sres_on:
        move.w  Y1,X0                   ; v
        move.w  Y0,B                    ; f
        move.w  X:(R2+4),A              ; fn
        move.w  X:(R2+6),Y1             ; kf
        tfra    R2,R0
        jsr     sres_int                ; df
        move.w  X0,B                    ; v
        move.w  X:(R2+5),A              ; vn
        move.w  X:(R2+7),Y1             ; kv
        adda    #2,R2,R0
        jsr     sres_int                ; dv
sres_out:
        move.l  X:(R2+2),A
        move.w  A1,Y0
        move.w  Y0,X:(R2+10)            ; dvo
        move.l  X:(R2),A
        move.w  A1,Y0                   ; df >> 16
        rts
; X:(R0) (long) += 2 Y1 sat16(A - B), clamped to +-lim 2^16; uses A, B,
; Y0, Y1.
sres_int:
        sub     B,A
        move.w  A,Y0                    ; error, saturated
        move.l  X:(R0),A
        mac     Y0,Y1,A
        move.w  X:(R2+8),B              ; lim
        cmp     B,A
        tgt     B,A
        neg     B
        cmp     B,A
        tlt     B,A
        move.l  A10,X:(R0)
        rts

; frac16 pc_vuf_asm(pc_vuf_t *c, const dsp_2ph_t *pos, const dsp_2ph_t *neg)
; pc_vuf_t, word offsets: 0 uf (long), 2 sh, 3 thr, 4 n, 5 cnt, 6 trip.
; dsp_sqrt_asm and dsp_div_asm keep R0, R2, R3 and N; mp waits in N.
pc_vuf_asm:
        lsra    R2
        lsra    R3
        move.l  A10,R0
        lsra    R0
        move.w  X:(R3),Y0
        move.w  X:(R3+1),Y1
        mpy     Y0,Y0,A
        mac     Y1,Y1,A
        move.w  #32767,B
        move.w  #$ffff,B0
        cmp     B,A
        tgt     B,A
        jsr     dsp_sqrt_asm
        moveu.w Y0,N                    ; mp
        move.w  X:(R0),Y0
        move.w  X:(R0+1),Y1
        mpy     Y0,Y0,A
        mac     Y1,Y1,A
        move.w  #32767,B
        move.w  #$ffff,B0
        cmp     B,A
        tgt     B,A
        jsr     dsp_sqrt_asm             ; Y0 = mn
        move.w  N,Y1
        jsr     dsp_div_asm              ; Y0 = mn / mp
        move.w  Y0,A
        move.l  X:(R2),B                ; uf
        sub     B,A
        move.w  X:(R2+2),X0             ; sh
        rep     X0
        asr     A
        add     B,A
        move.l  A10,X:(R2)
        move.w  A1,Y0                   ; uf >> 16
        move.w  X:(R2+3),B              ; thr
        cmp.w   Y0,B
        blt     vu_over
        move.w  #0,X:(R2+5)
        rts
vu_over:
        move.w  X:(R2+5),X0             ; cnt
        cmp.w   #32767,X0
        beq     vu_c
        inc.w   X0
        move.w  X0,X:(R2+5)
vu_c:
        move.w  X:(R2+4),B              ; n
        cmp.w   X0,B
        bgt     vu_out
        move.w  #1,X:(R2+6)
vu_out:
        rts

; frac16 pc_scap_asm(pc_scap_t *c, frac16 v)
; pc_scap_t, word offsets: 0 vmin2, 1 k, 2 sh, 3 imax, 4 plim.
pc_scap_asm:
        lsra    R2
        mpy     Y0,Y0,A
        move.w  A,X0                    ; v2, saturated
        move.w  X0,A
        move.w  X:(R2),B                ; vmin2
        sub     B,A
        move.w  A,X0                    ; e, saturated
        move.w  X:(R2+1),Y1             ; k
        mpy     X0,Y1,A
        move.w  X:(R2+2),X0             ; sh
        rep     X0
        asl     A
        move.w  #32767,B
        move.w  #$ffff,B0
        cmp     B,A
        tgt     B,A
        clr     B
        cmp     B,A
        tlt     B,A
        move.w  A1,X0                   ; soe
        move.w  X:(R2+3),Y1             ; imax
        mpy     Y0,Y1,A
        move.w  A,Y1                    ; plim, saturated
        move.w  Y1,X:(R2+4)
        move.w  X0,Y0
        rts

; frac16 pc_lclad_asm(pc_lclad_t *a, frac16 uref, frac16 vc)
; pc_lclad_t, word offsets: 0 kc, 1 kd, 2 sh, 3 vprev, 4 icf (long).
; The Q12 products are the fractional products shifted left three times
; (36 bits); the filter difference runs in 36 bits like dsp_ema.
pc_lclad_asm:
        lsra    R2
        move.w  X:(R2+3),X0             ; vprev
        move.w  Y1,X:(R2+3)
        move.w  Y1,A
        sub     X0,A
        move.w  A,X0                    ; dv, saturated
        move.w  X:(R2),Y1               ; kc
        mpy     X0,Y1,A
        asl     A
        asl     A
        asl     A
        move.w  A,X0                    ; icr, saturated
        move.l  X:(R2+4),B              ; icf
        move.w  X0,A
        sub     B,A
        move.w  X:(R2+2),X0             ; sh
        rep     X0
        asr     A                       ; all 36 bits
        add     B,A
        move.l  A10,X:(R2+4)
        move.w  A1,X0                   ; ic
        move.w  X:(R2+1),Y1             ; kd
        mpy     X0,Y1,A
        asl     A
        asl     A
        asl     A
        move.w  #0,A0
        move.w  Y0,B
        sub     A,B
        move.w  B,Y0                    ; u, saturated
        rts

; frac16 pc_soc_asm(pc_soc_t *s, frac16 i, frac16 v)
; pc_soc_t, word offsets: 0 k, 1 irest, 2 nrest, 3 cnt, 4 kocv, 5 n,
; 6 tab (long, bytes), 8 soc (long). dsp_lut1d_asm leaves R0 and N alone:
; R0 holds s, N holds v.
pc_soc_asm:
        lsra    R2
        tfra    R2,R0
        move.w  Y1,N                    ; v
        move.w  X:(R0),X0               ; k
        mpy     Y0,X0,A                 ; 2 k i, 36 bits
        move.l  X:(R0+8),B
        add     B,A
        bsr     so_clamp
        move.l  A10,X:(R0+8)
        move.w  Y0,A
        abs     A
        move.w  X:(R0+1),B              ; irest
        cmp     B,A
        bge     so_move
        move.w  X:(R0+3),X0             ; cnt
        cmp.w   #32767,X0
        bge     so_cnt
        inc.w   X0
        bra     so_cnt
so_move:
        clr.w   X0
so_cnt:
        move.w  X0,X:(R0+3)
        move.w  X:(R0+2),Y1             ; nrest
        cmp.w   Y1,X0
        blt     so_ret
        move.w  N,Y0
        move.w  X:(R0+5),Y1             ; n
        move.l  X:(R0+6),R2
        jsr     dsp_lut1d_asm            ; so
        move.w  Y0,A
        move.l  X:(R0+8),B
        move.w  B1,B
        sub     B,A
        move.w  A,X0                    ; e, saturated
        move.w  X:(R0+4),Y0             ; kocv
        mpy     X0,Y0,A
        move.l  X:(R0+8),B
        add     B,A
        bsr     so_clamp
        move.l  A10,X:(R0+8)
so_ret:
        move.l  X:(R0+8),A
        move.w  A1,Y0
        rts
; A = clamp(A, 0, 2^31 - 1); uses B.
so_clamp:
        tst     A
        bge     so_pos
        clr     A
        rts
so_pos:
        move.l  #$7fffffff,B
        cmp     B,A
        ble     so_cr
        tfr     B,A
so_cr:
        rts

; int16_t pc_arcdet_asm(pc_arcdet_t *c, frac16 x)
; pc_arcdet_t, word offsets: 0 acc (long), 2 base (long), 4 nf, 5 n, 6 sh,
; 7 k, 8 ks, 9 floor, 10 shb, 11 ntrip, 12 cnt, 13 trip, 14 e. The frame
; level is clamped to 16 bits at bit 0 before it becomes e.
pc_arcdet_asm:
        lsra    R2
        move.w  Y0,A
        abs     A
        move.w  A,X0                    ; |x|, saturated
        move.w  X0,B
        asr16   B,B                     ; at bit 0
        move.l  X:(R2),A
        add     B,A
        move.l  A10,X:(R2)              ; acc += |x| (wraps)
        move.w  X:(R2+5),X0
        inc.w   X0                      ; n + 1
        move.w  X:(R2+4),B              ; nf
        cmp.w   X0,B
        ble     arc_frame
        move.w  X0,X:(R2+5)
        bra     arc_out
arc_frame:
        move.w  #0,X:(R2+5)
        move.w  X:(R2+6),X0             ; sh
        rep     X0
        asr     A                       ; acc >> sh, at bit 0
        clr     B
        move.w  #32767,B0
        cmp     B,A
        tgt     B,A
        move.w  #-1,B
        move.w  #$8000,B0               ; -32768
        cmp     B,A
        tlt     B,A
        move.w  A0,X0                   ; e
        move.w  X0,X:(R2+14)
        clr     A
        move.l  A10,X:(R2)              ; acc = 0
        move.l  X:(R2+2),A
        move.w  A1,Y1                   ; base >> 16
        move.w  X:(R2+7),Y0             ; k
        mpy     Y0,Y1,A
        move.w  X:(R2+8),Y1             ; ks
        rep     Y1
        asl     A
        move.w  X:(R2+9),B              ; floor 2^16
        add     B,A
        move.w  A,Y1                    ; thr, saturated
        move.w  X0,A
        move.w  Y1,B
        cmp     B,A
        bgt     arc_hit
        move.w  X:(R2+12),Y0            ; quiet frame
        tst.w   Y0
        ble     arc_base
        dec.w   Y0
        move.w  Y0,X:(R2+12)
arc_base:
        move.w  X0,A                    ; e 2^16
        move.l  X:(R2+2),B
        sub     B,A
        move.w  X:(R2+10),Y0            ; shb
        rep     Y0
        asr     A
        add     B,A
        move.l  A10,X:(R2+2)
        bra     arc_chk
arc_hit:
        move.w  X:(R2+12),Y0
        cmp.w   #32767,Y0
        beq     arc_chk
        inc.w   Y0
        move.w  Y0,X:(R2+12)
arc_chk:
        move.w  X:(R2+12),Y0            ; cnt
        move.w  X:(R2+11),B             ; ntrip
        cmp.w   Y0,B
        bgt     arc_out
        move.w  #1,X:(R2+13)
arc_out:
        move.w  X:(R2+13),Y0
        rts

; frac16 pc_dcinj_asm(pc_dcinj_t *d, frac16 x)
; pc_dcinj_t, word offsets: 0 acc (long), 2 u (long), 4 m, 5 k, 6 ki,
; 7 umax, 8 dclim, 9 ntrip, 10 cnt, 11 trip, 12 dc. u - 2 ki dc is exact in
; the 36-bit accumulator, so the clamp to +-umax 2^16 needs no sat32.
pc_dcinj_asm:
        lsra    R2
        move.l  X:(R2),A
        move.w  Y0,B
        asr16   B,B                     ; x at bit 0
        add     B,A
        move.l  A10,X:(R2)              ; acc += x
        move.w  X:(R2+5),X0
        inc.w   X0                      ; k + 1
        move.w  X0,X:(R2+5)
        move.w  X:(R2+4),Y1             ; m
        move.w  #1,B
        rep     Y1
        asl     B                       ; 2^m
        cmp.w   X0,B
        bgt     dcj_out
        move.w  #0,X:(R2+5)             ; period end
        rep     Y1
        asr     A                       ; acc >> m, at bit 0
        move.w  A0,Y0                   ; dc
        move.w  Y0,X:(R2+12)
        clr     A
        move.l  A10,X:(R2)              ; acc = 0
        move.l  X:(R2+2),A
        move.w  X:(R2+6),X0             ; ki
        mac     -X0,Y0,A                ; u - 2 ki dc
        move.w  X:(R2+7),B              ; umax 2^16
        cmp     B,A
        tgt     B,A
        neg     B
        cmp     B,A
        tlt     B,A
        move.l  A10,X:(R2+2)
        move.w  Y0,B
        abs     B                       ; |dc| 2^16
        move.w  X:(R2+8),A              ; dclim
        move.w  X:(R2+10),Y1            ; cnt
        cmp     A,B
        ble     dcj_quiet
        cmp.w   #32767,Y1
        beq     dcj_chk
        inc.w   Y1
        bra     dcj_cnt
dcj_quiet:
        move.w  #0,Y1
dcj_cnt:
        move.w  Y1,X:(R2+10)
dcj_chk:
        move.w  X:(R2+9),B              ; ntrip
        cmp.w   Y1,B
        bgt     dcj_out
        move.w  #1,X:(R2+11)
dcj_out:
        move.w  X:(R2+3),Y0             ; u >> 16
        rts

; frac16 pc_soh_asm(pc_soh_t *h, frac16 i, int16_t rest, frac16 s)
; pc_soh_t, word offsets: 0 q (long), 2 sh, 3 dsmin, 4 kf, 5 s0, 6 valid,
; 7 soh, 8 n, 9 est. N keeps s across dsp_div_asm (which keeps R2).
pc_soh_asm:
        lsra    R2
        move.w  A1,N                    ; s
        move.l  X:(R2),A
        move.w  Y0,B
        asr16   B,B                     ; i at bit 0
        add     B,A
        move.l  A10,X:(R2)              ; q += i (wraps)
        tst.w   Y1
        beq     soh_ret                 ; not at rest
        move.w  X:(R2+6),Y0
        tst.w   Y0
        bne     soh_have
        move.w  N,X:(R2+5)              ; first rest point: s0 = s
        move.w  #1,X:(R2+6)
        bra     soh_clr
soh_have:
        move.w  N,A
        move.w  X:(R2+5),B
        sub     B,A                     ; ds 2^16
        move.w  A1,Y1                   ; ds
        abs     A
        move.w  X:(R2+3),B              ; dsmin
        cmp     B,A
        blt     soh_ret                 ; too small: keep counting
        move.w  N,X:(R2+5)              ; s0 = s
        move.l  X:(R2),A
        move.w  X:(R2+2),X0             ; sh
        rep     X0
        asr     A                       ; q >> sh, at bit 0
        clr     B
        move.w  #32767,B0
        cmp     B,A
        tgt     B,A
        move.w  #-1,B
        move.w  #$8000,B0               ; -32768
        cmp     B,A
        tlt     B,A
        move.w  A0,Y0                   ; qh
        jsr     dsp_div_asm             ; est = qh / ds
        move.w  Y0,X:(R2+9)
        tst.w   Y0
        ble     soh_clr                 ; inconsistent window: dropped
        move.w  X:(R2+7),B              ; soh 2^16
        move.w  Y0,A
        sub     B,A                     ; (est - soh) 2^16
        move.w  X:(R2+4),X0             ; kf
        rep     X0
        asr     A
        add     B,A
        move.w  A1,X:(R2+7)             ; soh += (est - soh) >> kf
        move.w  X:(R2+8),Y0
        cmp.w   #32767,Y0
        bge     soh_clr
        inc.w   Y0
        move.w  Y0,X:(R2+8)             ; n
soh_clr:
        clr     A
        move.l  A10,X:(R2)              ; q = 0
soh_ret:
        move.w  X:(R2+7),Y0
        rts

; frac16 pc_sfra_asm(pc_sfra_t *s, frac16 x1, frac16 x2)
; pc_sfra_t, word offsets: 0 th, 1 dth, 2 amp, 3 sh, 4 nskip, 5 n, 6 cnt,
; 7 done, 8 sc (sin, cos), 10 s1, 12 c1, 14 s2, 16 c2 (longs). x1 in N,
; x2 in R0, the struct in R1; dsp_sincos_asm (A, B, X0, Y0, Y1) gets sc's
; byte address in R2. A sum's store through the limiter is the sat32.
pc_sfra_asm:
        tfra    R2,R1
        lsra    R1
        move.w  X:(R1+7),B
        tst.w   B
        bne     sfa_off
        move.w  Y0,N                    ; x1
        move.w  Y1,R0                   ; x2
        adda    #8,R2
        adda    #8,R2                   ; &sc (bytes)
        move.w  X:(R1),Y0               ; th
        jsr     dsp_sincos_asm
        move.w  X:(R1+6),A              ; cnt
        move.w  X:(R1+4),B              ; nskip
        cmp     B,A
        blt     sfa_count
        move.w  X:(R1+3),Y1             ; sh
        move.w  N,X0                    ; x1
        move.w  X:(R1+8),Y0             ; sin
        mpy     X0,Y0,B
        rep     Y1
        asr     B
        move.l  X:(R1+10),A
        add     B,A
        sat     A,A
        move.l  A10,X:(R1+10)           ; s1
        move.w  X:(R1+9),Y0             ; cos
        mpy     X0,Y0,B
        rep     Y1
        asr     B
        move.l  X:(R1+12),A
        add     B,A
        sat     A,A
        move.l  A10,X:(R1+12)           ; c1
        move.w  R0,X0                   ; x2
        move.w  X:(R1+8),Y0
        mpy     X0,Y0,B
        rep     Y1
        asr     B
        move.l  X:(R1+14),A
        add     B,A
        sat     A,A
        move.l  A10,X:(R1+14)           ; s2
        move.w  X:(R1+9),Y0
        mpy     X0,Y0,B
        rep     Y1
        asr     B
        move.l  X:(R1+16),A
        add     B,A
        sat     A,A
        move.l  A10,X:(R1+16)           ; c2
sfa_count:
        move.w  X:(R1+6),X0
        inc.w   X0
        move.w  X0,X:(R1+6)             ; cnt + 1
        move.w  X:(R1+4),A
        move.w  X:(R1+5),B
        add     B,A                     ; nskip + n
        cmp     X0,A
        bne     sfa_th
        move.w  #1,X:(R1+7)
sfa_th:
        move.w  X:(R1),A
        move.w  X:(R1+1),B
        add     B,A                     ; th + dth, wraps in A1
        move.w  A1,X:(R1)
        move.w  X:(R1+2),X0             ; amp
        move.w  X:(R1+8),Y0
        mpy     X0,Y0,A
        move.w  A1,Y0                   ; d = amp sin >> 15
        rts
sfa_off:
        move.w  #0,Y0
        rts

; void pc_sfra_get_asm(const pc_sfra_t *s, pc_sfra_res_t *r)
; The h values go to r as scratch (0 hs1, 1 hc1, 2 hs2, 3 hc2) and are
; replaced by m1, m2, ph, k. k in R1, a1 in N across dsp_atan2_asm (which
; uses R0) and dsp_sqrt_asm.
pc_sfra_get_asm:
        lsra    R2
        lsra    R3
        clr     A
        move.l  X:(R2+10),B
        abs     B
        cmp     B,A
        tlt     B,A
        move.l  X:(R2+12),B
        abs     B
        cmp     B,A
        tlt     B,A
        move.l  X:(R2+14),B
        abs     B
        cmp     B,A
        tlt     B,A
        move.l  X:(R2+16),B
        abs     B
        cmp     B,A
        tlt     B,A                     ; the largest |sum|
        tst     A
        beq     sfg_zero
        move.w  #0,Y1                   ; k
        move.l  #$40000000,B
sfg_down:
        cmp     B,A
        blt     sfg_up0
        asr     A
        dec.w   Y1
        bra     sfg_down
sfg_up0:
        asr     B                       ; 2^29
sfg_up:
        cmp     B,A
        bge     sfg_hs
        asl     A
        inc.w   Y1
        bra     sfg_up
sfg_hs:
        move.w  Y1,R1                   ; k
        move.l  X:(R2+10),A
        jsr     sfg_h
        move.w  A1,X:(R3)               ; hs1
        move.l  X:(R2+12),A
        jsr     sfg_h
        move.w  A1,X:(R3+1)             ; hc1
        move.l  X:(R2+14),A
        jsr     sfg_h
        move.w  A1,X:(R3+2)             ; hs2
        move.l  X:(R2+16),A
        jsr     sfg_h
        move.w  A1,X:(R3+3)             ; hc2
        move.w  X:(R3+1),Y0
        move.w  X:(R3),Y1
        jsr     dsp_atan2_asm
        move.w  Y0,N                    ; a1
        move.w  X:(R3+3),Y0
        move.w  X:(R3+2),Y1
        jsr     dsp_atan2_asm
        move.w  Y0,A
        move.w  N,X0
        sub     X0,A                    ; a2 - a1, wraps in A1
        move.w  A1,N                    ; ph
        move.w  X:(R3),Y0
        mpy     Y0,Y0,A
        move.w  X:(R3+1),Y0
        mac     Y0,Y0,A                 ; 2 (hs1^2 + hc1^2)
        jsr     dsp_sqrt_asm
        move.w  Y0,X:(R3)               ; m1
        move.w  X:(R3+2),Y0
        mpy     Y0,Y0,A
        move.w  X:(R3+3),Y0
        mac     Y0,Y0,A
        jsr     dsp_sqrt_asm
        move.w  Y0,X:(R3+1)             ; m2
        move.w  N,X:(R3+2)              ; ph
        move.w  R1,Y0
        move.w  Y0,X:(R3+3)             ; k
        rts
sfg_zero:
        move.w  #0,X:(R3)
        move.w  #0,X:(R3+1)
        move.w  #0,X:(R3+2)
        move.w  #0,X:(R3+3)
        rts
; A = A 2^k (k in Y1, -2 .. 30): the upper word is then floor(v 2^k / 2^16)
sfg_h:
        tst.w   Y1
        blt     sfg_hneg
        rep     Y1
        asl     A
        rts
sfg_hneg:
        asr     A
        cmp.w   #-1,Y1
        beq     sfg_hret
        asr     A
sfg_hret:
        rts

; frac16 pc_avp_asm(pc_avp_t *a, frac16 io)
; pc_avp_t, word offsets: 0 vnom, 1 rll, 2 sh, 3 vmin, 4 vmax, 5 slew,
; 6 v, 8 il (long). The 16-bit values sit at bit 16 of A and B.
pc_avp_asm:
        lsra    R2
        move.l  X:(R2+8),A              ; il
        move.w  Y0,B                    ; io 2^16
        sub     A,B
        move.w  X:(R2+2),X0             ; sh
        rep     X0
        asr     B
        add     B,A
        move.l  A10,X:(R2+8)            ; il += floor((io 2^16 - il) / 2^sh)
        move.w  A1,Y0                   ; il >> 16
        move.w  X:(R2+1),X0             ; rll
        mpy     X0,Y0,B
        move.w  B1,Y1                   ; floor(rll i / 2^15)
        move.w  X:(R2),A                ; vnom
        sub     Y1,A
        move.w  X:(R2+4),B              ; vmax
        cmp     B,A
        tgt     B,A
        move.w  X:(R2+3),B              ; vmin
        cmp     B,A
        tlt     B,A                     ; t
        move.w  X:(R2+6),B              ; v
        sub     B,A                     ; t - v
        move.w  X:(R2+5),B              ; slew
        cmp     B,A
        tgt     B,A
        neg     B
        cmp     B,A
        tlt     B,A
        move.w  X:(R2+6),B
        add     B,A
        move.w  A1,Y0
        move.w  Y0,X:(R2+6)             ; v
        rts

; int16_t pc_sremu_asm(pc_sremu_t *s, int16_t ton, frac16 vin, frac16 vout)
; pc_sremu_t, word offsets: 0 mode, 1 period, 2 k, 3 tdt, 4 tsr, 5 dcm.
; ton in Y0, vin in Y1, vout in A1; tmax in N; then vup in Y1, vdn in X0.
; The division is ripple_one's DIV recipe: floor(m / d) for m < d 2^15.
pc_sremu_asm:
        lsra    R2
        move.w  A1,X0                   ; vout
        move.w  X:(R2+1),A
        sub     Y0,A
        move.w  X:(R2+3),B
        sub     B,A                     ; period - ton - tdt
        tst     A
        bge     sre_tmax
        clr     A
sre_tmax:
        move.w  A1,N                    ; tmax
        move.w  X:(R2),B
        tst.w   B
        bne     sre_boost
        move.w  Y1,A
        sub     X0,A
        move.w  A,Y1                    ; vup = sat16(vin - vout); vdn = vout
        bra     sre_v
sre_boost:
        move.w  X0,A
        sub     Y1,A
        move.w  A,X0                    ; vdn = sat16(vout - vin); vup = vin
sre_v:
        cmp.w   #2,X0
        blt     sre_ccm                 ; vdn < 2
        tst.w   Y1
        ble     sre_zero
        tst.w   Y0
        ble     sre_zero
        mpy     Y0,Y1,B
        asr     B                       ; m = ton vup (exact)
        clr     A
        move.w  X0,A1
        asr     A                       ; vdn 2^15
        cmp     A,B
        bge     sre_qsat
        sxt.l   B,B
        asl     B
        bfclr   #1,SR
        rep     #16
        div     X0,B
        move.w  B0,Y1                   ; q = floor(m / vdn)
        bra     sre_k
sre_qsat:
        move.w  #32767,Y1
sre_k:
        move.w  X:(R2+2),X0             ; k
        mpy     X0,Y1,B
        move.w  B1,A                    ; t = floor(k q / 2^15)
        bra     sre_cmp
sre_zero:
        clr     A
        bra     sre_cmp
sre_ccm:
        move.w  N,A                     ; t = tmax
sre_cmp:
        move.w  N,B
        cmp     B,A
        blt     sre_dcm
        move.w  N,Y0
        move.w  #0,X:(R2+5)             ; CCM
        bra     sre_out
sre_dcm:
        move.w  A1,Y0
        move.w  #1,X:(R2+5)
sre_out:
        move.w  Y0,X:(R2+4)             ; tsr
        rts

; frac16 pc_rocof_asm(pc_rocof_t *r, frac16 f)
; pc_rocof_t, word offsets: 0 fl (long), 2 sh, 3 thr, 4 n, 5 cnt, 6 trip,
; 7 d. f in Y0 (f 2^16 in B); d in Y1, cnt in X0.
pc_rocof_asm:
        lsra    R2
        move.l  X:(R2),A                ; fl
        move.w  Y0,B
        sub     A,B                     ; f 2^16 - fl
        move.w  X:(R2+2),X0             ; sh
        rep     X0
        asr     B
        add     B,A
        move.l  A10,X:(R2)              ; fl
        move.w  Y0,B
        sub     A,B
        move.w  B,Y1                    ; d = sat16((f 2^16 - fl) >> 16)
        move.w  Y1,X:(R2+7)
        move.w  Y1,B
        abs     B
        move.w  X:(R2+3),A              ; thr
        move.w  X:(R2+5),X0             ; cnt
        cmp     A,B
        ble     rcf_quiet
        cmp.w   #32767,X0
        beq     rcf_chk
        inc.w   X0
        bra     rcf_cnt
rcf_quiet:
        move.w  #0,X0
rcf_cnt:
        move.w  X0,X:(R2+5)
rcf_chk:
        move.w  X:(R2+4),B              ; n
        cmp     X0,B
        bgt     rcf_out
        move.w  #1,X:(R2+6)
rcf_out:
        move.w  Y1,Y0
        rts

; frac16 pc_sop_asm(pc_sop_t *s, frac16 ocv, frac16 r)
; pc_sop_t, word offsets: 0 vmin, 1 vmax, 2 idmax, 3 icmax, 4 idis,
; 5 ichg, 6 pdis, 7 pchg. ocv in Y0 (kept in N), r in Y1 (kept in X0).
pc_sop_asm:
        lsra    R2
        move.w  Y0,N                    ; ocv
        move.w  Y1,X0                   ; r
        move.w  Y0,A
        move.w  X:(R2),B                ; vmin
        sub     B,A
        move.w  A,Y0                    ; sat16(ocv - vmin)
        move.w  Y0,A
        jsr     sop_q
        move.w  Y0,A
        move.w  X:(R2+2),B              ; idmax
        cmp     B,A
        tgt     B,A
        move.w  A,Y0                    ; idis
        move.w  Y0,X:(R2+4)
        mpy     Y0,X0,B                 ; 2 idis r
        move.w  B1,Y1
        move.w  N,A
        sub     Y1,A
        move.w  A,Y1                    ; vd = sat16(ocv - floor(idis r / 2^15))
        mpy     Y0,Y1,B
        move.w  B1,Y1
        move.w  Y1,X:(R2+6)             ; pdis
        move.w  X:(R2+1),A              ; vmax
        move.w  N,Y1
        sub     Y1,A
        move.w  A,Y0                    ; sat16(vmax - ocv)
        move.w  Y0,A
        jsr     sop_q
        move.w  Y0,A
        move.w  X:(R2+3),B              ; icmax
        cmp     B,A
        tgt     B,A
        move.w  A,Y0                    ; ichg
        move.w  Y0,X:(R2+5)
        mpy     Y0,X0,B
        move.w  B1,Y1
        move.w  N,A
        add     Y1,A
        move.w  A,Y1                    ; vc = sat16(ocv + floor(ichg r / 2^15))
        mpy     Y0,Y1,B
        move.w  B1,Y1
        move.w  Y1,X:(R2+7)             ; pchg
        move.w  X:(R2+4),Y0             ; idis
        rts
; q(dv) of pc_sop: dv at bit 16 of A, r in X0 (kept); result in Y0; uses
; A, B. The division is ripple_one's DIV recipe.
sop_q:
        tst     A
        ble     sop_zero
        cmp.w   #2,X0
        blt     sop_sat
        clr     B
        move.w  X0,B1
        cmp     B,A
        bge     sop_sat                 ; dv >= r
        asr     A                       ; m = dv 2^15
        tfr     A,B
        sxt.l   B,B
        asl     B
        bfclr   #1,SR
        rep     #16
        div     X0,B
        move.w  B0,Y0
        rts
sop_zero:
        move.w  #0,Y0
        rts
sop_sat:
        move.w  #32767,Y0
        rts

; int16_t pc_sagdet_asm(pc_sagdet_t *d, frac16 v, frac16 vexp)
; pc_sagdet_t, word offsets: 0 ms (long), 2 dmax, 3 nf, 4 cf, 5 sh, 6 lo,
; 7 hi, 8 ns, 9 cs, 10 trip. v in Y0, vexp in Y1; then trip in Y1, the
; window code (0, 2, 4) in X0.
pc_sagdet_asm:
        lsra    R2
        move.w  Y0,A
        sub     Y1,A
        abs     A                       ; |v - vexp|
        move.w  X:(R2+2),B              ; dmax
        move.w  X:(R2+4),X0             ; cf
        cmp     B,A
        ble     sgd_fz
        cmp.w   #32767,X0
        beq     sgd_fc
        inc.w   X0
        bra     sgd_fc
sgd_fz:
        move.w  #0,X0
sgd_fc:
        move.w  X0,X:(R2+4)
        move.w  X:(R2+10),Y1            ; trip
        move.w  X:(R2+3),B              ; nf
        cmp     X0,B
        bgt     sgd_ms
        move.w  #1,X0
        or.w    X0,Y1
sgd_ms:
        mpy     Y0,Y0,B                 ; 2 v^2
        sat     B,B
        move.l  X:(R2),A                ; ms
        sub     A,B
        move.w  X:(R2+5),X0             ; sh
        rep     X0
        asr     B
        add     B,A
        move.l  A10,X:(R2)              ; ms
        move.w  A1,Y0                   ; m = ms >> 16
        move.w  Y0,B
        move.w  X:(R2+6),X0             ; lo
        mpy     X0,X0,A
        move.w  #0,A0                   ; (2 lo^2 >> 16) 2^16
        move.w  #2,X0
        cmp     A,B
        blt     sgd_out                 ; sag
        move.w  X:(R2+7),X0             ; hi
        mpy     X0,X0,A
        move.w  #0,A0
        move.w  #4,X0
        cmp     A,B
        bgt     sgd_out                 ; swell
        move.w  #0,X0
sgd_out:
        move.w  X:(R2+9),Y0             ; cs
        tst.w   X0
        beq     sgd_in
        cmp.w   #32767,Y0
        beq     sgd_cc
        inc.w   Y0
        bra     sgd_cc
sgd_in:
        move.w  #0,Y0
sgd_cc:
        move.w  Y0,X:(R2+9)
        move.w  X:(R2+8),B              ; ns
        cmp     Y0,B
        bgt     sgd_ret
        or.w    X0,Y1
sgd_ret:
        move.w  Y1,X:(R2+10)
        move.w  Y1,Y0
        rts

; frac16 pc_fan_asm(pc_fan_t *f, frac16 t, frac16 spd)
; pc_fan_t, word offsets: 0 ton, 1 toff, 2 tlo, 3 kp, 4 sh, 5 dmin,
; 6 dkick, 7 nkick, 8 step, 9 smin, 10 nst, 11 on, 12 kc, 13 cnt,
; 14 fault, 15 d. t in Y0, spd in Y1. The curve doubles 2 kp x sh times,
; saturating at 32 bits (the C model's 64-bit product, then saturated).
pc_fan_asm:
        lsra    R2
        move.w  Y0,B                    ; t
        move.w  X:(R2+11),X0            ; on
        tst.w   X0
        bne     fan_ison
        move.w  X:(R2),A                ; ton
        cmp     A,B
        blt     fan_off
        move.w  #1,X:(R2+11)
        move.w  X:(R2+7),X0             ; nkick
        move.w  X0,X:(R2+12)
        bra     fan_run
fan_ison:
        move.w  X:(R2+1),A              ; toff
        cmp     A,B
        bge     fan_run
        move.w  #0,X:(R2+11)
        move.w  #0,X:(R2+12)
fan_off:
        move.w  #0,X:(R2+13)
        move.w  #0,X:(R2+15)
        move.w  #0,Y0
        rts
fan_run:
        move.w  X:(R2+2),X0             ; tlo
        sub     X0,B
        move.w  B,Y0                    ; x = sat16(t - tlo)
        move.w  X:(R2+3),X0             ; kp
        mpy     X0,Y0,B
        move.w  X:(R2+4),X0             ; sh
        tst.w   X0
        beq     fan_noshift
fan_shift:
        asl     B
        sat     B,B
        dec.w   X0
        bne     fan_shift
fan_noshift:
        move.w  B,Y0                    ; v
        move.w  X:(R2+5),A              ; dmin
        add     Y0,A
        move.w  A,X0
        move.w  X0,B                    ; sat16(dmin + v)
        move.w  X:(R2+5),A
        cmp     A,B
        tlt     A,B                     ; tgt = max(., dmin)
        move.w  X:(R2+12),X0            ; kc
        tst.w   X0
        ble     fan_ramp
        dec.w   X0
        move.w  X0,X:(R2+12)
        move.w  #0,X:(R2+13)
        move.w  X:(R2+6),Y0             ; dkick
        move.w  Y0,X:(R2+15)
        rts
fan_ramp:
        move.w  X:(R2+15),X0            ; d
        sub     X0,B                    ; e = tgt - d
        move.w  X:(R2+8),A              ; step
        cmp     A,B
        tgt     A,B
        neg     A
        cmp     A,B
        tlt     A,B
        add     X0,B
        move.w  B,Y0                    ; d = sat16(d + e)
        move.w  Y0,X:(R2+15)
        move.w  Y1,B                    ; spd
        move.w  X:(R2+9),A              ; smin
        cmp     A,B
        bge     fan_spin
        move.w  X:(R2+13),X0
        cmp.w   #32767,X0
        beq     fan_chk
        inc.w   X0
        move.w  X0,X:(R2+13)
        bra     fan_chk
fan_spin:
        move.w  #0,X:(R2+13)
fan_chk:
        move.w  X:(R2+13),B             ; cnt
        move.w  X:(R2+10),A             ; nst
        cmp     A,B
        blt     fan_ret
        move.w  #1,X:(R2+14)
fan_ret:
        rts

; frac16 pc_sstart_asm(pc_sstart_t *s, int16_t en, frac16 vo)
; pc_sstart_t, word offsets: 0 vref, 1 step, 2 win, 3 npg, 4 vov, 5 vuv,
; 6 nuv, 7 st, 8 ref, 9 cnt, 10 ucnt, 11 pg, 12 sr, 13 fault. en in Y0,
; vo in Y1 (and in A until the state code); st in X0. Laid out so that
; regulating with power good (st 2, in the window, no fault) takes no
; branch: taken branches cost the most when running from flash.
pc_sstart_asm:
        lsra    R2
        tst.w   Y0
        beq     ss_dis
        move.w  X:(R2+7),X0             ; st
        move.w  Y1,A                    ; vo
        move.w  X:(R2+4),B              ; vov
        cmp     B,A
        bgt     ss_ovp
        cmp.w   #2,X0
        bne     ss_other
        move.w  X:(R2),X0               ; st 2: vref
        sub     X0,A
        abs     A                       ; |vo - vref|, 36 bits
        move.w  X:(R2+2),B              ; win
        cmp     B,A
        bgt     ss_outwin
        move.w  X:(R2+9),Y0             ; cnt
        move.w  X:(R2+3),X0             ; npg
        cmp.w   X0,Y0
        blt     ss_count
        move.w  #1,Y0                   ; pg
ss_pgst:
        move.w  Y0,X:(R2+11)
        move.w  X:(R2+5),X0             ; vuv
        cmp.w   X0,Y1
        blt     ss_under
        clr.w   Y0
        move.w  Y0,X:(R2+10)            ; ucnt = 0
ss_reg:
        move.w  #1,Y0
        move.w  Y0,X:(R2+12)            ; sr
        move.w  X:(R2+8),Y0
        rts
ss_count:
        inc.w   Y0
        move.w  Y0,X:(R2+9)
        cmp.w   X0,Y0
        move.w  #1,Y0
        bge     ss_pgst
        clr.w   Y0
        bra     ss_pgst
ss_outwin:
        clr.w   Y0
        move.w  Y0,X:(R2+9)
        bra     ss_pgst
ss_under:
        move.w  X:(R2+10),Y0            ; ucnt
        cmp.w   #32767,Y0
        beq     ss_uvc
        inc.w   Y0
        move.w  Y0,X:(R2+10)
ss_uvc:
        move.w  X:(R2+6),X0             ; nuv
        cmp.w   X0,Y0
        blt     ss_reg
        move.w  #3,X0
        move.w  X0,X:(R2+7)
        move.w  #2,X:(R2+13)            ; under-voltage
        bra     ss_off
ss_dis:
        move.w  #0,X:(R2+7)
        move.w  #0,X:(R2+8)
        move.w  #0,X:(R2+9)
        move.w  #0,X:(R2+11)
        move.w  #0,X:(R2+12)
        move.w  #0,X:(R2+13)
        move.w  #0,Y0
        rts
ss_ovp:
        cmp.w   #3,X0
        beq     ss_off
        move.w  #3,X0
        move.w  X0,X:(R2+7)
        move.w  #1,X:(R2+13)            ; over-voltage
        bra     ss_off
ss_other:
        tst.w   X0
        beq     ss_s0
        cmp.w   #1,X0
        beq     ss_s1
        cmp.w   #3,X0
        beq     ss_off
        bra     ss_flags
ss_s0:
        clr     B
        cmp     B,A
        tlt     B,A                     ; max(vo, 0)
        move.w  X:(R2),B                ; vref
        cmp     B,A
        tgt     B,A                     ; min(., vref): the pre-bias start
        move.w  A1,Y0
        move.w  Y0,X:(R2+8)
        move.w  #1,X0
        move.w  X0,X:(R2+7)
        move.w  #0,X:(R2+9)
        move.w  #0,X:(R2+10)
        bra     ss_flags
ss_s1:
        move.w  X:(R2+8),A              ; ref
        move.w  X:(R2+1),B              ; step
        add     B,A
        move.w  X:(R2),B                ; vref
        cmp     B,A
        blt     ss_ramp
        tfr     B,A
        move.w  #2,X0
        move.w  X0,X:(R2+7)
        move.w  #0,X:(R2+9)
ss_ramp:
        move.w  A1,Y0
        move.w  Y0,X:(R2+8)
        bra     ss_flags
ss_off:
        move.w  #0,X:(R2+8)
        move.w  #0,X:(R2+9)
ss_flags:
        move.w  #0,Y0                   ; pg
        cmp.w   #2,X0
        bne     ss_pg
        move.w  X:(R2+9),A
        move.w  X:(R2+3),B
        cmp     B,A
        blt     ss_pg
        move.w  #1,Y0
ss_pg:
        move.w  Y0,X:(R2+11)
        move.w  #1,Y0                   ; sr
        cmp.w   #2,X0
        beq     ss_sr
        move.w  #0,Y0
        cmp.w   #1,X0
        bne     ss_sr
        move.w  X:(R2+8),A              ; ref
        move.w  Y1,B
        cmp     B,A
        ble     ss_sr
        move.w  #1,Y0
ss_sr:
        move.w  Y0,X:(R2+12)
        move.w  X:(R2+8),Y0
        rts
