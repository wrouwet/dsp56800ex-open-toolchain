; flib vector kernels in DSP56800EF assembly (EFPU), bit-exact with
; src/c/vector.c: the same operations in the same order. Conventions as in
; flib_ef.asm: pointers in R2, R3, then A10 (byte addresses); a float
; argument in A10 or B10 (or the first float after the pointers in A10);
; a 16-bit count in Y0; a float result in A10. EFPU stores only have the
; X:(Rn+offset) form, loads also (Rn)+.

        .text

; void dsp_vadd_f32_asm(const float *a, const float *b, float *y, int16_t n)
dsp_vadd_f32_asm:
        tst.w   Y0
        ble     .vadd_done
        lsra    R2
        lsra    R3
        move.l  A10,R0
        lsra    R0
        do      Y0,.vadd_end
        fsmld.l X:(R2)+,F0
        fsmld.l X:(R3)+,F1
        fsadd   F0,F1,F0
        fsmst.l F0,X:(R0+0)
        adda    #2,R0
.vadd_end:
.vadd_done:
        rts

; void dsp_vsub_f32_asm(const float *a, const float *b, float *y, int16_t n)
dsp_vsub_f32_asm:
        tst.w   Y0
        ble     .vsub_done
        lsra    R2
        lsra    R3
        move.l  A10,R0
        lsra    R0
        do      Y0,.vsub_end
        fsmld.l X:(R2)+,F0
        fsmld.l X:(R3)+,F1
        fssub   F0,F1,F0                ; a - b
        fsmst.l F0,X:(R0+0)
        adda    #2,R0
.vsub_end:
.vsub_done:
        rts

; void dsp_vmul_f32_asm(const float *a, const float *b, float *y, int16_t n)
dsp_vmul_f32_asm:
        tst.w   Y0
        ble     .vmul_done
        lsra    R2
        lsra    R3
        move.l  A10,R0
        lsra    R0
        do      Y0,.vmul_end
        fsmld.l X:(R2)+,F0
        fsmld.l X:(R3)+,F1
        fsmul   F0,F1,F0
        fsmst.l F0,X:(R0+0)
        adda    #2,R0
.vmul_end:
.vmul_done:
        rts

; void dsp_vscale_f32_asm(const float *a, float k, float *y, int16_t n)
; a in R2, k in A10, y in R3
dsp_vscale_f32_asm:
        tst.w   Y0
        ble     .vsc_done
        lsra    R2
        lsra    R3
        fspld   A10,F1                  ; k
        do      Y0,.vsc_end
        fsmld.l X:(R2)+,F0
        fsmul   F0,F1,F0                ; a k
        fsmst.l F0,X:(R3+0)
        adda    #2,R3
.vsc_end:
.vsc_done:
        rts

; void dsp_vaxpy_f32_asm(float k, const float *x, float *y, int16_t n)
; x in R2, y in R3, k in A10
dsp_vaxpy_f32_asm:
        tst.w   Y0
        ble     .axpy_done
        lsra    R2
        lsra    R3
        fspld   A10,F1                  ; k
        do      Y0,.axpy_end
        fsmld.l X:(R2)+,F0
        fsmld.l X:(R3+0),F2
        fsmadd  F1,F0,F2                ; y = k x + y
        fsmst.l F2,X:(R3+0)
        adda    #2,R3
.axpy_end:
.axpy_done:
        rts

; void dsp_vclip_f32_asm(const float *a, float lo, float hi, float *y, int16_t n)
; a in R2, y in R3, lo in A10, hi in B10
dsp_vclip_f32_asm:
        tst.w   Y0
        ble     .clip_done
        lsra    R2
        lsra    R3
        fspld   A10,F1                  ; lo
        fspld   B10,F2                  ; hi
        do      Y0,.clip_end
        fsmld.l X:(R2)+,F0
        fsmax   F0,F1,F0
        fsmin   F0,F2,F0
        fsmst.l F0,X:(R3+0)
        adda    #2,R3
.clip_end:
.clip_done:
        rts

; float dsp_vsum_f32_asm(const float *a, int16_t n)
dsp_vsum_f32_asm:
        move.l  #0,A
        fspld   A10,F0                  ; s = 0
        tst.w   Y0
        ble     .vsum_done
        lsra    R2
        do      Y0,.vsum_end
        fsmld.l X:(R2)+,F1
        fsadd   F0,F1,F0                ; s + a
.vsum_end:
.vsum_done:
        fspst   F0,A10
        rts

; float dsp_vpower_f32_asm(const float *a, int16_t n)
dsp_vpower_f32_asm:
        move.l  #0,A
        fspld   A10,F0
        tst.w   Y0
        ble     .vpow_done
        lsra    R2
        do      Y0,.vpow_end
        fsmld.l X:(R2)+,F1
        fsmadd  F1,F1,F0                ; s = a a + s
.vpow_end:
.vpow_done:
        fspst   F0,A10
        rts

; float dsp_vmax_f32_asm(const float *a, int16_t n, int16_t *idx)
; a in R2, idx in R3 (may be null). The first maximum, by C's a > m (not
; FSMAX: for a -0 / +0 pair the compare keeps the first).
dsp_vmax_f32_asm:
        move.w  #0,A                    ; k = 0 (A1)
        tst.w   Y0
        bgt     .vmax_go
        move.l  #0,B
        fspld   B10,F0
        bra     .vmax_out
.vmax_go:
        lsra    R2
        fsmld.l X:(R2)+,F0              ; m = a[0]
        move.w  #1,X0                   ; i
        dec.w   Y0
        beq     .vmax_out
.vmax_top:                              ; (a software loop: branches inside)
        fsmld.l X:(R2)+,F1
        fscmpgt F1,F0                   ; a[i] > m
        beq     .vmax_next
        fsfld   F1,F0
        move.w  X0,A
.vmax_next:
        inc.w   X0
        dec.w   Y0
        bne     .vmax_top
.vmax_out:
        move.w  A1,X0                   ; k
        move.l  R3,A                    ; idx null?
        tst.l   A
        beq     .vmax_ret
        lsra    R3
        move.w  X0,X:(R3)
.vmax_ret:
        fspst   F0,A10
        rts

; void dsp_cmagsq_f32_asm(const float *z, float *y, int16_t n)
dsp_cmagsq_f32_asm:
        tst.w   Y0
        ble     .cms_done
        lsra    R2
        lsra    R3
        do      Y0,.cms_end
        fsmld.l X:(R2)+,F0              ; re
        fsmld.l X:(R2)+,F1              ; im
        fsmul   F1,F1,F2                ; s = im im
        fsmadd  F0,F0,F2                ; re re + s
        fsmst.l F2,X:(R3+0)
        adda    #2,R3
.cms_end:
.cms_done:
        rts

; void dsp_cmul_f32_asm(const float *a, const float *b, float *y, int16_t n)
dsp_cmul_f32_asm:
        tst.w   Y0
        ble     .cmul_done
        lsra    R2
        lsra    R3
        move.l  A10,R0
        lsra    R0
        do      Y0,.cmul_end
        fsmld.l X:(R2)+,F0              ; ar
        fsmld.l X:(R2)+,F1              ; ai
        fsmld.l X:(R3)+,F2              ; br
        fsmld.l X:(R3)+,F3              ; bi
        fsmul   F1,F3,F4                ; t = ai bi
        fsmul   F0,F2,F5                ; ar br
        fssub   F5,F4,F5                ; re = ar br - t
        fsmul   F1,F2,F4                ; u = ai br
        fsmadd  F0,F3,F4                ; im = ar bi + u
        fsmst.l F5,X:(R0+0)
        fsmst.l F4,X:(R0+2)
        adda    #4,R0
.cmul_end:
.cmul_done:
        rts
