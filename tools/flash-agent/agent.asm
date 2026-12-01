; Flash agent: runs from program RAM and programs P flash with data streamed
; by the host through the Enhanced OnCE receive register (ORX). Writing ORX
; over JTAG is about 10x faster than the probe's memory-write command.
;
; Loaded by dsc-probe at P:$60000 (program RAM, the same physical RAM as
; X:$0000). Variables live in X RAM at STATUS, the stack above them. They
; are addressed absolutely: the short X:(Rn+x) forms use a split offset
; field whose bit order isn't confirmed yet.
;
; Host protocol: every ORX word is 32 bits, read into Y (Y0 = low half).
;   cmd 1, ERASE:   [cmd=1 | 0]      [byte address]
;   cmd 2, PROGRAM: [cmd=2 | phrases] [byte address] then 2 ORX words
;                   (4 flash words, in address order) per phrase
;   cmd 3, SUM:     [cmd=3 | 0]      [word address] [word count, max $ffff]
;   cmd 4, ECHO:    [cmd=4 | 0]      [value]  (stored at STATUS+6/7)
; After each command the agent ORs any FTFE error bits into STATUS+1 and
; increments STATUS+2. SUM leaves two Fletcher-style sums in STATUS+3
; (sum of words) and STATUS+4 (sum of running sums), both mod 2^16.

        .include "../../include/mc56f83789.inc"

EONCE_OTXRXSR   = -3            ; X:$FFFFFD, bit 0: ORX full
EONCE_ORX       = -2            ; X:$FFFFFE, 32-bit receive register
MCM_CPCR        = $C006         ; bit 10 FCCCLR clears the flash cache (MCM struct offsets are bytes)
MCM_CPCR_FCCCLR = $0400
MCM_CPCR_NOCACHE = $F800        ; flash cache and speculation buffers off

STATUS          = $0F00         ; +0 ready magic, +1 FTFE errors, +2 commands
                                ; done, +3/+4 sums, +6/+7 scratch (long)
STACK           = $0F20
MAGIC           = $A55A

FSTAT_ERRORS    = $0031         ; ACCERR | FPVIOL | MGSTAT0
FTFE_ERASE_SECTOR  = $0900
FTFE_PROGRAM_PHRASE = $0700

        .org $60000
agent:
        bfset #SR_I_MASK,SR
        bfclr #COP_CTRL_CEN,X:COP_CTRL
        ; Reads of flash we just programmed can come from stale cache or
        ; speculation buffers even after FCCCLR, so switch them all off.
        ; We run from RAM, and a reset follows.
        bfset #MCM_CPCR_NOCACHE|MCM_CPCR_FCCCLR,X:MCM_CPCR
        move.l #STACK,SP
        move.l #EONCE_ORX,R1
        move.l #EONCE_OTXRXSR,R3
        move.l #FTFE_BASE,R2
        clr.w X:STATUS+1
        clr.w X:STATUS+2
        move.w #MAGIC,X:STATUS

command:
        jsr get                         ; Y0 = command, Y1 = argument
        move.w Y1,X:STATUS+5              ; keep the argument
        cmp.w #1,Y0
        beq do_erase
        cmp.w #2,Y0
        beq do_program
        cmp.w #3,Y0
        beq do_sum
        cmp.w #4,Y0
        beq do_echo
        bra done                        ; unknown command: just count it

; get: wait for the host's next ORX word, return it in Y.
get:
        brclr #1,X:(R3),get
        move.l X:(R1),Y
        rts

; ERASE: one sector at the byte address that follows.
do_erase:
        jsr get
        move.w Y0,X:FTFE_BASE+2         ; FCCOB3..2 = address[15:0]
        move.w Y1,X0
        bfset #FTFE_ERASE_SECTOR,X0
        move.w X0,X:FTFE_BASE+3         ; FCCOB1..0 = command | address[23:16]
        jsr launch
        bra done

; PROGRAM: X:STATUS+5 phrases starting at the byte address that follows.
do_program:
        jsr get
        move.l Y,X:STATUS+6               ; byte address (even address, long)
program_phrase:
        jsr get
        move.w Y0,X:FTFE_BASE+4         ; flash words 0 and 1
        move.w Y1,X:FTFE_BASE+5
        jsr get
        move.w Y0,X:FTFE_BASE+6         ; flash words 2 and 3
        move.w Y1,X:FTFE_BASE+7
        move.w X:STATUS+6,X0
        move.w X0,X:FTFE_BASE+2
        move.w X:STATUS+7,X0
        bfset #FTFE_PROGRAM_PHRASE,X0
        move.w X0,X:FTFE_BASE+3
        jsr launch
        move.l X:STATUS+6,R0              ; next phrase: address + 8 bytes
        adda #8,R0
        move.l R0,X:STATUS+6
        dec.w X:STATUS+5
        bne program_phrase
        bra done

; launch: start the FTFE command, wait for it, collect error bits.
launch:
        move.w #$0030,X:FTFE_BASE       ; clear ACCERR/FPVIOL from earlier
        move.w #$0080,X:FTFE_BASE       ; CCIF = 1 starts the command
launch_wait:
        brclr #$80,X:FTFE_BASE,launch_wait
        move.w X:FTFE_BASE,X0
        bfclr #~FSTAT_ERRORS&$ffff,X0   ; keep only the error bits
        move.w X:STATUS+1,Y0
        or.w X0,Y0
        move.w Y0,X:STATUS+1
        rts

; SUM: Fletcher-style sums over P memory, so the host can verify without
; reading every word back.
do_sum:
        bfset #MCM_CPCR_FCCCLR,X:MCM_CPCR   ; don't read stale cached flash
        jsr get
        move.l Y,R0                     ; start word address
        jsr get
        move.w Y0,X:STATUS+5              ; count
        clr.w X:STATUS+3
        clr.w X:STATUS+4
sum_loop:
        move.w P:(R0)+,X0
        add.w X:STATUS+3,X0
        move.w X0,X:STATUS+3
        add.w X:STATUS+4,X0
        move.w X0,X:STATUS+4
        dec.w X:STATUS+5
        bne sum_loop
        bra done

; ECHO: store the next ORX word, to check the link and word order.
do_echo:
        jsr get
        move.l Y,X:STATUS+6

done:
        bfset #MCM_CPCR_FCCCLR,X:MCM_CPCR
        inc.w X:STATUS+2
        bra command
