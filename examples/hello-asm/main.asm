; hello-asm: print a banner on the UART, then toggle the green LED every
; 250 ms and print a dot each time.
;
; Clocks: the chip boots on the 48 MHz RC oscillator, but rather than rely
; on that we select it explicitly: master clock 48 MHz, core/bus 24 MHz.
; QSCI2 runs from the 2x clock (48 MHz): 115200 baud needs
; SBR = 48e6 / (16 * 115200) = 26.04, so 26 (0.16% error).
; The blink is timed by PIT0 on the 24 MHz bus clock / 1024 = 23437.5 Hz.

BUS_HZ          = 24000000
UART_RATE       = 26 << 3
PIT_PRESCALE    = 10                            ; / 1024
BLINK_TICKS     = BUS_HZ / 1024 / 4             ; 250 ms

main:
        ; Clock: 48 MHz RC as master clock, PLL off, no output divider.
        bfset #SIM_MISC0_IRC48M_EN,X:SIM_MISC0
        move.w #(3 << 2)|OCCS_CTRL_PLLPD,X:OCCS_CTRL
        bfclr #OCCS_DIVBY_COD,X:OCCS_DIVBY

        ; Clock the ports, the UART and the timer.
        bfset #PCE0_GPIOD|PCE0_GPIOF,X:SIM_PCE0
        bfset #PCE1_QSCI2,X:SIM_PCE1
        bfset #PCE2_PIT0,X:SIM_PCE2
        bfset #SIM_PCR_SCI2_CR,X:SIM_PCR

        ; Green LED: GPIO output.
        bfclr #LED_GREEN_MASK,X:LED_GREEN_PORT+GPIO_PER
        bfset #LED_GREEN_MASK,X:LED_GREEN_PORT+GPIO_DDR

        ; UART pins to peripheral mode (GPSDL selects RXD2/TXD2 at reset).
        bfset #UART_PIN_MASK,X:UART_PORT+GPIO_PER

        ; QSCI2: 115200 8N1, transmitter and receiver on.
        move.w #UART_RATE,X:QSCI2_BASE+QSCI_RATE
        move.w #QSCI_CTRL1_TE|QSCI_CTRL1_RE,X:QSCI2_BASE+QSCI_CTRL1

        ; PIT0: roll over every 250 ms.
        move.w #BLINK_TICKS-1,X:PIT0_BASE+PIT_MOD
        move.w #(PIT_PRESCALE << PIT_CTRL_PRESCALER_SHIFT)|PIT_CTRL_CNT_EN,X:PIT0_BASE+PIT_CTRL

        move.l #banner,R0
        jsr puts

blink:
        bfchg #LED_GREEN_MASK,X:LED_GREEN_PORT+GPIO_DR
        move.w #46,Y0                   ; '.'
        jsr putc
        jsr wait_tick
        bra blink

; puts: print the zero-terminated string at P:R0 (one character per word).
puts:
        move.w P:(R0)+,Y0
        tst.w Y0
        beq puts_done
        jsr putc
        bra puts
puts_done:
        rts

; putc: send the character in Y0.
putc:
        brclr #QSCI_STAT_TDRE,X:QSCI2_BASE+QSCI_STAT,putc
        move.w Y0,X:QSCI2_BASE+QSCI_DATA
        rts

; wait_tick: wait for the next PIT0 roll-over, then clear the flag.
wait_tick:
        brclr #PIT_CTRL_PRF,X:PIT0_BASE+PIT_CTRL,wait_tick
        bfclr #PIT_CTRL_PRF,X:PIT0_BASE+PIT_CTRL
        rts

banner:
        .asciz "\r\nhello world from MC56F83789, built with dsc-as on Linux\r\n"
