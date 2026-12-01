/* hello-c: the hello-asm program in C, built with clang for the DSC.
 * Prints a banner on the UART with printf(), then toggles the green LED every
 * 250 ms, printing a dot each time and the elapsed seconds every 2 s. Clocks as in hello-asm: 48 MHz RC, bus 24 MHz. */
#include "mc56f83789.h"

#define BUS_HZ       24000000UL
#define UART_RATE    (26 << 3)          /* 115200 baud from the 48 MHz clock */
#define PIT_PRESCALE 10                 /* / 1024 */
#define BLINK_TICKS  (BUS_HZ / 1024 / 4) /* 250 ms */

static void uart_putc(char c)
{
    while (!(DSC_REG16(QSCI2_BASE + QSCI_STAT) & QSCI_STAT_TDRE))
        ;
    DSC_REG16(QSCI2_BASE + QSCI_DATA) = c;
}

int printf(const char *fmt, ...);

/* printf() (runtime/printf.c) writes through this. */
void __dsc_putchar(char c)
{
    uart_putc(c);
}

static void wait_tick(void)
{
    while (!(DSC_REG16(PIT0_BASE + PIT_CTRL) & PIT_CTRL_PRF))
        ;
    DSC_REG16(PIT0_BASE + PIT_CTRL) &= ~PIT_CTRL_PRF;
}

int main(void)
{
    /* Clock: 48 MHz RC as master clock, PLL off, no output divider. */
    DSC_REG16(SIM_MISC0) |= SIM_MISC0_IRC48M_EN;
    DSC_REG16(OCCS_CTRL) = (3 << 2) | OCCS_CTRL_PLLPD;
    DSC_REG16(OCCS_DIVBY) &= ~OCCS_DIVBY_COD;

    /* Clock the ports, the UART and the timer. */
    DSC_REG16(SIM_PCE0) |= PCE0_GPIOD | PCE0_GPIOF;
    DSC_REG16(SIM_PCE1) |= PCE1_QSCI2;
    DSC_REG16(SIM_PCE2) |= PCE2_PIT0;
    DSC_REG16(SIM_PCR) |= SIM_PCR_SCI2_CR;

    /* Green LED: GPIO output. UART pins: peripheral mode. */
    DSC_REG16(LED_GREEN_PORT + GPIO_PER) &= ~LED_GREEN_MASK;
    DSC_REG16(LED_GREEN_PORT + GPIO_DDR) |= LED_GREEN_MASK;
    DSC_REG16(UART_PORT + GPIO_PER) |= UART_PIN_MASK;

    /* QSCI2: 115200 8N1. PIT0: roll over every 250 ms. */
    DSC_REG16(QSCI2_BASE + QSCI_RATE) = UART_RATE;
    DSC_REG16(QSCI2_BASE + QSCI_CTRL1) = QSCI_CTRL1_TE | QSCI_CTRL1_RE;
    DSC_REG16(PIT0_BASE + PIT_MOD) = BLINK_TICKS - 1;
    DSC_REG16(PIT0_BASE + PIT_CTRL) =
        (PIT_PRESCALE << PIT_CTRL_PRESCALER_SHIFT) | PIT_CTRL_CNT_EN;

    printf("\r\nhello world from MC56F83789, built with clang on Linux\r\n");
    for (unsigned long ticks = 0;; ticks++) {
        DSC_REG16(LED_GREEN_PORT + GPIO_DR) ^= LED_GREEN_MASK;
        if (ticks % 8 == 7)
            printf(" %lu s\r\n", (ticks + 1) / 4);
        else
            uart_putc('.');
        wait_tick();
    }
}
