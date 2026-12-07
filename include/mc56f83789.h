/* Generated from mc56f83789.inc by tools/inc2h; do not edit. */
#ifndef MC56F83789_INC_H
#define MC56F83789_INC_H

/* Register at X word address a (data pointers are byte addresses). */
#define DSC_REG16(a) (*(volatile unsigned short *)((unsigned long)(a) * 2))

/* MC56F83789 register addresses (16-bit word addresses in X space). */
/* Source: NXP mcux-devices-dsc, MC56F83xxx/MC56F83789/MC56F83789_COMMON.h and */
/* periph/PERI_*.h (BSD-3-Clause). Only what the examples use so far. */
/* --- Core OMR bits (MC56F83xxx_init.asm) --- */
#define OMR_NL (0x8000)  /* nested looping */
#define OMR_CM (0x0100)
#define OMR_XP (0x0080)
#define OMR_R (0x0020)
#define OMR_SA (0x0010)
#define OMR_EX (0x0008)
#define SR_I_MASK (0x0300)  /* I1:I0 = 11 masks all maskable interrupts */
/* --- COP watchdog --- */
#define COP_BASE (0xE320)
#define COP_CTRL (COP_BASE+0)
#define COP_CTRL_CEN (0x0002)  /* COP enable */
/* --- INTC (interrupt controller) --- */
#define INTC_BASE (0xE300)
#define INTC_IPR0 (INTC_BASE+0)  /* priority registers IPR0..IPR12: 2 bits per source */
#define INTC_IPR10 (INTC_BASE+10)  /* bits 13:12 = PIT0 (vector 95) */
#define INTC_IPR12 (INTC_BASE+12)
#define INTC_VBA (INTC_BASE+13)  /* vector table base / 256 words */
#define INTC_IRQP0 (INTC_BASE+20)  /* pending flags IRQP0..IRQP6 */
#define INTC_CTRL (INTC_BASE+27)
#define INTC_CTRL_INT_DIS (0x0020)  /* disable all interrupts */
#define INTC_CTRL_VAB (0x1FC0)  /* vector number of the last interrupt taken */
#define INTC_CTRL_VAB_SHIFT (6)
/* --- OCCS (clocks) --- */
#define OCCS_BASE (0xE2B0)
#define OCCS_CTRL (OCCS_BASE+0)
#define OCCS_DIVBY (OCCS_BASE+1)
#define OCCS_STAT (OCCS_BASE+2)
#define OCCS_OSCTL1 (OCCS_BASE+4)
#define OCCS_OSCTL2 (OCCS_BASE+5)
#define OCCS_PROT (OCCS_BASE+8)
#define OCCS_CTRL_ZSRC (0x0001)  /* 0: master osc, 1: PLL / 2 */
#define OCCS_CTRL_PRECS (0x000C)  /* master osc: 0 RC48/6, 1 external, 2 RC200k, 3 RC48 */
#define OCCS_CTRL_PLLPD (0x0010)  /* PLL power down */
#define OCCS_DIVBY_COD (0x0F00)  /* output divide (2^n) */
/* --- SIM --- */
#define SIM_BASE (0xE400)
#define SIM_CTRL (SIM_BASE+0x00)
#define SIM_RSTAT (SIM_BASE+0x01)
#define SIM_MSHID (SIM_BASE+0x06)
#define SIM_LSHID (SIM_BASE+0x07)
#define SIM_PCR (SIM_BASE+0x0B)
#define SIM_PCE0 (SIM_BASE+0x0C)
#define SIM_PCE1 (SIM_BASE+0x0D)
#define SIM_PCE2 (SIM_BASE+0x0E)
#define SIM_PCE3 (SIM_BASE+0x0F)
#define SIM_GPSDL (SIM_BASE+0x1D)
#define SIM_MISC0 (SIM_BASE+0x2A)
#define SIM_PCR_SCI2_CR (0x0800)  /* QSCI2 runs from the 2x bus clock */
#define SIM_MISC0_IRC48M_EN (0x0040)  /* 48 MHz RC oscillator on */
/* Clock gates: kCLOCK_x in fsl_clock.h, register = x >> 4, bit = x & 15. */
#define PCE0_GPIOF (0x0002)  /* kCLOCK_GPIOF = 1 */
#define PCE0_GPIOE (0x0004)  /* 2 */
#define PCE0_GPIOD (0x0008)  /* 3 */
#define PCE0_GPIOC (0x0010)  /* 4 */
#define PCE1_QSCI2 (0x0400)  /* kCLOCK_QSCI2 = 26 */
#define PCE2_PIT0 (0x0008)  /* kCLOCK_PIT0 = 35 */
/* --- PIT (periodic interval timer) --- */
#define PIT0_BASE (0xE100)
#define PIT_CTRL (0)
#define PIT_MOD (1)
#define PIT_CNTR (2)
#define PIT_CTRL_CNT_EN (0x0001)
#define PIT_CTRL_PRF (0x0004)  /* roll-over flag, cleared by writing 0 */
#define PIT_CTRL_PRESCALER_SHIFT (3)  /* divide by 2^n, n = 0..15 */
/* --- GPIO ports (16 registers each) --- */
#define GPIOA_BASE (0xE200)
#define GPIOB_BASE (0xE210)
#define GPIOC_BASE (0xE220)
#define GPIOD_BASE (0xE230)
#define GPIOE_BASE (0xE240)
#define GPIOF_BASE (0xE250)
#define GPIOG_BASE (0xE260)
#define GPIO_PUR (0)  /* register offsets */
#define GPIO_DR (1)
#define GPIO_DDR (2)
#define GPIO_PER (3)
/* --- QSCI (UART) --- */
#define QSCI0_BASE (0xE080)
#define QSCI1_BASE (0xE090)
#define QSCI2_BASE (0xE0A0)  /* wired to the on-board probe's CDC serial port */
#define QSCI_RATE (0)  /* SBR in bits 15:3, fraction (1/8) in bits 2:0 */
#define QSCI_CTRL1 (1)
#define QSCI_CTRL2 (2)
#define QSCI_STAT (3)
#define QSCI_DATA (4)
#define QSCI_CTRL3 (5)
#define QSCI_CTRL1_TE (0x0008)
#define QSCI_CTRL1_RE (0x0004)
#define QSCI_STAT_TDRE (0x8000)
#define QSCI_STAT_RDRF (0x2000)
/* --- MCM (core platform control). PERI_MCM.h gives byte offsets. --- */
#define MCM_BASE (0xC000)
#define MCM_CPCR (MCM_BASE+6)  /* 32-bit, low word first */
#define MCM_CPCR_FCCCLR (0x0400)  /* write 1: clear the flash controller cache */
/* --- FTFE flash controller --- */
#define FTFE_BASE (0xE3C0)
/* --- Board (MC56F83000-EVK board.h) --- */
#define LED_GREEN_PORT (GPIOF_BASE)
#define LED_GREEN_MASK (0x0200)  /* GPIOF9 */
#define UART_PORT (GPIOD_BASE)
#define UART_PIN_MASK (0x0060)  /* GPIOD5 = RXD2, GPIOD6 = TXD2 */

#endif /* MC56F83789_INC_H */
