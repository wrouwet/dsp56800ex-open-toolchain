; MC56F83789 register addresses (16-bit word addresses in X space).
; Source: NXP mcux-devices-dsc, MC56F83xxx/MC56F83789/MC56F83789_COMMON.h and
; periph/PERI_*.h (BSD-3-Clause). Only what the examples use so far.

; --- Core OMR bits (MC56F83xxx_init.asm) ---
OMR_NL          = $8000         ; nested looping
OMR_CM          = $0100
OMR_XP          = $0080
OMR_R           = $0020
OMR_SA          = $0010
OMR_EX          = $0008
SR_I_MASK       = $0300         ; I1:I0 = 11 masks all maskable interrupts

; --- COP watchdog ---
COP_BASE        = $E320
COP_CTRL        = COP_BASE+0
COP_CTRL_CEN    = $0002         ; COP enable

; --- INTC (interrupt controller) ---
INTC_BASE       = $E300
INTC_IPR0       = INTC_BASE+0   ; priority registers IPR0..IPR12: 2 bits per source
INTC_IPR10      = INTC_BASE+10  ; bits 13:12 = PIT0 (vector 95)
INTC_IPR12      = INTC_BASE+12
INTC_VBA        = INTC_BASE+13  ; vector table base / 256 words
INTC_IRQP0      = INTC_BASE+20  ; pending flags IRQP0..IRQP6
INTC_CTRL       = INTC_BASE+27
INTC_CTRL_INT_DIS = $0020       ; disable all interrupts
INTC_CTRL_VAB   = $1FC0         ; vector number of the last interrupt taken
INTC_CTRL_VAB_SHIFT = 6

; --- OCCS (clocks) ---
OCCS_BASE       = $E2B0
OCCS_CTRL       = OCCS_BASE+0
OCCS_DIVBY      = OCCS_BASE+1
OCCS_STAT       = OCCS_BASE+2
OCCS_OSCTL1     = OCCS_BASE+4
OCCS_OSCTL2     = OCCS_BASE+5
OCCS_PROT       = OCCS_BASE+8
OCCS_CTRL_ZSRC  = $0001         ; 0: master osc, 1: PLL / 2
OCCS_CTRL_PRECS = $000C         ; master osc: 0 RC48/6, 1 external, 2 RC200k, 3 RC48
OCCS_CTRL_PLLPD = $0010         ; PLL power down
OCCS_DIVBY_COD  = $0F00         ; output divide (2^n)

; --- SIM ---
SIM_BASE        = $E400
SIM_CTRL        = SIM_BASE+$00
SIM_RSTAT       = SIM_BASE+$01
SIM_MSHID       = SIM_BASE+$06
SIM_LSHID       = SIM_BASE+$07
SIM_PCR         = SIM_BASE+$0B
SIM_PCE0        = SIM_BASE+$0C
SIM_PCE1        = SIM_BASE+$0D
SIM_PCE2        = SIM_BASE+$0E
SIM_PCE3        = SIM_BASE+$0F
SIM_GPSDL       = SIM_BASE+$1D
SIM_MISC0       = SIM_BASE+$2A
SIM_PCR_SCI2_CR = $0800         ; QSCI2 runs from the 2x bus clock
SIM_MISC0_IRC48M_EN = $0040     ; 48 MHz RC oscillator on

; Clock gates: kCLOCK_x in fsl_clock.h, register = x >> 4, bit = x & 15.
PCE0_GPIOF      = $0002         ; kCLOCK_GPIOF = 1
PCE0_GPIOE      = $0004         ; 2
PCE0_GPIOD      = $0008         ; 3
PCE0_GPIOC      = $0010         ; 4
PCE1_QSCI2      = $0400         ; kCLOCK_QSCI2 = 26
PCE2_PIT0       = $0008         ; kCLOCK_PIT0 = 35

; --- PIT (periodic interval timer) ---
PIT0_BASE       = $E100
PIT_CTRL        = 0
PIT_MOD         = 1
PIT_CNTR        = 2
PIT_CTRL_CNT_EN = $0001
PIT_CTRL_PRF    = $0004         ; roll-over flag, cleared by writing 0
PIT_CTRL_PRESCALER_SHIFT = 3    ; divide by 2^n, n = 0..15

; --- GPIO ports (16 registers each) ---
GPIOA_BASE      = $E200
GPIOB_BASE      = $E210
GPIOC_BASE      = $E220
GPIOD_BASE      = $E230
GPIOE_BASE      = $E240
GPIOF_BASE      = $E250
GPIOG_BASE      = $E260
GPIO_PUR        = 0             ; register offsets
GPIO_DR         = 1
GPIO_DDR        = 2
GPIO_PER        = 3

; --- QSCI (UART) ---
QSCI0_BASE      = $E080
QSCI1_BASE      = $E090
QSCI2_BASE      = $E0A0         ; wired to the on-board probe's CDC serial port
QSCI_RATE       = 0             ; SBR in bits 15:3, fraction (1/8) in bits 2:0
QSCI_CTRL1      = 1
QSCI_CTRL2      = 2
QSCI_STAT       = 3
QSCI_DATA       = 4
QSCI_CTRL3      = 5
QSCI_CTRL1_TE   = $0008
QSCI_CTRL1_RE   = $0004
QSCI_STAT_TDRE  = $8000
QSCI_STAT_RDRF  = $2000

; --- MCM (core platform control). PERI_MCM.h gives byte offsets. ---
MCM_BASE        = $C000
MCM_CPCR        = MCM_BASE+6    ; 32-bit, low word first
MCM_CPCR_FCCCLR = $0400         ; write 1: clear the flash controller cache

; --- FTFE flash controller ---
FTFE_BASE       = $E3C0

; --- Board (MC56F83000-EVK board.h) ---
LED_GREEN_PORT  = GPIOF_BASE
LED_GREEN_MASK  = $0200         ; GPIOF9
UART_PORT       = GPIOD_BASE
UART_PIN_MASK   = $0060         ; GPIOD5 = RXD2, GPIOD6 = TXD2
