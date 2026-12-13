# What the vendor libraries provide

The functions in this library follow what the motor-control and digital
power libraries of the main MCU vendors offer, so that code written
against them maps onto these functions. Nothing is copied from them: every
function here is written from the published mathematics.

| Area | NXP RTCESL | TI C2000 (DCL, MotorControl SDK, DigitalPower SDK) | ST (MC SDK, digital power) | here |
|---|---|---|---|---|
| Clarke / inverse Clarke | GMCLIB_Clark, ClarkInv | CLARKE, iCLARKE | Clarke (MC SDK) | dsp_clarke, dsp_clarke_inv |
| Park / inverse Park | GMCLIB_Park, ParkInv | PARK, IPARK | Park, Rev_Park | dsp_park, dsp_park_inv |
| sin / cos | GFLIB_Sin, Cos (polynomial) | IQsin, IQcos, TMU | MCM_Trig_Functions (table) | dsp_sincos |
| Space-vector modulation | GMCLIB_SvmStd, SvmDpwm, SvmIct | SVGEN, SVGEN_DPWM | PWMC_SetPhaseVoltage (min-max) | dsp_svm |
| PI controller | GFLIB_CtrlPIpAW (parallel, anti-windup) | DCL_PI, PI | PI_Controller (pid_regulator.c) | dsp_pi |
| PID | GFLIB_CtrlPIDpAW | DCL_PID (series, parallel), DCL_PID64 | PID (D term optional) | planned |
| First-order filter | GDFLIB_FilterIIR1 | DCL_DF11 | (low-pass in speed sensors) | dsp_iir1 |
| Second-order filter / 2P2Z | GDFLIB_FilterIIR2 | DCL_DF22, CNTL_2P2Z | 2P2Z compensator | planned (see dsp56800ex-sogi for the Q31 TDF-II) |
| 3P3Z compensator | (PCLIB_Ctrl3P3Z) | DCL_DF23, CNTL_3P3Z | 3P3Z compensator | planned |
| Moving average | GDFLIB_FilterMA | (MATH_EMAVG) | | planned |
| Ramp, limits | GFLIB_Ramp, Limit, LowerLimit | RAMPGEN, RMPCNTL | RevUp (start-up ramp) | planned |
| Circle limitation | GFLIB_VectorLimit | (in PI clamping) | Circle_Limitation | planned |
| DC-bus ripple elimination | GMCLIB_ElimDcBusRip | (in SVGEN) | | planned |
| Decoupling | GMCLIB_DecouplingPMSM | | | planned |
| BEMF observer | AMCLIB_PMSMBemfObsrvDQ | ESMOPOS (sliding mode) | STO (state observer) + PLL | planned (the motor-control project's observer) |
| Tracking observer / angle PLL | AMCLIB_TrackObsrv | SPLL, angle tracking | PLL in STO_PLL | planned |
| Single-phase grid PLL | (PCLIB) | SPLL_1PH_SOGI | | done in dsp56800ex-sogi (Q31 SOGI) |
| Three-phase grid PLL | | SPLL_3PH_SRF, DDSRF | | planned |
| Power measurement (RMS, P, Q) | | POWER_MEAS_SINE_ANALYZER | | planned |
| MPPT | | MPPT_PNO, MPPT_INCC | | planned |

Sources:
- NXP Real Time Control Embedded Software Libraries (RTCESL): GFLIB, GMCLIB,
  GDFLIB, AMCLIB, PCLIB user guides and release notes
  (nxp.com/rtcesl).
- TI C2000 Digital Control Library (DCL) user's guide (DCL_PI, DCL_PID,
  DCL_DF11/DF13/DF22/DF23, DCL_NLPID), C2000Ware MotorControl SDK math
  blocks, DigitalPower SDK (SPLL, CNTL_2P2Z/3P3Z, POWER_MEAS).
- ST STM32 Motor Control SDK manuals (UM1052 and MC SDK 5.x/6.x): PI
  regulator, Clarke/Park, circle limitation, state observer with PLL.
