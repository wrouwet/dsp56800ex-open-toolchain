# dsp56800ex-mclib

Motor-control and power-conversion building blocks for the NXP DSP56800EX
core (MC56F83xxx), in fixed point: each function exists as portable C and as
hand-written 56800EX assembly (the `_asm` variant), and the two give the same
bits. The set follows what the vendor libraries offer (NXP RTCESL, TI C2000
DCL / MotorControl SDK / DigitalPower SDK, ST MC SDK; see
[docs/survey.md](docs/survey.md)), written from the published mathematics.

Built and tested with the open toolchain
[dsp56800ex-open-toolchain](https://github.com/wrouwet/dsp56800ex-open-toolchain)
(LLVM-based C compiler, assembler, flasher, debugger; Linux, no vendor IDE).

## Functions

| Function | What it does |
|---|---|
| `mc_clarke`, `mc_clarke_inv` | Clarke transform (amplitude invariant) and inverse |
| `mc_park`, `mc_park_inv` | Park transform and inverse |
| `mc_sincos` | sin and cos of a Q15 angle (1.0 = pi), polynomial, error <= 3.5 LSB |
| `mc_svm` | space-vector modulation, min-max (third-harmonic) injection |
| `mc_cur3sh` | three-shunt current reconstruction (rebuilds the phase with the highest duty) |
| `mc_ofs` | current-sensor offset calibration: rounded mean of 2^sh readings with the PWM off, plausibility check, then subtracted from every reading |
| `mc_1sh_pwm`, `mc_1sh_cur` | single-shunt sensing: measurement windows from the duties, pulse shifting to a minimum window, ADC trigger times, validity flag; currents from the two samples |
| `mc_deadtime` | dead-time compensation with a linear zone around zero current |
| `mc_npbal` | three-level NPC neutral-point balancing (TI / Infineon 3-level notes): zero-sequence offset from the capacitor voltage difference and the direction of sum sgn(d) i, limited so every phase stays within the duty range |
| `mc_vienna` | Vienna rectifier modulation: min-max injection plus a neutral-point balancing offset, duty per phase from its current's sign, average midpoint current |
| `mc_minpulse` | minimum pulse elimination (ST / NXP / TI PWM drivers): duties below dmin dropped to 0 or widened to dmin (and the same at the top), with the volt-second error carried to the next period so the average duty is kept |
| `mc_dither` | PWM frequency dithering (spread spectrum): triangular plus pseudo-random (LFSR) period modulation, compare value that keeps the duty cycle |
| `mc_svm_dpwm` | discontinuous PWM (DPWMMIN, DPWMMAX, 60-degree clamp) and sine PWM |
| `mc_svm_ovm` | space-vector modulation with overmodulation (minimum phase error): alpha-beta in units of Udc, the vector is shortened to the hexagon, its angle kept; returns the gain applied |
| `mc_svm3l` | three-level NPC / T-type modulation equal to nearest-three-vector SVM: two zero-sequence offsets for phase-disposition carriers, neutral-point balancing offset within the levels |
| `mc_phvolt` | phase voltages (alpha-beta) from the duty cycles and the bus voltage, the voltage input of observers |
| `mc_idc` | DC-bus current from the duty cycles and phase currents (input power estimate without a DC-link shunt) |
| `mc_pi` | parallel PI controller with anti-windup (clamped Q31 integrator) |
| `mc_pr` | proportional-resonant controller, frequency adaptive (zero error on a sinusoid; grid inverters) |
| `mc_rc` | plug-in repetitive controller: internal model of every harmonic of an N-sample period, zero-phase Q filter, phase lead, caller-supplied delay buffer |
| `mc_cog` | cogging torque compensation by angle (ST / Infineon / TI servo examples, angle-based repetitive control): 2^n-bin feedforward table over one turn, learned from the speed controller output, interpolated between bins |
| `mc_mff` | mechanical feedforward for a speed or position servo (TI InstaSPIN-MOTION style inertia and friction feedforward): J dw, viscous B w and Coulomb friction with a linear zone around zero speed, from the reference speed |
| `mc_iir1` | first-order IIR filter (Q14 coefficients) |
| `mc_ramp` | rate limiter with separate up and down steps |
| `mc_framp` | flex ramp (GFLIB_FlexRamp): reaches each new target in n calls, step computed once per target change, steepest step limited |
| `mc_scurve` | jerk-limited S-curve ramp (ST MC SDK S-curve profiles): acceleration changes by at most j per call and is limited, braking planned from the closed-form stopping distance so the target is reached without overshoot; a target that cannot be met is passed and approached again |
| `mc_zvd` | input shaper (ZV / ZVD): the command as impulses half a damped resonance period apart, cancelling residual vibration of a lightly damped load |
| `mc_refgen` | reference generator (TI DCL REFGEN): static, sine, square, saw, triangle, pulse and three-phase sine, amplitude ramp, offset |
| `mc_foldback` | foldback: a limit derated linearly above a threshold (temperature, speed, bus voltage), with a floor |
| `mc_vhz` | V/f profile with low-speed boost and angle integration (induction motor scalar control) |
| `mc_revup` | open-loop start-up: speed ramp (Q31) and integrated angle |
| `mc_amerge` | angle merging from the open-loop angle to an observer's, the short way round |
| `mc_ema` | exponential moving average, Q31 accumulator |
| `mc_mavg` | moving average over a 2^n-sample ring buffer |
| `mc_speed` | speed from an angle: wrapped difference, averaged and scaled |
| `mc_atan2` | four-quadrant arctangent, CORDIC (16 rotations) |
| `mc_asin` | arcsine as a Q15 angle, atan2 of x and sqrt(1 - x^2) (acos = 0.5 - asin) |
| `mc_div` | fractional division x / y, truncated, saturated (hardware DIV) |
| `mc_lut1d` | 1-D lookup table with linear interpolation (2^n + 1 points) |
| `mc_lut2d` | 2-D lookup table with bilinear interpolation ((2^ny + 1) x (2^nx + 1) grid; flux, inductance, efficiency maps) |
| `mc_integ` | trapezoidal integrator, Q31, wrapping (also speed to angle) |
| `mc_df22`, `mc_df23` | 2-pole/2-zero and 3-pole/3-zero compensators (direct form I) with output clamp |
| `mc_pid` | PID with filtered derivative and clamped integrator |
| `mc_fal` | NLPID nonlinear gain sign(e) abs(e)^alpha with a linear region (TI DCL NLPID), log2 / exp2 tables |
| `mc_adrc` | linear ADRC for a first-order plant: extended state observer for the total disturbance, bandwidth-parameterised control law, no windup |
| `mc_sqrt` | square root of a Q31 value |
| `mc_dqlimit` | dq voltage limit to a circle, d axis first |
| `mc_decouple` | PMSM dq cross-coupling feed-forward |
| `mc_vimp` | current-limiting (adaptive) virtual impedance for grid-forming inverters: R + jX drop on the voltage reference, growing with the current above a threshold |
| `mc_torque` | PMSM / IPMSM electromagnetic torque estimate (magnet and reluctance torque) |
| `mc_plim` | electrical power limit on the torque current (battery / PFC input power, regenerative power so the DC link does not overcharge): bounds iq where vd id + vq iq reaches the motoring or generating limit |
| `mc_dtq` | direct torque control (Takahashi switching table): two-level flux and three-level torque hysteresis comparators, flux sector without atan2, zero vector one switch away; returns the inverter state |
| `mc_dbeat` | deadbeat (predictive) current control of one axis, PWM delay compensated |
| `mc_mpc` | finite-set model-predictive current control of a two-level inverter: RL + back-EMF model, one sample of delay compensation, the vector of the seven whose predicted current lands closest to the reference |
| `mc_mtpa` | maximum torque per ampere: d-axis current for an interior PMSM |
| `mc_fwff` | feedforward field weakening: d current that puts the steady-state PMSM voltage on the limit, id = (sqrt((vmax/w)^2 - (lq iq)^2) - psi) / ld |
| `mc_mtpv` | maximum torque per volt for an IPM in deep field weakening: d flux, d current and q-current limit on the voltage limit, no division by the saliency |
| `mc_fw` | field weakening: PI on the voltage margin gives the d-axis current reference |
| `mc_bemfdq` | sensorless back-EMF observer in the estimated dq frame, returns the angle error |
| `mc_flux` | rotor-flux observer, voltage model with a leaky integrator (also induction motors: with l = sigma Ls the angle is the rotor-flux angle) |
| `mc_curmod` | induction motor current model (indirect field orientation): magnetising current, slip, rotor-flux angle |
| `mc_mras` | MRAS speed estimator for induction motors: current model turning at the estimated speed, PI on the flux cross product against a voltage-model flux |
| `mc_ltob` | load torque observer: Luenberger speed and disturbance observer of the mechanical model, filtered speed and load torque for feedforward |
| `mc_rse` | online stator resistance estimate for a PMSM: LMS fit of the steady-state d-axis voltage equation vd = rs id - w lq iq (needs a small d current) |
| `mc_capmon` | DC-link capacitor health monitor: LMS fit of Ts / C and ESR from the bus voltage step and the capacitor current (trapezoidal charge plus ESR drop) |
| `mc_lid` | inductance identification (NXP motor parameter identification, ST motor profiler, TI InstaSPIN Ls ID): square-wave voltage injection, current ripple averaged over 2^sh half periods after a settling time, L = cl / ripple |
| `mc_rid` | stator resistance identification (NXP motor parameter identification, TI InstaSPIN Rs ID): integral current control at two DC levels, voltage and current averaged in each, R from the differences so the inverter voltage drop cancels |
| `mc_keid` | flux / back-EMF constant identification (NXP motor parameter identification Ke, TI InstaSPIN flux ID): back-EMF vector from the dq voltage equations averaged at steady speed, psi = \|e\| / w, independent of a constant angle error |
| `mc_dtid` | inverter dead-time voltage identification (NXP motor parameter identification transfer characteristic): DC current stepped through np levels by an integral controller, mean voltage per level into a U(I) table, dead-time voltage for `mc_deadtime` from the end points and Rs |
| `mc_catch` | catch spin (flying start): back-EMF angle and speed with the inverter off, decides spinning or standstill |
| `mc_stall` | sensorless observer plausibility and stall detection: back-EMF amplitude against the one the estimated speed implies, leaky fault counter |
| `mc_ophase` | open-phase detection: low-passed mean absolute current of each phase against the average of the three, counter per phase, latched fault bits |
| `mc_ipd` | initial rotor position at standstill from six voltage pulses (inductive saliency): d axis from the second harmonic of the peak currents, polarity from the first (saturation) |
| `mc_hfi` | square-wave high-frequency injection demodulation: angle error, polarity signal, fundamental current (sensorless at standstill) |
| `mc_rsv` | resolver carrier demodulation: synchronous products of both windings with the excitation, low-pass filtered, signal magnitude for winding/excitation fault detection |
| `mc_smo` | sliding-mode position observer in alpha-beta (sign with a linear zone) |
| `mc_ripple` | DC-bus ripple compensation (divides by the bus voltage) |
| `mc_pfc_iref` | PFC current reference with 1/Vrms^2 feed-forward |
| `mc_pffd` | boost PFC duty feedforward d = 1 - (\|vac\| - L di/dt) / vbus plus the current PI output, clamped (removes the zero-crossing distortion of a PI-only loop) |
| `mc_pfccap` | PFC input (X) capacitor current compensation: C dv/dt of the line voltage taken out of the inductor current reference, so the line current stays in phase at light load |
| `mc_pfcmcm` | boost PFC duty feedforward in mixed conduction mode: the smaller of the CCM duty 1 - vin / vo and the DCM duty sqrt(K i (1 - vin / vo) / vin) |
| `mc_crm` | critical / triangular conduction mode boost PFC timing: off-time ton vin / (vo - vin) plus the ZVS reverse-current time, period clamped to the frequency limits |
| `mc_fsbb` | four-switch buck-boost duty split: one ratio vo / vin over both legs, buck leg up to dmax with the boost leg at its bootstrap minimum dmin, then boost with the buck leg at dmax; no step at the mode change |
| `mc_fcbal` | flying capacitor balancing for a 3-level flying capacitor leg: outer and inner duties d +- clamp(kb (vfc - vo / 2) >> sh), sign by the current direction |
| `mc_clllc` | bidirectional CLLLC resonant converter, hybrid PFM / phase shift: period from the gain request above ups, phase shift between the active bridge legs below it (light load), a parameter set per power direction |
| `mc_dtcv` | direct torque control vector selection: flux (2-level) and torque (3-level) hysteresis, flux sector without atan2, Takahashi switching table, zero vector with one leg change |
| `mc_rzpwm` | random zero-vector PWM: common offset of the three duties drawn per period (LCG, amount kr), line-to-line volt-seconds unchanged |
| `mc_srm` | switched reluctance motor commutation and current chopping: per-phase conduction window [on, off) on the electrical angle, hysteresis band around iref inside it |
| `mc_ustep` | stepper microstepping: microstep counter to electrical angle (2^msh per full step), sine / cosine coil currents, standstill current reduction after nidle calls |
| `mc_ttpfc` | totem-pole bridgeless PFC leg logic: polarity with a zero-crossing dead band and hysteresis, soft start after each crossing, fast-leg duty swap |
| `mc_dab_phase` | dual active bridge: phase shift for a power command (inverse of the SPS power curve) |
| `mc_dabeps` | dual active bridge extended phase shift: inner shift on the higher-voltage bridge matched to the voltage ratio, outer shift for the power (both power regions), lower circulating current at voltage mismatch |
| `mc_llc` | LLC resonant converter: switching period from the voltage loop, burst mode with hysteresis at light load |
| `mc_srllc` | LLC synchronous-rectifier timing: SR on-time creeps up on the end of conduction from the body-diode time, backs off at once after a current reversal, clamped to half the period minus dead time; enable with hysteresis on the load |
| `mc_psfb` | phase-shifted full bridge: phase shift from the controller, leading- and lagging-leg dead times that follow the load, synchronous-rectifier enable with hysteresis |
| `mc_ilbal` | interleaved converter current sharing: per-phase duty trim against the phase average (2 or 4 phases) |
| `mc_shed` | phase shedding for interleaved converters: phases added at once when the load needs them, dropped after a dwell time below the threshold minus hysteresis, active phases spread evenly over the period |
| `mc_pmeas`, `mc_pmeas_get` | Vrms, Irms and active power by running means |
| `mc_droop` | P-f and Q-V droop with low-passed powers (grid-forming, parallel converters) |
| `mc_lclad` | LCL filter active damping without a capacitor current sensor: virtual resistor from the low-passed difference of the capacitor voltage, taken off the inverter voltage |
| `mc_cccv` | CC-CV charger control: two PIs, the lower output wins, the other tracks it |
| `mc_soc` | battery state of charge: coulomb counter (Q31), pulled toward the SoC of an OCV table once the cell has rested for a number of calls |
| `mc_mppt_po`, `mc_mppt_ic` | MPPT: perturb and observe, incremental conductance |
| `mc_spll3` | three-phase grid PLL, synchronous reference frame |
| `mc_spll1` | single-phase grid PLL: SOGI quadrature generator tuned to the PLL's frequency, then SRF PLL |
| `mc_dsogi` | positive / negative sequence calculation with a dual SOGI (DSOGI-PNSC): balanced input for a PLL on unbalanced grids, unbalance measurement |
| `mc_fll` | single-phase SOGI-FLL: grid frequency and a filtered in-phase / quadrature pair without a PLL, loop gain normalised by the amplitude |
| `mc_zcd` | zero-crossing frequency meter: grid frequency and RoCoF per cycle without a PLL, crossing interpolated to 1/16 sample, noise hysteresis |
| `mc_gprot` | grid protection: eight voltage / frequency trip windows (OV2, OV1, UV1, UV2, OF2, OF1, UF1, UF2) with clearing times, latched trip bits |
| `mc_gcurve` | grid-code response curve (IEEE 1547 / SunSpec volt-var, volt-watt, frequency-watt): four-breakpoint piecewise-linear curve and the first-order open-loop response time filter |
| `mc_pcmc` | digital peak current mode: duty predicted from the current sampled at the start of the period, with slope compensation (a fraction of the falling slope); predicted peak and next valley |
| `mc_burst` | light-load burst mode: PWM gated with hysteresis on the voltage-loop output, minimum on and off times, floor duty during bursts, burst counter |
| `mc_qrv` | quasi-resonant flyback valley switching: valley times from demagnetization time and ringing period, valley lock with hysteresis against valley hopping |
| `mc_psr` | flyback primary-side regulation knee sampling: after blanking the leakage ringing, latch the auxiliary winding sample just before it collapses (secondary current at zero) |
| `mc_pwmin` | PWM speed-command input (fans, ESCs, pumps): period check from an input capture, duty by division, start / stop hysteresis, linear speed map, fail-safe command after n lost captures |
| `mc_qi_ce`, `mc_qi` | Qi wireless power transmitter control (WPC power transfer PID): each control error packet sets the coil current target ia (1 + ce / 128); per iteration PID with integral and output limits moves the operating point (frequency, duty or rail voltage) by sv PID, clamped |
| `mc_leddim` | hybrid LED dimming: analog current at the top, PWM at a fixed current below it (less colour shift), analog again under the minimum pulse; optional b^2 perceptual curve; returns the current reference and the duty |
| `mc_brown` | AC input brown-in / brown-out with hysteresis on the half-cycle peak (nh half cycles), zero crossings with a noise band, dropout flag after tdrop samples below vlow (ride on hold-up), line lost after tmax samples without a crossing |
| `mc_sync` | synchronizing check (ANSI 25) and phase matching before an inverter or genset closes onto a live grid: frequency trim from the phase difference (clamped), close permit after the voltage, frequency and phase differences stay in their windows for n samples |
| `mc_posctl` | servo position loop: 32-bit wrapping position error with a latched following-error fault, scaled and saturated to 16 bits with a deadband, P gain with a shift plus the trajectory speed feedforward, clamped speed reference |
| `mc_hrduty` | high-resolution duty by sigma-delta error feedback (first or second order): the compare count carries the fraction of per duty to the next periods, clamped, for PWM timers without HRPWM or few counts per period |
| `mc_rcmu` | residual current monitoring for transformerless PV inverters (IEC 62109-2 / VDE 0126-1-1): per line cycle, three jump levels against the minimum of a short history ring and one continuous level, each with its own cycle count, latched trip bits |
| `mc_riso` | PV array insulation resistance before connection (IEC 62109-2): switched-resistor bridge, Rp and Rn from the four settled voltages of the two states, by a 32-bit restoring division; returns the smaller |
| `mc_hiccup` | hiccup over-current protection: trip after nocp samples over the limit, off for toff, retry with a soft-start reference, latch after nretry retries; the retry count clears after tok fault-free samples |
| `mc_lshare` | load sharing between parallel modules over a share bus (max-share as in the UCC39002, or average share): deadband, clamped 32-bit trim integrator for the voltage reference, latched fault when the module cannot follow the bus |
| `mc_lvrt` | low-voltage ride-through (VDE-AR-N 4110/4120, ENTSO-E RfG): outside the voltage deadband, reactive current k (u - un -/+ db) on top of the request, dq limited with q priority; afterwards the active current returns on a ramp, d priority |
| `mc_ripcnt` | brushed DC motor current ripple counting (window lift, seat drives): DC level removed by a first-order filter, hysteresis crossings, blanking at a quarter of the last period, up to nmax missed pulses inserted per gap, period forgotten after a gap over tmax |
| `mc_apf` | shunt active power filter current reference by the p-q theory (Akagi): p and q of the load, mean p by a first-order filter, compensating current for the oscillating p, all of q and the DC-link demand, divided by \|v\|^2 with the DIV iteration |
| `mc_triac` | triac / SCR phase-angle control (universal motors, soft starters, dimmers): zero crossing with hysteresis, half period measured, firing delay (1 - c) thalf, soft start of c one step per half cycle, gate pulse suppressed when it would reach the next crossing |
| `mc_cellbal` | passive cell balancing for a series stack (up to 16 cells): cells above the lowest by thon (thoff while bleeding), none when the lowest is under vlow, up to nmax at once, largest first, never two adjacent |
| `mc_hcc` | hysteresis (bang-bang) current control with a band that adapts to a target switching frequency: turn-ons counted per window, band moved by the surplus, clamped |
| `mc_vshift` | vector shift (phase jump) loss-of-mains relay (G99 / VDE-AR-N 4105): each period from mc_zcd against a slow mean of the recent ones, the shift in degrees, latched trip above thr after narm cycles |
| `mc_vsd6`, `mc_vsd6_inv` | vector space decomposition for asymmetrical six-phase machines (two windings 30 degrees apart): alpha-beta (torque), x-y (5th / 7th harmonics, winding unbalance), the two zero sequences, and back |
| `mc_egear` | electronic gearing num / den from a wrapping 16-bit master counter, the division remainder carried so the slave never drifts; 32 / 16 division in two 15-bit DIV stages |
| `mc_blash` | backlash compensation for a position loop: on a reversal of the commanded speed the reference offset moves to the other side of the play at a limited rate |
| `mc_lmc` | loss-minimising flux search for an induction motor at light load (automatic energy optimisation): input power summed per window after a settling time, flux stepped the way the power falls, full flux again on a load change |
| `mc_coil` | contactor / relay coil economiser: pull-in voltage for tpull calls, then the hold voltage, the duty divided by the supply (mc_div); a supply dip restarts the pull-in once the supply is back |
| `mc_vfcomp` | V/f compensations of scalar drives: slip compensation from the filtered active current, IR boost voltage, and the current limit (stall prevention) that takes frequency back while the current is over ilim |
| `mc_keb` | kinetic buffering through a mains loss (VFD power-loss ride-through): below von a PI on the bus voltage takes the speed reference down so the load's kinetic energy holds vset; above voff the normal reference returns |
| `mc_dcir` | online internal resistance of a battery (BMS DCIR): every current step of at least dimin gives dv / di (mc_div), plausible values filtered, count of accepted steps |
| `mc_pi2` | two-degree-of-freedom PI (setpoint weighting): proportional on b r - y, integral on r - y, clamped integrator and output as mc_pi |
| `mc_epulse` | energy meter pulse output (IEC 62053 LED / S0 pulses): signed energy sum with a no-load (anti-creep) threshold, one import or export pulse of tw calls per eq of energy |
| `mc_gscan` | global MPPT scan for partially shaded strings: every tper calls the voltage is swept from vstart to vstop, the best point (the operating point included) handed back to the local tracker |
| `mc_jeita` | JEITA charge profile: five temperature zones with their own charge current and voltage limits, the zone moving only h past a threshold |
| `mc_wind` | wind turbine MPPT by optimal torque: generator torque kopt w^2 from the filtered speed, none below cut-in, a steep extra slope above wmax |
| `mc_chg` | charge cycle state machine: precharge below vpre, fast charge, end when the current stays under iterm for nterm calls, recharge below vrch, latched safety-timer fault |
| `mc_pqref` | grid-following current reference from P and Q set points: (vd p + vq q, vq p - vd q) / \|v\|^2 with mc_apf's division, then the imax circle with d (active) or q (reactive) priority |
| `mc_secres` | secondary frequency and voltage restoration for droop-controlled inverters: clamped integrators on fn - f and vn - v give offsets for the droop set points, broadcast to all units so the sharing stays |
| `mc_pibc` | PI with back-calculation anti-windup: the integrator pulled back by kb times what the output limit cut off |
| `mc_vuf` | voltage unbalance factor (IEC 61000-4-30): \|V-\| / \|V+\| of mc_dsogi's sequences with mc_sqrt and mc_div, filtered, latched trip after n calls over thr |
| `mc_scap` | supercapacitor state of energy (v^2 - vmin^2) k, clamped 0 .. 1, and the power available at the current limit v imax |
| `mc_sms` | slip-mode frequency shift anti-islanding: current-reference phase offset thm sin(pi/2 (f - fg) / (fm - fg)), clamped at fm |
| `mc_vsg` | virtual synchronous generator (grid forming): swing equation with virtual inertia and damping for frequency and angle, Q-V droop for the voltage amplitude |
| `mc_hall` | Hall sensors: angle with interpolation between edges, speed, stall detection |
| `mc_bldc` | sensorless six-step BLDC commutation: back EMF zero crossing with blanking, 30 degree delay, forced commutation on timeout |
| `mc_enc` | quadrature encoder: position modulo any counts per revolution, electrical angle, speed (M method) |
| `mc_speedpr` | speed from the capture period (Hall, tachometer): k / period at edges, falls as soon as an edge is late, stall detection |
| `mc_i2t` | motor overload protection: I^2 t thermal image (first-order heating), trip with hysteresis |
| `mc_tj` | power-switch junction temperature: conduction and switching losses from the current through a four-stage Foster network (datasheet Zth) above the heatsink temperature |
| `mc_brake` | brake chopper for DC-bus overvoltage: hysteretic enable, proportional duty, resistor thermal image that blocks it while hot |
| `mc_prechg` | DC-bus precharge: relay closes once the bus is above a level and has stopped rising, closing delay, fault on timeout, recharge after a sag |
| `mc_jid` | inertia identification: alternating torque steps, least-squares speed slopes per phase, J from the slope difference (load and friction cancel) |
| `mc_ato` | angle tracking observer (resolver, sin/cos encoder): angle and speed |
| `mc_abg` | alpha-beta-gamma tracking filter for an encoder angle: position, speed and acceleration (32-bit states), no speed lag at constant acceleration |
| `mc_sccal` | sin/cos encoder and resolver signal self-calibration: peak envelopes give offsets and amplitudes, angle from the corrected pair (atan2, cross-scaled, no division) |
| `mc_notch` | notch-filter coefficients for `mc_df22` |
| `mc_anf` | adaptive notch filter (servo resonance suppression, frequency tracking; Nehorai constrained-pole form): a = -2 cos w0 adapted by a gradient step on the notch output |
| `mc_fir` | FIR filter (GDFLIB_FilterFIR): doubled delay line so the taps never wrap, one MAC per tap with two parallel reads, rounded output |
| `mc_goertzel`, `mc_goertzel_get` | Goertzel single-bin DFT (harmonics, grid impedance, frequency response), Q31 states and coefficients |
| `mc_sinc` | sinc3 decimation filter for a sigma-delta modulator's bit stream (isolated current and voltage sensing without a hardware filter), 16 bits per call, OSR 16..128 |

Formats are in [include/mclib.h](include/mclib.h): frac16 is Q15, frac32
Q31; products are exact and sums saturate like the 56800EX's MAC followed
by a saturating move, which is how C and assembly stay bit-exact.

## Cycles per call

MC56F83789 at 100 MHz, code in flash, measured on the board by
`make board-test` (cycles per call including the call and return, the
empty loop subtracted; 256 calls on pseudo-random inputs):

| Function | C (clang -O2) | asm |
|---|---:|---:|
| clarke | 42 | 34 |
| clarke_inv | 59 | 39 |
| park | 67 | 54 |
| park_inv | 74 | 54 |
| sincos | 184 | 147 |
| svm | 415 | 108 |
| svm_ovm (outside, inside the hexagon) | 542, 535 | 154, 144 |
| svm3l | 443 | 288 |
| phvolt | 77 | 55 |
| idc | 220 | 47 |
| cur3sh | 132 | 69 |
| ofs (calibrating / running) | 122 / 80 | 114 / 73 |
| 1sh_pwm | 482 | 305 |
| 1sh_cur | 79 | 60 |
| deadtime | 824 | 215 |
| npbal | 434 | 191 |
| vienna | 427 | 180 |
| minpulse | 375 | 194 |
| dither | 145 | 80 |
| svm_dpwm (min, max, 60, sine) | 511, 499, 505, 503 | 184, 184, 194, 176 |
| pi | 495 | 88 |
| pr | 655 | 82 |
| rc | 468 | 169 |
| cog | 98 | 79 |
| mff | 101 | 77 |
| iir1 | 89 | 41 |
| ramp | 49 | 39 |
| framp | 659 | 600 |
| scurve | 674 | 187 |
| zvd | 180 | 76 |
| refgen (sine) | 391 | 214 |
| foldback | 39 | 39 |
| vhz | 351 | 76 |
| revup | 200 | 53 |
| amerge | 25 | 25 (the compiler finds the same three instructions) |
| ema (sh 4) | 111 | 61 |
| mavg (16 samples) | 60 | 57 |
| speed (sh 4) | 383 | 87 |
| atan2 | 792 | 501 |
| asin | 1167 | 808 |
| div | 368 | 96 |
| lut1d (65 points) | 76 | 55 |
| lut2d (33 x 17) | 264 | 125 |
| integ | 46 | 36 |
| df22 | 415 | 65 |
| df23 | 487 | 79 |
| pid | 587 | 93 |
| fal | 228 | 113 |
| adrc | 1488 | 151 |
| sqrt | 149 | 145 |
| dqlimit | 297 | 222 |
| decouple | 276 | 57 |
| vimp | 879 | 344 |
| torque | 339 | 51 |
| plim | 775 | 204 |
| dtq | 331 | 261 |
| dbeat | 556 | 69 |
| mpc | 831 | 562 |
| fw | 883 | 392 |
| mtpa | 380 | 294 |
| fwff | 878 | 404 |
| mtpv | 1913 | 989 |
| bemfdq | 2253 | 849 |
| smo | 2055 | 778 |
| flux | 1340 | 801 |
| curmod | 464 | 115 |
| mras | 1171 | 114 |
| ltob | 543 | 78 |
| rse | 443 | 73 |
| capmon | 707 | 115 |
| lid | 144 | 96 |
| rid | 388 | 99 |
| keid | 644 | 148 |
| dtid | 376 | 85 |
| catch | 948 | 549 |
| stall | 165 | 94 |
| ophase | 511 | 202 |
| ipd | 2271 | 1663 (two atan2 calls) |
| hfi | 113 | 84 |
| rsv | 388 | 93 |
| ripple | 783 | 186 |
| pfc_iref | 310 | 104 |
| pffd | 496 | 148 |
| pfccap | 63 | 58 |
| pfcmcm | 1331 | 620 |
| crm | 476 | 87 |
| fsbb | 496 | 168 |
| fcbal | 116 | 84 |
| clllc | 83 | 70 |
| dtcv | 240 | 180 |
| rzpwm | 119 | 95 |
| srm | 148 | 105 |
| ustep | 383 | 312 |
| ttpfc | 107 | 86 |
| dab_phase | 384 | 308 |
| dabeps | 779 | 444 |
| llc | 49 | 50 (the compiler finds essentially the same code) |
| srllc | 73 | 66 |
| psfb | 88 | 74 |
| ilbal (4 phases) | 987 | 212 |
| shed (4 phases) | 246 | 160 |
| pmeas (sh 5) | 308 | 201 |
| pmeas_get | 660 | 561 |
| droop (sh 4) | 348 | 150 |
| lclad | 228 | 66 |
| cccv | 1087 | 165 |
| soc (at rest, with the table) | 554 | 229 |
| mppt_po | 108 | 74 |
| mppt_ic | 270 | 83 |
| spll3 | 895 | 413 |
| spll1 | 1319 | 467 |
| dsogi | 1104 | 153 |
| fll | 1308 | 349 |
| ato | 835 | 406 |
| abg | 108 | 79 |
| sccal | 1410 | 781 |
| hall (between edges) | 90 | 78 |
| enc | 79 | 77 |
| speedpr | 434 | 125 |
| zcd | 260 | 98 |
| gprot | 402 | 318 |
| gcurve | 751 | 212 |
| pcmc | 663 | 128 |
| burst | 61 | 67 |
| qrv | 439 | 211 |
| psr | 80 | 66 |
| pwmin | 739 | 128 |
| qi | 603 | 94 |
| leddim | 424 | 90 |
| brown | 168 | 116 |
| sync | 212 | 105 |
| posctl | 876 | 132 |
| hrduty | 89 | 74 |
| rcmu | 543 | 360 |
| riso | 5863 | 560 |
| hiccup | 84 | 79 |
| lshare | 415 | 79 |
| lvrt | 1123 | 452 |
| ripcnt | 276 | 100 |
| apf | 1635 | 296 |
| triac | 443 | 109 |
| cellbal | 2404 | 1556 |
| hcc | 463 | 110 |
| vshift | 767 | 216 |
| vsd6 | 1307 | 208 |
| vsd6_inv | 1603 | 131 |
| egear | 455 | 169 |
| blash | 103 | 80 |
| lmc | 236 | 156 |
| coil | 476 | 184 |
| vfcomp | 587 | 93 |
| keb | 355 | 91 |
| dcir | 652 | 272 |
| pi2 | 563 | 86 |
| epulse | 87 | 70 |
| gscan | 184 | 69 |
| jeita | 157 | 127 |
| wind | 583 | 91 |
| chg | 148 | 102 |
| pqref | 1507 | 656 |
| secres | pending | pending |
| pibc | pending | pending |
| vuf | pending | pending |
| scap | pending | pending |
| sms | 1028 | 204 |
| vsg | 671 | 75 |
| bldc | 76 | 57 |
| i2t | 74 | 45 |
| tj | 1151 | 187 |
| brake | 317 | 102 |
| prechg | 65 | 79 |
| jid (per sample) | 104 | 80 |
| notch (design) | 324 | 218 |
| anf | 683 | 83 |
| fir (16 taps) | 967 | 84 |
| goertzel (per sample) | 252 | 41 |
| sinc (16 bits, new output every call) | 892 | 252 |

All functions: 0 mismatches between C and assembly, and the board's checksum
of the C outputs equals the host build's.

## Accuracy

`make host-test` checks every function against double precision (gcc on the
host):

| Function | worst error |
|---|---|
| clarke | 1.67 LSB |
| clarke_inv | 1.08 LSB |
| park, park_inv | 1.00 LSB |
| sincos | 3.48 LSB |
| svm | 1.87 LSB |
| svm_ovm | within 1.44 LSB of the definition inside the hexagon, 2.24 LSB outside; outside, the duties span the full bus and the produced vector keeps the angle within 0.004 degrees |
| svm3l | exact against the definition (300k random inputs); balanced references 0.05 .. 1.15 every 0.5 degree: line voltages unchanged, redundant small vector equal at both ends of the period within 1 LSB (15742 LSB apart without the second offset); a neutral-point offset leaves the line voltages alone |
| phvolt | within 2.65 LSB of the formula in double (rounded 2/3, 1/3, 1/sqrt3 and two floors); duties from svm_ovm give alpha-beta back within 3 LSB |
| idc | exact against the definition (300k random inputs); mc_svm duties of m 0.8 with currents 0.5 lagging 0 .. 90 degrees: within 2.49 LSB of sqrt3/2 m I cos phi at every angle |
| flux | angle within 0.010 degrees of the same leaky integrator in double; off the rotor flux by 1.22 x atan(wc / w), the leak's lead |
| curmod | magnetising current within 0.56 LSB, slip within 0.45 LSB of the rotor-flux equations in double with the same constants (flux build-up, motoring, braking) |
| mras | exact against the definition (100k random inputs and states); simulated current-fed induction motor (Ts / Tr = 1/500), rotor speed steps 0.3 -> 0.6 -> -0.4: the estimate is within 0.1 % after 503 and 701 samples (2838 from standstill with no flux) and then within 14.8 LSB |
| ltob | exact against the definition (300k random inputs and states); drive at 10 kHz with a P speed loop and +-64 LSB speed noise, poles 0.98: load steps of iq 0.3 and -0.2 estimated within 5 % after 231 and 274 samples, then within 1.9 %; speed noise 37.2 -> 5.6 LSB rms |
| rse | exact against the definition (200k random inputs and states); PMSM in steady state with w and iq wandering, a +-0.15 id square wave and 20 LSB of vd noise: within 1 % of rs after 1751 samples from 0, then a 30 % rise followed within 1.1 % (rounding g instead of a floor removed a 1 % low bias) |
| capmon | exact against the definition (300 x 1000 random); DC link Ts / C 0.002, ESR 0.05, +-2 LSB noise: estimates 0.00200 and 0.0500 after 20000 samples, ESR doubled: 0.00199 and 0.1000 |
| lid | exact against the definition (300k random states); RL load (Ts / L 0.1, R Ts / L 0.002, u 0.25, 4 samples per half period, 8 skipped, 64 averaged) read through a Q15 ADC: L within 0.09 % (16369 for 16384), within 0.15 % with +-20 LSB noise; square wave exact until done after 288 calls, 0 after. Cycles: 2^14 half periods of one call, so each call ends one |
| rid | exact against the definition (300k random states); RL load (R 0.5, Ts / L 0.05) behind a 0.02 inverter drop, currents 0.2 and 0.4 through a Q15 ADC with +-20 LSB noise: R within 0.03 % (16389 for 16384), where one point reads 0.599 (20 % high); done after 2 (300 + 256) calls |
| keid | exact against the definition (300k random inputs and states); PMSM at w 0.6, psi 0.5, R 0.1, L 0.2 seen 20 degrees off the dq frame with +-20 LSB noise: psi within 0.03 % (16379 for 16384), where the q-axis EMF alone reads 0.470 (6 % low). Cycles: 2^14 averaged calls, so mostly the accumulating path |
| dtid | exact against the definition (300k random states, 2 to 8 levels); RL load (R 0.2) behind an inverter losing 0.03 tanh(i / 0.02), 17 levels over -0.4 .. 0.4 with +-20 LSB ADC noise: U(I) - R I within 0.18 % of the loss amplitude at every level, vdt 982 (true 983). Cycles: 2^14 averaged calls per level |
| catch | exact against the definition (300k random inputs and states, counter at +-32767); coasting rotor with 1 % noise: spinning after 32 samples, speed within 1.7 %, angle within 0.51 degree; back-EMF below emin: standstill after 32 samples |
| stall | exact against the definition (300k random inputs and states, counter at 32767); with 15 % amplitude noise no fault in 100k samples; locked rotor and diverged speed estimate fault after nmax = 100 samples; below wmin no check |
| ophase | exact against the definition (300k random inputs and states, counters at 32767); 50 Hz at 10 kHz, amplitude 0.5 with +-200 LSB noise and one phase 20 % low: no fault in 2 s; phase b opened: flagged after 850 samples (4.2 periods, sh 9, n 200), the other phases stay clear; at 0.02 (below imin) nothing |
| ipd | exact against the definition (300k random inputs, all at +-full scale); pulse currents with 5 % saliency and 1.9 % saturation: within 0.022 degree, polarity right at all 3600 angles; with 20 LSB noise: within 0.73 degree, polarity always right |
| hfi | simulated salient PMSM at standstill, estimated frame off by -85 .. 85 degrees: angle error signal within 0.68 LSB and polarity signal within 0.78 LSB of the analytic response, fundamental current free of injection ripple, sign right everywhere |
| rsv | exact against the definition (100k random inputs); simulated resolver, carrier at fs/8 shifted 25 degrees in the windings: mc_atan2(ys, yc) within 1.78 LSB of the angle at 72 standstill angles (the carrier ripple is common to both channels and cancels); an open sine winding drops mag below a quarter in 21 samples |
| smo | angle within 0.42 degrees of the rotor angle minus the predicted filter lag (three speeds, both directions) |
| cur3sh | exact: consistent currents come back unchanged whatever the high-duty shunt read (300k cases, with ties) |
| ofs | exact against the definition (300k random inputs and states, sh 0..14); offsets 500, -300, 1200 with +-100 LSB noise, sh 10: found 499, -298, 1199 after 1024 calls; with omax 1000 the 1200 offset gives st 2 |
| 1sh_pwm, 1sh_cur | simulated DC-link current over the period (300k random duties and currents, with ties): every pulse keeps its width; where ok is set (94 %) both windows are >= tmin, the samples at t1 and t2 are i[imax] and -i[imin], and the three currents come back exactly |
| deadtime | exact against the clamp definition over the whole current range |
| npbal | exact against the definition (300k random inputs, duty limits 0..32767); averaged NPC inverter (m 0.8, current 0.5 at 0.3 rad lag) with the capacitor difference starting at 0.2 and a 0.02 neutral-point leakage: \|dv\| after 2 s 0.40 without balancing, 0.0055 with gain 4, phases always within the duty range |
| vienna | exact against the definition (300k random inputs); unity power factor, m 0.9: line-to-line voltages exact (min-max injection keeps each phase on its current's sign); midpoint current -0.00002 at v0 0, -0.04775 at +0.05, +0.04771 at -0.05 |
| minpulse | exact against the definition (300k random duties and carries, dmin 0..16383); 3-phase sine 0.5 +- 0.49 with dmin 1000: no pulse narrower than dmin, running volt-second error per phase within 500 LSB periods (dmin / 2) where plain snapping drifts by 23176 |
| dither | period, compare, triangle and LFSR exact against the definition (200k calls, random settings); LFSR runs through all 65535 states; +-4 % triangle plus +-2 % random lowers the highest spectral line near the carrier of a 50 % PWM by 9.6 dB |
| svm_dpwm | 1.96 LSB; the clamped phase sits at exactly 0 or 100 % |
| pi | settles on the setpoint in closed loop with a first-order plant; output and integrator stay within the limits (anti-windup) |
| pr | resonance at 200.10 samples per period for 200.08 expected (50 Hz at 10 kHz), amplitude x 1.0001 after 20 periods; closed loop with a first-order plant: steady error 0.0006 at 50 Hz and 0.0004 after a change to 60 Hz (P alone: 0.34); output and states stay within lim |
| rc | exact against the definition (100k random buffers, lengths, leads and states); voltage loop with a first-order plant and a 5th + 7th + 11th harmonic disturbance (200 samples per period): RMS error 0.0035 after 100 periods against 0.22 with P only (63x lower) |
| cog | exact against the definition (300k random tables, angles and errors, n 0..15, saturating bins); speed loop on a rotor with 6th and 12th harmonic cogging (0.05, 0.02) and friction, 64 bins, g 4000: speed ripple 56 % of speed without learning, 0.76 % after 300 turns (74x lower) |
| mff | exact against the definition (300k random inputs and states); servo with inertia, viscous and Coulomb friction tracking 0.3 sin with a P speed controller: rms speed error 0.04456 -> 0.00050 with the feedforward (88x lower) |
| revup | exact: the speed reaches the target after ceil(W / acc) samples on the ramp, the angle is the exact sum (and the double integral, wrapped); reverses to a negative target |
| amerge | exact against the definition (300k inputs); lam 0 gives a, 32767 b within 1 LSB; across the wrap it takes the short way |
| iir1, ema | within the expected truncation of the fixed-point recursion |
| mavg | exact (floor of the window mean) |
| speed | settles within 1 LSB of step x 2^gsh, through the wrap-around, both directions |
| mtpa | 1.00 LSB against the closed form; 0.89 LSB against a brute-force torque-per-ampere search |
| fwff | exact against the definition (200k random inputs); interior PMSM swept over speed and iq: on the 90 points with id between idmin and 0 the steady-state voltage is within 1.7 LSB of vmax, and with id = 0 it stays inside the limit |
| mtpv | exact against the definition (200k random inputs); IPM (ld 0.5, lq 1, psi 0.5) for flux limits 0.1 .. 1: d flux within 3.96 LSB of the exact MTPV point, best torque on the flux circle at most 0.015 % higher; SPM gives d flux 0 |
| fw | id stays 0 with voltage margin; at the limit settles on the id that puts the voltage at ulim (-0.1673 vs -0.1673) |
| atan2 | 0.82 LSB |
| asin | 1.07 LSB against asin over every input (acos = 16384 - asin) |
| div | exact against trunc(x 2^15 / y) with saturation: every x for 600 divisors (all small ones, the edges) and 10^7 random pairs; under 1 LSB from x / y |
| lut1d | exact against the definition (n 0..8, random tables); a 257-point sine table within 3.44 LSB of sin() |
| lut2d | within 1.996 LSB of exact bilinear interpolation of the table (random full-range tables, 4 grid sizes; below 2 by construction: three floors); a 33 x 17 map of sin x cos y within 157.9 LSB, its grid's own interpolation error |
| integ | within 0.98 LSB of the trapezoid in double; wraps as an angle integrator |
| df22, df23 | 1 LSB against the same recursion in double |
| sqrt, ripple | exact (floor), every input tried |
| decouple | 1.24 LSB |
| vimp | exact against the definition (300k random inputs); grid-forming inverter on X 0.5 with a grid dip 0.85 -> 0.3: current peak 0.784 and settled 0.588 with the adaptive virtual impedance, 2.227 and 1.175 without; plain rv + j xv drop exact below ith |
| fal | within 2.80 LSB of abs(e)^alpha for every e (alpha 0.25 .. 1); linear region exact; a 3 LSB step at delta |
| adrc | exact against the definition (100k random states); simulated plant with 20 % gain error and u clamped to +-0.15: reference steps without overshoot, final error below 3 LSB; a load disturbance is rejected back within 0.002 in 224 samples |
| torque | 1.92 LSB (in units of 2^sh LSB; 400k random cases, every shift); the MTPA point from mc_mtpa gives more torque than its neighbours on the same current circle (12 currents) |
| plim | exact against the definition (300k random inputs); power after limiting within 2 LSB of the limit (148k limited cases); motor from standstill with iq 0.8, then braked with -0.8: power -0.1000 .. 0.2000 for limits 0.2 / -0.1 |
| dtq | exact against the definition (300k random inputs and states), sector right against atan2 away from the lines; idealised drive (flux step 0.01 per sample, band 0.01; torque band 0.005): flux 0.485 .. 0.515, torque 0.044 .. 0.053, mean 0.048 for 0.05, 0.32 switchings per sample |
| dbeat | simulated RL load with back EMF and a one-sample PWM delay: on the reference exactly 2 samples after each step (within 1.5 LSB); with the inductance overestimated 1.3x it overshoots and settles in 12 samples, with 2.2x it oscillates, as predicted |
| mpc | exact against the definition (300k random inputs and states); RL load with a rotating back EMF and the vector applied one sample late: rms current error 0.0207 against a reference of 0.5 (vector step 0.033), prediction within 3.2 LSB of the plant, 1.13 switchings per sample |
| bemfdq | angle error within 0.031 degrees of the true offset (simulated motor, offsets from -170 to 120 degrees) |
| pfc_iref | exact against the integer definition (300k inputs); sine input within 1.07 LSB of the ideal |
| pffd | exact against the definition (300k random inputs and states, -32768 cases); simulated boost PFC with a P current loop: rms current error 18.7 LSB with the feedforward against 9268 LSB without |
| pfccap | exact against the definition (300k random inputs and states); 50 Hz line at 20 kHz, X capacitor current 0.02 peak, ideal current loop: power factor 0.9290 -> 0.9929 at iref 0.05, 0.9951 -> 0.9999 at iref 0.2 |
| pfcmcm | exact against the definition (300k random inputs); boost switching cycle with K 0.5 over vin / vo 0.01 .. 0.99 and i 0.0025 .. 0.15: where the DCM duty is picked the true average current is within 0.75 % of i (i > 0.01) and the cycle stays discontinuous (the CCM duty there would give up to 32x the current); where the CCM duty is picked, i is at or above the boundary current |
| crm | exact against the definition (300k random inputs); CrM boost PFC, vin 0.7 abs(sin), vo 0.8, ton 2000 ticks: power factor 1.0000, period 2001 .. 16000 ticks (held at tmax near the line peak) |
| fsbb | exact against the definition (300k random inputs); dmax 0.9, dmin 0.05 over vin 0.2 .. 1 and vo 0.02 .. 1: duties within 1.99 vo LSB of the exact split, limits kept, 17 mode changes with steps at most 2.4x the slope 1 / vin; inductor current at M = 1 is 0.56 of one duty on both legs |
| fcbal | exact against the definition (300k random inputs); cycle-averaged 3-level FC boost, kb 0.5: vfc from 0.2 settles on vo / 2 for both current directions; a 0.5 % outer duty error leaves 0.005 instead of walking the capacitor to the rail |
| clllc | exact against the definition (300k random inputs); CLLLC tank (first harmonic) under an integrating voltage loop, both directions, 20 operating points (Q 0.2 .. 0.8, light load Q 0.02 with target 0.5): mean output on the target, phase shift taking over at every light-load point (frequency alone stops at gain 0.87) |
| dtcv | exact against the definition (300k random inputs), sector matches the angle (away from the boundaries); PMSM DTC with flux 0.6 and torque +-0.1, bands 0.005: flux rms error 0.0040, torque mean error -0.0024, peak 0.0060 |
| rzpwm | exact against the definition (300k random inputs); SVPWM 0.6 over 2048 centre-aligned periods: line-to-line duties unchanged, all in range; common-mode lines 3 fs -7.1 dB, 5 fs -19.4 dB, 7 fs -14.8 dB, but fs only -0.6 dB (centre-aligned pulses) |
| srm | exact against the definition (300k random inputs); 3-phase SRM model (L 0.1 .. 0.6, hard chopping), iref 0.5, h 0.02: chopping current 0.466 .. 0.527, no gate outside the window, mean torque +0.028 motoring and -0.024 with the window moved by pi |
| ustep | exact against the definition (300 x 1000 random step sequences); 16 microsteps: current vector within 0.004 deg electrical of the command, magnitude 0.9999 .. 1.0001, back at the start after 64 + 64 steps, hold current after nidle idle calls |
| ttpfc | 10 line cycles with noise of a quarter of the dead band: exactly 4 polarity changes per cycle (no chatter), no switching inside the dead band or against the polarity, soft start and duty swap exact |
| dab_phase | 0.5 LSB, every input; P(phi) gives p back within 2 LSB |
| dabeps | exact against the definition (64 voltage ratios x 21846 powers); power of the returned D1, D2 (closed forms checked against a waveform simulation) within 8.4 LSB of p; m 0.5, p 0.1: rms inductor current 47 % lower than single phase shift (0.0382 vs 0.0727) |
| llc | period exact for every u; a slow pass down and up through the burst band with noise of 2/3 of the hysteresis switches off once and on once, never on the wrong side |
| srllc | exact against the definition (300k random inputs and states); simulated secondary (900 ticks of conduction, kup 2, tgt 4): within tgt + kup of the end after 522 calls, no reversal; conduction 10 % shorter: three reversals (ceil(90 / kdn 40)), then none; off at the first call below ioff |
| psfb | phase and both dead times exact for every u and il (negative dead-time spans); a slow pass down and up through the rectifier band with noise of 2/3 of the hysteresis switches off once and on once, never on the wrong side |
| ilbal | 0 mismatches against the definition (200k random cases, 1/2/4 phases, every shift); four phases with gains 0.8 .. 1.2: current spread 0.1200 -> 0.0403, ratio 0.336 against the predicted 1/3 |
| shed | exact against the definition (300k random inputs and states, 1 to 8 phases, counter at 32767); load ramp 0 to 1 and back with 4 phases of 0.25: added at 0.25, 0.5, 0.75 with no delay, dropped 50 calls (dwell) after the load falls below 0.73, 0.48, 0.23, six changes in all (no chatter); 3-phase offsets 0, 1/3, 2/3 |
| pmeas | Vrms, Irms, P within 0.0011 at 200 samples per period |
| droop | steady f, v within 0.92 LSB; the filter reaches 63 % after 64 samples at sh 6 |
| lclad | exact against the definition (300k random inputs and states); lossless LCL with the resonance at fs / 10, step of the inverter voltage: capacitor-voltage ringing after 150 samples 0.999 of the initial without damping, 0.0012 with kd 0.5 (kd 2 is unstable through the sample delay) |
| cccv | simulated charge: i within 0.0004 of the set current (CC), v on the set voltage (CV) with 0.0003 overshoot, current tapering |
| soc | exact against the definition (300k random inputs and states); 10000 calls at -0.5 count exactly 2 k i each; at rest a count 0.3 off reaches the OCV SoC within 2 LSB after 4585 calls (kocv 64), then 0.2 LSB off |
| mppt_po, mppt_ic | Vref settles within 0.003 of the maximum power point of a PV model |
| hall | angle within 1.08 degrees at constant speed in both directions (edges seen up to a sample late, speed truncated); w drops to 0 after maxcnt |
| enc | theta within 1.01 LSB of pp 2^16 (count mod cpr) / cpr (truncation and the rounding of kth), w within 0.95 LSB of d pp 2^16 / cpr; 5 line counts (1000 .. 32767 counts), both directions, through the counter wrap |
| speedpr | exact (trunc(k / period)) at every edge; between edges never above k / elapsed time; a train slowing to a stop: each of the 11 periods over 32767 ticks flags a stall and the next edge restarts from 0 |
| zcd | 50.3 Hz at 10 kHz: f within 4.7 LSB (bound 5.1 from the 1/16-sample interpolation); one crossing per cycle with noise 0.02 and hysteresis 0.03; mean RoCoF 12.87 LSB per cycle on a 2 Hz/s ramp (13.11 expected); f falls to 0 2047 samples after the signal stops |
| gprot | exact against the definition (200k random inputs, counters at the 32767 limit); IEEE 1547-like settings: a 159 ms over-voltage does not trip, 160 ms does, and each of the eight windows trips at its clearing time with the right bit |
| gcurve | exact against the definition (300k random curves, inputs and states); IEEE 1547 category B volt-var default: within 1.00 LSB of the curve, 90 % of a step after 147 samples at sh 6 (2.3 * 2^6 = 147) |
| pcmc | exact against the definition (200k random inputs); buck at d = 0.7 with ka = 0.5: a valley error of 2000 LSB dies out (0.1 LSB left), the peak sits within 0.8 LSB of iref - ma d, the next valley is predicted within 0.7 LSB; with ka = 0 the duty ends in a period-2 oscillation (26697 LSB swing) |
| burst | exact against the definition (300k random inputs and states, counter at 32767); buck-like stage under a PI loop: at 3 % load 1247 bursts, output within 0.9 % of the reference, minimum on and off times never violated; at 50 % load no burst |
| qrv | exact against the definition (300k random inputs and states); off time ramped 200 -> 1500 -> 200 ticks with +-25 ticks of noise: always on a valley at or after the request, 18 valley changes with h 60 (the 18 crossings) against 4696 with h 0 |
| psr | exact against the definition (300k random); 400 synthetic aux-winding cycles (demagnetization 20 .. 60 samples, +-2 LSB noise): knee within 0.0079 of vo + vf0, none missed; a fixed mid-demagnetization sample is off by up to 0.077 |
| pwmin | exact against the definition (300k random); 25 kHz fan command, duty swept 0 .. 1 .. 0 with +-1 count jitter and lost captures: starts at 0.119 (don 0.12), stops at 0.079 (doff 0.08), speed map exact to 1 LSB, a 20-capture dropout gives sloss after 3 misses |
| qi | exact against the definition (300k random, ce and iterations); closed loop with a resonant coil current vs frequency, ce every 20 iterations: within 2 % of the target after 11 packets from the highest frequency, load step 1.0 -> 0.7 recovered in 1 packet, last 20 packets within 0.31 % (ce resolution 1/128) |
| leddim | exact against the definition (300k random); b^2 sweep over all codes (bt 0.3, dmin 0.02): light iref duty within 0.11 % of the command above 0.001, monotonic, largest step 0.00006, dimmest light 0.00003 against 0.02 for PWM alone at full current |
| brown | exact against the definition (300k random); 50 Hz line at 20 kHz, +-0.01 noise: brown-in 15 ms after the peak reaches von, a sag to 0.5 ridden, brown-out 20 ms into a 0.4 sag, a 10 ms dropout flagged after 1.6 ms and ridden, line lost 30 ms into an outage, no false dropout flags; 58 zero crossings counted against 1154 without the noise band |
| sync | exact against the definition (300k random); 10 kHz phase matching from 170 degrees with the trim limited to 0.5 Hz and +-2 LSB noise: close permit after 1.24 s, never with the true differences outside the windows, phase error 0.28 degrees at 4 s |
| posctl | exact against the definition (300k random); 3 rev trapezoid move with a 5 ms speed loop, Kv 30 /s: following error 0.032 rev with the speed feedforward against 0.64 without, final error 11 counts (deadband 16); blocked shaft: following-error fault after 20.1 ms (0.1 rev at 5 rev/s) with the output at 0 |
| hrduty | exact against the definition (300k random); 100 counts per period, 500 random duties through a second-order output filter (fs / 50): average error 0.50 counts with plain rounding, 0.0006 first order, < 0.0001 second order; filtered ripple 0.049 (first) and 0.031 (second order) counts |
| rcmu | exact against the definition (300k random); 50 Hz cycles on a 50 mA baseline with +-3 mA noise: 35 / 70 / 160 mA steps trip after 0.20 / 0.10 / 0.02 s (limits 0.3 / 0.15 / 0.04 s), no trip on a 25 mA step or a 100 mA drift over 10 s, a slow rise trips the continuous level at 296 mA |
| riso | exact against the definition (300k random); 600 V string, Rs 100 k, +-2 LSB noise: Rp and Rn over 10 k .. 800 k within 0.97 %, a 20 k fault on either side found below the 33 k limit (C: 64-bit library division) |
| hiccup | exact against the definition (300k random); converter at 20 kHz, ilim 0.8, off 100 ms, 25 ms soft start, 5 retries: a 300 ms short gives 3 trips and the output is back 33 ms after it clears; a persistent short latches after 6 trips (521 ms) with the converter enabled 3.3 % of the time; a load step to 0.75 does not trip |
| lshare | exact against the definition (300k random); three modules with +-0.5 % reference mismatch and 0.02 output resistance: current imbalance 133 % unshared, 0.58 % with max-share, 1.6 % with average share (deadband 1 %); a module failing open sets only its own fault flag while the other two carry the load |
| lvrt | exact against the definition (300k random); 1 pu = 0.5, k 2, deadband 0.1 pu, imax 1.1 pu, request d 0.9 pu: a dip to 0.5 pu gives q 0.800 pu and d 0.755 pu (on the circle), d back on the ramp in 118.8 ms; a dip to 0.1 pu gives q 1.1 pu, d 0; a swell to 1.2 pu gives q -0.2 pu |
| ripcnt | exact against the definition (300k random); brushed DC motor at 20 kHz, ripple 0.03 with +-0.006 noise, inrush, load step, 0 -> 400 Hz -> 0 and back in reverse, three two-pulse ripple dropouts: 586 counted for 585 pulses each way, worst running error 1.35 pulses (sh 5, h 0.01, nmax 2; h 0.006 counts noise, sh 7 loses pulses after the load step) |
| apf | exact against the definition (300k random); balanced 50 Hz grid, load 0.3 at 30 degrees lag plus 5th and 7th harmonics: grid current THD 30.7 % -> 0.37 %, displacement 30.0 -> 0.01 degrees, amplitude 0.2598 = p / \|v\|; pdc 0.02 adds 0.0400 |
| triac | exact against the definition (300k random); 50 Hz at 10 kHz with +-0.02 noise: 200 crossings in 200 half cycles, thalf 99..101, soft start to 0.8 in 41 half cycles, gate at tfire; resistive load at c 0.3 fires 71.7 samples after the zero, power 0.134 of full against 0.133 from the firing angle; no gate at c 0 |
| cellbal | exact against the definition (300k random); 12 cells at rest with a 10 % SOC spread, thon 10 mV, thoff 3 mV, nmax 4: balanced after 675 calls to a 10.1 mV spread, at most 4 cells at once, never two adjacent; a cell under vlow stops all bleeding (cycles: 12 cells, 4 picked) |
| hcc | exact against the definition (300k random); half bridge into R-L with back EMF at 200 kHz, target 10 kHz: 10050 / 10000 / 10050 Hz for the base plant, twice the inductance and 1.5 times the bus voltage (bands 0.040 / 0.020 / 0.060), where a fixed band of 0.02 gives 17750 / 9900 / 24400 Hz |
| vshift | exact against the definition (300k random); with mc_zcd on 50 Hz at 10 kHz with +-0.01 noise, thr 8 degrees: largest shift 1.12 degrees at 50 Hz and 2.20 on a 1 Hz/s ramp (no trip), 4.38 for a 4 degree jump (no trip), 11.69 for a 12 degree jump (trip) |
| vsd6 | exact against the definition both ways (300k random); six-phase currents of amplitude 0.6: h1 and h11 at 0.6000 in alpha-beta, h5 and h7 at 0.6000 in x-y, nothing in z; forward then inverse within 3 LSB |
| egear | exact against the definition (300k random); master back and forth for 2 million calls at 3/7, -1000/333, 32767/1 and 1/32767: the slave equals floor(total num / den) after every call |
| blash | exact against the definition (300k random); 0.02 play, command 0.3 sin(2 pi t) at 10 kHz, ideal motor: load error RMS 0.00968 / worst 0.0100 without, 0.00001 / 0.0001 with compensation |
| lmc | exact against the definition (300k random); motor with losses 0.05 phi^2 + 0.02 (T / phi)^2 and a 50-sample flux lag, step 0.01: T 0.1 settles at flux 0.261 (optimum 0.251, losses 0.0064 against 0.0063, full flux 0.0323), T 0.3 at 0.447 (0.436; 0.0191 against 0.0190, 0.0348); the load step restores full flux at once |
| coil | exact against the definition (300k random); 12 V coil, L / R 20 ms: 0.99 of rated current after the 100 ms pull-in, hold current 0.350 over a 9 -> 16 V supply (a fixed duty: 0.233 .. 0.415), 12 % of the pull-in coil power; after a 5 V dip it pulls in again for the full time (1.00) |
| vfcomp | exact against the definition (300k random); induction motor in its linear region: load 0.3 at 0.5 droops the speed 0.0150 without and 0.0000 with slip compensation; a 0 -> 0.5 ramp in 0.1 s peaks at 1.04 current without and 0.64 with the 0.6 limit (ki 2000; 4000 rings), reaching speed after 195 instead of 115 ms |
| keb | exact against the definition (300k random); fan drive running at 0.5 with a 0.05 bus capacitor, 2 s mains loss: the bus reaches the 0.6 trip after 67 ms without buffering, never with it (0.665 .. 0.797 while the speed lasts, speed 0.23 when the mains returns, then the normal reference again); kp 300 would hold it only 172 ms |
| dcir | exact against the definition (300k random); Li-ion cell with R0 50 mOhm and a 20 mOhm / 10 s RC branch, 10 Hz samples with noise, random current steps: 49.9 mOhm after 300 s; R0 raised to 80 mOhm: 80.2 after 600 s, within 4 mOhm after 14 steps |
| pi2 | exact against the definition (300k random); first-order plant, setpoint step: overshoot 19.0 / 13.7 / 5.5 % for b = 1 / 0.6 / 0.3, the same load-step IAE 3.46 for all three |
| epulse | exact against the definition (300k random); 600 s at 4 kHz on v i: 58 import pulses for 58.59 pulse energies at phi 0, 29 for 29.29 at 60 degrees, 58 export for 58.60 at 180 degrees, none with no load; every pulse 200 calls wide |
| gscan | exact against the definition (300k random); three modules with bypass diodes, one shaded to 40 %: P&O alone holds 0.673 on the local maximum, after the scan 0.992 (the global maximum 0.992); the scans cost 1.89 % of the energy |
| jeita | exact against the definition (300k random); -5 -> 65 -> -5 C with +-0.4 C noise, h 1 C: exactly 8 zone changes (1 2 3 4 3 2 1 0), no chatter |
| wind | exact against the definition (300k random); turbine with the usual Cp(lambda) (max 0.4800): Cp 0.4800 at wind 0.10, 0.06 and 0.08; at 0.13 the speed is held at 0.936 against wmax 0.9 (free: 1.053) |
| chg | exact against the definition (300k random); 2.5 Ah cell from 1 % at 1 call/s: fast charge after 3128 s of precharge, done at 7072 s, recharge at 19454 s under a 50 mA load, done again at 20393 s; with a 1 h timer the fault latches at 3600 s |
| pqref | exact against the definition (300k random); P 0.4, Q 0.15 at \|v\| 0.8 come back within 0.00002; in a sag to 0.3 with imax 0.6, d priority delivers P 0.180 (Q 0), q priority Q 0.150 (P 0.099) |
| secres | exact against the definition (300k random); two droop inverters (2:1 sharing): f 0.4920, v 0.7933 with the droop alone, restored to 0.5000, 0.8000 with P1/P2 and Q1/Q2 still 2.000; f back to 0.5000 after the load halves |
| pibc | exact against the definition (300k random); first-order plant with output limits: a step that saturates on the way up overshoots 11.1 % without anti-windup, 3.0 % with back-calculation (mc_pi clamping 3.2 %); after an unreachable set point it recovers in 123 calls against 130, but undershoots more than clamping (0.119 against 0.039) when kp e alone exceeds the limit |
| vuf | exact against the definition (300k random); 50 Hz sequences for 1 / 2 / 3 % unbalance read 0.995 / 1.996 / 2.994 %; with a 2 % threshold only the 3 % case trips |
| scap | exact against the definition (300k random); 1 F bank discharged 48 -> 12 V at 400 W: gauge within 0.0001 of the usable energy fraction, the power limit cutting in at 19.99 V (expected 20 V) |
| sms | x exact, dth within the sine bound (200k random inputs); island with a parallel RLC load at 50 Hz (thm 10 deg, fm 51.5 Hz): Qf 2.5 runs past 50.5 Hz after 7 cycles (settles at 51.79 Hz), Qf 5 stays at 50.008 Hz (inside the non-detection zone, as predicted by the slopes) |
| vsg | exact against the definition (200k random inputs and states); on a stiff grid through a reactance (p = 0.9 sin delta, 10 kHz): a pref step 0 -> 0.5 settles on 0.5 within 0.7 LSB with 12.8 % overshoot, the first frequency step is the inertia term exactly; with the grid 0.1 Hz high p settles 1 LSB from the droop line; e = e0 + kq qref |
| bldc | simulated back EMFs with noise, constant speed then +50 %: every commutation after lock within 1.27 degrees of 30 + 60 k (one sample is 0.9 degrees), new step always right; forced commutation exactly every tmax without crossings |
| i2t | within 0.57 LSB of a double first-order model (3 time constants, random currents and steps); trip at 1.5x nominal after 879 samples (analytic 880), clears after 120 (120) |
| tj | exact against the definition (300k random inputs and states); 4-stage network (tau 5 ms .. 3 s at 1 kHz), 20 random current steps: within 5.6 LSB of the network in double; steady state 21148 for 21152.2 (one floor per stage) |
| brake | exact against the definition (200k random inputs and states); DC bus fed by a regenerating drive: held below 0.8501 (von 0.85) while the resistor is cool; with sustained regeneration the thermal image blocks the chopper after 51372 calls (the bus rises) and releases it after cooling |
| prechg | exact against the definition (300k random inputs and states, counter at 32767); bus charged through a resistor (tau 50 calls, 7 LSB noise): relay closes once after 150 calls with a 0.038 step on 0.8; a bus load holding it below vok ends in the fault state after tmax; a supply dip opens the relay and charges again |
| jid | exact against the definition (200k random states, phase ends included); simulated drive with load torque, friction and +-4 LSB speed noise: J = 1000, 2000, 4000 estimated within 0.05 % |
| framp | exact against the definition (300k random inputs and states); a step reached in exactly n = 1000 calls, in 1844 = ceil(d / imax) with the step limited, and n calls after a target change half way. Cycles: target changing on every call, so each call divides (32 bits by 16) |
| scurve | exact against the definition (300k random consistent states, braking distance from its closed form); a step 0 to 0.9 from rest with nmax 100, j 20000 lands after 1066 calls, the ideal dv / amax + nmax, with no overshoot, every acceleration change within j (the landing within 2 j) and max acceleration nmax j; a target reversed half way settles after 1022 calls and one moved just ahead of the fast state after 209, with the same jerk bound |
| zvd | exact against the definition (300 x 1000 random); step into a resonance with zeta 0.05: residual vibration 62.4 % unshaped, 0.01 % with ZV or ZVD; with the resonance 20 % off ZV 21.9 %, ZVD 7.0 % |
| refgen | exact against the definition (300k random, every mode); sine ramping to 0.8 at 40 LSB per call reaches it after 656 calls, frequency and peak (26213 for 26214) as set; three-phase outputs sum to within 8 LSB |
| foldback | 0 mismatches against the definition for every x (4 slopes, including the full-range ones); a 32767 to 0 derating over 20000 .. 26000 gives 6 at 25999, 0 at 26000 |
| vhz | 0 mismatches against the definition for every f (3 profiles, including full range and the largest shift); angle exact modulo 2^16 |
| ato | locks to 0.012 degrees, speed within 4.1 LSB (raw PI output), also through a reversal |
| abg | exact against the definition (300 x 1000 random); 4096-count encoder at constant acceleration: speed error mean -0.000 LSB, rms 0.168 LSB (alpha-beta without gamma: mean -1.246 LSB lag) |
| sccal | exact against the definition (300k random inputs and states); encoder with offsets 0.05 and -0.08, amplitudes 0.7 and 0.55, +-50 LSB noise: angle error 15.9 degrees with plain atan2, 0.30 degrees calibrated after two revolutions |
| notch | coefficients within 3.21 LSB (the cosine's error); w0 0.1, r 0.95: gain 0.0011 at w0, 1.05 at 0.5 |
| anf | exact against the definition (300k random inputs and states); tone 0.5 at 0.05 cycles per sample with +-0.03 noise, rho 0.95, mu 2000, from a = 0: a within 0.087 % of -2 cos w0 after 20000 samples, within 0.003 % 4000 samples after a step to 0.08, tone left in the output 0.07 % |
| fir | exact against a plain ring buffer (400 random filters of 1..16 taps, 500 samples each); 31-tap windowed-sinc lowpass: -0.013 dB at 0.02 fs, -64.3 dB at 0.3 fs |
| goertzel | within 0.48 LSB of the exact DFT (N = 200, bin 3, with a harmonic, offset and noise); amplitude 0.69993 for 0.7, phase within 0.0006 rad. A Q15 coefficient was 0.017 rad off (the resonance moves with the rounding of cos w), hence Q31 |
| sinc | exact against the direct convolution with the sinc^3 impulse response (10324 outputs, ndec 1..8, random streams of three densities and all ones through the integrators' wrap); sine of 0.7 through a second-order sigma-delta modulator at OSR 64: error 3.5 LSB rms, 19.3 LSB max (includes the 2.8 LSB droop of sinc^3 at fs / 200) |
| spll1 | static phase error 0.02-0.03 degrees; locks to a 52 Hz input from 50 Hz nominal within 0.20 degrees, w within 0.8 LSB, also after a 60 degree phase jump; 0.24 degrees with 5 % third harmonic |
| dsogi | exact against the definition (100k random states); unbalanced grid (0.6 positive, 0.2 negative sequence): both sequences within 13 LSB after 3 cycles; 10 % negative-sequence 5th harmonic leaks through by about 12 % of its amplitude (the SOGI's band-pass with k = sqrt 2) |
| fll | exact against the definition (300k random inputs and states); 10 kHz, g 1024, sh 8: 50 -> 52 Hz within 2 LSB of w (0.3 Hz) after 0.8 cycles, then within 0.8 LSB; 52 -> 48 Hz after 1.1 cycles; amplitude 0.1 at 52 Hz after 2.4 cycles, within 1.2 LSB |
| spll3 | locks to 0.008 degrees; frequency within 2.2 LSB, also after a 60 degree phase jump |

## Building and testing

    make host-test                  # every function against double precision
    make TOOLCHAIN=../dsp56800ex-open-toolchain
    make board-test                 # on an MC56F83000-EVK: C vs asm, checksum, cycles

`make board-test` flashes `build/board_test.bin` with the toolchain's
`dsc-probe`, runs it, reads the console log over the probe and compares the
checksum with the host build.

## Layout

    include/mclib.h        API and formats
    src/c/                 portable C
    src/asm/mclib_dsc.asm  56800EX assembly
    test/host_test.c       accuracy against double precision
    test/board_test.c      C vs asm on the board, cycle counts
    tools/board_run.py     flash, run, read the log, compare
    docs/survey.md         what the vendor libraries provide

## License

MIT, see [LICENSE](LICENSE).
