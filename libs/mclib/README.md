# dsp56800ex motor control library (mclib)

Motor control: single- and three-shunt current sensing and offsets, dead-time compensation and identification, back-EMF / sliding-mode / flux observers, Hall, encoder, resolver and sin-cos sensors, high-frequency injection and initial position detection, start-up, MTPA / MTPV and field weakening, motor parameter identification, V/f control, BLDC six-step, stepper and SRM drives, servo features (position loop, feedforward, input shaping, backlash, electronic gearing) and drive protection.

Every function exists as portable C and as hand-written 56800EX assembly
(the `_asm` variant), and the two give the same bits. It builds on the core library ([../core](../core)), which it links.
The set follows what the vendor libraries offer (NXP RTCESL, TI C2000
DCL / MotorControl SDK / DigitalPower SDK, ST MC SDK; see
[../docs/survey.md](../docs/survey.md)), written from the published
mathematics.

## Functions

| Function | What it does |
|---|---|
| `mc_cur3sh` | three-shunt current reconstruction (rebuilds the phase with the highest duty) |
| `mc_ofs` | current-sensor offset calibration: rounded mean of 2^sh readings with the PWM off, plausibility check, then subtracted from every reading |
| `mc_1sh_pwm`, `mc_1sh_cur` | single-shunt sensing: measurement windows from the duties, pulse shifting to a minimum window, ADC trigger times, validity flag; currents from the two samples |
| `mc_deadtime` | dead-time compensation with a linear zone around zero current |
| `mc_phvolt` | phase voltages (alpha-beta) from the duty cycles and the bus voltage, the voltage input of observers |
| `mc_idc` | DC-bus current from the duty cycles and phase currents (input power estimate without a DC-link shunt) |
| `mc_cog` | cogging torque compensation by angle (ST / Infineon / TI servo examples, angle-based repetitive control): 2^n-bin feedforward table over one turn, learned from the speed controller output, interpolated between bins |
| `mc_mff` | mechanical feedforward for a speed or position servo (TI InstaSPIN-MOTION style inertia and friction feedforward): J dw, viscous B w and Coulomb friction with a linear zone around zero speed, from the reference speed |
| `mc_zvd` | input shaper (ZV / ZVD): the command as impulses half a damped resonance period apart, cancelling residual vibration of a lightly damped load |
| `mc_vhz` | V/f profile with low-speed boost and angle integration (induction motor scalar control) |
| `mc_revup` | open-loop start-up: speed ramp (Q31) and integrated angle |
| `mc_amerge` | angle merging from the open-loop angle to an observer's, the short way round |
| `mc_speed` | speed from an angle: wrapped difference, averaged and scaled |
| `mc_decouple` | PMSM dq cross-coupling feed-forward |
| `mc_torque` | PMSM / IPMSM electromagnetic torque estimate (magnet and reluctance torque) |
| `mc_plim` | electrical power limit on the torque current (battery / PFC input power, regenerative power so the DC link does not overcharge): bounds iq where vd id + vq iq reaches the motoring or generating limit |
| `mc_dtq` | direct torque control (Takahashi switching table): two-level flux and three-level torque hysteresis comparators, flux sector without atan2, zero vector one switch away; returns the inverter state |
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
| `mc_lid` | inductance identification (NXP motor parameter identification, ST motor profiler, TI InstaSPIN Ls ID): square-wave voltage injection, current ripple averaged over 2^sh half periods after a settling time, L = cl / ripple |
| `mc_rid` | stator resistance identification (NXP motor parameter identification, TI InstaSPIN Rs ID): integral current control at two DC levels, voltage and current averaged in each, R from the differences so the inverter voltage drop cancels |
| `mc_keid` | flux / back-EMF constant identification (NXP motor parameter identification Ke, TI InstaSPIN flux ID): back-EMF vector from the dq voltage equations averaged at steady speed, psi = \|e\| / w, independent of a constant angle error |
| `mc_dtid` | inverter dead-time voltage identification (NXP motor parameter identification transfer characteristic): DC current stepped through np levels by an integral controller, mean voltage per level into a U(I) table, dead-time voltage for `mc_deadtime` from the end points and Rs |
| `mc_catch` | catch spin (flying start): back-EMF angle and speed with the inverter off, decides spinning or standstill |
| `mc_stall` | sensorless observer plausibility and stall detection: back-EMF amplitude against the one the estimated speed implies, leaky fault counter |
| `mc_angchk` | position sensor plausibility (IEC 61800-5-2 style): encoder or resolver angle against a sensorless observer, mean offset (misalignment), leaky mismatch counter with latched fault, no judgement below wmin |
| `mc_ctune` | current-loop PI tuning from identified R and L (NXP MCAT, ST motor profiler, TI InstaSPIN): kp = L wc, ki = R wc Ts so the PI zero cancels the R-L pole, written into a `dsp_pi_t` with the shift chosen for the gain, saturation reported |
| `mc_fid` | friction identification (TI InstaSPIN-MOTION and servo mechanical identification): LMS fit of the steady-speed torque to Coulomb plus viscous friction, tc sign(w) + kb w, giving mc_mff's tc and kb; nothing learnt in the stiction band |
| `mc_gfd` | ground (earth) fault detection from the three phase currents (IEC 61800-5-1 drives): the zero-sequence sum, a fast trip on a hard short and a slow one on the mean of a leak, latched |
| `mc_spdlim` | speed limit in torque control (winders, test benches, traction): the accelerating torque limited by a proportional term on the margin to the limit, braking above it, with a latched overspeed trip |
| `mc_dcbrake` | DC injection braking and holding for induction motors (stop without a brake resistor, standstill hold, preheating): demagnetising wait, current ramp, brake until the speed has been low for a while, then a holding current |
| `mc_hbrake` | holding brake control (hoists, vertical axes, servo drives; IEC 61800-5-2 safe brake control): torque proven before the brake lifts, speed reference held while it opens and closes, closed only at standstill, the feedback contact supervised (latched fault, then a controlled close) |
| `mc_ophase` | open-phase detection: low-passed mean absolute current of each phase against the average of the three, counter per phase, latched fault bits |
| `mc_ipd` | initial rotor position at standstill from six voltage pulses (inductive saliency): d axis from the second harmonic of the peak currents, polarity from the first (saturation) |
| `mc_hfi` | square-wave high-frequency injection demodulation: angle error, polarity signal, fundamental current (sensorless at standstill) |
| `mc_rsv` | resolver carrier demodulation: synchronous products of both windings with the excitation, low-pass filtered, signal magnitude for winding/excitation fault detection |
| `mc_smo` | sliding-mode position observer in alpha-beta (sign with a linear zone) |
| `mc_dtcv` | direct torque control vector selection: flux (2-level) and torque (3-level) hysteresis, flux sector without atan2, Takahashi switching table, zero vector with one leg change |
| `mc_rzpwm` | random zero-vector PWM: common offset of the three duties drawn per period (LCG, amount kr), line-to-line volt-seconds unchanged |
| `mc_srm` | switched reluctance motor commutation and current chopping: per-phase conduction window [on, off) on the electrical angle, hysteresis band around iref inside it |
| `mc_ustep` | stepper microstepping: microstep counter to electrical angle (2^msh per full step), sine / cosine coil currents, standstill current reduction after nidle calls |
| `mc_pwmin` | PWM speed-command input (fans, ESCs, pumps): period check from an input capture, duty by division, start / stop hysteresis, linear speed map, fail-safe command after n lost captures |
| `mc_posctl` | servo position loop: 32-bit wrapping position error with a latched following-error fault, scaled and saturated to 16 bits with a deadband, P gain with a shift plus the trajectory speed feedforward, clamped speed reference |
| `mc_ripcnt` | brushed DC motor current ripple counting (window lift, seat drives): DC level removed by a first-order filter, hysteresis crossings, blanking at a quarter of the last period, up to nmax missed pulses inserted per gap, period forgotten after a gap over tmax |
| `mc_vsd6`, `mc_vsd6_inv` | vector space decomposition for asymmetrical six-phase machines (two windings 30 degrees apart): alpha-beta (torque), x-y (5th / 7th harmonics, winding unbalance), the two zero sequences, and back |
| `mc_egear` | electronic gearing num / den from a wrapping 16-bit master counter, the division remainder carried so the slave never drifts; 32 / 16 division in two 15-bit DIV stages |
| `mc_blash` | backlash compensation for a position loop: on a reversal of the commanded speed the reference offset moves to the other side of the play at a limited rate |
| `mc_lmc` | loss-minimising flux search for an induction motor at light load (automatic energy optimisation): input power summed per window after a settling time, flux stepped the way the power falls, full flux again on a load change |
| `mc_vfcomp` | V/f compensations of scalar drives: slip compensation from the filtered active current, IR boost voltage, and the current limit (stall prevention) that takes frequency back while the current is over ilim |
| `mc_keb` | kinetic buffering through a mains loss (VFD power-loss ride-through): below von a PI on the bus voltage takes the speed reference down so the load's kinetic energy holds vset; above voff the normal reference returns |
| `mc_hall` | Hall sensors: angle with interpolation between edges, speed, stall detection |
| `mc_bldc` | sensorless six-step BLDC commutation: back EMF zero crossing with blanking, 30 degree delay, forced commutation on timeout |
| `mc_enc` | quadrature encoder: position modulo any counts per revolution, electrical angle, speed (M method) |
| `mc_sinenc` | sin/cos encoder interpolation: offset and gain correction, angle within the signal period, the quadrature count made consistent with it (16 bits per period), signal-loss detection |
| `mc_i2t` | motor overload protection: I^2 t thermal image (first-order heating), trip with hysteresis |
| `mc_brake` | brake chopper for DC-bus overvoltage: hysteretic enable, proportional duty, resistor thermal image that blocks it while hot |
| `mc_therm` | two-node motor thermal model (winding and frame): copper loss with the resistance's temperature coefficient, iron loss with the speed squared, frame cooling that improves with speed (shaft fan), winding over-temperature trip with hysteresis |
| `mc_jid` | inertia identification: alternating torque steps, least-squares speed slopes per phase, J from the slope difference (load and friction cancel) |
| `mc_ato` | angle tracking observer (resolver, sin/cos encoder): angle and speed |
| `mc_abg` | alpha-beta-gamma tracking filter for an encoder angle: position, speed and acceleration (32-bit states), no speed lag at constant acceleration |
| `mc_sccal` | sin/cos encoder and resolver signal self-calibration: peak envelopes give offsets and amplitudes, angle from the corrected pair (atan2, cross-scaled, no division) |

Formats are in [../core/include/dsp.h](../core/include/dsp.h): frac16 is
Q15, frac32 Q31; products are exact and sums saturate like the 56800EX's
MAC followed by a saturating move, which is how C and assembly stay
bit-exact.

## Cycles per call

MC56F83789 at 100 MHz, code in flash, measured on the board by
`make board-test` (cycles per call including the call and return, the
empty loop subtracted; 256 calls on pseudo-random inputs):

| Function | C (clang -O2) | asm |
|---|---:|---:|
| phvolt | 77 | 55 |
| idc | 220 | 47 |
| cur3sh | 132 | 69 |
| ofs (calibrating / running) | 122 / 80 | 114 / 73 |
| 1sh_pwm | 482 | 305 |
| 1sh_cur | 79 | 60 |
| deadtime | 824 | 215 |
| cog | 98 | 79 |
| mff | 101 | 77 |
| zvd | 180 | 76 |
| vhz | 351 | 76 |
| revup | 200 | 53 |
| amerge | 25 | 25 (the compiler finds the same three instructions) |
| speed (sh 4) | 383 | 87 |
| decouple | 276 | 57 |
| torque | 339 | 51 |
| plim | 775 | 204 |
| dtq | 331 | 261 |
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
| dtcv | 240 | 180 |
| rzpwm | 119 | 95 |
| srm | 148 | 105 |
| ustep | 383 | 312 |
| ato | 835 | 406 |
| abg | 108 | 79 |
| sccal | 1410 | 781 |
| hall (between edges) | 90 | 78 |
| enc | 79 | 77 |
| sinenc | 1124 | 680 |
| pwmin | 739 | 128 |
| posctl | 876 | 132 |
| ripcnt | 276 | 100 |
| vsd6 | 1307 | 208 |
| vsd6_inv | 1603 | 131 |
| egear | 455 | 169 |
| blash | 103 | 80 |
| lmc | 236 | 156 |
| vfcomp | 587 | 93 |
| keb | 355 | 91 |
| bldc | 76 | 57 |
| i2t | 74 | 45 |
| brake | 317 | 102 |
| jid (per sample) | 104 | 80 |
| angchk | 314 | 99 |
| ctune | 152 | 121 |
| fid | 570 | 126 |
| gfd | 237 | 123 |
| spdlim | 178 | 112 |
| dcbrake (braking) | 76 | 70 |
| therm | 1232 | 131 |
| hbrake (stopping) | 251 | 192 |

All functions measured: 0 mismatches between C and assembly, and the
board's checksum of the C outputs equals the host build's.

## Accuracy

`make host-test` checks every function against double precision (gcc on
the host):

| Function | worst error |
|---|---|
| phvolt | within 2.65 LSB of the formula in double (rounded 2/3, 1/3, 1/sqrt3 and two floors); duties from svm_ovm give alpha-beta back within 3 LSB |
| idc | exact against the definition (300k random inputs); dsp_svm duties of m 0.8 with currents 0.5 lagging 0 .. 90 degrees: within 2.49 LSB of sqrt3/2 m I cos phi at every angle |
| flux | angle within 0.010 degrees of the same leaky integrator in double; off the rotor flux by 1.22 x atan(wc / w), the leak's lead |
| curmod | magnetising current within 0.56 LSB, slip within 0.45 LSB of the rotor-flux equations in double with the same constants (flux build-up, motoring, braking) |
| mras | exact against the definition (100k random inputs and states); simulated current-fed induction motor (Ts / Tr = 1/500), rotor speed steps 0.3 -> 0.6 -> -0.4: the estimate is within 0.1 % after 503 and 701 samples (2838 from standstill with no flux) and then within 14.8 LSB |
| ltob | exact against the definition (300k random inputs and states); drive at 10 kHz with a P speed loop and +-64 LSB speed noise, poles 0.98: load steps of iq 0.3 and -0.2 estimated within 5 % after 231 and 274 samples, then within 1.9 %; speed noise 37.2 -> 5.6 LSB rms |
| rse | exact against the definition (200k random inputs and states); PMSM in steady state with w and iq wandering, a +-0.15 id square wave and 20 LSB of vd noise: within 1 % of rs after 1751 samples from 0, then a 30 % rise followed within 1.1 % (rounding g instead of a floor removed a 1 % low bias) |
| lid | exact against the definition (300k random states); RL load (Ts / L 0.1, R Ts / L 0.002, u 0.25, 4 samples per half period, 8 skipped, 64 averaged) read through a Q15 ADC: L within 0.09 % (16369 for 16384), within 0.15 % with +-20 LSB noise; square wave exact until done after 288 calls, 0 after. Cycles: 2^14 half periods of one call, so each call ends one |
| rid | exact against the definition (300k random states); RL load (R 0.5, Ts / L 0.05) behind a 0.02 inverter drop, currents 0.2 and 0.4 through a Q15 ADC with +-20 LSB noise: R within 0.03 % (16389 for 16384), where one point reads 0.599 (20 % high); done after 2 (300 + 256) calls |
| keid | exact against the definition (300k random inputs and states); PMSM at w 0.6, psi 0.5, R 0.1, L 0.2 seen 20 degrees off the dq frame with +-20 LSB noise: psi within 0.03 % (16379 for 16384), where the q-axis EMF alone reads 0.470 (6 % low). Cycles: 2^14 averaged calls, so mostly the accumulating path |
| dtid | exact against the definition (300k random states, 2 to 8 levels); RL load (R 0.2) behind an inverter losing 0.03 tanh(i / 0.02), 17 levels over -0.4 .. 0.4 with +-20 LSB ADC noise: U(I) - R I within 0.18 % of the loss amplitude at every level, vdt 982 (true 983). Cycles: 2^14 averaged calls per level |
| catch | exact against the definition (300k random inputs and states, counter at +-32767); coasting rotor with 1 % noise: spinning after 32 samples, speed within 1.7 %, angle within 0.51 degree; back-EMF below emin: standstill after 32 samples |
| stall | exact against the definition (300k random inputs and states, counter at 32767); with 15 % amplitude noise no fault in 100k samples; locked rotor and diverged speed estimate fault after nmax = 100 samples; below wmin no check |
| ophase | exact against the definition (300k random inputs and states, counters at 32767); 50 Hz at 10 kHz, amplitude 0.5 with +-200 LSB noise and one phase 20 % low: no fault in 2 s; phase b opened: flagged after 850 samples (4.2 periods, sh 9, n 200), the other phases stay clear; at 0.02 (below imin) nothing |
| ipd | exact against the definition (300k random inputs, all at +-full scale); pulse currents with 5 % saliency and 1.9 % saturation: within 0.022 degree, polarity right at all 3600 angles; with 20 LSB noise: within 0.73 degree, polarity always right |
| hfi | simulated salient PMSM at standstill, estimated frame off by -85 .. 85 degrees: angle error signal within 0.68 LSB and polarity signal within 0.78 LSB of the analytic response, fundamental current free of injection ripple, sign right everywhere |
| rsv | exact against the definition (100k random inputs); simulated resolver, carrier at fs/8 shifted 25 degrees in the windings: dsp_atan2(ys, yc) within 1.78 LSB of the angle at 72 standstill angles (the carrier ripple is common to both channels and cancels); an open sine winding drops mag below a quarter in 21 samples |
| smo | angle within 0.42 degrees of the rotor angle minus the predicted filter lag (three speeds, both directions) |
| cur3sh | exact: consistent currents come back unchanged whatever the high-duty shunt read (300k cases, with ties) |
| ofs | exact against the definition (300k random inputs and states, sh 0..14); offsets 500, -300, 1200 with +-100 LSB noise, sh 10: found 499, -298, 1199 after 1024 calls; with omax 1000 the 1200 offset gives st 2 |
| 1sh_pwm, 1sh_cur | simulated DC-link current over the period (300k random duties and currents, with ties): every pulse keeps its width; where ok is set (94 %) both windows are >= tmin, the samples at t1 and t2 are i[imax] and -i[imin], and the three currents come back exactly |
| deadtime | exact against the clamp definition over the whole current range |
| cog | exact against the definition (300k random tables, angles and errors, n 0..15, saturating bins); speed loop on a rotor with 6th and 12th harmonic cogging (0.05, 0.02) and friction, 64 bins, g 4000: speed ripple 56 % of speed without learning, 0.76 % after 300 turns (74x lower) |
| mff | exact against the definition (300k random inputs and states); servo with inertia, viscous and Coulomb friction tracking 0.3 sin with a P speed controller: rms speed error 0.04456 -> 0.00050 with the feedforward (88x lower) |
| revup | exact: the speed reaches the target after ceil(W / acc) samples on the ramp, the angle is the exact sum (and the double integral, wrapped); reverses to a negative target |
| amerge | exact against the definition (300k inputs); lam 0 gives a, 32767 b within 1 LSB; across the wrap it takes the short way |
| speed | settles within 1 LSB of step x 2^gsh, through the wrap-around, both directions |
| mtpa | 1.00 LSB against the closed form; 0.89 LSB against a brute-force torque-per-ampere search |
| fwff | exact against the definition (200k random inputs); interior PMSM swept over speed and iq: on the 90 points with id between idmin and 0 the steady-state voltage is within 1.7 LSB of vmax, and with id = 0 it stays inside the limit |
| mtpv | exact against the definition (200k random inputs); IPM (ld 0.5, lq 1, psi 0.5) for flux limits 0.1 .. 1: d flux within 3.96 LSB of the exact MTPV point, best torque on the flux circle at most 0.015 % higher; SPM gives d flux 0 |
| fw | id stays 0 with voltage margin; at the limit settles on the id that puts the voltage at ulim (-0.1673 vs -0.1673) |
| decouple | 1.24 LSB |
| torque | 1.92 LSB (in units of 2^sh LSB; 400k random cases, every shift); the MTPA point from mc_mtpa gives more torque than its neighbours on the same current circle (12 currents) |
| plim | exact against the definition (300k random inputs); power after limiting within 2 LSB of the limit (148k limited cases); motor from standstill with iq 0.8, then braked with -0.8: power -0.1000 .. 0.2000 for limits 0.2 / -0.1 |
| dtq | exact against the definition (300k random inputs and states), sector right against atan2 away from the lines; idealised drive (flux step 0.01 per sample, band 0.01; torque band 0.005): flux 0.485 .. 0.515, torque 0.044 .. 0.053, mean 0.048 for 0.05, 0.32 switchings per sample |
| bemfdq | angle error within 0.031 degrees of the true offset (simulated motor, offsets from -170 to 120 degrees) |
| dtcv | exact against the definition (300k random inputs), sector matches the angle (away from the boundaries); PMSM DTC with flux 0.6 and torque +-0.1, bands 0.005: flux rms error 0.0040, torque mean error -0.0024, peak 0.0060 |
| rzpwm | exact against the definition (300k random inputs); SVPWM 0.6 over 2048 centre-aligned periods: line-to-line duties unchanged, all in range; common-mode lines 3 fs -7.1 dB, 5 fs -19.4 dB, 7 fs -14.8 dB, but fs only -0.6 dB (centre-aligned pulses) |
| srm | exact against the definition (300k random inputs); 3-phase SRM model (L 0.1 .. 0.6, hard chopping), iref 0.5, h 0.02: chopping current 0.466 .. 0.527, no gate outside the window, mean torque +0.028 motoring and -0.024 with the window moved by pi |
| ustep | exact against the definition (300 x 1000 random step sequences); 16 microsteps: current vector within 0.004 deg electrical of the command, magnitude 0.9999 .. 1.0001, back at the start after 64 + 64 steps, hold current after nidle idle calls |
| hall | angle within 1.08 degrees at constant speed in both directions (edges seen up to a sample late, speed truncated); w drops to 0 after maxcnt |
| enc | theta within 1.01 LSB of pp 2^16 (count mod cpr) / cpr (truncation and the rounding of kth), w within 0.95 LSB of d pp 2^16 / cpr; 5 line counts (1000 .. 32767 counts), both directions, through the counter wrap |
| sinenc | position within 1.6 LSB of a period (1/65536) with offset and gain errors corrected and the counter's edges a fifth of a quadrant early or late; count and angle quadrant always agree; no false signal-loss faults, loss detected at amplitude 0 |
| pwmin | exact against the definition (300k random); 25 kHz fan command, duty swept 0 .. 1 .. 0 with +-1 count jitter and lost captures: starts at 0.119 (don 0.12), stops at 0.079 (doff 0.08), speed map exact to 1 LSB, a 20-capture dropout gives sloss after 3 misses |
| posctl | exact against the definition (300k random); 3 rev trapezoid move with a 5 ms speed loop, Kv 30 /s: following error 0.032 rev with the speed feedforward against 0.64 without, final error 11 counts (deadband 16); blocked shaft: following-error fault after 20.1 ms (0.1 rev at 5 rev/s) with the output at 0 |
| ripcnt | exact against the definition (300k random); brushed DC motor at 20 kHz, ripple 0.03 with +-0.006 noise, inrush, load step, 0 -> 400 Hz -> 0 and back in reverse, three two-pulse ripple dropouts: 586 counted for 585 pulses each way, worst running error 1.35 pulses (sh 5, h 0.01, nmax 2; h 0.006 counts noise, sh 7 loses pulses after the load step) |
| vsd6 | exact against the definition both ways (300k random); six-phase currents of amplitude 0.6: h1 and h11 at 0.6000 in alpha-beta, h5 and h7 at 0.6000 in x-y, nothing in z; forward then inverse within 3 LSB |
| egear | exact against the definition (300k random); master back and forth for 2 million calls at 3/7, -1000/333, 32767/1 and 1/32767: the slave equals floor(total num / den) after every call |
| blash | exact against the definition (300k random); 0.02 play, command 0.3 sin(2 pi t) at 10 kHz, ideal motor: load error RMS 0.00968 / worst 0.0100 without, 0.00001 / 0.0001 with compensation |
| lmc | exact against the definition (300k random); motor with losses 0.05 phi^2 + 0.02 (T / phi)^2 and a 50-sample flux lag, step 0.01: T 0.1 settles at flux 0.261 (optimum 0.251, losses 0.0064 against 0.0063, full flux 0.0323), T 0.3 at 0.447 (0.436; 0.0191 against 0.0190, 0.0348); the load step restores full flux at once |
| vfcomp | exact against the definition (300k random); induction motor in its linear region: load 0.3 at 0.5 droops the speed 0.0150 without and 0.0000 with slip compensation; a 0 -> 0.5 ramp in 0.1 s peaks at 1.04 current without and 0.64 with the 0.6 limit (ki 2000; 4000 rings), reaching speed after 195 instead of 115 ms |
| keb | exact against the definition (300k random); fan drive running at 0.5 with a 0.05 bus capacitor, 2 s mains loss: the bus reaches the 0.6 trip after 67 ms without buffering, never with it (0.665 .. 0.797 while the speed lasts, speed 0.23 when the mains returns, then the normal reference again); kp 300 would hold it only 172 ms |
| bldc | simulated back EMFs with noise, constant speed then +50 %: every commutation after lock within 1.27 degrees of 30 + 60 k (one sample is 0.9 degrees), new step always right; forced commutation exactly every tmax without crossings |
| i2t | within 0.57 LSB of a double first-order model (3 time constants, random currents and steps); trip at 1.5x nominal after 879 samples (analytic 880), clears after 120 (120) |
| brake | exact against the definition (200k random inputs and states); DC bus fed by a regenerating drive: held below 0.8501 (von 0.85) while the resistor is cool; with sustained regeneration the thermal image blocks the chopper after 51372 calls (the bus rises) and releases it after cooling |
| jid | exact against the definition (200k random states, phase ends included); simulated drive with load torque, friction and +-4 LSB speed noise: J = 1000, 2000, 4000 estimated within 0.05 % |
| angchk | exact against the definition (300k random inputs and states, counter at 32767); encoder 5 degrees off against an observer with +-3 degrees of noise, tol 20 degrees, nmax 50: no fault, offset found within 0.005 degree; frozen encoder at 200 counts per call: fault after 72 calls (23 to pass tol, then nmax); below wmin a random observer angle never faults |
| ctune | exact against the definition (300k random parameters, the PI's other fields untouched); R 0.1 with L / Ts 4 (sh 0) and 100 (sh 3), wc Ts 0.05: a current step on a Q15 R-L plant under dsp_pi reaches 63 % in 20 samples (1 / wc Ts), no overshoot; L / Ts 1000 at wc Ts 0.1 reported as saturated |
| fid | exact against the definition (300k random inputs and states, sums at the saturation limits); a load needing 0.1 sign(w) + 0.3 w with +-0.02 torque noise, speeds +-0.2 .. +-0.8 held 500 samples each, 32 sweeps, shc 12, shb 10: tc 0.1012, kb 0.2994; random speeds inside the stiction band leave both unchanged. At a held speed only tc + kb w is observable, so the speeds must vary over both signs |
| gfd | exact against the definition (300k random inputs and states, saturating sums, counters at 32767); 0.8 currents at 50 Hz with +-0.01 noise per phase: no trip in 1 s; a 5 % earth leak: slow trip only, after 0.054 s; a 50 % earth short: fast trip 2 samples after the sum crosses ihi |
| spdlim | exact against the definition (300k random inputs and states, -1 inputs, counter at 32767); inertia model, limit 0.6: a +-0.5 torque command settles at 0.6 without overshoot; an overhauling load of 0.9 is held at 0.656 (below the 0.7 trip) by braking; one of 1.2, beyond full braking, trips |
| dcbrake | exact against the definition (300k random states, commands and speeds); coasting motor from 0.5, 200-call demagnetising wait, ramp to 0.6 in 0.01 steps: zero for exactly 200 calls, at the injection current at call 259, stopped, holding current exactly 100 calls after the speed fell below wstop; a dropped command gives 0 and a new one starts over |
| therm | exact against the definition (300k random inputs and states, -1 inputs, sums at the saturation limits); against the same model in double precision (1.0 = 200 C, ambient 25 C, one call a second): rated load 4 h ends 0.013 K from it; 10 min of twice the rated current at standstill trip at 155 C after 275 s (double 275), and cooling clears the trip below 140 C after 204 s (double 206) |
| hbrake | exact against the definition (300k random states, commands, feedback and speeds, counters at 32767); a hoist whose brake opens 30 calls after the release and closes 20 after it drops: release exactly 50 calls (tmag) after the command, 0 calls with the brake open and no torque, 0 calls driving against a closed brake, the inverter off 40 calls (tclose) after the release drops; a brake that never opens faults 60 calls (nfb) after the release and the drive turns off 40 calls later without restarting; a brake stuck open at idle faults |
| zvd | exact against the definition (300 x 1000 random); step into a resonance with zeta 0.05: residual vibration 62.4 % unshaped, 0.01 % with ZV or ZVD; with the resonance 20 % off ZV 21.9 %, ZVD 7.0 % |
| vhz | 0 mismatches against the definition for every f (3 profiles, including full range and the largest shift); angle exact modulo 2^16 |
| ato | locks to 0.012 degrees, speed within 4.1 LSB (raw PI output), also through a reversal |
| abg | exact against the definition (300 x 1000 random); 4096-count encoder at constant acceleration: speed error mean -0.000 LSB, rms 0.168 LSB (alpha-beta without gamma: mean -1.246 LSB lag) |
| sccal | exact against the definition (300k random inputs and states); encoder with offsets 0.05 and -0.08, amplitudes 0.7 and 0.55, +-50 LSB noise: angle error 15.9 degrees with plain atan2, 0.30 degrees calibrated after two revolutions |

## Building and testing

This directory is meant to live at `libs/mclib` inside
[dsp56800ex-open-toolchain](https://github.com/wrouwet/dsp56800ex-open-toolchain);
elsewhere, pass `TOOLCHAIN=` (the toolchain checkout).

    make host-test                  # every function against double precision
    make                            # build/board_test.bin
    make board-test                 # on an MC56F83000-EVK: C vs asm, checksum, cycles
    make sim-test                   # the same on the instruction-set simulator (cycles estimated)

`make board-test` flashes `build/board_test.bin` with the toolchain's
`dsc-probe`, runs it, reads the console log over the probe and compares the
checksum with the host build.

## Layout

    include/mclib.h       API
    src/c/                 portable C
    src/asm/mclib_dsc.asm  56800EX assembly
    test/host_test.c       accuracy against double precision
    test/board_test.c      C vs asm on the board, cycle counts

## License

MIT, see [../LICENSE](../LICENSE).
