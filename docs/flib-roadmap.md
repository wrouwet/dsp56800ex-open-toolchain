# flib roadmap: single-precision kernels for the DSP56800EF

What the float libraries of other DSC / MCU vendors offer, and where flib
stands. Our own implementations throughout (C plus EFPU assembly where it
beats the compiler), bit-exact C / assembly / host, tested against double
on the host, on the EF simulator and (C, soft float) on the EX board.

Sources surveyed (function sets, not code):
- TI C2000Ware: DCL (digital control library), FPU DSP library (FFT,
  FIR, IIR, vector ops), FPUfastRTS (fast math), CLA math, the motor
  control SDK libraries (Clarke, Park, SVGEN, PI, PID, RAMPGEN, SMOPOS,
  ESTIMATOR-style observers, SPLL), DigitalPower SDK (SPLL 1ph SOGI / notch,
  3ph SRF / DDSRF, power measurement, MPPT, SFRA).
- Arm CMSIS-DSP: basic math, fast math, complex math, filtering (FIR,
  FIR decimate / interpolate / lattice / sparse, biquad DF1 / DF2T, LMS,
  NLMS, convolution, correlation), matrix (incl. inverse, Cholesky, LDLT,
  solvers), transforms (CFFT, RFFT, DCT4), controller (PID, Clarke, Park,
  sin_cos), statistics, support (copy, fill, conversion, sort), interpolation
  (linear, bilinear, spline), distance and quaternion functions.
- NXP RTCESL (float variants): MLIB (math), GFLIB (sin, cos, tan, atan,
  atan2, sqrt, controllers, ramps, limits, hysteresis, LUTs, integrator,
  flex / dynamic ramps), GDFLIB (IIR1/2/3, moving average), GMCLIB (Clarke,
  Park, SVM variants, decoupling, DC-bus ripple elimination), AMCLIB (BEMF
  observers, tracking observer, angle tracking, ACIM rotor flux / speed).
- ST X-CUBE-MCSDK: PI with anti-windup, ramps, circle limitation, flux
  weakening, feed-forward, MTPA, STO PLL / STO CORDIC observers, RevUp,
  speed / position feedback processing, on-the-fly start.
- Microchip motor control and DSP libraries (dsPIC33): Clarke / Park,
  PI, SVM, sin / cos, atan2 CORDIC, filters, FFT, vector ops.
- Infineon (XMC / MOTIX math libraries), Renesas, Analog Devices: overlap
  with the above (filters, transforms, motor-control transforms).

## Done
- Vectors and filters: dot, FIR, biquad DF2T cascade, first-order LPF,
  Goertzel, LMS, PID.
- Math: sin/cos, atan2 (polynomial and CORDIC engine), sqrt.
- Motor: Clarke, Park, inverse Park, SVM, PI, ramp, PLL, FOC step, BEMF
  observer (dq), SMO, friction identification, thermal model, MTPA, FW.
- Power: 2p2z, 3p3z, RMS, PFC current reference, MPPT P&O, AVP, SFRA.
- 1, vectors, statistics, complex vectors (flib_vector.h): vadd vsub vmul
  vscale voffset vaxpy vabs vneg vclip vfill vcopy, vsum vmean vpower vrms
  vvar vstd vmax vmin vabsmax, cmag cmagsq cmul cmulconj cmulreal cconj
  cdot. Assembly for the hot loops.
- 2, filters (flib_filter.h): FIR decimate / interpolate, biquad DF1
  cascade (asm), RBJ biquad designs (LPF HPF BPF notch peak shelves APF),
  NLMS, convolution (asm), correlation, moving average, median 3 / 5,
  IIR1, DC blocker, sliding DFT.
- 3, transforms (flib_transform.h): complex FFT radix 4 (asm stages and
  bit reversal),
  real FFT (CMSIS packing), bit reversal, windows (Hann, Hamming,
  Blackman, Blackman-Harris, Nuttall, flat top, Bartlett), power spectrum.
- 4, matrices (flib_matrix.h): add sub scale transpose multiply (asm)
  vector, 2x2 / 3x3 determinant and inverse, Gauss-Jordan inverse,
  Cholesky, LDL^T, triangular solves, SPD solve; quaternions.
- 5, interpolation and lookup (flib_util.h): uniform and periodic tables,
  piecewise linear, bilinear 2D, natural cubic spline, Horner, limits,
  hysteresis, deadband, sign, trapezoidal integrator, dynamic / flex /
  jerk-limited ramps.
- 6, control (flib_ctrl.h): PI series, back-calculation PI, PI2, 2-DOF PID,
  fal / NLPID, DF11, lead-lag, PR, beta-I-P, PI with output low-pass,
  ADRC (ESO), reference generator, state space (n <= 4).
- 7, motor (flib_motor.h): inverse Clarke, dq decoupling, DC-bus ripple
  elimination, circle limitation, SVM U0n / U7n / DPWM and sector, dead-time
  compensation, current reconstruction, angle tracking observer, BEMF
  observer alpha-beta, voltage-model flux observer, ACIM rotor-flux model
  and MRAS, V/f, M/T encoder speed, Luenberger speed / load observer,
  torque, MTPV.
- 8, power and grid (flib_power.h): SOGI, SOGI-PLL, SRF-PLL, DSOGI,
  notch SPLL, power meter, THD (Goertzel), droop, VSG, MPPT incremental
  conductance, Sandia frequency shift.
- 9, fast math (flib_fastmath.h) beside libm: exp exp2 log log2 log10 pow
  tanh sigmoid, reciprocal, inverse square root, tan atan asin acos hypot,
  vector exp / log / sin / cos.
- 10, statistics and estimation (flib_misc.h): MSE, entropy, KL, logsumexp,
  weighted mean, sort, median, distances (Euclid, city block, Chebyshev,
  cosine, Minkowski, Bray-Curtis, Canberra), autocorrelation, Levinson-
  Durbin, FIR / IIR lattices, sparse FIR, Kalman (scalar, constant
  velocity), Q15 / Q31 conversions.
- 11, design (flib_design.h): Kaiser / Tukey / Gaussian windows and Kaiser's
  beta and length, windowed-sinc FIR design (LP HP BP BS), DCT-II and
  inverse, least squares, Smith predictor, zero-crossing frequency meter.

## Still open
- The real FFT's split in assembly (the complex FFT under it is).
- One-shunt current reconstruction (needs the PWM sampling scheme),
  DDSRF, Vbus notch, LLC / phase-shifted full bridge helpers.
- Assembly for more hot loops once the compiler's AGU fix (pointer webs
  with loads) and float selects land: the C of FIR, LMS and vmax is far
  from the asm today.
- MFCC (mel filter bank + DCT), Welch PSD.

## Inventories (function names, 2026-12-21)

CMSIS-DSP (f32, from its headers): add sub mult scale abs negate offset clip
dot_prod; sin cos vexp vlog sqrt atan2; sin_cos pid park inv_park clarke
inv_clarke; cmplx conj mag mag_squared dot_prod mult_real mult_cmplx; mat
init add sub mult cmplx_mult vec_mult scale trans cmplx_trans inverse
cholesky ldlt solve_lower/upper_triangular qr householder; logsumexp
logsumexp_dot_prod entropy kullback_leibler power mean var rms std min max
(and no-index forms) absmin absmax mse accumulate; copy fill float<->q
conversions sort (bitonic bubble heap insertion quick selection) merge_sort
weighted_average barycenter; linear_interp bilinear_interp spline; fir
fir_decimate fir_interpolate fir_lattice iir_lattice fir_sparse biquad
df1 / df2T / stereo df2T lms lms_norm conv conv_partial correlate
levinson_durbin; cfft (16 .. 4096) rfft_fast mfcc; windows welch bartlett
hamming hanning nuttall3/3a/3b/4/4a/4b/4c blackman_harris_92db flat-top
hft90d hft95 hft116d hft144d hft169d hft196d hft223d hft248d; quaternion
norm inverse conjugate normalize product rotation <-> quaternion; distances
euclidean braycurtis canberra chebyshev cityblock correlation cosine
jensenshannon minkowski dtw.

NXP RTCESL (DSP56800EX user guides): GFLIB Sin Cos Tan Asin Acos Atan AtanYX
Sqrt Limit LowerLimit UpperLimit VectorLimit VectorLimit1 Hyst Lut1D
LutPer1D Ramp DRamp FlexRamp FlexSRamp DFlexRamp Integrator CtrlPIpAW
CtrlPIDpAW CtrlBetaIPpAW CtrlBetaIPDpAW; GDFLIB FilterIIR1..4 FilterMA
FilterExp; GMCLIB Clark ClarkInv Park ParkInv DecouplingPMSM ElimDcBusRip
ElimDcBusRipFOC SvmStd SvmIct SvmU0n SvmU7n SvmDpwm SvmExDpwm SvmGenDpwm;
AMCLIB AngleTrackObsrv TrackObsrv PMSMBemfObsrvAB PMSMBemfObsrvDQ
CtrlFluxWkng ACIMRotFluxObsrv ACIMSpeedMRAS ACIMCtrlMTPA; PCLIB CtrlPI
CtrlPIandLPFilter CtrlPID Ctrl2P2Z Ctrl3P3Z.

TI C2000 (from its documentation, not fetched): DCL PI (series, parallel,
anti-windup and saturation variants), PI2, PID (ideal / parallel, derivative
filter, set-point weighting), DF11, DF13, DF22, DF23, NLPID, gain scheduler,
reference generator, clamp, frequency-response log; FPUfastRTS sin cos
sincos atan atan2 sqrt isqrt div exp log pow; FPU DSP library CFFT / ICFFT
radix-2 and radix-4, RFFT (and from ADC samples), FIR, IIR DF2, vector abs,
add, mac, maxidx, mean, median, multiply (real / complex combinations),
qsort, round, subtract, memcpy / memset.

Microchip dsPIC33 DSP library (from its documentation): vector add, multiply,
dot product, power, max / min, convolve, correlate, window; matrix add,
multiply, invert, transpose; FIR, FIR decimate / interpolate / lattice, IIR
canonic / lattice / transposed, complex FFT / IFFT, bit reversal, twiddle
factors, Bartlett / Blackman / Hamming / Hanning / Kaiser windows, PID.
