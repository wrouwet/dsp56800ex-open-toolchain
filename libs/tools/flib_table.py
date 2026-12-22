#!/usr/bin/env python3
"""The README's cycle table for flib's later batches, from the test output:
flib_table.py EF_SIM_LOG [EX_BOARD_LOG]. A row's label "x/y" times two
functions (the C and asm columns are x and y, both C); otherwise C and
assembly of one function. One-shot rows (a whole FFT, sort, matrix...)
are per call, the others per element or sample as the label says."""
import re
import sys

ORIG = [
    ('dsp_dot_f32', 'dot (16)', 'dot product (16 elements)'),
    ('dsp_fir_f32', 'fir 9 (/smp)', 'FIR, 9 taps (per sample)'),
    ('dsp_biquad_f32', 'biquad 2 (/smp)', 'biquad cascade, TDF-II, 2 sections (per sample)'),
    ('dsp_lpf1_f32', 'lpf1', 'first-order low-pass'),
    ('dsp_goertzel_f32', 'goertzel(/smp)', 'Goertzel, power of one bin (per sample)'),
    ('dsp_lms_f32', 'lms (8 taps)', 'LMS adaptive FIR, 8 taps'),
    ('dsp_pid_f32', 'pid', 'PID, filtered derivative, clamped integrator'),
    ('dsp_sincos_f32', 'sincos', 'sin and cos, error < 3e-7'),
    ('dsp_atan2_f32', 'atan2', 'atan2, error < 3e-7'),
    ('dsp_sincos_crd_f32', 'sincos crd', 'sin and cos on the CORDIC engine, error < 5e-7'),
    ('dsp_atan2_crd_f32', 'atan2 crd', 'atan2 and magnitude on the CORDIC engine, error < 5e-7'),
    ('dsp_sqrt_f32', 'sqrt', 'square root (FSSQRT)'),
    ('mc_clarke_f32', 'clarke', 'Clarke'),
    ('mc_park_f32', 'park', 'Park'),
    ('mc_park_inv_f32', 'park_inv', 'inverse Park'),
    ('mc_svm_f32', 'svm', 'SVM, min-max injection'),
    ('mc_pi_f32', 'pi', 'PI with clamped integrator'),
    ('mc_ramp_f32', 'ramp', 'rate limiter'),
    ('mc_pll_f32', 'pll', 'angle-tracking PLL'),
    ('mc_foc_f32', 'foc step', 'FOC current step (Clarke, Park, 2 PI, circle limit, inverse Park, SVM)'),
    ('mc_bemf_f32', 'bemf obs', 'back-EMF observer in the estimated dq frame, angle error'),
    ('mc_smo_f32', 'smo', 'sliding-mode observer, rotor angle'),
    ('mc_fid_f32', 'fid', 'friction identification, LMS fit of Coulomb plus viscous'),
    ('mc_therm_f32', 'therm', 'two-node motor thermal model (winding and frame), over-temperature trip'),
    ('mc_mtpa_f32', 'mtpa', 'MTPA for an interior PMSM'),
    ('mc_fw_f32', 'fw', 'field weakening by the voltage loop'),
    ('pc_2p2z_f32', '2p2z', '2-pole 2-zero compensator'),
    ('pc_3p3z_f32', '3p3z', '3-pole 3-zero compensator'),
    ('pc_rms_f32', 'rms', 'running RMS'),
    ('pc_pfc_iref_f32', 'pfc_iref', 'PFC current reference'),
    ('pc_mppt_po_f32', 'mppt p&o', 'MPPT, perturb and observe'),
    ('pc_avp_f32', 'avp', 'adaptive voltage positioning (load line), slew-limited'),
    ('pc_sfra_f32', 'sfra', 'frequency response analyzer, per sample (rotating phasor, no sine evaluation)'),
]

# label -> (what, kind): kind "asm" = C and asm of one function, "pair" = two
# functions (both C), "one" = one function, C only, timed once (the log
# divides by 64: multiplied back here)
ROWS = {
    "vadd (16)": ("vector add, 16 elements", "asm"),
    "vsub (16)": ("vector subtract, 16", "asm"),
    "vmul (16)": ("vector multiply, 16", "asm"),
    "vscale (16)": ("scale by a constant, 16", "asm"),
    "voffset (16)": ("add a constant, 16", "asm"),
    "vaxpy (16)": ("a x + y, 16", "asm"),
    "vabs/vneg (16)": ("absolute value / negate, 16", "pair"),
    "vclip (16)": ("clip to a range, 16", "asm"),
    "vfill/vcopy": ("fill / copy, 16", "pair"),
    "vsum (16)": ("sum, 16", "asm"),
    "vpower (16)": ("sum of squares, 16", "asm"),
    "vmean (16)": ("mean, 16", "asm"),
    "vrms (16)": ("RMS, 16", "asm"),
    "vvar (16)": ("variance, 16", "asm"),
    "vstd (16)": ("standard deviation, 16", "asm"),
    "vmax (16)": ("maximum with index, 16", "asm"),
    "vmin/vabsmax": ("minimum / largest magnitude with index, 16", "pair"),
    "cmagsq (16)": ("complex squared magnitude, 16", "asm"),
    "cmag (16)": ("complex magnitude, 16", "asm"),
    "cmul (16)": ("complex multiply, 16", "asm"),
    "cmulconj/cdot": ("complex conjugate multiply / dot product, 16", "pair"),
    "firdec 12/4": ("FIR decimator, 12 taps, by 4 (per output)", "asm"),
    "firint 12/3": ("FIR interpolator, 12 taps, by 3 (per output)", "asm"),
    "biquad1 2 (/smp)": ("biquad DF1, 2 sections (per sample)", "asm"),
    "bq design": ("RBJ biquad design (peaking)", "asm"),
    "conv 32x16": ("convolution 32 x 16 (47 outputs, per call)", "one2"),
    "corr 32x16": ("correlation 32 x 16 (per call)", "one"),
    "nlms (8 taps)": ("NLMS, 8 taps (per sample)", "asm"),
    "mavg 12": ("moving average, 12 (per sample)", "asm"),
    "median3/5": ("median of 3 / of 5", "pair"),
    "iir1/dcblock": ("first-order IIR / DC blocker", "pair"),
    "sdft": ("sliding DFT bin (per sample)", "asm"),
    "exp": ("fast exp", "asm"), "exp2": ("fast exp2", "asm"), "log": ("fast log", "asm"),
    "log2": ("fast log2", "asm"), "log10": ("fast log10", "asm"), "tanh": ("fast tanh", "asm"),
    "sigmoid": ("sigmoid", "asm"), "inv": ("reciprocal", "asm"), "isqrt": ("inverse square root", "asm"),
    "tan": ("fast tan", "asm"), "atan": ("fast atan", "asm"), "asin": ("fast asin", "asm"),
    "acos": ("fast acos", "asm"), "pow/hypot": ("fast pow / hypot", "pair"),
    "vexp/vsin (16)": ("vector exp / sin, 16", "pair"),
    "cfft 256": ("complex FFT, 256 points (per call)", "one2"),
    "bitrev 256": ("bit reversal, 256 points (per call)", "one2"),
    "rfft 256": ("real FFT, 256 points (per call)", "one2"),
    "window hann 64": ("Hann window, 64 points (per call)", "one"),
    "mat mult 6x6": ("matrix multiply 6 x 6 (per call)", "one2"),
    "mat inv 6x6": ("Gauss-Jordan inverse 6 x 6 (per call)", "one"),
    "chol/spd 6x6": ("Cholesky / SPD solve 6 x 6 (per call)", "pairone"),
    "mat inv3": ("3 x 3 inverse", "asm"),
    "quat mul/rot": ("quaternion multiply / rotate a vector", "pair"),
    "lut1/lut2": ("1D / bilinear 2D table", "pair"),
    "pwl/spline 10": ("piecewise linear / cubic spline, 10 points", "pair"),
    "integ/sramp": ("integrator / jerk-limited ramp", "pair"),
    "pis/pid2": ("PI series / 2-DOF PID", "pair"),
    "nlpid/adrc": ("nonlinear PID / ADRC", "pair"),
    "pr/ss2": ("PR controller / state space n = 2", "pair"),
    "bemfab/fluxobs": ("BEMF observer alpha-beta / flux observer", "pair"),
    "mras/ato": ("ACIM MRAS / angle tracking observer", "pair"),
    "dpwm/circlim": ("DPWM / circle limitation", "pair"),
    "spll1/spll3": ("SOGI-PLL / SRF-PLL", "pair"),
    "spllnotch/dsogi": ("notch SPLL / DSOGI", "pair"),
    "thd/pmeter 64": ("THD (5 harmonics) / power meter, 64 samples (per call)", "pairone"),
    "sort 64": ("sort, 64 (per call)", "one"),
    "kf1/kfcv": ("Kalman scalar / constant velocity", "pair"),
    "firlat/iirlat 3": ("FIR / IIR lattice, order 3", "pair"),
    "smith/freqm": ("Smith predictor / frequency meter", "pair"),
    "dct2 16": ("DCT-II, 16 points (per call)", "one"),
}


def parse(path):
    r = {}
    for line in open(path, errors="replace"):
        m = re.match(r"^(.*?)\s+C\s+(\d+)\s+asm\s+(\d+)\s+cycles/call", line)
        if m:
            r[m.group(1).strip()] = (int(m.group(2)), int(m.group(3)))
    return r


def asm_names():
    """The functions with an assembly version: _asm labels in src/asm and
    _asm functions in the EF-only C (the FFT's wrapper)."""
    import glob
    import os
    top = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "flib", "src")
    names = set()
    for f in glob.glob(os.path.join(top, "asm", "*.asm")):
        names |= set(re.findall(r"^(\w+)_asm:", open(f).read(), re.M))
    for f in glob.glob(os.path.join(top, "c", "*_ef.c")):
        names |= set(re.findall(r"^\w[\w ]*?\b(\w+)_asm\(", open(f).read(), re.M))
    return names


def has_asm(label, names):
    short = {"mat": "mat_mult", "biquad1": "biquad1", "cfft": "cfft"}.get(label.split()[0], label.split()[0])
    return any(n.endswith("_" + short + "_f32") or n == "dsp_" + short + "_f32" for n in names)


def main():
    names = asm_names()
    ef = parse(sys.argv[1])
    ex = parse(sys.argv[2]) if len(sys.argv) > 2 else {}
    f = lambda v: "" if v is None else str(v)
    print("| Function | What | EF C | EF asm | EX C (soft float) |")
    print("|---|---|---:|---:|---:|")
    for fn, label, what in ORIG:
        c, a = ef.get(label, (None, None))
        xc = ex.get(label, (None, None))[0]
        print(f"| `{fn}` | {what} | {f(c)} | {f(a) if fn in names else ''} | {f(xc)} |")
    print()
    print("| Function | What | EF C | EF asm | EX C (soft float) |")
    print("|---|---|---:|---:|---:|")
    for label, (what, kind) in ROWS.items():
        if label not in ef:
            continue
        c, a = ef[label]
        xc, xa = ex.get(label, (None, None))
        mul = 64 if kind.startswith("one") or kind == "pairone" else 1
        f = lambda v: "" if v is None else str(v * mul)
        if kind in ("pair", "pairone"):
            x, y = label.split("/", 1)
            print(f"| {x} / {y} | {what} | {f(c)} / {f(a)} | | {f(xc)} / {f(xa)} |")
        elif kind == "one":
            print(f"| {label} | {what} | {f(c)} | | {f(xc)} |")
        else:  # asm, one2: C and asm of one function
            print(f"| {label} | {what} | {f(c)} | {f(a) if has_asm(label, names) else ''} | {f(xc)} |")


if __name__ == "__main__":
    main()
