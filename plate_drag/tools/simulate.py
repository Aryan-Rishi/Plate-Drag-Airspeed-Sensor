"""
simulate.py - design-phase simulation of the plate-drag sensor.

Runs the firmware's own estimator (firmware/lib/core/drag_core.c, built as
tests/libdragcore.*) on synthetic step, ramp and gust profiles in the style
of ISO 17713-1, plus a low-speed profile, then tunes the filter and compares
it with simpler estimators. Needs scipy.

    make -C tests                      # builds the shared library
    python tools/simulate.py           # figures -> docs/figures, tables -> docs/generated_sim.tex

Model:
  tunnel speed  v(t)  = profile through a first-order fan lag + coherent turbulence
  plate force   F(t)  = 0.5 rho Cd A v_p|v_p| (1 + shedding);  v_p = v through a wake lag 2D/v
  structure     y(t)  = H_n(s) [F - m_eff a_base]           (1-DOF, f_n, zeta)
  ADC           z[k]  = mean of y over 1/320 s + white noise sigma_F, quantised
Every assumed parameter is in SimParams.

calibrate.py uses CoreEstimator, SimParams and synthesize() from here.
"""
import ctypes
import os
import sys
from dataclasses import dataclass, replace

import numpy as np
from scipy import signal
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.join(HERE, "..")
FIG = os.path.join(ROOT, "docs", "figures")
os.makedirs(FIG, exist_ok=True)

sys.path.insert(0, HERE)
from plate_model import (Plate, LoadCell, Sting, natural_frequency, maskell_factor,  # noqa: E402
                         TUNNEL_SECTION, style, PALETTE, INK2, RHO_STD)


# ------------------------------------------------------------------ C core
def load_core():
    for name in ("libdragcore.dylib", "libdragcore.so"):
        path = os.path.join(ROOT, "tests", name)
        if os.path.exists(path):
            lib = ctypes.CDLL(path)
            lib.sim_new.restype = ctypes.c_void_p
            lib.sim_free.argtypes = [ctypes.c_void_p]
            lib.sim_set.argtypes = [ctypes.c_void_p, ctypes.c_char_p, ctypes.c_double]
            lib.sim_push.argtypes = [ctypes.c_void_p, ctypes.c_uint, ctypes.c_int]
            lib.sim_out.argtypes = [ctypes.c_void_p, ctypes.c_uint]
            lib.sim_out.restype = ctypes.c_float
            lib.sim_accel.argtypes = [ctypes.c_void_p, ctypes.c_float]
            return lib
    raise SystemExit("build the core first:  make -C tests")


CORE = load_core()


class CoreEstimator:
    """The C estimator behind a small Python interface.

    cfg keys are drag_core parameter names (c2, q_jerk, out_lead_s, ...).
    Times are in microseconds and wrap at 32 bits, as on the board.
    """

    def __init__(self, **cfg):
        self.h = CORE.sim_new()
        for k, val in cfg.items():
            if not CORE.sim_set(self.h, k.encode(), float(val)):
                raise KeyError(k)

    def __del__(self):
        CORE.sim_free(self.h)

    def push(self, t_us, raw, acc=None):
        if acc is not None:
            CORE.sim_accel(self.h, acc)
        CORE.sim_push(self.h, int(t_us) & 0xFFFFFFFF, int(raw))

    def out(self, t_us):
        return CORE.sim_out(self.h, int(t_us) & 0xFFFFFFFF)


# ------------------------------------------------------------------ model
@dataclass
class SimParams:
    fs_sim: float = 5000.0
    tau_fan: float = 0.30         # ASSUMED fan/tunnel first-order lag [s]
    turb_int: float = 0.01        # ASSUMED coherent turbulence intensity (seen by pitot too)
    turb_bw: float = 3.0          # [Hz]
    shed_amp: float = 0.03        # ASSUMED rms drag fluctuation from shedding (fraction)
    plate_turb: float = 0.005     # ASSUMED incoherent turbulence at plate only
    wake_lag: float = 2.0         # ASSUMED wake lag tau_w = wake_lag * D / v (0 = off)
    fn: float = 163.0             # structural mode [Hz] (overwritten by params_for)
    zeta: float = 0.03
    m_eff: float = 0.033          # [kg] (overwritten by params_for)
    vib_f: tuple = (24.0, 48.0)   # ASSUMED fan-induced base vibration lines [Hz]
    vib_a: tuple = (0.15, 0.10)   # [m/s^2] amplitudes
    acc_noise: float = 0.01       # IMU noise [m/s^2 rms]
    seed: int = 1


def profile(name, fs):
    """Commanded fan speed (before fan lag) for the three brief profiles."""
    if name == "step":
        seg = [(3.0, 12.0), (8.0, 15.0), (4.0, 15.0)]                 # (speed, duration)
        return np.concatenate([np.full(int(d * fs), s) for s, d in seg])
    if name == "ramp":
        parts = [np.full(int(5 * fs), 2.0),
                 np.linspace(2, 10, int(8 * fs)),
                 np.full(int(5 * fs), 10.0),
                 np.linspace(10, 2, int(8 * fs)),
                 np.full(int(5 * fs), 2.0)]
        return np.concatenate(parts)
    if name == "gust":
        out = []
        for base, pulse in [(4.0, 2.0), (6.0, 2.5), (8.0, -2.0), (5.0, 3.0)]:
            seg = np.full(int(8 * fs), base)
            i0 = int(3 * fs)
            seg[i0:i0 + int(1.5 * fs)] += pulse
            out.append(seg)
        return np.concatenate(out)
    if name == "low":
        # not in the brief: rest, holds below 2 m/s and a start from rest
        seg = [(0.0, 6.0), (1.0, 6.0), (0.5, 6.0), (2.0, 6.0), (0.0, 6.0), (3.0, 6.0)]
        v = np.concatenate([np.full(int(d * fs), s) for s, d in seg])
        return np.concatenate([v, np.linspace(3, 0, int(3 * fs)), np.zeros(int(4 * fs))])
    raise ValueError(name)


def first_order(x, tau, fs):
    """First-order low-pass with time constant tau, started at rest on x[0]."""
    if tau <= 0:
        return x.copy()
    a = np.exp(-1 / (tau * fs))
    return signal.lfilter([1 - a], [1, -a], x, zi=[x[0] * a])[0]


def band_noise(n, fs, bw, rms, rng, f0=None):
    """Gaussian noise of the given rms: low-pass to bw, or band-pass f0 +- bw."""
    w = rng.standard_normal(n)
    if f0 is None:
        b, a = signal.butter(2, bw / (fs / 2))
    else:
        b, a = signal.butter(2, [max(f0 - bw, 0.1) / (fs / 2), (f0 + bw) / (fs / 2)], "band")
    y = signal.lfilter(b, a, w)
    return y / (np.std(y) + 1e-12) * rms


def synthesize(name, sp: SimParams, plate: Plate, cell: LoadCell):
    """Simulate one profile. Returns the true speed at fs_sim and the ADC
    counts, accelerometer and timestamps at the ADC rate."""
    rng = np.random.default_rng(sp.seed)
    fs = sp.fs_sim
    v_cmd = profile(name, fs)
    n = len(v_cmd)
    t = np.arange(n) / fs
    v_true = first_order(v_cmd, sp.tau_fan, fs)
    v_true = v_true * (1 + band_noise(n, fs, sp.turb_bw, sp.turb_int, rng))

    # plate sees v through a wake re-establishment lag tau_w = 2D/v (speed-dependent,
    # floored at 0.5 m/s so it stays finite at rest)
    v_plate = np.empty_like(v_true)
    vp = v_true[0]
    for i, vi in enumerate(v_true):
        a = np.exp(-max(vi, 0.5) / (sp.wake_lag * plate.D * fs)) if sp.wake_lag > 0 else 0.0
        vp = a * vp + (1 - a) * vi
        v_plate[i] = vp
    v_plate = v_plate * (1 + band_noise(n, fs, 8.0, sp.plate_turb, rng))
    F = plate.force(v_plate)
    # shedding: narrowband at 2 f_s; the frequency follows v, so integrate the phase
    fsh = 2 * plate.shedding_hz(np.maximum(v_plate, 0.5))
    phase = 2 * np.pi * np.cumsum(fsh) / fs
    amp = sp.shed_amp * np.sqrt(2) * (1 + 0.3 * band_noise(n, fs, 0.5, 1.0, rng))
    F = F * (1 + amp * np.sin(phase))

    a_base = sum(A * np.sin(2 * np.pi * f * t + rng.uniform(0, 2 * np.pi))
                 for f, A in zip(sp.vib_f, sp.vib_a))

    # 1-DOF structure wn^2 / (s^2 + 2 zeta wn s + wn^2), bilinear transform
    wn = 2 * np.pi * sp.fn
    sys_ = signal.cont2discrete(([wn ** 2], [1, 2 * sp.zeta * wn, wn ** 2]), 1 / fs, method="bilinear")
    b, a = np.squeeze(sys_[0]), sys_[1]
    drive = F - sp.m_eff * a_base
    y = signal.lfilter(b, a, drive, zi=signal.lfilter_zi(b, a) * drive[0])[0]

    # ADC: average over each 1/320 s conversion, add white noise, quantise
    dec = int(round(fs / cell.fs))
    m = (n // dec) * dec
    z = y[:m].reshape(-1, dec).mean(axis=1)
    z = z + rng.standard_normal(len(z)) * cell.sigma_F
    zero = 120000.0  # arbitrary bridge offset in counts
    raw = np.round(zero + z / cell.newton_per_count).astype(np.int64)
    t_adc = (np.arange(len(z)) + 1) * dec / fs
    acc_adc = a_base[:m].reshape(-1, dec)[:, -1] + rng.standard_normal(len(z)) * sp.acc_noise
    return dict(t=t, v_true=v_true, t_adc=t_adc, raw=raw, acc=acc_adc, zero=zero)


# ------------------------------------------------------------------ estimators
def vib_rms_N(m_eff, sp=None):
    """rms inertial force from the base vibration lines."""
    sp = sp or SimParams()
    return m_eff * np.sqrt(sum(a * a for a in sp.vib_a) / 2)


def params_for(plate, cell, sp=None):
    """SimParams with f_n and m_eff consistent with this plate and cell."""
    fn, _, m = natural_frequency(plate, Sting(), cell)
    return replace(sp or SimParams(), fn=float(fn), m_eff=float(m))


def base_cfg(plate, cell, zero, sigma_F=None):
    """Estimator config for this plate and cell, using the theoretical c2.

    sigma_F defaults to the total additive noise the filter sees: ADC plus the
    uncompensated base vibration (the electronics sit outside the tunnel, so by
    default there is no accelerometer on the sensor base).
    """
    if sigma_F is None:
        m = natural_frequency(plate, Sting(), cell)[2]
        sigma_F = float(np.hypot(cell.sigma_F, vib_rms_N(m)))
    return dict(newton_per_count=cell.newton_per_count, zero_counts=zero, fs_adc=cell.fs,
                c2=0.5 * RHO_STD * plate.Cd * plate.area, c1=0.0, rho_cal=RHO_STD,
                rho_fixed=RHO_STD, sigma_F=sigma_F)


def run_core(data, cfg, use_acc=False, out_hz=200.0):
    """Feed the ADC samples to the C estimator and read its output at out_hz."""
    est = CoreEstimator(**cfg)
    t_out = np.arange(0.5, data["t_adc"][-1], 1 / out_hz)
    v_out = np.empty_like(t_out)
    j = 0
    for i, ta in enumerate(data["t_adc"]):
        while j < len(t_out) and t_out[j] < ta:
            v_out[j] = est.out(t_out[j] * 1e6)
            j += 1
        est.push(ta * 1e6, data["raw"][i], data["acc"][i] if use_acc else None)
    while j < len(t_out):
        v_out[j] = est.out(t_out[j] * 1e6)
        j += 1
    return t_out, v_out


def run_ema(data, plate, cell, tau, out_hz=200.0):
    """Baseline: first-order low-pass on the force, then invert F = 0.5 rho Cd A v^2."""
    F = (data["raw"] - data["zero"]) * cell.newton_per_count
    a = np.exp(-1 / (tau * cell.fs)) if tau > 0 else 0.0
    Ff = signal.lfilter([1 - a], [1, -a], F, zi=[F[0] * a])[0]
    vs = np.sign(Ff) * np.sqrt(2 * np.abs(Ff) / (RHO_STD * plate.Cd * plate.area))
    t_out = np.arange(0.5, data["t_adc"][-1], 1 / out_hz)
    idx = np.searchsorted(data["t_adc"], t_out) - 1
    return t_out, np.clip(vs[np.clip(idx, 0, None)], 0, None)


def score(data, t_out, v_out, skip=1.0):
    """Error statistics against the true speed, ignoring the first `skip` seconds."""
    truth = np.interp(t_out, data["t"], data["v_true"])
    m = t_out > skip
    e = v_out[m] - truth[m]
    return dict(mse=float(np.mean(e ** 2)), bias=float(np.mean(e)), std=float(np.std(e)))


# ------------------------------------------------------------------ main
def main():
    plate, cell = Plate(), LoadCell()
    sp = params_for(plate, cell)
    print(f"baseline: D={plate.D*1e3:.0f} mm, cell {cell.capacity_N/9.80665:.1f} kg, f_n={sp.fn:.0f} Hz, m_eff={sp.m_eff*1e3:.0f} g")
    profiles = ["step", "ramp", "gust", "low"]
    data = {p: synthesize(p, sp, plate, cell) for p in profiles}

    # ---- tune q, sigma_rel and the output lead on the mean MSE over all profiles
    def mean_mse(extra):
        # no accelerometer: the Nucleo and IMU board sit outside the tunnel
        return float(np.mean([score(data[p], *run_core(
            data[p], base_cfg(plate, cell, data[p]["zero"]) | extra))["mse"] for p in profiles]))

    qs = [1, 3, 10, 30, 100, 300]
    srs = [0.0, 0.02, 0.05, 0.10]
    grid = {sr: [mean_mse(dict(q_jerk=q, sigma_rel=sr, out_lead_s=0.03)) for q in qs] for sr in srs}
    sr_best, iq = min(((sr, int(np.argmin(c))) for sr, c in grid.items()), key=lambda t: grid[t[0]][t[1]])
    q_best = qs[iq]
    leads = [0.0, 0.01, 0.02, 0.03, 0.04, 0.05, 0.06]
    lead_curve = [mean_mse(dict(q_jerk=q_best, sigma_rel=sr_best, out_lead_s=L)) for L in leads]
    lead_best = leads[int(np.argmin(lead_curve))]
    tuned = dict(q_jerk=q_best, sigma_rel=sr_best, out_lead_s=lead_best)
    print("tuned", tuned)

    taus = [0.0, 0.01, 0.02, 0.04, 0.08]
    ema_tot = [np.mean([score(data[p], *run_ema(data[p], plate, cell, tau))["mse"] for p in profiles]) for tau in taus]
    tau_best = taus[int(np.argmin(ema_tot))]

    fig, axs = plt.subplots(1, 2, figsize=(7.0, 2.4))
    for i, sr in enumerate(srs):
        axs[0].plot(qs, np.array(grid[sr]) * 1e3, "o-", ms=3, lw=1.5, color=PALETTE[i],
                    label=f"$\\sigma_{{rel}}$ = {sr:g}")
    axs[0].set_xscale("log")
    style(axs[0], r"process noise $q$ [(m/s$^2$)$^2$/s]", r"mean MSE [$10^{-3}$ (m/s)$^2$]")
    axs[0].legend(fontsize=7, frameon=False)
    axs[1].plot(np.array(leads) * 1e3, np.array(lead_curve) * 1e3, "o-", ms=3, lw=1.5, color=PALETTE[0])
    style(axs[1], "output lead $t_\\ell$ [ms]", r"mean MSE [$10^{-3}$ (m/s)$^2$]")
    fig.tight_layout(); fig.savefig(os.path.join(FIG, "tuning_q.pdf")); plt.close(fig)

    # ---- IMU configuration: vibration is fed forward, so the only additive noise
    # left is the ADC's. Re-tune q and sigma_rel for it to keep the comparison fair.
    def imu_mse(extra):
        return float(np.mean([score(data[p], *run_core(
            data[p], base_cfg(plate, cell, data[p]["zero"], sigma_F=cell.sigma_F)
            | dict(use_imu=1, m_eff=sp.m_eff, out_lead_s=lead_best) | extra, use_acc=True))["mse"] for p in profiles]))
    igrid = {(q, sr): imu_mse(dict(q_jerk=q, sigma_rel=sr)) for q in qs for sr in srs}
    iq_best, isr_best = min(igrid, key=igrid.get)
    imu_tuned = dict(q_jerk=iq_best, sigma_rel=isr_best, out_lead_s=lead_best, use_imu=1, m_eff=sp.m_eff)
    print("imu tuned", imu_tuned)

    # ---- comparison table
    rows = []
    variants = [
        ("No filter (invert each sample)", lambda p: run_ema(data[p], plate, cell, 0.0)),
        (f"Force low-pass, $\\tau={tau_best*1e3:.0f}$\\,ms", lambda p: run_ema(data[p], plate, cell, tau_best)),
        ("EKF, additive noise only, no lead", lambda p: run_core(data[p], base_cfg(plate, cell, data[p]["zero"]) | dict(q_jerk=q_best, sigma_rel=0.0))),
        ("EKF tuned ($q$, $\\sigma_{rel}$, $t_\\ell$)", lambda p: run_core(data[p], base_cfg(plate, cell, data[p]["zero"]) | tuned)),
        ("EKF tuned + IMU feed-forward$^\\dagger$", lambda p: run_core(data[p], base_cfg(plate, cell, data[p]["zero"], sigma_F=cell.sigma_F) | imu_tuned, use_acc=True)),
    ]
    results = {}
    for label, fn in variants:
        r = {p: score(data[p], *fn(p)) for p in profiles}
        results[label] = r
        rows.append(label + " & " + " & ".join(
            f"{r[p]['mse']*1e3:.2f} & {r[p]['bias']*1e3:+.0f}" for p in profiles) + r" \\")
        print(f"{label:40s} " + "  ".join(f"{p}: mse={r[p]['mse']:.5f} bias={r[p]['bias']:+.4f} std={r[p]['std']:.4f}" for p in profiles))

    # ---- ideal-step response (ISO 17713-1 step metrics) without fan lag or turbulence
    sp0 = replace(sp, tau_fan=0.0, turb_int=0.0, plate_turb=0.0, shed_amp=0.0, vib_a=(0.0, 0.0))
    d0 = synthesize("step", sp0, plate, cell)
    t0, v0 = run_core(d0, base_cfg(plate, cell, d0["zero"]) | tuned | dict(out_lead_s=0.0))
    k = (t0 > 12.0) & (t0 < 14.0)
    tt, vv = t0[k] - 12.0, v0[k]
    t10 = tt[np.argmax(vv > 3 + 0.1 * 5)]; t63 = tt[np.argmax(vv > 3 + 0.632 * 5)]; t90 = tt[np.argmax(vv > 3 + 0.9 * 5)]
    overshoot = (vv.max() - 8.0) / 5.0 * 100
    print(f"ideal step 3->8: t10={t10*1e3:.0f} ms t63={t63*1e3:.0f} ms t90={t90*1e3:.0f} ms overshoot={overshoot:.1f} %")

    # ---- error budget: keep one noise source at a time, with the same tuned
    # filter (baseline sigma_F) in every row, so only the signal changes
    sigma_F_base = float(np.hypot(cell.sigma_F, vib_rms_N(sp.m_eff, sp)))

    def total_mse(spx):
        tot = 0.0
        for p in profiles:
            d = synthesize(p, spx, plate, cell)
            cfg = base_cfg(plate, cell, d["zero"], sigma_F=sigma_F_base) | tuned
            tot += score(d, *run_core(d, cfg))["mse"]
        return tot / len(profiles)
    quiet = replace(sp, turb_int=0.0, plate_turb=0.0, shed_amp=0.0, vib_a=(0.0, 0.0))
    budget = [
        ("All sources (baseline)", total_mse(sp)),
        ("Vortex-shedding drag fluctuation only", total_mse(replace(quiet, shed_amp=sp.shed_amp))),
        ("Plate-local turbulence only", total_mse(replace(quiet, plate_turb=sp.plate_turb))),
        ("Coherent tunnel turbulence only", total_mse(replace(quiet, turb_int=sp.turb_int))),
        ("Base vibration only (uncompensated)", total_mse(replace(quiet, vib_a=sp.vib_a))),
        ("ADC noise + wake and filter lag only", total_mse(quiet)),
        ("All sources, wake lag removed (reference)", total_mse(replace(sp, wake_lag=0.0))),
    ]
    budget_rows = [f"{lab} & {m*1e3:.2f} & {np.sqrt(m)*1e3:.0f} \\\\" for lab, m in budget]
    for lab, m in budget:
        print(f"budget {lab:42s} mse={m:.5f} rmse={np.sqrt(m):.4f}")

    with open(os.path.join(ROOT, "docs", "generated_sim.tex"), "w") as f:
        f.write("\\newcommand{\\simBudgetRows}{%\n" + "\n".join(budget_rows) + "\n}\n")
        f.write("% generated by tools/simulate.py - do not edit\n")
        f.write(f"\\newcommand{{\\simQbest}}{{{q_best}}}\n")
        f.write(f"\\newcommand{{\\simSrBest}}{{{sr_best:g}}}\n")
        f.write(f"\\newcommand{{\\simLeadBest}}{{{lead_best*1e3:.0f}}}\n")
        f.write(f"\\newcommand{{\\simEmaBest}}{{{min(ema_tot)*1e3:.2f}}}\n")
        f.write(f"\\newcommand{{\\simEkfBest}}{{{min(lead_curve)*1e3:.2f}}}\n")
        f.write(f"\\newcommand{{\\simTauBest}}{{{tau_best*1e3:.0f}}}\n")
        f.write(f"\\newcommand{{\\simTten}}{{{t10*1e3:.0f}}}\n")
        f.write(f"\\newcommand{{\\simTsixtythree}}{{{t63*1e3:.0f}}}\n")
        f.write(f"\\newcommand{{\\simTninety}}{{{t90*1e3:.0f}}}\n")
        f.write(f"\\newcommand{{\\simOvershoot}}{{{overshoot:.1f}}}\n")
        f.write(f"\\newcommand{{\\simDistConst}}{{{3.0*t63:.2f}}}\n")
        f.write("\\newcommand{\\simTableRows}{%\n" + "\n".join(rows) + "\n}\n")

    # ---- time-series figures
    best_cfg = lambda p: base_cfg(plate, cell, data[p]["zero"]) | tuned
    fig, axs = plt.subplots(4, 1, figsize=(7.0, 8.2))
    for ax, p in zip(axs, profiles):
        t_e, v_e = run_core(data[p], best_cfg(p))
        t_r, v_r = run_ema(data[p], plate, cell, 0.0)
        ax.plot(t_r, v_r, color="#c9c8c2", lw=0.6, label="raw inversion")
        ax.plot(data[p]["t"], data[p]["v_true"], color=INK2, lw=1.2, label="ground truth")
        ax.plot(t_e, v_e, color=PALETTE[0], lw=1.0, label="EKF output (200 Hz)")
        style(ax, None, "$v$ [m/s]")
        ax.set_title(f"{p} profile   MSE = {score(data[p], t_e, v_e)['mse']*1e3:.2f}e-3 (m/s)$^2$",
                     fontsize=8, color=INK2, loc="left")
    axs[0].legend(fontsize=7, frameon=False, ncol=1, loc="center right")
    axs[-1].set_xlabel("time [s]", fontsize=9)
    fig.tight_layout(); fig.savefig(os.path.join(FIG, "sim_profiles.pdf")); plt.close(fig)

    fig, axs = plt.subplots(1, 2, figsize=(7.0, 2.4))
    p = "step"
    t_e, v_e = run_core(data[p], best_cfg(p))
    t_l, v_l = run_ema(data[p], plate, cell, tau_best)
    for ax, (a, b) in zip(axs, [(11.5, 13.5), (26.5, 28.5)]):
        ax.plot(data[p]["t"], data[p]["v_true"], color=INK2, lw=1.2, label="ground truth")
        ax.plot(t_l, v_l, color=PALETTE[1], lw=1.0, label=f"low-pass {tau_best*1e3:.0f} ms")
        ax.plot(t_e, v_e, color=PALETTE[0], lw=1.0, label="EKF")
        ax.set_xlim(a, b)
        style(ax, "time [s]", "$v$ [m/s]")
    axs[0].legend(fontsize=7, frameon=False)
    fig.tight_layout(); fig.savefig(os.path.join(FIG, "sim_step_zoom.pdf")); plt.close(fig)
    print("q_best", q_best, "tau_best", tau_best)

    # ---- load-cell capacity study on the low-speed profile. The bridge-voltage
    # noise is the same, so a smaller cell has proportionally less force noise.
    # The EKF is given the total sigma_F (ADC + vibration) for each cell.
    cell_rows = []
    for label, cap_kg in [("5\\,kg (kit TAL220B)", 5.0), ("\\textbf{1\\,kg (secured)}", 1.0), ("500\\,g", 0.5)]:
        cell_c = LoadCell(capacity_N=cap_kg * 9.80665)
        spc = params_for(plate, cell_c, sp)
        fn_cell = spc.fn
        d = synthesize("low", spc, plate, cell_c)
        sF = float(np.hypot(cell_c.sigma_F, vib_rms_N(spc.m_eff, spc)))
        cfg = base_cfg(plate, cell_c, d["zero"]) | tuned | dict(sigma_F=sF)
        t_o, v_o = run_core(d, cfg)
        tr = np.interp(t_o, d["t"], d["v_true"])
        lv = []
        for lev in (0.0, 0.5, 1.0, 2.0):
            mk = np.abs(tr - lev) < 0.02
            e = v_o[mk] - tr[mk]
            lv.append(f"{np.mean(e)*1e3:+.0f}/{np.sqrt(np.mean(e**2))*1e3:.0f}")
        # lowest speed whose force equals the ADC noise in a 5 Hz bandwidth
        vmin = np.sqrt(cell_c.sigma_F * np.sqrt(10 / cell_c.fs) / (0.5 * 1.2 * plate.Cd * plate.area))
        mse = score(d, t_o, v_o)["mse"]
        cell_rows.append(f"{label} & {fn_cell:.0f} & {cell_c.sigma_F*1e3:.2f} & {vmin:.2f} & " + " & ".join(lv) + f" & {mse*1e3:.2f} \\\\")
        print(f"cell {cap_kg} kg: sigma_F={cell_c.sigma_F*1e3:.2f} mN v_min={vmin:.2f} " + " ".join(lv) + f" mse={mse:.5f}")
    with open(os.path.join(ROOT, "docs", "generated_sim.tex"), "a") as f:
        f.write("\\newcommand{\\simCellRows}{%\n" + "\n".join(cell_rows) + "\n}\n")

    # ---- disc-size study (1 kg cell, ~300 mm section)
    C = TUNNEL_SECTION ** 2
    disk_rows = []
    for D in (0.070, 0.080, 0.090, 0.100, 0.120):
        pl = Plate(D=D)
        spd = params_for(pl, cell, sp)
        mses = {}
        for p in profiles:
            d = synthesize(p, spd, pl, cell)
            sF = float(np.hypot(cell.sigma_F, vib_rms_N(spd.m_eff, spd)))
            mses[p] = score(d, *run_core(d, base_cfg(pl, cell, d["zero"], sigma_F=sF) | tuned))["mse"]
        vmin = np.sqrt(cell.sigma_F * np.sqrt(10 / cell.fs) / (0.5 * RHO_STD * pl.Cd * pl.area))
        mean = float(np.mean(list(mses.values())))
        name = f"\\textbf{{{D*1e3:.0f}}}" if abs(D - plate.D) < 1e-6 else f"{D*1e3:.0f}"
        disk_rows.append(f"{name} & {pl.area/C*100:.1f} & +{(maskell_factor(pl, C)-1)*100:.0f} & {pl.force(10)*1e3:.0f} & "
                         f"{vmin:.2f} & {spd.fn:.0f} & {mses['step']*1e3:.2f} & {mses['low']*1e3:.2f} & {mean*1e3:.2f} \\\\")
        print(f"disk {D*1e3:.0f} mm: S/C={pl.area/C*100:.1f}% mean={mean:.5f} low={mses['low']:.5f}")
    with open(os.path.join(ROOT, "docs", "generated_sim.tex"), "a") as f:
        f.write("\\newcommand{\\simDiskRows}{%\n" + "\n".join(disk_rows) + "\n}\n")


if __name__ == "__main__":
    main()
