"""
calibrate.py - turn calibration logs into firmware/include/calibration.h.

Each fitting step updates tools/cal_state.json; `write` then regenerates the
header (and docs/calibration.json) from that file.

  static    dead weights hung on the plate centre over a pulley (or the rig
            tilted 90 deg). CSV with columns mass_g,log_file
            -> newton_per_count and the linearity residual
  thermal   fan-off log while the structure warms or cools
            -> zero_tc [counts/degC] and T_ref
  wind      raw log from logger.py plus a ground-truth CSV (host_t,v) recorded
            at the same time -> lag, c2, c1 and the noise model, then replays
            the firmware estimator on the log to tune q_jerk and out_lead_s
  holds     fallback when there is no time-aligned ground truth: steady holds
            read off the tunnel display
  logger    fit c2, c1 from a Wind Tunnel Logger run
            (<name>_student.csv and <name>_vdas.csv)
  write     -> firmware/include/calibration.h and docs/calibration.json
  selftest  synthetic end-to-end check, no hardware (needs scipy and the
            C core built with `make -C tests`)

  python tools/calibrate.py logger run_student.csv run_vdas.csv
  python tools/calibrate.py write
"""
import argparse
import csv
import json
import os
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.join(HERE, "..")
STATE = os.path.join(HERE, "cal_state.json")
HEADER = os.path.join(ROOT, "firmware", "include", "calibration.h")
G = 9.80665

# Fallbacks for any key missing from cal_state.json: the 100 g bench gain and
# the theoretical c2 of the 80 mm disc (Cd 1.17, rho 1.20).
DEFAULTS = dict(
    cal_id="bench-gain-1kg-D80", newton_per_count=-8.8742e-06, zero_counts=0.0, zero_tc=0.0,
    T_ref=22.0, c2=3.5286e-03, c1=0.0, rho_cal=1.20, use_measured_rho=0, rho_fixed=1.20,
    use_imu=0, m_eff=0.033, notch_hz=0.0, notch_q=2.0, sigma_F=4.4e-03, sigma_rel=0.0,
    q_jerk=3.0, tau_a=1.0, v_floor=0.1, gate_sigma=6.0, out_lead_s=0.02, v_deadband=0.0,
    out_delay_s=0.2, out_tau_s=0.3,
)


# ------------------------------------------------------------------ io
def load_state():
    st = dict(DEFAULTS)
    if os.path.exists(STATE):
        with open(STATE) as f:
            st.update(json.load(f))
    return st


def save_state(st):
    with open(STATE, "w") as f:
        json.dump(st, f, indent=2)


def read_log(path):
    """Parse a logger.py CSV into numpy arrays, one per line kind.

    Firmware raw-mode lines, after the host time logger.py puts in front:
      R,t_us,counts[,acc_mm_s2]
      V,t_us,v,F_mN
      E,t_us,T_struct,T_mcp,T_lps,p_Pa,RH,rho   (rho is not kept)
    Also returns t (host clock), counts and acc [m/s^2] from the R lines.
    """
    R, V, E = [], [], []
    with open(path) as f:
        next(f)
        for line in f:
            p = line.strip().split(",")
            if len(p) < 3:
                continue
            k = p[1]
            try:
                if k == "R":
                    acc = float(p[4]) if len(p) > 4 and p[4] else np.nan
                    R.append([float(p[0]), float(p[2]), float(p[3]), acc])
                elif k == "V":
                    V.append([float(p[0]), float(p[2]), float(p[3]), float(p[4])])
                elif k == "E":
                    E.append([float(x) for x in [p[0]] + p[2:8]])
            except (ValueError, IndexError):
                continue
    R, V, E = (np.array(x) if x else np.zeros((0, 4)) for x in (R, V, E))
    out = dict(R=R, V=V, E=E)
    if len(R):
        out["t"] = host_time_from_device(R[:, 0], R[:, 1])
        out["counts"] = R[:, 2]
        out["acc"] = R[:, 3] * 1e-3
    return out


def host_time_from_device(host_t, dev_us):
    """Map the device microsecond counter onto the host clock.

    The 32-bit counter is unwrapped, then host = a + b*dev is fitted and shifted
    down to the lower envelope of the residuals: USB latency only ever delays a
    line, so the earliest arrivals are the best estimate of the true time.
    """
    d = np.unwrap(dev_us * 2 * np.pi / 2 ** 32) * 2 ** 32 / (2 * np.pi) * 1e-6
    b, a = np.polyfit(d, host_t, 1)
    resid = host_t - (a + b * d)
    a += np.percentile(resid, 2)
    return a + b * d


def read_truth(path, tcol="host_t", vcol="v"):
    with open(path) as f:
        rows = list(csv.DictReader(f))
    t = np.array([float(r[tcol]) for r in rows])
    v = np.array([float(r[vcol]) for r in rows])
    return t, v


# ------------------------------------------------------------------ steps
def fit_static(rows, st):
    """rows: list of (mass_g, mean_counts). Linear fit counts = z + k*F."""
    m = np.array([r[0] for r in rows]) * 1e-3
    c = np.array([r[1] for r in rows])
    F = m * G
    k, z = np.polyfit(F, c, 1)
    resid_N = (c - (z + k * F)) / k
    st["newton_per_count"] = float(1.0 / k)
    st["static_nonlin_N_max"] = float(np.max(np.abs(resid_N)))
    print(f"newton_per_count = {1/k:.5e} N/count   max residual {np.max(np.abs(resid_N))*1e3:.2f} mN")
    return st


def fit_thermal(log, st):
    E = log["E"]
    t_e, T = E[:, 0], E[:, 2]               # T_struct: sensor on the pillar
    # 1 s moving mean of the counts, sampled at the E-line times
    c = np.interp(t_e, log["t"], np.convolve(log["counts"], np.ones(320) / 320, "same"))
    tc, z0 = np.polyfit(T - T.mean(), c, 1)
    st["zero_tc"] = float(tc)
    st["T_ref"] = float(T.mean())
    st["zero_counts"] = float(z0)
    print(f"zero_tc = {tc:.2f} counts/degC  ({tc*st['newton_per_count']*1e3:.3f} mN/degC) at T_ref={T.mean():.2f}")
    return st


def wind_fit(t, counts, t_gt, v_gt, st, tare_seconds=3.0, rho_cal=None, max_lag=0.3):
    """Estimate the lag to the ground truth, then least-squares F = c2 v|v| + c1 v.

    The run must start with the fan off for `tare_seconds`.
    """
    tare = np.median(counts[t < t[0] + tare_seconds])
    F = (counts - tare) * st["newton_per_count"]

    # resample both on a common 200 Hz grid
    tg = np.arange(max(t[0], t_gt[0]) + 1, min(t[-1], t_gt[-1]) - 1, 1 / 200)
    Fg = np.interp(tg, t, F)

    # Lag: cross-correlate the derivatives of signed sqrt(F) and v, which are
    # both roughly linear in v. 40 samples = 0.2 s smoothing.
    def sm(x):
        return np.convolve(x, np.ones(40) / 40, "same")

    s = sm(np.sign(Fg) * np.sqrt(np.abs(Fg)))
    best = (None, -np.inf)
    for lag in np.arange(-max_lag, max_lag, 0.005):
        vg = sm(np.interp(tg + lag, t_gt, v_gt))
        r = np.corrcoef(np.diff(s)[50:-50], np.diff(vg)[50:-50])[0, 1]
        if r > best[1]:
            best = (lag, r)
    lag = best[0]
    vg = np.interp(tg + lag, t_gt, v_gt)

    # low-pass both (0.5 s) so shedding noise does not bias the fit
    n_lp = 100
    ker = np.ones(n_lp) / n_lp
    Fs, vs = np.convolve(Fg, ker, "valid"), np.convolve(vg, ker, "valid")
    A = np.column_stack([vs * np.abs(vs), vs])
    (c2, c1), *_ = np.linalg.lstsq(A, Fs, rcond=None)
    Fpred = c2 * vg * np.abs(vg) + c1 * vg
    resid = Fg - Fpred

    # Noise model var = sigma_F^2 + (sigma_rel F)^2: regress the residual
    # variance in 64-sample blocks on F^2. sigma_F comes out of the tunnel data,
    # so it includes fan vibration as well as the ADC noise.
    nblk = 64
    nb = len(resid) // nblk
    var_b = resid[:nb * nblk].reshape(nb, nblk).var(axis=1)
    F2_b = (Fpred[:nb * nblk].reshape(nb, nblk).mean(axis=1)) ** 2
    slope, icpt = np.polyfit(F2_b, var_b, 1)
    sigma_rel = float(np.sqrt(max(slope, 1e-6)))
    sigma_F = float(np.sqrt(max(icpt, 1e-10)))
    st["sigma_F"] = sigma_F

    st.update(c2=float(c2), c1=float(c1), zero_counts=float(tare), sigma_rel=sigma_rel,
              gt_lag_s=float(lag), rho_cal=float(rho_cal or st["rho_cal"]))
    Cd_A = 2 * c2 / st["rho_cal"]
    print(f"lag(ground truth vs sensor) = {lag*1e3:.0f} ms   corr={best[1]:.3f}")
    print(f"c2 = {c2:.5e} N s^2/m^2  (Cd*A = {Cd_A*1e4:.2f} cm^2)   c1 = {c1:.3e} N s/m")
    print(f"noise model: sigma_F = {sigma_F*1e3:.2f} mN (per sample)   sigma_rel = {sigma_rel:.3f}")
    return st, dict(tg=tg, vg=vg, Fg=Fg)


def find_holds(t, F, min_hold=8.0, settle=2.0):
    """Steady stretches of the force.

    A 1 s window of the 1 s moving mean counts as steady when its spread is
    under 1 mN or 3 % of the level. Consecutive steady windows are merged and
    the first `settle` seconds of each hold are dropped.
    Returns [(t0, t1, mean_F, std_F)].
    """
    fs = 1.0 / np.median(np.diff(t))
    n = max(int(fs), 1)
    Fs = np.convolve(F, np.ones(n) / n, "same")
    steady = []
    for i in range(0, len(F) - n, n):
        w = Fs[i:i + n]
        steady.append((t[i], t[i + n - 1], np.ptp(w) < max(1e-3, 0.03 * abs(w.mean()))))
    holds, cur = [], None
    for a, b, ok in steady:
        if ok and cur is None:
            cur = [a, b]
        elif ok:
            cur[1] = b
        elif cur is not None:
            holds.append(cur)
            cur = None
    if cur is not None:
        holds.append(cur)
    out = []
    for a, b in holds:
        if b - a < min_hold:
            continue
        m = (t >= a + settle) & (t <= b)
        out.append((a + settle, b, float(F[m].mean()), float(F[m].std())))
    return out


def holds_fit(t, counts, speeds, st, tare_seconds=3.0, min_hold=8.0):
    """Calibrate from steady holds whose speeds were read off the tunnel display.

    No time-aligned ground truth is needed. The run must start with the fan off
    for the tare, then hold the listed speeds in that order.
    """
    tare = np.median(counts[t < t[0] + tare_seconds])
    F = (counts - tare) * st["newton_per_count"]
    holds = find_holds(t, F, min_hold)
    print(f"found {len(holds)} steady holds (>= {min_hold:.0f} s):")
    for i, (a, b, m, sd) in enumerate(holds):
        print(f"  {i+1:2d}: t={a - t[0]:7.1f}-{b - t[0]:7.1f} s  F={m*1e3:8.2f} mN  sd={sd*1e3:5.2f} mN"
              f"  (theory v={np.sqrt(max(m, 0) / st['c2']):.2f} m/s)")
    if len(holds) != len(speeds):
        raise SystemExit(f"{len(holds)} holds found but {len(speeds)} speeds given - pass --min-hold, or "
                         "give one speed per hold listed above (in order)")
    v = np.array(speeds, float)
    Fm = np.array([h[2] for h in holds])
    k = v > 0
    A = np.column_stack([v[k] ** 2, v[k]])
    (c2, c1), *_ = np.linalg.lstsq(A, Fm[k], rcond=None)
    vfit = (-c1 + np.sqrt(np.maximum(c1 ** 2 + 4 * c2 * np.maximum(Fm, 0), 0))) / (2 * c2)
    for vi, Fi, vf in zip(v, Fm, vfit):
        print(f"  v_ref={vi:5.2f}  F={Fi*1e3:8.2f} mN  -> model {vf:5.2f} m/s  (error {vf - vi:+.3f})")
    zero_holds = [h for h, vi in zip(holds, v) if vi == 0]
    if zero_holds:
        st["sigma_F_rest"] = float(np.mean([h[3] for h in zero_holds]))
    st.update(c2=float(c2), c1=float(c1), zero_counts=float(tare))
    print(f"c2 = {c2:.5e} N s^2/m^2 (Cd*A = {2*c2/st['rho_cal']*1e4:.2f} cm^2, theory 58.8)   c1 = {c1:.3e} N s/m")
    return st


def logger_fit(student_csv, vdas_csv, st, min_hold=6.0, windows=None):
    """Calibrate from a Wind Tunnel Logger run (<name>_student.csv + <name>_vdas.csv).

    The logger records our streamed speed and the VDAS reference (about 4 Hz,
    whole pascals of dynamic pressure). Our speed was computed with the c2, c1
    in st (the values flashed at the time), so c2*v|v| + c1*v gives back the
    measured force. On steady holds of the reference we then fit
    F = c2*v_ref^2 + c1*v_ref.

    `windows` = [(t0, t1), ...], in seconds from the first reference sample,
    replaces the automatic hold finder, which tends to merge short ramps into
    holds on the coarse VDAS signal. Also reports the time shift between our
    stream and the reference; a positive shift is added to out_lead_s.
    """
    def cols(path):
        with open(path, newline="", encoding="utf-8") as f:
            r = [row for row in csv.DictReader(f) if row.get("value_raw_mps", "") not in ("", None)]
        return (np.array([float(x["timestamp_epoch"]) for x in r]),
                np.array([float(x["value_raw_mps"]) for x in r]))

    ts, vs = cols(student_csv)
    tg, vg = cols(vdas_csv)
    c2u, c1u = st["c2"], st["c1"]
    Fs = c2u * vs * np.abs(vs) + c1u * vs

    # steady holds on the reference: trailing 2 s windows with spread < 0.25 m/s + 3 %
    holds, cur = [], None
    for i in range(len(tg)):
        w = (tg >= tg[i] - 2.0) & (tg <= tg[i])
        ok = w.sum() >= 5 and np.ptp(vg[w]) < 0.25 + 0.03 * vg[w].mean()
        if ok and cur is None:
            cur = [tg[i] - 2.0, tg[i]]
        elif ok:
            cur[1] = tg[i]
        elif cur is not None:
            holds.append(cur)
            cur = None
    if cur is not None:
        holds.append(cur)
    if windows:
        holds = [(tg[0] + a - 2.0, tg[0] + b) for a, b in windows]   # the loop below adds the 2 s back
        min_hold = 0.0

    rows = []
    for a0, a1 in holds:
        if a1 - a0 < min_hold:
            continue
        a0 += 2.0                                       # let the fan and the wake settle
        mg = (tg >= a0) & (tg <= a1)
        ms = (ts >= a0) & (ts <= a1)
        if mg.sum() < 5 or ms.sum() < 50:
            continue
        # rms of the reference = speed of the mean dynamic pressure (drag goes with v^2)
        rows.append((a0 - tg[0], a1 - tg[0], np.sqrt(np.mean(vg[mg] ** 2)), vs[ms].mean(), Fs[ms].mean()))
    print(f"{len(rows)} steady holds (>= {min_hold:.0f} s):")
    for a0, a1, g, v, F in rows:
        print(f"  t={a0:7.1f}-{a1:7.1f} s  truth {g:6.2f} m/s  ours {v:6.2f} m/s  F {F*1e3:8.2f} mN")

    R = np.array([r[2:] for r in rows])                 # columns: v_ref, v_ours, F
    k = R[:, 0] > 0.5
    if k.sum() < 2:
        raise SystemExit("need at least two non-zero holds")
    A = np.column_stack([R[k, 0] ** 2, R[k, 0]])
    (c2, c1), *_ = np.linalg.lstsq(A, R[k, 2], rcond=None)
    vfit = (-c1 + np.sqrt(c1 ** 2 + 4 * c2 * np.maximum(R[:, 2], 0))) / (2 * c2)
    print("  re-calibrated hold errors [m/s]:", np.round(vfit - R[:, 0], 3))

    # timing: MSE of the re-calibrated stream against the reference (>= 1.5 m/s) vs a time shift
    vn = (-c1 + np.sqrt(c1 ** 2 + 4 * c2 * np.maximum(Fs, 0))) / (2 * c2)
    sel = vg >= 1.5

    def mse(lag):
        return np.mean((np.interp(tg[sel] + lag, ts, vn) - vg[sel]) ** 2)

    lags = np.arange(-1.5, 0.5, 0.05)
    best = min(((lag, mse(lag)) for lag in lags), key=lambda x: x[1])
    mse_before = np.nanmean((np.interp(tg[sel], ts, vs) - vg[sel]) ** 2)
    print(f"c2 = {c2:.5e} (was {c2u:.5e}; Cd*A = {2*c2/st['rho_cal']*1e4:.2f} cm^2)   c1 = {c1:.3e}")
    print(f"MSE (truth >= 1.5 m/s): as recorded {mse_before:.4f}, re-calibrated {mse(0.0):.4f} (m/s)^2; "
          f"best shift {best[0]*1e3:+.0f} ms -> {best[1]:.4f}  (negative = the truth lags us)")
    st.update(c2=float(c2), c1=float(c1), gt_lag_s=float(best[0]))
    if best[0] > 0:
        st["out_lead_s"] = float(min(st.get("out_lead_s", 0.0) + best[0], 0.2))
    return st


def replay_tune(t, counts, t_gt, v_gt, st, acc=None):
    """Replay the firmware estimator (the C core, via ctypes) on a real log and
    grid-search q_jerk, out_lead_s and v_deadband for minimum MSE."""
    sys.path.insert(0, HERE)
    from simulate import CoreEstimator   # noqa: E402
    keys = ["newton_per_count", "zero_counts", "zero_tc", "T_ref", "c2", "c1", "rho_cal",
            "rho_fixed", "sigma_F", "sigma_rel", "tau_a", "v_floor", "gate_sigma"]
    base = {k: st[k] for k in keys}
    base["use_imu"] = int(acc is not None and st.get("use_imu", 0))
    base["m_eff"] = st["m_eff"]
    t_out = np.arange(t[0] + 1.0, t[-1], 1 / 200)
    # Score as the assessment does: our value against the ground truth at the
    # same wall-clock instant, with no lag removed. out_lead_s absorbs the lag.
    truth = np.interp(t_out, t_gt, v_gt)

    def run(q, lead, dband=0.0):
        e = CoreEstimator(**base, q_jerk=q, out_lead_s=lead, v_deadband=dband)
        out = np.empty_like(t_out)
        j = 0
        for i in range(len(t)):
            while j < len(t_out) and t_out[j] < t[i]:
                out[j] = e.out((t_out[j] - t[0]) * 1e6)
                j += 1
            e.push((t[i] - t[0]) * 1e6, int(counts[i]), None if acc is None else float(acc[i]))
        while j < len(t_out):
            out[j] = e.out((t_out[j] - t[0]) * 1e6)
            j += 1
        return float(np.mean((out - truth) ** 2))

    best = min(((run(q, L), q, L) for q in [1, 3, 10, 30, 100] for L in [0.0, 0.02, 0.04, 0.06]))
    # a dead-band only helps if the ground truth itself reads about 0 with the fan off
    db = min(((run(best[1], best[2], d), d) for d in [0.0, 0.05, 0.1, 0.15]))
    st.update(q_jerk=float(best[1]), out_lead_s=float(best[2]), v_deadband=float(db[1]), replay_mse=db[0])
    print(f"replay: best q_jerk={best[1]}  out_lead_s={best[2]}  v_deadband={db[1]}  MSE={db[0]:.5f} (m/s)^2")
    return st


# ------------------------------------------------------------------ output
def write_header(st):
    st = dict(DEFAULTS) | st
    st["cal_id"] = st.get("cal_id_override") or time.strftime("cal-%Y%m%d-%H%M")

    def f(x):
        return f"{x:.6e}f"

    lines = [
        "/*", " * calibration.h - GENERATED by tools/calibrate.py - do not edit by hand.",
        *[f" * {n}" for n in st.get("notes", [])], " */",
        "#ifndef CALIBRATION_H", "#define CALIBRATION_H", "",
        f'#define CAL_ID               "{st["cal_id"]}"',
    ]
    for key, macro in [("newton_per_count", "NEWTON_PER_COUNT"), ("zero_counts", "ZERO_COUNTS"),
                       ("zero_tc", "ZERO_TC"), ("T_ref", "T_REF"), ("c2", "C2"), ("c1", "C1"),
                       ("rho_cal", "RHO_CAL"), ("rho_fixed", "RHO_FIXED"), ("m_eff", "M_EFF"),
                       ("notch_hz", "NOTCH_HZ"), ("notch_q", "NOTCH_Q"), ("sigma_F", "SIGMA_F"),
                       ("sigma_rel", "SIGMA_REL"), ("q_jerk", "Q_JERK"), ("tau_a", "TAU_A"),
                       ("v_floor", "V_FLOOR"), ("gate_sigma", "GATE_SIGMA"), ("out_lead_s", "OUT_LEAD_S"),
                       ("v_deadband", "V_DEADBAND"), ("out_delay_s", "OUT_DELAY_S"), ("out_tau_s", "OUT_TAU_S")]:
        lines.append(f"#define CAL_{macro:<17s}{f(float(st[key]))}")
    lines.append(f"#define CAL_USE_MEASURED_RHO {int(st['use_measured_rho'])}")
    lines.append(f"#define CAL_USE_IMU          {int(st['use_imu'])}")
    lines += ["", "#endif", ""]
    with open(HEADER, "w") as fh:
        fh.write("\n".join(lines))
    with open(os.path.join(ROOT, "docs", "calibration.json"), "w") as fh:
        json.dump(st, fh, indent=2)
    print(f"wrote {HEADER}")


# ------------------------------------------------------------------ selftest
def selftest():
    """Synthetic data through the real pipeline: must recover c2 within 3 %."""
    sys.path.insert(0, HERE)
    import simulate as S
    from plate_model import Plate, LoadCell
    pl, cell, sp = Plate(), LoadCell(), S.SimParams()
    st = dict(DEFAULTS)
    st["newton_per_count"] = cell.newton_per_count
    # fan-off tare period followed by the ramp profile
    d = S.synthesize("ramp", sp, pl, cell)
    n0 = int(3 * cell.fs)
    counts = np.concatenate([np.full(n0, d["zero"]) + np.random.default_rng(0).normal(0, 200, n0), d["raw"]])
    t = 1000.0 + np.concatenate([np.arange(n0) / cell.fs, 3.0 + d["t_adc"]])
    lag_true = 0.05                       # ground-truth clock ahead of ours
    t_gt = np.concatenate([[1000.0, 1003.0 + lag_true - 1e-3], 1000.0 + 3.0 + d["t"] + lag_true])
    v_gt = np.concatenate([[0.0, 0.0], d["v_true"]])          # fan off during the tare
    st, _ = wind_fit(t, counts, t_gt, v_gt, st)
    true_c2 = 0.5 * 1.2 * pl.Cd * pl.area
    err = abs(st["c2"] - true_c2) / true_c2
    print(f"selftest: c2 error {err*100:.2f} %  (true {true_c2:.5e}),  lag {st['gt_lag_s']*1e3:.0f} ms (true ~{lag_true*1e3:.0f})")
    assert err < 0.03, "c2 not recovered"
    st = replay_tune(t, counts, t_gt, v_gt, st)
    assert st["replay_mse"] < 0.02, "replay MSE unexpectedly high"
    print("selftest passed")


# ------------------------------------------------------------------ cli
def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    s1 = sub.add_parser("static")
    s1.add_argument("table", help="CSV: mass_g,log_file")
    s2 = sub.add_parser("thermal")
    s2.add_argument("log")
    s3 = sub.add_parser("wind")
    s3.add_argument("log")
    s3.add_argument("truth")
    s3.add_argument("--tcol", default="host_t")
    s3.add_argument("--vcol", default="v")
    s3.add_argument("--rho", type=float, help="air density during the run (if ground truth used it)")
    s4 = sub.add_parser("holds", help="fallback: steady holds read off the tunnel display")
    s4.add_argument("log")
    s4.add_argument("--speeds", required=True,
                    help="comma-separated reference speeds of the holds, in order, e.g. 0,2,4,6,8,10,0")
    s4.add_argument("--min-hold", type=float, default=8.0)
    s5 = sub.add_parser("logger", help="calibrate from a Wind Tunnel Logger run")
    s5.add_argument("student_csv")
    s5.add_argument("vdas_csv")
    s5.add_argument("--min-hold", type=float, default=6.0)
    s5.add_argument("--windows", help="hand-picked steady windows, s from the first truth sample: 25-31,36-42,...")
    sub.add_parser("write")
    sub.add_parser("selftest")
    a = ap.parse_args()

    if a.cmd == "selftest":
        return selftest()
    st = load_state()
    if a.cmd == "static":
        rows = []
        with open(a.table) as f:
            for r in csv.DictReader(f):
                lg = read_log(os.path.join(os.path.dirname(a.table), r["log_file"]))
                rows.append((float(r["mass_g"]), float(np.median(lg["counts"]))))
        st = fit_static(rows, st)
    elif a.cmd == "thermal":
        st = fit_thermal(read_log(a.log), st)
    elif a.cmd == "wind":
        lg = read_log(a.log)
        t_gt, v_gt = read_truth(a.truth, a.tcol, a.vcol)
        st, _ = wind_fit(lg["t"], lg["counts"], t_gt, v_gt, st, rho_cal=a.rho)
        acc = lg["acc"] if np.isfinite(lg["acc"]).all() else None
        st = replay_tune(lg["t"], lg["counts"], t_gt, v_gt, st, acc)
    elif a.cmd == "holds":
        lg = read_log(a.log)
        st = holds_fit(lg["t"], lg["counts"], [float(x) for x in a.speeds.split(",")], st, min_hold=a.min_hold)
    elif a.cmd == "logger":
        win = [tuple(float(x) for x in w.split("-")) for w in a.windows.split(",")] if a.windows else None
        st = logger_fit(a.student_csv, a.vdas_csv, st, a.min_hold, win)
    elif a.cmd == "write":
        write_header(st)
        return
    save_state(st)


if __name__ == "__main__":
    main()
