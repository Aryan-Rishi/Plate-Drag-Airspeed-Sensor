#!/usr/bin/env python3
"""Plot the bare-wire characterisation data recorded with hotwire_logger.py.

Reads the CSV files and gzipped scope captures in this folder and writes the
figures to plots/. The fitted R0 and dR/dP values appear in the legend of
r_vs_p_sweep2.png, and the 10 ohm step time constant is printed at the end.

Usage (needs matplotlib, runs from any directory):
  python plot_measurements.py
"""

import csv
import gzip
import math
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt

HERE = Path(__file__).parent
OUT = HERE / "plots"
R_SHUNT = 10.6  # measured value of the nominal 10 ohm shunt R12, as used when logging

# Series colours, then text and background greys
BLUE, ORANGE = "#2a78d6", "#eb6834"
INK, INK2, MUTED = "#0b0b0b", "#52514e", "#8a8984"
SURFACE, GRID = "#fcfcfb", "#e6e5e1"

plt.rcParams.update({
    "figure.facecolor": SURFACE, "axes.facecolor": SURFACE, "savefig.facecolor": SURFACE,
    "axes.edgecolor": MUTED, "axes.labelcolor": INK2, "text.color": INK,
    "xtick.color": INK2, "ytick.color": INK2, "axes.grid": True, "grid.color": GRID,
    "grid.linewidth": 0.8, "axes.spines.top": False, "axes.spines.right": False,
    "axes.titlesize": 12, "axes.titleweight": "bold", "axes.titlelocation": "left",
    "font.size": 10, "lines.linewidth": 1.5, "lines.markersize": 7,
    "legend.frameon": False, "legend.labelcolor": INK2,
})


# ---------------------------------------------------------------- loading

def open_text(path):
    return (gzip.open if str(path).endswith(".gz") else open)(path, "rt")


def read_rows(path):
    """CSV rows as dicts, skipping the '#' header lines the logger writes."""
    with open_text(path) as f:
        return list(csv.DictReader(l for l in f if not l.startswith("#")))


def read_capture(path, bin_size=50):
    """Load a scope capture, averaged over bins of bin_size samples.

    Returns a dict of lists: t (ms), ch1 and ch2 (V), and clipped, which is True
    where any raw CH1 sample in the bin is at the record's minimum or maximum.
    """
    with open_text(path) as f:
        r = csv.reader(l for l in f if not l.startswith("#"))
        next(r)
        t, a, b = [], [], []
        for row in r:
            t.append(float(row[0])); a.append(float(row[1])); b.append(float(row[2]))
    lo1, hi1 = min(a), max(a)
    out = {"t": [], "ch1": [], "ch2": [], "clipped": []}
    for k in range(0, len(t) - bin_size + 1, bin_size):
        sa, sb = a[k:k + bin_size], b[k:k + bin_size]
        out["t"].append(t[k + bin_size // 2] * 1e3)
        out["ch1"].append(sum(sa) / bin_size)
        out["ch2"].append(sum(sb) / bin_size)
        # CH1 samples sitting at the extreme codes mean the trace ran off screen
        out["clipped"].append(any(x <= lo1 + 1e-6 or x >= hi1 - 1e-6 for x in sa))
    return out


def linfit(x, y):
    """Least-squares straight line; returns (intercept, slope)."""
    n = len(x); mx = sum(x) / n; my = sum(y) / n
    b = sum((u - mx) * (v - my) for u, v in zip(x, y)) / sum((u - mx) ** 2 for u in x)
    return my - b * mx, b


def fit_tau(t, v, t_start, t_end):
    """Fit v = v_inf + A exp(-(t - t_start)/tau) between t_start and t_end.

    v_inf is the mean of the last 10 % of the window. tau comes from a straight-line
    fit to log|v - v_inf|, using only points more than 5 % of the initial step from
    v_inf so that noise around the final value does not bend the fit.
    """
    seg = [(tt, vv) for tt, vv in zip(t, v) if t_start <= tt <= t_end]
    v_inf = sum(vv for _, vv in seg[-len(seg) // 10:]) / (len(seg) // 10)
    pts = [(tt, math.log(abs(vv - v_inf))) for tt, vv in seg
           if abs(vv - v_inf) > 0.05 * abs(seg[0][1] - v_inf)]
    _, slope = linfit([p[0] for p in pts], [p[1] for p in pts])
    return -1 / slope, v_inf


def save(fig, name):
    OUT.mkdir(exist_ok=True)
    fig.tight_layout()
    fig.savefig(OUT / name, dpi=150)
    plt.close(fig)
    print(f"  plots/{name}")


# ---------------------------------------------------------------- figures

def fig_r_vs_p():
    """Self-heating sweep: the straight-line fit of R against P gives R0 at P = 0 and dR/dP."""
    rows = read_rows(HERE / "r0_sweep_2.csv")
    P = [float(r["p_dut_W_mean"]) * 1e3 for r in rows]
    R = [float(r["r_dut_ohm_mean"]) for r in rows]
    Rs = [float(r["r_dut_ohm_std"]) for r in rows]
    I = [float(r["i_dut_A_mean"]) for r in rows]
    V1 = [float(r["v_ch_high_mean"]) for r in rows]
    V2 = [float(r["v_ch_low_mean"]) for r in rows]
    D = [float(r["dmm_reading_mean"]) for r in rows]
    # The sweep used --low-from-dmm, so the low side already comes from the DMM but
    # CH1 is uncorrected. CH2 and the DMM measure the same node, so a straight-line
    # fit of (CH2 - DMM) against voltage gives the scope's offset and gain error.
    # Assuming CH1 errs in the same way, subtract that error from CH1 and recompute R.
    off, gain = linfit(D, [v2 - d for v2, d in zip(V2, D)])
    Rc = [((v1 - (off + gain * v1)) - d) / i for v1, d, i in zip(V1, D, I)]

    fig, ax = plt.subplots(figsize=(7.5, 4.6))
    x_line = [0, max(P) * 1.05]
    for y, color, marker, name in ((R, BLUE, "o", "Measured"), (Rc, ORANGE, "s", "Scope-error corrected")):
        r0, slope = linfit(P, y)
        ax.plot(x_line, [r0 + slope * x for x in x_line], color=color, lw=1.5, ls="--", alpha=0.8)
        ax.errorbar(P, y, yerr=Rs if y is R else None, fmt=marker, color=color, mec=SURFACE,
                    mew=1.5, capsize=3, label=f"{name}: R₀ = {r0:.3f} Ω, {slope*1e3:.1f} mΩ/mW")
        ax.plot([0], [r0], marker=marker, mfc=SURFACE, mec=color, mew=2, ms=8)  # R0 at P = 0
    for p, r, i in zip(P, R, I):
        ax.annotate(f"{i*1e3:.0f} mA", (p, r), xytext=(8, -12), textcoords="offset points",
                    color=MUTED, fontsize=8)
    ax.set_xlim(left=-0.8)
    ax.annotate("open markers at P = 0: extrapolated R₀", (0.98, 0.03), xycoords="axes fraction",
                ha="right", color=MUTED, fontsize=8)
    ax.set_ylim(bottom=min(R) - 0.03)
    ax.set_xlabel("Power dissipated in wire, P (mW)")
    ax.set_ylabel("Wire resistance, R (Ω)")
    ax.set_title("Nichrome wire self-heating: R vs P (sweep 2)")
    ax.legend(loc="upper left", fontsize=9)
    save(fig, "r_vs_p_sweep2.png")


def fig_sweep_history():
    # Both sweeps on one x axis in measurement order, with a one-point gap between them
    fig, ax = plt.subplots(figsize=(8, 4.4))
    n = 0
    ticks, labels = [], []
    for path, color, name in (("r0_sweep.csv", BLUE, "Sweep 1"), ("r0_sweep_2.csv", ORANGE, "Sweep 2")):
        rows = read_rows(HERE / path)
        xs = list(range(n, n + len(rows)))
        ax.plot(xs, [float(r["r_dut_ohm_mean"]) for r in rows], "-o", color=color,
                mec=SURFACE, mew=1.5, label=name)
        ticks += xs; labels += [r["label"].replace("_", "\n") for r in rows]
        n += len(rows) + 1
    # Between the 30 mA and 45 mA points of sweep 1, where R dropped by about 4.6 ohm
    ax.axvline(2.5, color=MUTED, lw=1, ls=":")
    ax.annotate("~130 mA excursion\n+ probe slip", (2.5, 10.2), xytext=(6, 0),
                textcoords="offset points", color=INK2, fontsize=9, va="center")
    ax.set_xticks(ticks, labels, fontsize=8)
    ax.set_ylabel("Wire resistance between probes (Ω)")
    ax.set_title("R at each point, in measurement order")
    ax.legend(loc="upper right")
    save(fig, "sweep_history.png")


def fig_scope_error():
    """DC error of scope CH2 against the DMM, which read the same node in both sweeps."""
    fig, ax = plt.subplots(figsize=(6.5, 4.2))
    D, E = [], []
    for path in ("r0_sweep.csv", "r0_sweep_2.csv"):
        for r in read_rows(HERE / path):
            D.append(float(r["dmm_reading_mean"]))
            E.append((float(r["v_ch_low_mean"]) - float(r["dmm_reading_mean"])) * 1e3)
    off, gain = linfit(D, E)
    xs = [0, max(D) * 1.05]
    ax.plot(xs, [off + gain * x for x in xs], color=BLUE, ls="--", lw=1.5)
    ax.plot(D, E, "o", color=BLUE, mec=SURFACE, mew=1.5)
    ax.axhline(0, color=MUTED, lw=1)
    # gain is in mV per V, so /10 gives percent
    ax.annotate(f"fit: offset {off:+.2f} mV, gain error {gain/10:+.2f} %", (0.97, 0.06),
                xycoords="axes fraction", ha="right", color=INK2, fontsize=9)
    ax.set_xlabel("Shunt voltage, DMM (V)")
    ax.set_ylabel("Scope CH2 − DMM (mV)")
    ax.set_title("Scope CH2 DC error against the DMM")
    save(fig, "scope_ch2_error.png")


def fig_step_resistor():
    """Step test with a fixed 10 ohm resistor in place of the wire.

    The resistor has no thermal time constant of its own, so the tau found here
    comes from the test circuit and supply rather than the DUT.
    """
    c = read_capture(HERE / "step_test_10ohm.csv.gz")
    # CH2 is the top of the shunt, so CH2 / R_SHUNT is the DUT current
    i_ma = [v / R_SHUNT * 1e3 for v in c["ch2"]]
    tau, _ = fit_tau(c["t"], i_ma, 0.2, 90)
    fig, ax = plt.subplots(figsize=(7.5, 4.2))
    ax.plot(c["t"], i_ma, color=BLUE, lw=1.5)
    ax.axvline(0, color=MUTED, lw=1, ls=":")
    ax.annotate(f"τ ≈ {tau:.1f} ms with a plain 10 Ω resistor\n→ circuit/supply response, not the DUT",
                # point on the trace nearest t = tau
                (tau, i_ma[min(range(len(c['t'])), key=lambda k: abs(c['t'][k] - tau))]),
                xytext=(20, -40), textcoords="offset points", color=INK2, fontsize=9,
                arrowprops=dict(arrowstyle="-", color=MUTED, lw=1))
    ax.set_xlabel("Time from trigger (ms)")
    ax.set_ylabel("DUT current, CH2 / R_shunt (mA)")
    ax.set_title("Step response with 10 Ω resistor DUT")
    save(fig, "step_10ohm_resistor.png")
    return tau


def fig_step_hotwire():
    c = read_capture(HERE / "step_hotwire_2.csv.gz")
    t, I, R = [], [], []
    for tt, v1, v2, clip in zip(c["t"], c["ch1"], c["ch2"], c["clipped"]):
        if clip:  # CH1 may have been off screen, so V and R can't be trusted
            continue
        i = v2 / R_SHUNT
        t.append(tt); I.append(i * 1e3); R.append((v1 - v2) / i)
    fig, (a1, a2) = plt.subplots(2, 1, figsize=(7.5, 5.6), sharex=True)
    a1.plot(t, I, ".", color=BLUE, ms=1.5)
    a1.set_ylabel("Current (mA)")
    a1.set_title("Hot-wire step (capture 2) — CH1-clipped samples removed")
    a2.plot(t, R, ".", color=ORANGE, ms=1.5)
    a2.set_ylabel("Wire R (Ω)")
    a2.set_xlabel("Time from trigger (ms)")
    for a in (a1, a2):
        a.axvline(0, color=MUTED, lw=1, ls=":")
    a2.annotate("Contacts unstable at this point —\nR levels not trustworthy", (0.98, 0.08),
                xycoords="axes fraction", ha="right", color=INK2, fontsize=9)
    save(fig, "step_hotwire_2.png")


def fig_contact_instability():
    fig, ax = plt.subplots(figsize=(7.5, 4.2))
    for path, color, name in (("ohms_r0_1.csv", BLUE, "Run 1"), ("ohms_r0_2.csv", ORANGE, "Run 2")):
        # drop the 9.9E+37 readings the DMM logs while a lead is off the wire
        rows = [r for r in read_rows(HERE / path) if float(r["r_ohm"]) < 1e30]
        ax.plot([float(r["t_s"]) for r in rows], [float(r["r_ohm"]) for r in rows], "-o",
                color=color, ms=4, mec=SURFACE, mew=1, label=name)
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("2-wire resistance (Ω)")
    ax.set_title("Hand-held 2-wire R₀ attempts — contact resistance dominates")
    ax.legend()
    save(fig, "ohms_2wire_instability.png")


if __name__ == "__main__":
    print("Writing:")
    fig_r_vs_p()
    fig_sweep_history()
    fig_scope_error()
    tau = fig_step_resistor()
    fig_step_hotwire()
    fig_contact_instability()
    print(f"10 ohm step tau = {tau:.2f} ms")
