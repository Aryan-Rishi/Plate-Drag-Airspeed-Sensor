"""
make_figures.py - figures and numbers for the Stage 1 report, all from logged data.

    cd plate_drag && python report/make_figures.py

Writes report/figures/{timing,calibration,assessment,zoom,noise}.pdf and
report/generated_results.tex (LaTeX macros used in the report text and
tables). If the hot-wire data is present it also writes hotwire_rp.pdf.

Input paths are relative to the plate_drag folder:
  logs/*.csv          bench logs (bench_test.py, capture_raw.py): t_s,counts
  logs/tunnel/        practice runs from the Wind Tunnel Logger
  logs/assessment/    the two assessment runs, same format
  ../hot_wire_anemometer/measurement/r0_sweep_2.csv
                      a teammate's hot-wire bench sweep (optional)

Each logger run is <name>_student.csv (our 320 Hz stream) and <name>_vdas.csv
(the VDAS reference, about 4 Hz, quantised to whole pascals of dynamic
pressure). Both have timestamp_epoch and value_raw_mps columns.
"""
import csv
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Patch
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.join(HERE, "..")
FIG = os.path.join(HERE, "figures")
os.makedirs(FIG, exist_ok=True)

C2, C1 = 3.839204e-3, 1.1386e-2          # final calibration, as in firmware/include/calibration.h
C2_OLD = 3.5286e-3                        # theoretical c2 (c1 = 0) flashed for practice 1 on 4 Nov
NPC = 8.8742e-6                           # |N per count|, 100 g dead weight, 28 Oct
DELAY, TAU = 0.2, 0.3                     # firmware output shaping: CAL_OUT_DELAY_S, CAL_OUT_TAU_S
CDA_THEORY = 58.81e-4                     # isolated 80 mm disc, Cd 1.17 [m^2]
RHO = 1.2041                              # air density for speed <-> dynamic pressure (20 degC, 1 atm)

BLUE, ORANGE, AQUA, INK, INK2, GRID = "#2a78d6", "#eb6834", "#1baf7a", "#0b0b0b", "#52514e", "#d9d8d4"
plt.rcParams.update({
    "font.family": "serif", "font.serif": ["Times New Roman", "Times", "STIXGeneral"],
    "mathtext.fontset": "stix", "font.size": 8, "axes.labelsize": 8, "legend.fontsize": 7,
    "xtick.labelsize": 7, "ytick.labelsize": 7, "axes.edgecolor": INK2, "axes.linewidth": 0.6,
    "xtick.color": INK2, "ytick.color": INK2, "axes.labelcolor": INK, "lines.linewidth": 1.0,
    "axes.grid": True, "grid.color": GRID, "grid.linewidth": 0.4, "legend.frameon": False,
    "savefig.bbox": "tight", "savefig.pad_inches": 0.02, "pdf.fonttype": 42,
})
COL = 3.45                                 # IEEE column width, inches
FULL = 7.16

# key: (path prefix, label, c2 and c1 flashed during the run, assessment run?)
RUNS = {
    "p1": ("logs/tunnel/Team_1_20261104_161911", "Practice 1 (4 Nov)", C2_OLD, 0.0, False),
    "p2": ("logs/tunnel/Team_1_20261105_092841", "Practice 2 (5 Nov)", C2, C1, False),
    "a1": ("logs/assessment/team1_log1_20261105_124407", "Assessment 1", C2, C1, True),
    "a2": ("logs/assessment/team1_log2_20261105_124730", "Assessment 2", C2, C1, True),
}


def col(path, *names):
    """Named CSV columns as float arrays (empty cells become NaN)."""
    rows = list(csv.DictReader(open(os.path.join(ROOT, path))))
    return [np.array([float(r[n] or "nan") for r in rows]) for n in names]


def force(v, c2, c1):
    return c2 * v * np.abs(v) + c1 * v


def speed(F):
    """Invert the final calibration: the speed that gives force F."""
    return np.sign(F) * (-C1 + np.sqrt(C1 ** 2 + 4 * C2 * np.abs(F))) / (2 * C2)


def shape(ts, v, tau=TAU, delay=DELAY):
    """Firmware output shaping: first-order low-pass, then a pure delay."""
    out = np.empty_like(v)
    lp = v[0]
    for i in range(len(v)):
        dt = ts[i] - ts[i - 1] if i else 0.0
        lp += dt / (tau + dt) * (v[i] - lp) if tau > 0 else (v[i] - lp)
        out[i] = lp
    return ts + delay, out


def pair(ts, sv, tg):
    """Our value for each reference row, paired the way the Wind Tunnel Logger
    does it: the nearest student line within 150 ms, else NaN (unscored)."""
    idx = np.clip(np.searchsorted(ts, tg), 1, len(ts) - 1)
    j = np.where(np.abs(ts[idx] - tg) < np.abs(ts[idx - 1] - tg), idx, idx - 1)
    return np.where(np.abs(ts[j] - tg) <= 0.15, sv[j], np.nan)


def steady_mask(g, half=6, tol=0.25, tol_pa=2.5):
    """Rows where the reference stays within 0.25 m/s, or within 2.5 Pa of
    dynamic pressure (the VDAS reads whole pascals), for +-half rows (~1.5 s)."""
    st = np.zeros(len(g), bool)
    for i in range(half, len(g) - half):
        w = g[i - half:i + half + 1]
        st[i] = np.ptp(w) < tol or (w.min() > 1.5 and np.ptp(0.5 * RHO * w ** 2) <= tol_pa)
    return st


def holds(g, st):
    """Index arrays of consecutive steady rows at the same speed: at least
    12 rows (~3 s) at 1.5 m/s or more. The speed tolerance widens at low
    speed, where one pascal is a larger step in m/s."""
    out, i = [], 0
    while i < len(g):
        if not st[i]:
            i += 1
            continue
        j = i
        while j + 1 < len(g) and st[j + 1] and abs(g[j + 1] - g[i]) < max(0.25, 0.75 / max(g[i], 1.0)):
            j += 1
        if j - i >= 11 and g[i] >= 1.5:
            out.append(np.arange(i, j + 1))
        i = j + 1
    return out


def load(key, shaped=None):
    path, name, c2o, c1o, assess = RUNS[key]
    ts, sv = col(path + "_student.csv", "timestamp_epoch", "value_raw_mps")
    tg, g = col(path + "_vdas.csv", "timestamp_epoch", "value_raw_mps")
    if shaped is None:
        shaped = not assess                # replay practice runs through the final settings
    if not assess:
        sv = speed(force(sv, c2o, c1o))    # re-express in the final calibration
        if shaped:
            ts, sv = shape(ts, sv)
    s = pair(ts, sv, tg)
    return dict(ts=ts, sv=sv, tg=tg, g=g, s=s, name=name)


def stats(e):
    """Summary statistics of an error array [m/s]."""
    return dict(n=len(e), mse=np.mean(e ** 2), rmse=np.sqrt(np.mean(e ** 2)), bias=np.mean(e),
                sd=np.std(e), mae=np.mean(np.abs(e)), mx=np.max(np.abs(e)))


def scored(d):
    """Rows the assessment scores: reference 2-10 m/s with a paired output."""
    return (d["g"] >= 2) & (d["g"] <= 10) & np.isfinite(d["s"])


# ------------------------------------------------------------------ data
D = {k: load(k) for k in RUNS}                         # as scored (practice runs replayed)
RAW = {k: load(k, shaped=False) for k in ("p1", "p2")}  # practice runs without output shaping
macros = {}                                            # name -> text, written to generated_results.tex


def mac(name, val, fmt):
    macros[name] = format(val, fmt)


# results table rows
rows = []
pooled = []
for k in ("p1", "p2", "a1", "a2"):
    d = D[k]
    m = scored(d)
    e = d["s"][m] - d["g"][m]
    st = stats(e)
    rows.append((d["name"] if k.startswith("a") else d["name"].split(" (")[0] + ", final settings", st))
    if k.startswith("a"):
        pooled.append(e)
ep = np.concatenate(pooled)
SP = stats(ep)
rows.append(("Assessment, both runs", SP))

tab = []
for name, s in rows:
    bold = name.startswith("Assessment")
    cells = [name, f"{s['n']}", f"{s['mse']:.4f}", f"{s['rmse']:.3f}", f"{s['bias']:+.3f}",
             f"{s['sd']:.3f}", f"{s['mx']:.2f}"]
    if name.startswith("Assessment, both"):
        cells = [r"\textbf{" + c + "}" for c in cells]
    tab.append(" & ".join(cells).replace("+", "$+$").replace("-0.", "$-$0.") + r" \\")
    if name.startswith("Practice 2, final"):
        tab.append(r"\midrule")
macros["resultsRows"] = "\n".join(tab)
mac("poolMSE", SP["mse"], ".4f"); mac("poolRMSE", SP["rmse"], ".3f"); mac("poolBias", SP["bias"], "+.3f")
mac("poolSD", SP["sd"], ".3f"); mac("poolMax", SP["mx"], ".2f"); mac("poolN", SP["n"], "d")
for k in ("a1", "a2"):
    d = D[k]; m = scored(d); e = d["s"][m] - d["g"][m]; s = stats(e)
    tag = "One" if k == "a1" else "Two"
    mac(f"assess{tag}MSE", s["mse"], ".4f"); mac(f"assess{tag}RMSE", s["rmse"], ".3f")
    mac(f"assess{tag}Bias", s["bias"], "+.3f"); mac(f"assess{tag}SD", s["sd"], ".3f")
    gaps = np.diff(d["ts"]); rate = (len(d["ts"]) - 1) / (d["ts"][-1] - d["ts"][0])
    mac(f"assess{tag}Rate", rate, ".1f"); mac(f"assess{tag}Gap", gaps.max() * 1e3, ".0f")
    mac(f"assess{tag}Dur", d["ts"][-1] - d["ts"][0], ".0f")

# ------------------------------------------------------------------ error budget (assessment, pooled)
# Split the pooled MSE into: mean offset on each steady hold, scatter about
# that offset, and everything outside the holds (ramps, steps, gusts). The hold
# scatter is then compared with our own output noise and the reference's 1 Pa
# quantisation.
parts = dict(hold_bias=0.0, hold_scatter=0.0, trans=0.0)
hold_rows = 0
our_sd, ref_sd, nq = [], [], []
by_level = {}
for k in ("a1", "a2"):
    d = D[k]
    m = scored(d)
    st = steady_mask(d["g"])
    e = d["s"] - d["g"]
    for h in holds(d["g"], st):
        h = h[m[h]]
        if len(h) < 5:
            continue
        mu = e[h].mean()
        parts["hold_bias"] += len(h) * mu ** 2
        parts["hold_scatter"] += np.sum((e[h] - mu) ** 2)
        hold_rows += len(h)
        lvl = round(d["g"][h].mean())
        by_level.setdefault(lvl, []).append((mu, len(h)))
        # our own 320 Hz output scatter inside the hold
        t0, t1 = d["tg"][h[0]], d["tg"][h[-1]]
        k2 = (d["ts"] >= t0) & (d["ts"] <= t1)
        our_sd.append((np.std(d["sv"][k2]), len(h)))
        v = d["g"][h].mean()
        nq.append((1.0 / (RHO * v) / np.sqrt(12), len(h)))   # 1 Pa reference quantisation
    tr = m & ~np.isin(np.arange(len(m)), np.concatenate(holds(d["g"], st)))
    parts["trans"] += np.sum(e[tr] ** 2)
N = SP["n"]
for kk in parts:
    parts[kk] /= N
w = np.array([n for _, n in our_sd])
our_var = np.sum(w * np.array([s for s, _ in our_sd]) ** 2) / w.sum()
q_var = np.sum(w * np.array([s for s, _ in nq]) ** 2) / w.sum()
mac("budHoldBias", parts["hold_bias"], ".4f"); mac("budHoldScatter", parts["hold_scatter"], ".4f")
mac("budTrans", parts["trans"], ".4f"); mac("budHoldFrac", hold_rows / N * 100, ".0f")
mac("budOurSD", np.sqrt(our_var), ".3f"); mac("budOurVar", our_var * hold_rows / N, ".4f")
mac("budQuantSD", np.sqrt(q_var), ".3f"); mac("budQuantVar", q_var * hold_rows / N, ".4f")
mac("budRest", parts["hold_scatter"] - (our_var + q_var) * hold_rows / N, ".4f")
eight = [x for L, xs in by_level.items() if L == 8 for x in xs]
mac("budEightBias", np.average([mu for mu, _ in eight], weights=[n for _, n in eight]), "+.2f")
mac("budEightMSE", sum(n * mu ** 2 for mu, n in eight) / N, ".4f")
lev_txt = []
for L in sorted(by_level):
    xs = by_level[L]
    lev_txt.append(f"{L}: " + ", ".join(f"{mu:+.2f}" for mu, _ in xs))
print("hold offsets by level:", "; ".join(lev_txt))

# ------------------------------------------------------------------ timing scans
def shift_mse(d, shifts):
    """MSE over 2-10 m/s with our output shifted in time by each value [s]."""
    m0 = (d["g"] >= 2) & (d["g"] <= 10)
    out = []
    for sh in shifts:
        s = np.interp(d["tg"] + sh, d["ts"], d["sv"])
        out.append(np.mean((s[m0] - d["g"][m0]) ** 2))
    return np.array(out)


shifts = np.arange(-1.0, 0.501, 0.025)
raw_scan = {k: shift_mse(RAW[k], shifts) for k in ("p1", "p2")}
for k in ("p1", "p2"):
    i = np.argmin(raw_scan[k])
    mac("refLag" + ("One" if k == "p1" else "Two"), -shifts[i], ".2f")
ass_scan = {k: shift_mse(D[k], shifts) for k in ("a1", "a2")}
for k in ("a1", "a2"):
    i = np.argmin(ass_scan[k]); i0 = np.argmin(np.abs(shifts))
    tag = "One" if k == "a1" else "Two"
    mac(f"assess{tag}BestShift", shifts[i], "+.2f")
    mac(f"assess{tag}ShiftGain", (1 - ass_scan[k][i] / ass_scan[k][i0]) * 100, ".1f")

# delay x tau grid on the two practice runs (unshaped EKF output, final calibration)
delays = np.arange(0.0, 0.601, 0.05)
taus = [0.0, 0.1, 0.3, 0.5]
grid = np.zeros((len(taus), len(delays)))
for a, tau in enumerate(taus):
    for b, dl in enumerate(delays):
        mse = []
        for k in ("p1", "p2"):
            r = RAW[k]
            t2, v2 = shape(r["ts"], r["sv"], tau, dl)
            s = pair(t2, v2, r["tg"])
            m = (r["g"] >= 2) & (r["g"] <= 10) & np.isfinite(s)
            mse.append(np.mean((s[m] - r["g"][m]) ** 2))
        grid[a, b] = np.mean(mse)
ia = taus.index(0.3); ib = int(np.argmin(np.abs(delays - 0.2)))
mac("gridNone", grid[0, 0], ".4f"); mac("gridChosen", grid[ia, ib], ".4f")
mac("gridBest", grid.min(), ".4f")
mac("gridRatio", grid[0, 0] / grid[ia, ib], ".1f")
bi = np.unravel_index(np.argmin(grid), grid.shape)
mac("gridBestTau", taus[bi[0]], ".1f"); mac("gridBestDelay", delays[bi[1]], ".2f")

# ------------------------------------------------------------------ Fig: timing
fig, ax = plt.subplots(1, 2, figsize=(COL, 1.5), gridspec_kw=dict(wspace=0.38))
cols = [INK2, BLUE, ORANGE, AQUA]
for a, tau in enumerate(taus):
    ax[0].plot(delays, grid[a], color=cols[a], marker="o", ms=2.2, lw=1.0,
               label=rf"$\tau$={tau:g} s")
ax[0].plot(0.2, grid[ia, ib], "o", ms=6, mfc="none", mec=INK, mew=0.8)
ax[0].set_xlabel("output delay $d$ [s]"); ax[0].set_ylabel(r"MSE [m$^2$/s$^2$]")
ax[0].legend(loc="lower center", bbox_to_anchor=(0.5, 1.0), ncol=2, handlelength=1.2,
             columnspacing=0.8, borderaxespad=0.1, labelspacing=0.15, fontsize=6.5)
ax[0].set_ylim(0, 0.125)
ax[0].text(0.03, 0.04, "(a)", transform=ax[0].transAxes, color=INK2)
ax[1].plot(shifts, raw_scan["p2"], color=INK2, ls="--", lw=1.0, label="unshaped EKF (P2)")
ax[1].plot(shifts, ass_scan["a1"], color=BLUE, lw=1.0, label="Assessment 1")
ax[1].plot(shifts, ass_scan["a2"], color=ORANGE, lw=1.0, label="Assessment 2")
ax[1].axvline(0, color=INK2, lw=0.5)
ax[1].set_xlabel("time shift applied to our output [s]")
ax[1].set_ylim(0, 0.4); ax[1].set_xlim(-1, 0.5)
ax[1].legend(loc="lower center", bbox_to_anchor=(0.5, 1.0), ncol=1, handlelength=1.6,
             borderaxespad=0.1, labelspacing=0.15, fontsize=6.5)
ax[1].text(0.03, 0.04, "(b)", transform=ax[1].transAxes, color=INK2)
fig.savefig(os.path.join(FIG, "timing.pdf"))
plt.close(fig)

# ------------------------------------------------------------------ Fig: calibration
fig, ax = plt.subplots(2, 1, figsize=(COL, 2.05), sharex=True,
                       gridspec_kw=dict(height_ratios=[1.7, 1], hspace=0.08))
vv = np.linspace(0, 11, 200)
ax[0].plot(vv, force(vv, C2, C1) * 1e3, color=INK, lw=1.0, label=r"fit $c_2v^2+c_1v$")
ax[0].plot(vv, 0.5 * RHO * CDA_THEORY * vv ** 2 * 1e3, color=INK2, ls=":", lw=1.0,
           label=r"isolated disc, $C_D$=1.17")
markers = {"p1": (BLUE, "o", "Practice 1 (fit)"), "p2": (AQUA, "s", "Practice 2"),
           "a1": (ORANGE, "^", "Assessment 1"), "a2": (ORANGE, "v", "Assessment 2")}
for k in ("p1", "p2", "a1", "a2"):
    d = RAW.get(k, D[k])                   # practice runs without the output shaping
    st = steady_mask(d["g"])
    c, mk, lab = markers[k]
    gv, Fv, ev = [], [], []
    for h in holds(d["g"], st):
        t0, t1 = d["tg"][h[0]], d["tg"][h[-1]]
        kk = (d["ts"] >= t0) & (d["ts"] <= t1)
        vm = d["sv"][kk].mean()
        gv.append(d["g"][h].mean()); Fv.append(force(vm, C2, C1)); ev.append(vm - d["g"][h].mean())
    filled = not k.startswith("a")
    ax[0].plot(gv, np.array(Fv) * 1e3, mk, ms=3.6, color=c, mfc=c if filled else "white", mew=0.8,
               label=lab, ls="none")
    ax[1].plot(gv, ev, mk, ms=3.6, color=c, mfc=c if filled else "white", mew=0.8, ls="none")
ax[0].set_ylabel("drag force [mN]"); ax[0].set_ylim(0, 560)
ax[0].legend(loc="upper left", ncol=1, handlelength=1.4, borderaxespad=0.1, labelspacing=0.15)
ax[1].axhline(0, color=INK2, lw=0.6)
ax[1].set_ylabel("hold error [m/s]"); ax[1].set_xlabel("VDAS reference speed [m/s]")
ax[1].set_xlim(0, 11); ax[1].set_ylim(-0.45, 0.45)
fig.savefig(os.path.join(FIG, "calibration.pdf"))
plt.close(fig)

# ------------------------------------------------------------------ uncertainty model
# Fixed before the assessment, from the practice runs replayed with the final settings:
#   u_cal    rms steady-hold error of the final calibration on the practice runs
#   u_dyn    |dv/dt| x sigma_t, where sigma_t combines the reference update
#            interval (0.25 s, uniform) and the lag spread (0.04 s)
#   u_noise  our own output scatter (0.5 s window)
pr_err = []
for k in ("p1", "p2"):
    d = D[k]
    for h in holds(d["g"], steady_mask(d["g"])):
        a, b = d["tg"][h[0]], d["tg"][h[-1]]
        kk = (d["ts"] >= a) & (d["ts"] <= b)
        pr_err.append(d["sv"][kk].mean() - d["g"][h].mean())
U_CAL = float(np.sqrt(np.mean(np.square(pr_err))))
SIG_T = float(np.sqrt(0.25 ** 2 / 12 + 0.04 ** 2))
mac("uCal", U_CAL, ".2f"); mac("sigT", SIG_T * 1e3, ".0f"); mac("uCalHolds", len(pr_err), "d")


def uncertainty(sv):
    """Standard uncertainty of each output sample; 160 samples = 0.5 s at 320 Hz."""
    n = 160
    k = np.ones(n) / n
    ma = np.convolve(sv, k, mode="same")
    noise = np.sqrt(np.convolve((sv - ma) ** 2, k, mode="same"))
    dv = np.gradient(ma) * 320.0                     # nominal line rate; the logger repeats some timestamps
    return np.sqrt(U_CAL ** 2 + noise ** 2 + (SIG_T * dv) ** 2)


# ------------------------------------------------------------------ phase segmentation of the assessment runs
SEG = {"rest": ("#e6e5e1", "rest (unscored)"), "trans": ("#fbe9bf", "ramps and steps"),
       "p10": ("#d3e4f7", "10 m/s plateau"), "p8": ("#fbd9cb", "8 m/s plateau"),
       "p7": ("#c9ecdf", "7 m/s plateau"), "gust": ("#f4d6e3", "gust pulses")}


SPAN_ALPHA = 0.4                                       # light phase shading


def segments(d):
    """Label each reference row with its phase of the test profile.

    Returns (lab, sub, merged): lab uses the SEG keys (for shading), sub splits
    "trans" into ramp up, steps and ramp down (for the table), and merged lists
    the plateaus as (level, row indices). Holds at the same level less than 3 s
    apart are joined; everything after the first rest following the last
    plateau is the gust section.
    """
    g = d["g"]; n = len(g); idx = np.arange(n)
    lab = np.array(["trans"] * n, dtype=object)
    merged = []
    for h in holds(g, steady_mask(g)):
        L = int(round(g[h].mean()))
        if merged and merged[-1][0] == L and d["tg"][h[0]] - d["tg"][merged[-1][1][-1]] < 3.0:
            merged[-1] = (L, np.arange(merged[-1][1][0], h[-1] + 1))
        else:
            merged.append((L, h))
    ext = []                                           # grow each plateau while within 0.3 m/s of its median
    for L, h in merged:
        med = np.median(g[h]); i0, i1 = h[0], h[-1]
        while i0 > 0 and g[i0 - 1] > 0 and abs(g[i0 - 1] - med) <= 0.3:
            i0 -= 1
        while i1 < n - 1 and g[i1 + 1] > 0 and abs(g[i1 + 1] - med) <= 0.3:
            i1 += 1
        ext.append((L, np.arange(i0, i1 + 1)))
    merged = ext
    for L, h in merged:
        lab[h] = f"p{L}" if f"p{L}" in SEG else "trans"
    lab[g == 0] = "rest"
    first, last = merged[0][1][0], merged[-1][1][-1]
    rest_after = np.flatnonzero((idx > last) & (g == 0))
    if len(rest_after):
        lab[(idx > rest_after[0]) & (lab != "rest")] = "gust"
    sub = lab.copy()                                   # finer names for the table
    tr = lab == "trans"
    sub[tr & (idx < first)] = "ramp up"
    sub[tr & (idx > first) & (idx < last)] = "steps"
    sub[tr & (idx > last)] = "ramp down"
    return lab, sub, merged


def draw_spans(ax, tg, lab):
    """Shade runs of equal phase label, with edges halfway between rows."""
    edges = np.concatenate([[tg[0]], (tg[1:] + tg[:-1]) / 2, [tg[-1]]])
    i = 0
    while i < len(lab):
        j = i
        while j + 1 < len(lab) and lab[j + 1] == lab[i]:
            j += 1
        ax.axvspan(edges[i], edges[j + 1], color=SEG[lab[i]][0], alpha=SPAN_ALPHA, lw=0, zorder=0)
        i = j + 1


def rolling_rmse(tg, e, win=5.0):
    """RMSE over a sliding window of every row (scored or not), so the trace is continuous."""
    ok = np.isfinite(e)
    out = np.full(len(tg), np.nan)
    for i in range(len(tg)):
        k = ok & (np.abs(tg - tg[i]) <= win / 2)
        if k.sum() >= 5:
            out[i] = np.sqrt(np.mean(e[k] ** 2))
    return out


A = {}
for k in ("a1", "a2"):
    d = D[k]
    path = RUNS[k][0]
    lo, hi_ = col(path + "_vdas.csv", "cov_lower_mps", "cov_upper_mps")
    u_ref = np.nan_to_num((hi_ - lo) / 2 / np.sqrt(3))          # +-1 Pa interval, rectangular
    u_out = uncertainty(d["sv"])
    u_row = np.interp(d["tg"], d["ts"], u_out)
    e = d["s"] - d["g"]
    m = scored(d)
    cover = np.abs(e) <= 2 * np.sqrt(u_row ** 2 + u_ref ** 2)
    lab, sub, merged = segments(d)
    A[k] = dict(d=d, lo=lo, hi=hi_, u_out=u_out, u_row=u_row, u_ref=u_ref, e=e, m=m, cover=cover,
                lab=lab, sub=sub, merged=merged, rr=rolling_rmse(d["tg"], e))

# per-phase table, both runs pooled; "cover" = |error| inside the combined +-2u band
order = [("ramp up", "Ramp up from rest"), ("p10", "10 m/s plateaus"), ("steps", "Steps between plateaus"),
         ("p8", "8 m/s plateaus"), ("p7", "7 m/s plateaus"), ("ramp down", "Ramp down"),
         ("gust", "Gust pulses")]
E_all = np.concatenate([A[k]["e"][A[k]["m"]] for k in A]); NS = len(E_all); SSE = np.sum(E_all ** 2)
seg_rows = []
for key, name in order:
    ee = np.concatenate([A[k]["e"][A[k]["m"] & (A[k]["sub"] == key)] for k in A])
    cc = np.concatenate([A[k]["cover"][A[k]["m"] & (A[k]["sub"] == key)] for k in A])
    if len(ee) == 0:
        continue
    s = stats(ee)
    seg_rows.append(f"{name} & {s['n']} & {s['mse']:.4f} & {s['rmse']:.3f} & {s['bias']:+.3f} & "
                    f"{s['sd']:.3f} & {np.sum(ee**2)/SSE*100:.0f} & {cc.mean()*100:.0f} \\\\")
    tag = {"ramp up": "RampUp", "p10": "Ten", "steps": "Steps", "p8": "Eight", "p7": "Seven",
           "ramp down": "RampDown", "gust": "Gust"}[key]
    mac(f"seg{tag}N", s["n"], "d"); mac(f"seg{tag}MSE", s["mse"], ".4f"); mac(f"seg{tag}RMSE", s["rmse"], ".3f")
    mac(f"seg{tag}Bias", s["bias"], "+.2f"); mac(f"seg{tag}SD", s["sd"], ".3f")
    mac(f"seg{tag}Share", np.sum(ee ** 2) / SSE * 100, ".0f"); mac(f"seg{tag}Cover", cc.mean() * 100, ".0f")
cc_all = np.concatenate([A[k]["cover"][A[k]["m"]] for k in A])
s = stats(E_all)
seg_rows.append(r"\midrule" + "\n" + f"All scored rows & {s['n']} & {s['mse']:.4f} & {s['rmse']:.3f} & "
                f"{s['bias']:+.3f} & {s['sd']:.3f} & 100 & {cc_all.mean()*100:.0f} \\\\")
macros["segmentRows"] = "\n".join(r.replace("+", "$+$").replace("& -0.", "& $-$0.") for r in seg_rows)
mac("coverAll", cc_all.mean() * 100, ".0f")
for k in A:
    unsc = (~A[k]["m"]).sum()
    mac("unscored" + ("One" if k == "a1" else "Two"), unsc, "d")
    mac("above" + ("One" if k == "a1" else "Two"), (A[k]["d"]["g"] > 10).sum(), "d")
    mac("maxRef" + ("One" if k == "a1" else "Two"), A[k]["d"]["g"].max(), ".1f")
print("u_cal", U_CAL, "sig_t", SIG_T, "coverage", cc_all.mean())
for r in seg_rows:
    print(r)


def panel(axs, k, t_lo=None, t_hi=None, ylim=None, title=None, stats_mask=None):
    """Draw one run on three stacked axes: speed, error, rolling RMSE.
    Returns the stats and coverage of the scored rows (within stats_mask)."""
    a = A[k]; d = a["d"]; t0 = d["tg"][0]
    tg, ts = d["tg"] - t0, d["ts"] - t0
    for ax in axs:
        draw_spans(ax, tg, a["lab"])
    ax0, ax1, ax2 = axs
    # reference with its +-1 Pa coverage interval
    ax0.fill_between(tg, np.where(np.isfinite(a["lo"]), a["lo"], d["g"]), np.where(np.isfinite(a["hi"]), a["hi"], d["g"]),
                     step="post", color=INK2, alpha=0.25, lw=0, zorder=1)
    ax0.step(tg, d["g"], where="post", color=INK, lw=0.9, zorder=3, label="VDAS reference ($\\pm$1 Pa interval shaded)")
    for lim in (2.0, 10.0):
        ax0.axhline(lim, color=INK2, lw=0.7, ls=(0, (4, 2)), zorder=2,
                    label="scored range, 2 and 10 m/s" if lim == 2.0 else None)
    ax0.fill_between(ts, d["sv"] - 2 * a["u_out"], d["sv"] + 2 * a["u_out"], color=BLUE, alpha=0.28, lw=0, zorder=2,
                     label="our output $\\pm2u$")
    ax0.plot(ts, d["sv"], color=BLUE, lw=0.8, zorder=4, label="our output (320 Hz)")
    band = 2 * np.sqrt(a["u_row"] ** 2 + a["u_ref"] ** 2)
    ax1.fill_between(tg, -band, band, color=BLUE, alpha=0.18, lw=0, zorder=1, label="combined $\\pm2u$")
    ax1.axhline(0, color=INK2, lw=0.6, zorder=2)
    m = a["m"]
    ax1.plot(tg[m], a["e"][m], "o", ms=1.9, color=INK, mew=0, zorder=3, label="error, scored (2\u201310 m/s)")
    ax1.plot(tg[~m], a["e"][~m], "o", ms=2.2, mfc="white", mec=INK2, mew=0.5, zorder=3,
             label="error, unscored")
    ax2.plot(tg, a["rr"], color=INK2, lw=1.0, zorder=3, label="rolling RMSE, 5 s, unscored row")
    ax2.plot(tg, np.where(m, a["rr"], np.nan), color=ORANGE, lw=1.0, zorder=4, label="rolling RMSE, 5 s, scored row")
    sel = m if stats_mask is None else (m & stats_mask)
    s = stats(a["e"][sel])
    ax2.axhline(s["rmse"], color=ORANGE, lw=0.7, ls="--", zorder=2)
    cov = a["cover"][sel].mean() * 100
    if title:
        txt = (f"{title}\nMSE {s['mse']:.4f} m$^2$/s$^2$, RMSE {s['rmse']:.3f} m/s, bias {s['bias']:+.3f} m/s\n"
               f"$\\sigma$ {s['sd']:.3f} m/s, {cov:.0f} % of scored rows inside $\\pm2u$")
        ax0.set_title(txt.replace("-0.", "\u22120."), fontsize=7, color=INK)
    if t_lo is not None:
        for ax in axs:
            ax.set_xlim(t_lo, t_hi)
    if ylim:
        ax0.set_ylim(*ylim)
    vis = np.ones(len(tg), bool) if t_lo is None else (tg >= t_lo) & (tg <= t_hi)
    ax1.set_ylim(-1.0, 1.0); ax2.set_ylim(0, max(0.6, np.nanmax(a["rr"][vis]) * 1.1))
    ax2.set_xlabel("time [s]")
    return s, cov


def label_plateaus(ax, k, ymax, t_lo=-1e9, t_hi=1e9):
    """Write the plateau speed above each plateau longer than 3 s."""
    a = A[k]; d = a["d"]; t0 = d["tg"][0]; tg = d["tg"] - t0
    lab = a["lab"]; i = 0
    while i < len(lab):
        j = i
        while j + 1 < len(lab) and lab[j + 1] == lab[i]:
            j += 1
        tc = (tg[i] + tg[j]) / 2
        txt = {"p10": "10 m/s", "p8": "8 m/s", "p7": "7 m/s", "gust": "gusts"}.get(lab[i])
        if txt and tg[j] - tg[i] > 3 and t_lo < tc < t_hi:
            ax.text(tc, ymax, txt, ha="center", va="top", fontsize=6.5, color=INK2, zorder=5)
        i = j + 1


# ------------------------------------------------------------------ Fig: both assessment runs
fig, ax = plt.subplots(3, 2, figsize=(FULL, 2.5), sharex="col",
                       gridspec_kw=dict(height_ratios=[2.3, 1.05, 0.75], hspace=0.1, wspace=0.1))
for j, k in enumerate(("a1", "a2")):
    panel(ax[:, j], k, ylim=(-0.4, 12.4), title=D[k]["name"])
    label_plateaus(ax[0, j], k, 12.2)
ax[0, 0].set_ylabel("speed [m/s]"); ax[1, 0].set_ylabel("error\n[m/s]"); ax[2, 0].set_ylabel("RMSE\n[m/s]")
fig.align_ylabels(ax[:, 0])
for r in range(3):
    ax[r, 1].tick_params(labelleft=False)
h0, l0 = ax[0, 0].get_legend_handles_labels(); h1, l1 = ax[1, 0].get_legend_handles_labels()
h2, l2 = ax[2, 0].get_legend_handles_labels()
patches = [Patch(color=SEG[s][0], alpha=SPAN_ALPHA, label=SEG[s][1]) for s in ("rest", "trans", "p10", "p8", "p7", "gust")]
fig.legend(h0 + h1 + h2 + patches, l0 + l1 + l2 + [p.get_label() for p in patches], loc="upper center",
           bbox_to_anchor=(0.5, 0.0), ncol=6, handlelength=1.5, columnspacing=1.0, fontsize=6.3)
fig.savefig(os.path.join(FIG, "assessment.pdf"))
plt.close(fig)

# ------------------------------------------------------------------ Fig: zoom on a poor 8 m/s and a good 10 m/s plateau
def plateau_window(k, level, pick):
    """(start, end, rows) of the plateau at `level` chosen by pick(candidates, A[k])."""
    a = A[k]; t0 = a["d"]["tg"][0]
    cands = [h for L, h in a["merged"] if L == level]
    h = pick(cands, a)
    return a["d"]["tg"][h[0]] - t0, a["d"]["tg"][h[-1]] - t0, h


worst8 = lambda c, a: max(c, key=lambda h: np.mean(a["e"][h] ** 2))
best10 = lambda c, a: min(c, key=lambda h: np.mean(a["e"][h] ** 2))
z8 = {k: plateau_window(k, 8, worst8) for k in A}
z10 = {k: plateau_window(k, 10, best10) for k in A}
k8 = max(A, key=lambda k: np.mean(A[k]["e"][z8[k][2]] ** 2))
k10 = min(A, key=lambda k: np.mean(A[k]["e"][z10[k][2]] ** 2))
fig, ax = plt.subplots(3, 2, figsize=(FULL, 1.9),
                       gridspec_kw=dict(height_ratios=[2.0, 1.05, 0.75], hspace=0.1, wspace=0.16))
zoom = []
for j, (k, (t_a, t_b, h), lev, name) in enumerate(((k8, z8[k8], 8, "worst 8 m/s plateau"),
                                                     (k10, z10[k10], 10, "best 10 m/s plateau"))):
    n = len(A[k]["d"]["g"]); msk = np.zeros(n, bool); msk[h] = True
    lv = A[k]["d"]["g"][h].mean()
    s, cov = panel(ax[:, j], k, t_a - 3.0, t_b + 3.0, ylim=(lv - 1.9, lv + 1.2),
                   title=f"({'ab'[j]}) {D[k]['name']}, {name} ({t_a:.0f}\u2013{t_b:.0f} s)", stats_mask=msk)
    for r in range(3):
        ax[r, j].sharex(ax[0, j])
    ax[0, j].tick_params(labelbottom=False); ax[1, j].tick_params(labelbottom=False)
    tag = "Eight" if lev == 8 else "Ten"
    mac(f"zoom{tag}MSE", s["mse"], ".4f"); mac(f"zoom{tag}RMSE", s["rmse"], ".3f")
    mac(f"zoom{tag}Bias", s["bias"], "+.3f"); mac(f"zoom{tag}SD", s["sd"], ".3f")
    mac(f"zoom{tag}Cover", cov, ".0f"); mac(f"zoom{tag}Run", 1 if k == "a1" else 2, "d")
    mac(f"zoom{tag}From", t_a, ".0f"); mac(f"zoom{tag}To", t_b, ".0f")
    mac(f"zoom{tag}URow", np.mean(A[k]["u_row"][h]), ".2f")
ax[0, 0].set_ylabel("speed [m/s]"); ax[1, 0].set_ylabel("error\n[m/s]"); ax[2, 0].set_ylabel("RMSE\n[m/s]")
fig.align_ylabels(ax[:, 0])
fig.savefig(os.path.join(FIG, "zoom.pdf"))
plt.close(fig)

# ------------------------------------------------------------------ Fig: noise spectra
def welch(x, fs, n=256):
    """One-sided PSD: Hann window, n-sample segments, 50 % overlap."""
    x = x - np.mean(x)
    w = np.hanning(n); step = n // 2
    segs = [x[i:i + n] * w for i in range(0, len(x) - n + 1, step)]
    P = np.mean([np.abs(np.fft.rfft(s)) ** 2 for s in segs], axis=0) / (fs * np.sum(w ** 2))
    P[1:-1] *= 2
    return np.fft.rfftfreq(n, 1 / fs), P


def notch(x, fs, f0=50.0, Q=2.0):
    """Biquad notch (RBJ cookbook), the same form as the firmware's optional notch."""
    w0 = 2 * np.pi * f0 / fs; al = np.sin(w0) / (2 * Q); cw = np.cos(w0)
    b = np.array([1, -2 * cw, 1]) / (1 + al); a = np.array([1, -2 * cw / (1 + al), (1 - al) / (1 + al)])
    y = np.zeros_like(x); x1 = x2 = y1 = y2 = 0.0
    for i, xi in enumerate(x):
        yi = b[0] * xi + b[1] * x1 + b[2] * x2 - a[1] * y1 - a[2] * y2
        x2, x1, y2, y1 = x1, xi, y1, yi; y[i] = yi
    return y


tb, cb = col("logs/bench_20261028_153032.csv", "t_s", "counts")   # on the bench
tm, cm = col("logs/check_raw_1.csv", "t_s", "counts")             # mounted in the tunnel, fan off
fsb, fsm = 1 / np.median(np.diff(tb)), 1 / np.median(np.diff(tm))
Fb, Fm = (cb - cb.mean()) * NPC * 1e3, (cm - cm.mean()) * NPC * 1e3   # [mN]
Fn = notch(Fm - Fm[0], fsm)[int(fsm * 0.5):]                          # drop the 0.5 s start transient
mac("noiseBench", Fb.std(), ".1f"); mac("noiseMounted", Fm.std(), ".1f"); mac("noiseNotched", Fn.std(), ".1f")
mac("adcRate", fsm, ".1f")
fig, ax = plt.subplots(figsize=(COL, 1.3))
for x, fs, c, lab in ((Fm, fsm, ORANGE, f"rig in tunnel, fan off ({Fm.std():.0f} mN rms)"),
                      (Fn, fsm, BLUE, f"same, after 50 Hz notch ({Fn.std():.0f} mN rms)"),
                      (Fb, fsb, INK2, f"bench, 28 Oct ({Fb.std():.1f} mN rms)")):
    f, P = welch(x, fs)
    ax.semilogy(f, np.sqrt(P), color=c, lw=0.9, label=lab)
ax.set_xlabel("frequency [Hz]"); ax.set_ylabel(r"force ASD [mN/$\sqrt{\mathrm{Hz}}$]")
ax.set_xlim(0, 160); ax.set_ylim(0.02, 300)
ax.legend(loc="upper right", handlelength=1.4, borderaxespad=0.1, labelspacing=0.15)
fig.savefig(os.path.join(FIG, "noise.pdf"))
plt.close(fig)

# ------------------------------------------------------------------ static gain
# 100 g put on and taken off repeatedly. Split the log into loaded and unloaded
# stretches, take the median of the middle 60 % of each stretch longer than
# 3 s (960 samples), and use every loaded/unloaded change as one gain step.
_, cg = col("logs/gain_100g.csv", "t_s", "counts")
mid = (np.percentile(cg, 5) + np.percentile(cg, 95)) / 2
hi = cg > mid
segs = np.split(np.arange(len(cg)), np.flatnonzero(np.diff(hi.astype(int))) + 1)
lv = [(hi[s[0]], np.median(cg[s[len(s) // 5:-len(s) // 5]])) for s in segs if len(s) > 960]
steps_ = np.array([abs(a[1] - b[1]) for a, b in zip(lv, lv[1:]) if a[0] != b[0]])
gains = 0.1 * 9.80665 / steps_
mac("gainSteps", len(steps_), "d"); mac("gainCountsPerHundred", steps_.mean() / 1e3, ".1f")
mac("gainRepeat", gains.std(ddof=1) / gains.mean() * 100, ".3f")
mac("gainMicroN", gains.mean() * 1e6, ".3f")

with open(os.path.join(HERE, "generated_results.tex"), "w") as f:
    f.write("% generated by report/make_figures.py from the logs - do not edit\n")
    for k, v in macros.items():
        if "\n" in v:
            f.write(f"\\newcommand{{\\{k}}}{{%\n{v}\n}}\n")
        else:
            f.write(f"\\newcommand{{\\{k}}}{{{v}}}\n")
for k, v in macros.items():
    if "\n" not in v:
        print(f"{k:22s} {v}")

# ------------------------------------------------------------------ hot-wire bench data (T. Frankel, 29 Oct)
# R against P for the wire; the intercept is the cold resistance R0. Skipped
# if the teammate's folder is not next to plate_drag.
HW = os.path.join(ROOT, "..", "hot_wire_anemometer", "measurement", "r0_sweep_2.csv")
if os.path.exists(HW):
    rows = [r for r in csv.DictReader(l for l in open(HW) if not l.startswith("#"))]
    P = np.array([float(r["p_dut_W_mean"]) for r in rows]) * 1e3
    R = np.array([float(r["r_dut_ohm_mean"]) for r in rows])
    Rs = np.array([float(r["r_dut_ohm_std"]) for r in rows])
    slope, r0 = np.polyfit(P, R, 1)
    fig, ax = plt.subplots(figsize=(COL, 1.45))
    pp = np.linspace(0, P.max() * 1.05, 50)
    ax.plot(pp, r0 + slope * pp, color=INK2, ls="--", lw=0.9,
            label=rf"fit: $R_0$ = {r0:.3f} $\Omega$, {slope*1e3:.1f} m$\Omega$/mW")
    ax.errorbar(P, R, yerr=Rs, fmt="o", ms=3.5, color=BLUE, mew=0, elinewidth=0.8, capsize=1.5,
                label="measured, 10--60 mA")
    ax.set_xlabel("power dissipated in the wire [mW]"); ax.set_ylabel(r"resistance [$\Omega$]")
    ax.legend(loc="upper left", handlelength=1.6, borderaxespad=0.2)
    fig.savefig(os.path.join(FIG, "hotwire_rp.pdf"))
    plt.close(fig)
    print(f"hot-wire fit R0 {r0:.3f} ohm, {slope*1e3:.2f} mohm/mW")
