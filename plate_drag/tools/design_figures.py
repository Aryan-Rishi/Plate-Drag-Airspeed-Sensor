"""
design_figures.py - sizing-study figures and numbers from the design phase.

    python tools/design_figures.py            # writes docs/figures/*.pdf and docs/generated_numbers.tex

Compares disc diameters and load cells using the models in plate_model.py:
force against speed, speed resolution from ADC noise, shedding and structural
frequencies, and wind-tunnel blockage. The numbers go into
docs/generated_numbers.tex as LaTeX macros.
"""
import os

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

from plate_model import (Plate, LoadCell, Sting, natural_frequency, velocity_sigma, TUNNEL_SECTION,
                         maskell_factor, style, PALETTE, INK2, RHO_STD)

HERE = os.path.dirname(os.path.abspath(__file__))
FIG = os.path.join(HERE, "..", "docs", "figures")
os.makedirs(FIG, exist_ok=True)
plt.rcParams.update({"font.family": "serif", "font.size": 9, "pdf.fonttype": 42})

cell = LoadCell()
v = np.linspace(0.1, 11, 400)
Ds = [0.070, 0.080, 0.090, 0.120]
D0 = Plate().D                             # chosen diameter
cell5 = LoadCell(capacity_N=5 * 9.80665)   # original 5 kg kit cell, for comparison


def sci_tex(x):
    """x as LaTeX 'm.mmm\\times10^{e}'."""
    exp = np.floor(np.log10(x))
    return "{:.3f}\\times10^{{{}}}".format(x / 10 ** exp, int(exp))


def save(fig, name):
    fig.tight_layout()
    fig.savefig(os.path.join(FIG, name))
    plt.close(fig)


# ---------------------------------------------------------- 1. force vs speed
fig, ax = plt.subplots(figsize=(3.4, 2.5))
for i, D in enumerate(Ds):
    p = Plate(D=D)
    ax.plot(v, p.force(v) * 1e3, color=PALETTE[i], lw=1.5, label=f"D = {D*1e3:.0f} mm")
s1 = cell.sigma_F * 1e3                                 # one sample
s5 = cell.sigma_F * np.sqrt(2 * 5 / cell.fs) * 1e3      # averaged to a 5 Hz bandwidth
ax.axhline(s1, color=INK2, lw=1, ls="--")
ax.axhline(s5, color=INK2, lw=1, ls=":")
ax.text(6.2, s1 * 1.25, "ADC noise, 1 sample", fontsize=7, color=INK2)
ax.text(6.2, s5 * 1.25, "ADC noise, 5 Hz BW", fontsize=7, color=INK2)
ax.axvspan(0, 10, color="#f3f2ee", zorder=0)
ax.set_yscale("log")
ax.set_ylim(0.05, 3000)
ax.set_xlim(0, 11)
style(ax, "airspeed $v$ [m/s]", "drag force $F$ [mN]")
ax.legend(fontsize=7, frameon=False, loc="upper left")
save(fig, "force_vs_speed.pdf")

# ---------------------------------------------------------- 2. velocity resolution
fig, ax = plt.subplots(figsize=(3.4, 2.5))
for i, D in enumerate(Ds):
    p = Plate(D=D)
    ax.plot(v, velocity_sigma(p, cell, v, 5.0), color=PALETTE[i], lw=1.5, label=f"D = {D*1e3:.0f} mm")
ax.plot(v, velocity_sigma(Plate(D=0.120), cell5, v, 5.0), color=INK2,
        lw=1.2, ls="--", label="original: 120 mm, 5 kg cell")
ax.axvspan(0, 10, color="#f3f2ee", zorder=0)
ax.axhline(0.1, color=INK2, lw=0.8, ls=":")
ax.set_yscale("log")
ax.set_xlim(0, 11)
ax.set_ylim(1e-3, 3)
style(ax, "airspeed $v$ [m/s]", r"$\sigma_v$ from ADC noise [m/s]  (1 kg cell)")
ax.legend(fontsize=7, frameon=False)
save(fig, "velocity_resolution.pdf")

# ---------------------------------------------------------- 3. frequencies
fig, ax = plt.subplots(figsize=(3.4, 2.5))
p = Plate()
vv = np.linspace(0.5, 10, 60)
ax.plot(vv, p.shedding_hz(vv), color=PALETTE[0], lw=1.5, label="vortex shedding $f_s$")
ax.plot(vv, 2 * p.shedding_hz(vv), color=PALETTE[0], lw=1.5, ls="--", label="drag fluctuation $2f_s$")
fn_d, _, _ = natural_frequency(p, Sting(), cell)
ax.axhline(fn_d, color=PALETTE[1], lw=1.2, label="$f_n$ (this design)")
ax.axhline(cell.fs - fn_d, color=PALETTE[2], lw=1.2, ls=":", label=f"its alias at {cell.fs:.0f} SPS")
ax.axhline(cell.fs / 2, color=INK2, lw=0.8, ls="-.", label="ADC Nyquist")
ax.axhspan(0, 5, color="#f3f2ee", zorder=0)
ax.text(4.2, 1.2, "signal band (steps, ramps, gusts)", fontsize=7, color=INK2)
ax.set_yscale("log")
ax.set_ylim(0.3, 20000)
style(ax, "airspeed $v$ [m/s]", "frequency [Hz]")
ax.legend(fontsize=6.5, frameon=False, loc="upper left", ncol=2)
save(fig, "frequencies.pdf")

# ---------------------------------------------------------- 4. blockage
fig, ax = plt.subplots(figsize=(3.4, 2.4))
Dg = np.linspace(0.05, 0.18, 100)
for i, (side, lab) in enumerate([(0.30, "300 mm (our tunnel, est.)"), (0.40, "400 mm"), (0.50, "500 mm")]):
    C = side ** 2
    ax.plot(Dg * 1e3, [(maskell_factor(Plate(D=d), C) - 1) * 100 for d in Dg],
            color=PALETTE[i], lw=2.0 if i == 0 else 1.2, label=f"square section {lab}")
ax.axvline(D0 * 1e3, color=INK2, lw=0.8, ls=":")
ax.text(D0 * 1e3 + 2, 52, f"chosen D = {D0*1e3:.0f} mm", fontsize=7, color=INK2)
ax.axvline(120, color=INK2, lw=0.8, ls=":")
ax.text(122, 8, "original 120 mm", fontsize=7, color=INK2)
style(ax, "disk diameter $D$ [mm]", "Maskell $\\Delta q / q$ [%]")
ax.legend(fontsize=7, frameon=False)
save(fig, "blockage.pdf")

# ---------------------------------------------------------- numbers for LaTeX
# key -> \num<key> macro. The 5 Hz figures use sqrt(10/fs), i.e. 2 x 5 Hz bandwidth.
p = Plate()
st = Sting()
fn, _, m = natural_frequency(p, st, cell)
nums = {
    "SensVperN": f"{cell.sens_V_per_N*1e6:.1f}",
    "NperCount": sci_tex(cell.newton_per_count),
    "SigmaFmN": f"{cell.sigma_F*1e3:.2f}",
    "SigmaFfiveHz": f"{cell.sigma_F*np.sqrt(10/cell.fs)*1e3:.2f}",
    "PlateArea": f"{p.area*1e4:.1f}",
    "CdA": f"{p.Cd*p.area*1e4:.2f}",
    "Ftwo": f"{p.force(2.0)*1e3:.1f}",
    "Ften": f"{p.force(10.0)*1e3:.0f}",
    "Gtwo": f"{p.force(2.0)/9.80665*1e3:.1f}",
    "Gten": f"{p.force(10.0)/9.80665*1e3:.0f}",
    "Retwo": f"{p.reynolds(2.0):.0f}",
    "Reten": f"{p.reynolds(10.0):.0f}",
    "SigVtwo": f"{velocity_sigma(p, cell, 2.0, 5.0):.3f}",
    "SigVten": f"{velocity_sigma(p, cell, 10.0, 5.0):.4f}",
    "Fshtwo": f"{p.shedding_hz(2.0):.1f}",
    "Fshten": f"{p.shedding_hz(10.0):.1f}",
    "PlateMass": f"{p.mass*1e3:.0f}",
    "StingK": f"{st.k_tip:.0f}",
    "CellK": f"{cell.k_cell:.0f}",
    "Fn": f"{fn:.0f}",
    "Meff": f"{m*1e3:.0f}",
    "UsePct": f"{p.force(10.0)/cell.capacity_N*100:.1f}",
    "Fone": f"{p.force(1.0)*1e3:.1f}",
    "Fhalf": f"{p.force(0.5)*1e3:.1f}",
    "Rehalf": f"{p.reynolds(0.5):.0f}",
    "SigVone": f"{velocity_sigma(p, cell, 1.0, 5.0):.3f}",
    "VminFive": f"{np.sqrt(cell5.sigma_F*np.sqrt(10/cell5.fs)/(0.5*RHO_STD*1.17*np.pi*0.12**2/4)):.2f}",
    "VminOne": f"{np.sqrt(cell.sigma_F*np.sqrt(10/cell.fs)/(0.5*RHO_STD*p.Cd*p.area)):.2f}",
    "Dmm": f"{p.D*1e3:.0f}",
    "CapN": f"{cell.capacity_N:.2f}",
    "SCpct": f"{p.area/TUNNEL_SECTION**2*100:.1f}",
    "MaskPct": f"{(maskell_factor(p, TUNNEL_SECTION**2)-1)*100:.0f}",
    "MaskOrig": f"{(maskell_factor(Plate(D=0.12), TUNNEL_SECTION**2)-1)*100:.0f}",
    "SCorig": f"{Plate(D=0.12).area/TUNNEL_SECTION**2*100:.1f}",
    "StingLmm": f"{st.L*1e3:.0f}",
}
with open(os.path.join(HERE, "..", "docs", "generated_numbers.tex"), "w") as f:
    f.write("% generated by tools/design_figures.py - do not edit\n")
    for key, val in nums.items():
        f.write(f"\\newcommand{{\\num{key}}}{{{val}}}\n")
for key, val in nums.items():
    print(f"{key:14s} {val}")
