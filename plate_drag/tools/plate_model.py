"""
plate_model.py - shared physics and plot style for the design-phase scripts.

Imported by design_figures.py, simulate.py and the calibrate.py selftest.
Numbers that are assumptions rather than datasheet values are marked ASSUMED.
These are the pre-build design values; the measured calibration lives in
firmware/include/calibration.h.
"""
from dataclasses import dataclass

import numpy as np

# ---------------------------------------------------------------- rig
TUNNEL_SECTION = 0.30   # ASSUMED square working-section side [m], estimated from photos on 15 Oct

# ---------------------------------------------------------------- air
RHO_STD = 1.20          # kg/m^3, ~20 degC, 1 atm
NU_AIR = 1.51e-5        # m^2/s kinematic viscosity at 20 degC
G = 9.80665

# ---------------------------------------------------------------- style
PALETTE = ["#2a78d6", "#eb6834", "#1baf7a", "#eda100", "#e87ba4", "#008300"]
INK, INK2, GRID = "#0b0b0b", "#52514e", "#e4e3df"


def style(ax, xlabel=None, ylabel=None):
    """Light grey axes and grid, no top/right spines."""
    for s in ("top", "right"):
        ax.spines[s].set_visible(False)
    for s in ("left", "bottom"):
        ax.spines[s].set_color(INK2)
        ax.spines[s].set_linewidth(0.6)
    ax.tick_params(colors=INK2, labelsize=8, width=0.6)
    ax.grid(True, color=GRID, linewidth=0.6)
    ax.set_axisbelow(True)
    if xlabel:
        ax.set_xlabel(xlabel, color=INK, fontsize=9)
    if ylabel:
        ax.set_ylabel(ylabel, color=INK, fontsize=9)


# ---------------------------------------------------------------- hardware
@dataclass
class LoadCell:
    capacity_N: float = 1 * G          # 1 kg straight-bar cell (the kit TAL220B is 5 kg)
    rated_mV_per_V: float = 1.0        # datasheet nominal (+/-0.15); the dead-weight test gives the real gain
    avdd: float = 3.0                  # NAU7802 internal LDO, code 5 (DVDD 3.3 V must be >= LDO + 0.3 V)
    pga: float = 128
    adc_bits: int = 24
    noise_uV_rms: float = 0.30         # ASSUMED @320 SPS (150 nV @80 SPS x sqrt(4))
    fs: float = 320.0                  # SPS
    deflection_fs_m: float = 0.25e-3   # ASSUMED full-scale deflection

    @property
    def sens_V_per_N(self):            # bridge output per newton
        return self.rated_mV_per_V * 1e-3 * self.avdd / self.capacity_N

    @property
    def counts_per_V(self):
        return 2 ** (self.adc_bits - 1) / (0.5 * self.avdd / self.pga)

    @property
    def newton_per_count(self):
        return 1.0 / (self.sens_V_per_N * self.counts_per_V)

    @property
    def sigma_F(self):                 # per-sample force noise from the ADC [N]
        return self.noise_uV_rms * 1e-6 / self.sens_V_per_N

    @property
    def k_cell(self):
        return self.capacity_N / self.deflection_fs_m


@dataclass
class Plate:
    D: float = 0.080          # disc diameter [m], chosen to keep blockage low in the ~300 mm section
    Cd: float = 1.17          # thin disk normal to flow, Re > 1e4 (Hoerner)
    thickness: float = 0.002
    density: float = 1270.0   # printed PETG (primary disk; cast acrylic backup is 1190)
    St: float = 0.135         # disk Strouhal number based on D

    @property
    def area(self):
        return np.pi * self.D ** 2 / 4

    @property
    def mass(self):
        return self.area * self.thickness * self.density

    def force(self, v, rho=RHO_STD):           # F = 0.5 rho Cd A v|v|
        return 0.5 * rho * self.Cd * self.area * v * np.abs(v)

    def dF_dv(self, v, rho=RHO_STD):
        return rho * self.Cd * self.area * np.abs(v)

    def reynolds(self, v):
        return v * self.D / NU_AIR

    def shedding_hz(self, v):                  # f_s = St v / D
        return self.St * v / self.D


@dataclass
class Sting:
    L: float = 0.0437         # lever: bar axis (z 12.35) to disk centre (z 56) [m]; conservative as a free length
    d_o: float = 0.008        # outer diameter
    d_i: float = 0.006        # inner diameter (0 for solid)
    E: float = 69e9           # aluminium 6061
    density: float = 2700.0

    @property
    def I(self):
        return np.pi * (self.d_o ** 4 - self.d_i ** 4) / 64

    @property
    def k_tip(self):          # cantilever tip stiffness 3EI/L^3
        return 3 * self.E * self.I / self.L ** 3

    @property
    def mass(self):
        return self.density * np.pi * (self.d_o ** 2 - self.d_i ** 2) / 4 * self.L


def natural_frequency(plate: Plate, sting: Sting, cell: LoadCell, extra_mass=0.020):
    """Lumped 1-DOF estimate: sting and cell as springs in series, carrying the
    tip mass plus 0.24 of the sting mass. Returns (f_n [Hz], k [N/m], m_eff [kg]).

    extra_mass = printed hub + ribs (4.2 g) + free block (11.6 g) + 2 x M4x12 (4.2 g),
    all lumped at the tip (conservative: the block and bolts sit at the cell end).
    """
    k = 1.0 / (1.0 / sting.k_tip + 1.0 / cell.k_cell)
    m = plate.mass + extra_mass + 0.24 * sting.mass
    return np.sqrt(k / m) / (2 * np.pi), k, m


def velocity_sigma(plate: Plate, cell: LoadCell, v, bandwidth_hz, lever_gain=1.0, rho=RHO_STD):
    """Speed noise from white ADC noise in a given bandwidth:
    sigma_v = sigma_F,B / (G dF/dv), G = lever_gain."""
    sigma_FB = cell.sigma_F * np.sqrt(2 * bandwidth_hz / cell.fs)
    return sigma_FB / (lever_gain * plate.dF_dv(v, rho))


def maskell_factor(plate: Plate, tunnel_area, AR=1.0):
    """Maskell blockage correction q_c/q = 1 + eps Cd S/C, eps from Maskell's flat-plate fit."""
    eps = 0.96 + 1.94 * np.exp(-0.06 * AR)
    return 1 + eps * plate.Cd * plate.area / tunnel_area
