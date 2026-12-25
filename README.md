# Plate-Drag Airspeed Sensor

Measuring 2–10 m/s airflow from the drag on an 80 mm disc. Built by a three-person team for UCL's COMP0219 *Sensors & Signal Conditioning* module, October–November 2026.

[Project page](https://www.aryanrishi.com/projects/airspeed) · [Technical report (PDF)](https://www.aryanrishi.com/reports/airspeed-sensor.pdf)

<p align="center">
  <img src="media/contact_based_air_sensor.webp" alt="The sensor: a red 80 mm disc on a load-cell mount above a clear base ring" width="560">
  <br>
  <em>The transducer: drag on the disc bends a 1 kg load cell.</em>
</p>

| **0.233 m/s** | **320 Hz** | **4×** |
|:---:|:---:|:---:|
| RMSE across both assessment runs (779 readings) | streamed with no dropped lines (brief: 200 Hz) | lower mean squared error in replay, from an output stage matched to the reference's lag |

## Overview

COMP0219 Stage 1, Team 1. Firmware, calibration, tools and logs for a drag-plate airspeed sensor, plus a constant-temperature hot-wire anemometer built alongside it.

The plate-drag sensor (`plate_drag/`) is the device that was assessed: an 80 mm disc on a 1 kg load cell, read by a NAU7802 ADC on a Nucleo-F411RE. The firmware estimates airspeed with a velocity-domain EKF and streams it at 320 Hz. The hot-wire anemometer (`hot_wire_anemometer/`) was built in parallel for sensor fusion but was not assessed.

The written report (`COMP0219_P1_Team1.pdf`) is not tracked in this repository; `plate_drag/report_figures/make_figures.py` regenerates every figure and number in it from the logs here.

## Highlights

| | |
|:---:|:---:|
| <img src="media/cad_assembly.webp" alt="CAD of the plate-drag assembly" width="400"><br>CAD of the plate-drag assembly | <img src="media/cad_assembly_side.webp" alt="Side view of the CAD: disc, load cell and mount" width="400"><br>Side view: disc, load cell and mount |
| <img src="media/calibration.webp" alt="Measured drag force against reference speed, and the hold error" width="400"><br>Calibration: drag force against reference speed, and the hold error | <img src="media/replay_tuning.webp" alt="Error against output delay and smoothing" width="400"><br>Replay tuning: error against output delay and smoothing |
| <img src="media/hotwire_pcb.webp" alt="Hot-wire anemometer PCB" width="400"><br>The second sensor: hot-wire anemometer PCB | <img src="media/electronics_on_base.webp" alt="Electronics on the sensor base" width="400"><br>Electronics on the sensor base |

## How it works

The disc sits on a 1 kg bar load cell, read at 320 samples per second by a 24-bit ADC. Drag rises roughly with the square of speed, so a two-term calibration converts force to speed, and an Extended Kalman Filter working in the velocity domain turns noisy force readings into a smooth estimate.

Testing against the tunnel's reference showed three quirks: it reads in whole pascals, it assumes a fixed air density, and it lags the real airflow by about 0.5 s. Because the score was measured against that reference, an output stage was tuned by replaying logged practice runs to delay and smooth the estimate to match it.

## Results

Over the two assessment runs the sensor scored **MSE 0.0545 m²/s² (RMSE 0.233 m/s)** across 779 readings. At the 10 m/s plateaus the RMSE was **0.057 m/s**. Most of the error came from the 8 m/s plateaus, which read about 0.32 m/s high: a steady offset that a two-term drag calibration can't follow.

<p align="center">
  <img src="media/assessment_runs.webp" alt="Both assessment runs, shaded by flow phase: reference, estimate and error" width="800">
  <br>
  <em>Both assessment runs, shaded by flow phase: reference, estimate and error.</em>
</p>

<p align="center">
  <img src="media/plateau_zoom.webp" alt="The worst (8 m/s) and best (10 m/s) plateaus up close" width="800">
  <br>
  <em>The worst (8 m/s) and best (10 m/s) plateaus up close.</em>
</p>

**Limitations and next steps.** Calibration rested on two practice runs, because the ground-truth logger was available only a week before assessment. More runs would have bought a mid-range correction table, a load-cell linearity check (only one test weight was used), temperature compensation and a tested fusion with the hot-wire.

## Repository layout

```
plate_drag/
  firmware/            PlatformIO project for the Nucleo-F411RE (the flashed firmware)
    lib/core/          drag_core: estimator library (EKF, notch, tare, formatter), also built for the PC
    include/           board.h (pins, rates), calibration.h (deployed calibration, generated)
    src/               main.c, sensors.c
  tests/               host unit tests; also builds libdragcore for the Python replay tools
  tools/               calibration, logging, bench test and design-phase simulation scripts
    cal_state.json     calibration state that calibrate.py turns into calibration.h
  docs/calibration.json  deployed calibration, the same values the device prints with `c`
  report_figures/      make_figures.py: every figure and number in the report, from the logs
  logs/
    *.csv              bench logs (gain, noise)
    tunnel/            practice wind-tunnel runs
    assessment/        the two assessment runs
hot_wire_anemometer/
  *.kicad_*            schematic and PCB (KiCad 10), footprints in hotwire.pretty/
  gerbers/             milling files for the LPKF ProtoMat E44 (output of e44.kicad_jobset)
  assembly/            board assembly checklist
  measurement/         bench characterisation of the nichrome wire: logger, data, plotting script
```

Each Wind Tunnel Logger run (`logs/tunnel/`, `logs/assessment/`) has three files: `_student.csv` (our stream), `_vdas.csv` (the tunnel reference, about 4 Hz, with its ±1 Pa interval) and `_aligned.csv` (each reference row paired with our nearest line, which is what the course scores).

Generated outputs (`report_figures/figures/`, `generated_results.tex`, `docs/figures/`, `measurement/plots/`, PlatformIO and test builds) are git-ignored; run the scripts below to recreate them.

## Deployed calibration

`firmware/include/calibration.h`, identifier `tunnel-20261105-delay-notch50`.

| Parameter | Value | Source |
|---|---|---|
| Force per ADC count | −8.874 µN | 100 g dead weight, 9 steps (negative: cell mounted with its arrow upstream) |
| Drag model F = c2·v\|v\| + c1·v | c2 = 3.839e-3 N s²/m², c1 = 1.139e-2 N s/m | fit to 9 steady holds of practice run 1 |
| Density | 1.20 kg/m³, fixed | the reference also uses a fixed density |
| Mains notch | 50 Hz, Q = 2 | hum measured on the mounted rig |
| EKF | σF = 4.4 mN, σrel = 0, q = 3, τa = 1 s, gate 6σ | tuned by replaying tunnel logs |
| Output stage | lead 20 ms, low-pass τ = 0.3 s, delay 0.2 s | matched to the reference's lag |

## Reproducing the results

Tested with Python 3.14 (numpy 2.5, matplotlib 3.11), PlatformIO 6.2 (ststm32 20.0.0, GCC 7.2.1) and KiCad 10.0.6. The firmware builds to 33 268 bytes of flash and 7 036 bytes of RAM, the same as the flashed image. `hot_wire_anemometer/` is taken from the hot-wire repository at commit `263cd1d`, with the comments in its two measurement scripts tidied.

```bash
pip install numpy matplotlib pyserial platformio

# Figures and numbers in the report (writes report_figures/figures/ and generated_results.tex)
cd plate_drag && python report_figures/make_figures.py

# Firmware: build, flash, and the host unit tests
(cd firmware && pio run)            # pio run -t upload to flash over ST-LINK
make -C tests

# Wind calibration from a logger run, then regenerate calibration.h.
# calibrate.py recovers the force by inverting the logged speeds with the c2, c1 in
# tools/cal_state.json, so first set them to the calibration the board ran during that
# log: for practice run 1, c2 = 3.5286e-3 and c1 = 0. The fit then gives the deployed values.
python tools/calibrate.py logger logs/tunnel/Team_1_20261104_161911_student.csv \
    logs/tunnel/Team_1_20261104_161911_vdas.csv \
    --windows 25-31,36-42,44-46,50-58,61-64,66-69,72-79,83-89,91-97
python tools/calibrate.py write

# Hot-wire bench plots
cd ../hot_wire_anemometer/measurement && python plot_measurements.py
```

`simulate.py` (design-phase simulation) also needs scipy. `logger.py`, `capture_raw.py` and `bench_test.py` talk to the board over serial, and `hotwire_logger.py` to the bench instruments over VISA.

Power the board up with the fan off and the rig still: it takes its zero from the first 2 s. Serial commands at 115200 baud: `s` stream (default), `r` raw log, `c` print calibration, `t` tare, `i` status, `h` help.

## Bill of materials

<details>
<summary>Parts for the plate-drag sensor and the hot-wire anemometer</summary>

**Plate-drag sensor (assessed)**

| Item | Qty | Notes |
|---|---|---|
| Nucleo-F411RE | 1 | |
| Adafruit NAU7802 board (#4538) | 1 | outside the tunnel, 3.0 V excitation |
| Straight-bar load cell, 1 kg, 80 × 12.7 × 12.7 mm | 1 | replaces the kit's 5 kg cell |
| PETG prints, 100 % infill | 4 parts, 55.2 g | Ø80 mm disc with hub 17.0 g, fixed block 15.5 g, free block 11.6 g, stop bracket 11.1 g |
| Mounting plate, Ø150 mm, 5 mm cast acrylic, laser-cut | 1, 46.5 g | standard plate design; the blocks screw through its existing holes |
| Aluminium tube, 8 mm OD × 1 mm wall | 39.5 mm, 2.3 g | sting, epoxied into the free block |
| M5 × 12 socket cap screw | 2 | fixed block to the cell |
| M4 × 12 socket cap screw | 2 | free block to the cell (never longer than 16 mm) |
| M2 × 8 screw + M2 nylon washer | 11 + 11 | blocks to the mounting plate |
| M3 × 12 set screw + M3 nut | 2 + 2 | overload stops, set a quarter turn off the free block |
| M3 × 3 cup-point set screw | 1 | disc hub to sting |
| 5-minute epoxy, bridge cable (~1 m, 4 core), TMP36 | | the TMP36 on the fixed block failed and was not used |

Masses are from the CAD volumes and the plate's cutting file (PETG 1.27 g/cm³, acrylic 1.19 g/cm³).

**Hot-wire anemometer (built, not assessed)**

| Item | Qty |
|---|---|
| Double-sided FR4 board, 83 × 81 mm, milled; 8 wire vias | 1 |
| MCP6022 dual op-amp (DIP-8), ZTX450 NPN, 2N7000 MOSFET | 1 each |
| Bourns 3296W trimmer (bridge setpoint) | 1 |
| 1206 resistors: 1 Ω, 2 × 22 Ω, 47 Ω, 4 × 100 Ω, 270 Ω, 620 Ω, 2 × 1 kΩ, 3 × 10 kΩ, 2 × 11 kΩ, 33 kΩ, 47 kΩ, 2 × 100 kΩ, 150 kΩ | 22 |
| 1206 capacitors, 100 nF | 6 |
| 2 × 5 IDC header and ribbon cable | 1 |
| Nichrome wire between two crocodile clips | 1 |

</details>

## Team

Tim Frankel, Edwin Redhead, Aryan Rishi
