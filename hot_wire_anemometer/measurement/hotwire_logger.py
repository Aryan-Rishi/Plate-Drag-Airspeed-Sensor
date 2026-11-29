#!/usr/bin/env python3
"""Bench logger for characterising a bare hot wire (the DUT) over USB with pyvisa.

Used with the characterisation board in wirecharacter.kicad_sch: the wire sits in
series with the shunt R12 (nominal 10 ohm, measured 10.6 ohm, which is the default
for --r-shunt), and a 2N7000 on Step_trigger switches the step for capture mode.

Instruments and wiring:
  Keysight EDU34450A DMM    DC volts across the shunt (V_Sense_Shunt+ / V_Sense_Shunt-)
  Keysight DSOX1204G scope  CH1 on hotwire+ (top of the wire), CH2 on hotwire- (bottom)
                            CH3 on Step_trigger (MOSFET gate), optional

Derived quantities:
  I_dut = V_shunt / R_shunt
  V_dut = V_ch1 - V_ch2
  R_dut = V_dut / I_dut,  P_dut = V_dut * I_dut

Modes:
  list     list the VISA instruments that answer *IDN?
  log      continuous timestamped logging to CSV (Ctrl-C to stop)
  points   press Enter to record an averaged point (self-heating, R vs P sweep)
  ohms     DMM-only resistance log (cold resistance R0, contact checks)
  capture  single-shot scope capture of CH1/CH2(/CH3) for step response and time constant

Examples:
  python hotwire_logger.py list
  python hotwire_logger.py --note "sweep 2" -o r0_sweep_2.csv points --low-from-dmm
  python hotwire_logger.py -o step.csv capture --timeout 30

Global options (shunt, DMM range, channels, -o) go before the mode name. On Linux the
instruments need the udev rule in 99-keysight.rules to be usable without root.
"""

import argparse
import csv
import datetime as dt
import math
import os
import statistics
import sys
import time

import pyvisa

DMM_ID = "EDU34450"
SCOPE_ID = "DSOX1204"

# Both instruments return 9.9E+37 for an invalid or overrange reading
# (scope trace off screen, DMM resistance input open).
OVERRANGE = 9e37


# ---------------------------------------------------------------- instruments

def open_instruments(rm, dmm_addr=None, scope_addr=None, need_dmm=True, need_scope=True):
    """Find the DMM and scope by *IDN? unless addresses are given explicitly."""
    dmm = scope = None
    if dmm_addr:
        dmm = rm.open_resource(dmm_addr)
    if scope_addr:
        scope = rm.open_resource(scope_addr)

    if (need_dmm and dmm is None) or (need_scope and scope is None):
        for addr in rm.list_resources():
            try:
                inst = rm.open_resource(addr, timeout=2000)
                idn = inst.query("*IDN?").strip()
            except Exception:
                continue
            if DMM_ID in idn and dmm is None and need_dmm:
                dmm = inst
            elif SCOPE_ID in idn and scope is None and need_scope:
                scope = inst
            else:
                inst.close()

    if need_dmm and dmm is None:
        sys.exit("EDU34450A DMM not found (run `list`, check USB/udev permissions)")
    if need_scope and scope is None:
        sys.exit("DSOX1204G scope not found (run `list`, check USB/udev permissions)")

    for inst in (dmm, scope):
        if inst is not None:
            inst.timeout = 10000
            inst.read_termination = "\n"
            inst.write_termination = "\n"
            print(f"  {inst.resource_name}: {inst.query('*IDN?').strip()}")
    return dmm, scope


def check_errors(inst, where):
    """Print anything left in the instrument's error queue (at most 10 entries)."""
    for _ in range(10):
        err = inst.query("SYST:ERR?").strip()
        if err.startswith(("+0", "0")):
            return
        print(f"  [{where}] {err}", file=sys.stderr)


def setup_dmm(dmm, args):
    # A fixed range at MED speed reads in about 20 ms. AUTO range or SLOW speed
    # take 0.7-0.9 s per reading, too slow for logging.
    dmm.write("*CLS")
    func = "CURR:DC" if args.dmm_mode == "current" else "VOLT:DC"
    dmm.write(f"CONF:{func} {args.dmm_range},{args.dmm_speed}")
    dmm.write("SAMP:COUN 1")
    check_errors(dmm, "DMM setup")


def read_dmm(dmm):
    return float(dmm.query("READ?"))


def setup_scope_dc(scope):
    # Free-running acquisition for DC averages. A NORMal trigger left over from a
    # capture would never fire on a DC level and the measurement queries would hang.
    scope.write(":TRIGger:SWEep AUTO")
    scope.write(":RUN")
    time.sleep(0.5)


def read_scope_means(scope, chans):
    """Mean voltage of each channel over the displayed record, NaN if invalid.

    Averaging the whole record resolves far finer than the 8-bit ADC step.
    Takes about 100 ms per channel.
    """
    q = ";".join(f":MEASure:VAVerage? DISPlay,CHANnel{c}" for c in chans)
    vals = [float(x) for x in scope.query(q).split(";")]
    return [math.nan if abs(v) > OVERRANGE else v for v in vals]


# ---------------------------------------------------------------- derived values

def dut_current(dmm_val, args):
    """DUT current in A, from the shunt voltage or read directly in current mode."""
    return dmm_val if args.dmm_mode == "current" else dmm_val / args.r_shunt


def take_sample(dmm, scope, args, t0, with_scope=True):
    """Read the DMM, then the scope, and return one CSV row as a dict.

    The two reads are sequential, so each gets its own timestamp; wall_time is
    taken after the last read. With with_scope=False only the DMM is read and the
    voltage columns are left blank.
    """
    t_dmm = time.perf_counter() - t0
    dmm_val = read_dmm(dmm)
    i = dut_current(dmm_val, args)
    row = {"wall_time": "", "t_dmm_s": t_dmm, "t_scope_s": "", "dmm_reading": dmm_val,
           "v_ch_high": "", "v_ch_low": "", "i_dut_A": i,
           "v_dut_V": "", "r_dut_ohm": "", "p_dut_W": ""}
    if with_scope:
        t_scope = time.perf_counter() - t0
        v1, v2 = read_scope_means(scope, (args.ch_high, args.ch_low))
        # With the shunt bottom at GND the DMM is reading the wire's low-side node
        # directly, and it is more accurate than CH2. v_ch_low still records CH2 so
        # the scope error can be checked against the DMM afterwards.
        v_low = dmm_val if getattr(args, "low_from_dmm", False) else v2
        v_dut = v1 - v_low
        row.update(t_scope_s=t_scope, v_ch_high=v1, v_ch_low=v2, v_dut_V=v_dut,
                   r_dut_ohm=v_dut / i if i != 0 else math.nan, p_dut_W=v_dut * i)
    row["wall_time"] = dt.datetime.now().isoformat(timespec="milliseconds")
    return row


# ---------------------------------------------------------------- CSV output

def default_name(prefix):
    return f"{prefix}_{dt.datetime.now():%Y%m%d_%H%M%S}.csv"


def write_header_comments(f, args, extra=""):
    """Record the settings needed to reinterpret the data as '#' lines at the top of the CSV."""
    f.write(f"# created {dt.datetime.now().isoformat()}\n")
    f.write(f"# r_shunt_ohm={args.r_shunt} dmm_mode={args.dmm_mode} "
            f"dmm_range={args.dmm_range} dmm_speed={args.dmm_speed} "
            f"ch_high={args.ch_high} ch_low={args.ch_low} t_ambient_C={args.t_ambient}\n")
    if args.note:
        f.write(f"# note: {args.note}\n")
    if extra:
        f.write(extra)


# ---------------------------------------------------------------- modes

def cmd_list(rm, args):
    for addr in rm.list_resources():
        try:
            inst = rm.open_resource(addr, timeout=2000)
            print(f"{addr}  ->  {inst.query('*IDN?').strip()}")
            inst.close()
        except Exception as e:
            print(f"{addr}  ->  (no response: {e})")


def cmd_log(rm, args):
    dmm, scope = open_instruments(rm, args.dmm, args.scope)
    setup_dmm(dmm, args)
    setup_scope_dc(scope)
    out = args.out or default_name("log")
    t0 = time.perf_counter()
    n = 0
    with open(out, "w", newline="") as f:
        write_header_comments(f, args)
        writer = None
        print(f"Logging to {out} every {args.interval}s, Ctrl-C to stop")
        try:
            while args.duration is None or time.perf_counter() - t0 < args.duration:
                t_next = time.perf_counter() + args.interval
                s = take_sample(dmm, scope, args, t0, with_scope=n % args.scope_every == 0)
                if writer is None:
                    writer = csv.DictWriter(f, fieldnames=list(s))
                    writer.writeheader()
                writer.writerow(s)
                f.flush()
                n += 1
                if s["r_dut_ohm"] == "":
                    # DMM-only sample; skip printing when logging fast to keep up
                    if args.interval >= 0.2:
                        print(f"t={s['t_dmm_s']:8.2f}s  I={s['i_dut_A']*1e3:9.3f} mA")
                else:
                    print(f"t={s['t_dmm_s']:8.2f}s  I={s['i_dut_A']*1e3:9.3f} mA  "
                          f"V={s['v_dut_V']:8.4f} V  R={s['r_dut_ohm']:8.4f} ohm  "
                          f"P={s['p_dut_W']*1e3:8.3f} mW")
                time.sleep(max(0.0, t_next - time.perf_counter()))
        except KeyboardInterrupt:
            pass
    print(f"\n{n} samples saved to {out}")


def autoscale(scope, chans, vdiv):
    """Centre each channel on its DC level at vdiv V/div, doubling until the trace fits.

    A finer V/div gives the averaged reading more ADC codes to work with, but the
    trace must stay fully on screen or VAVerage becomes invalid.
    """
    for c in chans:
        scope.write(f":CHANnel{c}:SCALe 2")
        scope.write(f":CHANnel{c}:OFFSet 6")
    time.sleep(1.0)
    levels = read_scope_means(scope, chans)
    for c, v in zip(chans, levels):
        if math.isnan(v):
            sys.exit(f"CH{c} is off screen at 2 V/div (check probe/circuit)")
        scale = vdiv
        while scale <= 2:
            scope.write(f":CHANnel{c}:SCALe {scale}")
            scope.write(f":CHANnel{c}:OFFSet {v:.4f}")
            time.sleep(1.0)
            vmax = float(scope.query(f":MEASure:VMAX? CHANnel{c}"))
            vmin = float(scope.query(f":MEASure:VMIN? CHANnel{c}"))
            if abs(vmax) < OVERRANGE and abs(vmin) < OVERRANGE:
                break
            scale *= 2
        print(f"  CH{c}: {scale*1e3:g} mV/div, offset {v:.4f} V")


def cmd_points(rm, args):
    """Averaged points for R vs P (self-heating) sweeps.

    Interactive by default; with --once it appends a single point to --out and exits,
    so a sweep can be scripted.
    """
    dmm, scope = open_instruments(rm, args.dmm, args.scope)
    setup_dmm(dmm, args)
    setup_scope_dc(scope)
    out = args.out or default_name("points")
    keys = ["i_dut_A", "v_dut_V", "r_dut_ohm", "p_dut_W", "v_ch_high", "v_ch_low", "dmm_reading"]
    fields = ["wall_time", "t_s", "label", "n"] + [f"{k}_{s}" for k in keys for s in ("mean", "std")]
    t0 = time.perf_counter()
    is_new = not args.once or not os.path.exists(out)
    with open(out, "w" if is_new else "a", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=fields)
        if is_new:
            write_header_comments(f, args, f"# low_from_dmm={args.low_from_dmm}\n")
            writer.writeheader()
        if not args.once:
            print(f"Saving to {out}. Set the operating point, wait for it to settle, then\n"
                  f"type an optional label (e.g. supply voltage) and press Enter. 'q' quits.")
        while True:
            if args.once:
                label = args.label
            else:
                try:
                    label = input("label> ").strip()
                except (EOFError, KeyboardInterrupt):
                    break
                if label.lower() == "q":
                    break
            if args.autoscale:
                autoscale(scope, (args.ch_high, args.ch_low), args.autoscale)
            samples = [take_sample(dmm, scope, args, t0) for _ in range(args.samples)]
            row = {"wall_time": samples[0]["wall_time"], "t_s": samples[0]["t_dmm_s"],
                   "label": label, "n": len(samples)}
            for k in keys:
                vals = [s[k] for s in samples]
                row[f"{k}_mean"] = statistics.fmean(vals)
                row[f"{k}_std"] = statistics.stdev(vals) if len(vals) > 1 else 0.0
            writer.writerow(row)
            f.flush()
            # CH2-DMM is the scope's DC error on the low side, worth watching during a sweep
            print(f"  I={row['i_dut_A_mean']*1e3:.3f} mA  V={row['v_dut_V_mean']:.4f} V  "
                  f"R={row['r_dut_ohm_mean']:.4f}±{row['r_dut_ohm_std']:.4f} ohm  "
                  f"P={row['p_dut_W_mean']*1e3:.3f} mW  "
                  f"(CH2-DMM {(row['v_ch_low_mean']-row['dmm_reading_mean'])*1e3:+.2f} mV)")
            if args.once:
                break
    print(f"Saved to {out}")


def cmd_ohms(rm, args):
    """DMM-only 2-wire resistance log. Power the circuit off first.

    If the DMM is already set up for resistance (e.g. with front-panel Null applied
    to cancel the leads) that setup is kept rather than reconfigured.
    """
    dmm, _ = open_instruments(rm, args.dmm, None, need_scope=False)
    if not dmm.query("CONF?").strip('"').startswith("RES"):
        dmm.write(f"CONF:RES AUTO,{args.dmm_speed}")
    dmm.write("SAMP:COUN 1")
    out = args.out or default_name("ohms")
    t0 = time.perf_counter()
    vals = []
    with open(out, "w", newline="") as f:
        write_header_comments(f, args, f"# dmm_config={dmm.query('CONF?').strip()}\n")
        w = csv.writer(f)
        w.writerow(["wall_time", "t_s", "r_ohm"])
        print(f"Logging resistance to {out}, Ctrl-C to stop")
        try:
            while args.duration is None or time.perf_counter() - t0 < args.duration:
                r = read_dmm(dmm)
                t = time.perf_counter() - t0
                w.writerow([dt.datetime.now().isoformat(timespec="milliseconds"), t, r])
                f.flush()
                if r < OVERRANGE:
                    vals.append(r)
                print(f"t={t:7.2f}s  R={'OPEN' if r > OVERRANGE else f'{r:.4f} ohm'}")
        except KeyboardInterrupt:
            pass
    if vals:
        print(f"\n{len(vals)} readings: mean {statistics.fmean(vals):.4f}  min {min(vals):.4f}  "
              f"max {max(vals):.4f} ohm")


def fetch_waveform(scope, chan):
    """Download one channel as (times in s, volts).

    WORD format gives 16-bit codes; RAW mode returns the full acquisition record
    rather than the decimated screen record.
    """
    scope.write(f":WAVeform:SOURce CHANnel{chan}")
    scope.write(":WAVeform:FORMat WORD")
    scope.write(":WAVeform:BYTeorder LSBFirst")
    scope.write(":WAVeform:UNSigned 1")
    scope.write(":WAVeform:POINts:MODE RAW")
    scope.write(":WAVeform:POINts MAX")
    pre = [float(x) for x in scope.query(":WAVeform:PREamble?").split(",")]
    _, _, _, _, xinc, xorg, xref, yinc, yorg, yref = pre
    codes = scope.query_binary_values(":WAVeform:DATA?", datatype="H",
                                      is_big_endian=False, container=list)
    t = [(i - xref) * xinc + xorg for i in range(len(codes))]
    v = [(c - yref) * yinc + yorg for c in codes]
    return t, v


def cmd_capture(rm, args):
    dmm, scope = open_instruments(rm, args.dmm, args.scope, need_dmm=not args.no_dmm)
    chans = [args.ch_high, args.ch_low]
    # Only save the trigger channel if it is switched on at the scope
    if args.ch_trig and int(scope.query(f":CHANnel{args.ch_trig}:DISPlay?")):
        chans.append(args.ch_trig)

    # DMM readings either side of the capture give the DC shunt voltage for reference
    dmm_before = None
    if dmm is not None:
        setup_dmm(dmm, args)
        dmm_before = read_dmm(dmm)

    # Trigger and timebase are set on the scope front panel; here we only arm a single shot.
    scope.write(":STOP")
    scope.write(":SINGle")
    time.sleep(0.2)
    print("Armed - apply the step now (Ctrl-C to abort)")
    t_arm = time.time()
    try:
        # Operation status bit 3 (value 8) is Run; it clears once the single acquisition completes.
        while int(scope.query(":OPERegister:CONDition?")) & 8:
            if args.timeout and time.time() - t_arm > args.timeout:
                sys.exit("Timed out waiting for trigger")
            time.sleep(0.05)
    except KeyboardInterrupt:
        scope.write(":STOP")
        sys.exit("Aborted")
    t_trig = dt.datetime.now()

    waves = {c: fetch_waveform(scope, c) for c in chans}
    dmm_after = read_dmm(dmm) if dmm is not None else None
    t = waves[chans[0]][0]

    out = args.out or default_name("capture")
    extra = (f"# triggered {t_trig.isoformat()}\n"
             f"# dmm_reading_before={dmm_before} dmm_reading_after={dmm_after}\n"
             f"# v_dut = ch{args.ch_high} - ch{args.ch_low}; t=0 is the trigger point\n")
    with open(out, "w", newline="") as f:
        write_header_comments(f, args, extra)
        w = csv.writer(f)
        w.writerow(["t_s"] + [f"v_ch{c}" for c in chans] + ["v_dut_V"])
        vh, vl = waves[args.ch_high][1], waves[args.ch_low][1]
        for k in range(len(t)):
            w.writerow([t[k]] + [waves[c][1][k] for c in chans] + [vh[k] - vl[k]])
    print(f"{len(t)} points x {len(chans)} channels "
          f"({t[0]*1e3:.3f} to {t[-1]*1e3:.3f} ms) saved to {out}")
    scope.write(":RUN")


# ---------------------------------------------------------------- CLI

def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--backend", default="@py", help="VISA backend: '@py' (pyvisa-py) or '' for system VISA")
    p.add_argument("--dmm", help="DMM VISA address (default: auto-detect)")
    p.add_argument("--scope", help="scope VISA address (default: auto-detect)")
    p.add_argument("--r-shunt", type=float, default=10.6, help="shunt resistance in ohm (measure it!)")
    p.add_argument("--dmm-mode", choices=["volt", "current"], default="volt",
                   help="volt: DMM across shunt; current: DMM in series on its A input")
    p.add_argument("--dmm-range", default="1", help="DMM range (V or A), or AUTO (slow, ~0.9 s/read)")
    p.add_argument("--dmm-speed", type=str.upper, choices=["SLOW", "MED", "FAST"], default="MED",
                   help="DMM speed: SLOW ~700 ms, MED ~20 ms, FAST ~9 ms per reading (more noise)")
    p.add_argument("--ch-high", type=int, default=1, help="scope channel on DUT high side")
    p.add_argument("--ch-low", type=int, default=2, help="scope channel on DUT low side")
    p.add_argument("--t-ambient", type=float, help="ambient temperature in C (recorded in header)")
    p.add_argument("--note", default="", help="free-text note for the file header")
    p.add_argument("-o", "--out", help="output CSV path")
    sub = p.add_subparsers(dest="cmd", required=True)

    sub.add_parser("list", help="list VISA instruments")

    s = sub.add_parser("log", help="continuous logging")
    s.add_argument("--interval", type=float, default=0.5, help="seconds between samples (0 = as fast as possible)")
    s.add_argument("--scope-every", type=int, default=1,
                   help="read the scope every N samples; others are DMM-only (scope takes ~0.2 s)")
    s.add_argument("--duration", type=float, help="seconds to log (default: until Ctrl-C)")

    s = sub.add_parser("points", help="averaged points on Enter")
    s.add_argument("--samples", type=int, default=10, help="readings averaged per point")
    s.add_argument("--once", action="store_true", help="take one point, append it to --out, and exit")
    s.add_argument("--label", default="", help="label for --once")
    s.add_argument("--autoscale", type=float, nargs="?", const=0.05, default=None,
                   help="recentre CH1/CH2 before each point at this V/div (default 0.05)")
    s.add_argument("--low-from-dmm", action="store_true",
                   help="use the DMM shunt voltage as the DUT low-side voltage (shunt bottom at GND)")

    s = sub.add_parser("ohms", help="DMM-only resistance log (circuit unpowered)")
    s.add_argument("--duration", type=float, help="seconds to log (default: until Ctrl-C)")

    s = sub.add_parser("capture", help="single-shot waveform capture")
    s.add_argument("--ch-trig", type=int, default=3, help="extra channel to save (0 to skip)")
    s.add_argument("--timeout", type=float, default=0, help="seconds to wait for trigger (0 = forever)")
    s.add_argument("--no-dmm", action="store_true", help="don't use the DMM")

    args = p.parse_args()
    if getattr(args, "ch_trig", None) == 0:
        args.ch_trig = None
    rm = pyvisa.ResourceManager(args.backend)
    {"list": cmd_list, "log": cmd_log, "points": cmd_points, "ohms": cmd_ohms,
     "capture": cmd_capture}[args.cmd](rm, args)


if __name__ == "__main__":
    main()
