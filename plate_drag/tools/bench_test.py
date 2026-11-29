"""
bench_test.py - first power-up test of the Nucleo, NAU7802 and load cell.

    python tools/bench_test.py                 # auto-detects /dev/cu.usbmodem*
    python tools/bench_test.py --mass 100      # also run the known-mass gain step (grams)

Steps, each printing PASS or CHECK with the numbers behind it:
  1. status   'i' command: ADC found, measured sample rate, DRDY mode, I2C devices
  2. noise    10 s raw log with nothing on the cell: rate, noise (counts, uV, mN), drift
  3. gain     optional: a known mass on the cell's free end, pulling in the drag
              direction (downstream, the way the end-face arrow points)
              -> N/count and the cell's rated output (mV/V); then remove it
              -> return to zero (hysteresis, creep)
  4. stream   back to stream mode: 320 lines/s of floats?
The raw data goes to logs/bench_<time>.csv (columns step,t_s,counts).
"""
import argparse
import glob
import os
import statistics as st
import sys
import time

try:
    import serial
except ImportError:
    sys.exit("pip install pyserial")

G = 9.80665
F_MAX = 1.0 * G              # 1 kg cell
AVDD = 3.0                   # NAU7802 internal LDO (board.h NAU_VLDO_CODE = 5)
PGA = 128
UV_PER_COUNT = 0.5 * AVDD / PGA / 2 ** 23 * 1e6     # 24-bit ADC, input range +-AVDD/2/PGA
# measured with 100 g on 28 Oct (the nominal 1 mV/V at 3.0 V predicted 4.57e-6)
N_PER_COUNT_NOM = 8.8742e-6


def lines(ser, seconds):
    """Yield (host_time, line) for `seconds`."""
    end = time.time() + seconds
    buf = b""
    while time.time() < end:
        buf += ser.read(ser.in_waiting or 1)
        while b"\n" in buf:
            ln, buf = buf.split(b"\n", 1)
            yield time.time(), ln.decode(errors="replace").strip()


def raw_block(ser, seconds):
    """Record `seconds` of raw-mode R lines; returns device times [s] and counts."""
    ser.write(b"r")
    t, c = [], []
    for _, ln in lines(ser, seconds):
        if ln.startswith("R,"):
            f = ln.split(",")
            try:
                t.append(int(f[1]) * 1e-6)
                c.append(int(f[2]))
            except (ValueError, IndexError):
                pass
    ser.write(b"q")
    time.sleep(0.2)
    ser.reset_input_buffer()
    # unwrap the 32-bit microsecond counter
    for i in range(1, len(t)):
        while t[i] < t[i - 1]:
            t[i] += 2 ** 32 * 1e-6
    return t, c


def report(name, ok, msg):
    print(f"[{'PASS ' if ok else 'CHECK'}] {name}: {msg}")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port")
    ap.add_argument("--mass", type=float, help="known mass in grams for the gain step")
    ap.add_argument("--seconds", type=float, default=10.0)
    a = ap.parse_args()
    port = a.port or (sorted(glob.glob("/dev/cu.usbmodem*")) or [None])[0]
    if not port:
        sys.exit("no /dev/cu.usbmodem* found - is the Nucleo plugged in?")
    os.makedirs("logs", exist_ok=True)
    log = open(time.strftime("logs/bench_%Y%m%d_%H%M%S.csv"), "w")
    log.write("step,t_s,counts\n")

    with serial.Serial(port, 115200, timeout=0.1) as ser:
        print(f"port {port} - waiting 4 s for boot/tare (keep the cell still)...")
        time.sleep(4.0)
        ser.write(b"q")
        time.sleep(0.3)
        ser.reset_input_buffer()

        # 1. status
        ser.write(b"i")
        status = [ln for _, ln in lines(ser, 1.0) if ln.startswith("#")]
        print("\n".join("    " + s for s in status))
        s = " ".join(status)
        report("I2C sees NAU7802 at 0x2A", "0x2A" in s, "")
        report("bridge ADC initialised", "ok=1" in s, "")
        sps = None
        if "sps=" in s:
            try:
                sps = float(s.split("sps=")[1].split()[0])
            except ValueError:
                pass
        report("sample rate", sps is not None and 300 <= sps <= 340, f"{sps} SPS (expect 320 +/- 3 %)")
        if "ok=1" in s:
            report("DRDY wire", "drdy=pin" in s, "pin" if "drdy=pin" in s else "falling back to I2C polling - check INT -> D7")
        else:
            print("[ -- ] DRDY wire: not tested (NAU7802 not initialised)")
        if "0x2A" not in s:
            print("    -> NAU7802 not on the bus: check SDA->D14 (PB9), SCL->D15 (PB8), VIN->5V, GND on the Adafruit NAU7802 board")

        # 2. noise
        print(f"\nnoise test: leave the cell unloaded and still for {a.seconds:.0f} s ...")
        t, c = raw_block(ser, a.seconds)
        for ti, ci in zip(t, c):
            log.write(f"noise,{ti:.6f},{ci}\n")
        if len(c) < 10:
            report("raw data", False, f"only {len(c)} samples - nothing streaming")
            return
        rate = (len(t) - 1) / (t[-1] - t[0])
        sd = st.pstdev(c)
        n = len(c)
        mt = sum(t) / n
        mc = sum(c) / n
        # least-squares drift slope [counts/s]
        slope = sum((ti - mt) * (ci - mc) for ti, ci in zip(t, c)) / sum((ti - mt) ** 2 for ti in t)
        report("raw rate", 300 <= rate <= 340, f"{rate:.1f} SPS")
        report("zero offset", abs(mc) < 0.5 * 2 ** 23, f"{mc:.0f} counts ({mc * UV_PER_COUNT / 1000:.3f} mV) - not saturated")
        report("noise", sd * UV_PER_COUNT < 0.6,
               f"{sd:.0f} counts rms = {sd * UV_PER_COUNT:.3f} uV = {sd * N_PER_COUNT_NOM * 1e3:.2f} mN per sample "
               f"(design assumes 0.3 uV / ~1.0 mN at 3.0 V excitation)")
        report("drift", abs(slope * N_PER_COUNT_NOM) < 0.05e-3,
               f"{slope * N_PER_COUNT_NOM * 1e3 * 60:.2f} mN/min (warm-up drift is normal for the first ~10 min)")

        # 3. gain with a known mass
        if a.mass:
            input(f"\nload the cell with {a.mass:g} g IN THE DRAG DIRECTION: clamp the fixed block so the cell's\n"
                  f"downstream face (end-face arrow) points DOWN and hang the mass from the free end,\n"
                  f"or the cell lying as installed with a string over a pulley pulling downstream. Then press Enter ")
            time.sleep(1.0)
            t1, c1 = raw_block(ser, 4.0)
            input("remove the mass, then press Enter ")
            time.sleep(1.0)
            t2, c2 = raw_block(ser, 4.0)
            for tag, tt, cc in (("loaded", t1, c1), ("unloaded", t2, c2)):
                for ti, ci in zip(tt, cc):
                    log.write(f"{tag},{ti:.6f},{ci}\n")
            d = st.mean(c1) - st.mean(c)
            F = a.mass * 1e-3 * G
            npc = F / d if d else float("nan")
            mvv = (abs(d) * UV_PER_COUNT * 1e-3) / (AVDD * F / F_MAX)
            ret = (st.mean(c2) - st.mean(c)) * abs(npc) * 1e3
            report("gain", 0.7 < mvv < 1.3, f"{d:.0f} counts for {a.mass:g} g -> {npc:.4e} N/count, rated output {mvv:.3f} mV/V"
                   + ("  (counts fell: fine - keep the NEGATIVE N/count so drag reads positive)" if d < 0 else ""))
            report("return to zero", abs(ret) < 0.5, f"{ret:+.2f} mN after unloading")
            print(f"    -> put CAL_NEWTON_PER_COUNT {npc:.4e}f in firmware/include/calibration.h (or run tools/calibrate.py static)")

        # 4. stream
        ser.write(b"s")
        got = [(ht, ln) for ht, ln in lines(ser, 5.0) if ln and ln[0].isdigit()]
        vals = []
        for _, ln in got:
            try:
                vals.append(float(ln))
            except ValueError:
                pass
        r = len(vals) / 5.0
        report("320 Hz stream", 315 <= r <= 325 and len(vals) == len(got), f"{r:.1f} lines/s, {len(got) - len(vals)} malformed")
    print(f"\nraw data saved to {log.name}")


if __name__ == "__main__":
    main()
