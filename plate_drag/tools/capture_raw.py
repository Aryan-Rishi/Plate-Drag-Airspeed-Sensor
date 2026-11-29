"""
capture_raw.py - log the board's raw ADC counts (R lines) for a fixed time.

    python tools/capture_raw.py --seconds 60 --out logs/test.csv [--port /dev/cu.usbmodemXXXX]

Writes t_s,counts with t_s in device time (seconds, not unwrapped), then puts
the board back in stream mode. Used for the dead-weight, sign and noise checks;
make_figures.py reads several of these logs.
"""
import argparse
import glob
import sys
import time

import serial


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port")
    ap.add_argument("--seconds", type=float, default=60.0)
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    port = a.port or (sorted(glob.glob("/dev/cu.usbmodem*")) or [None])[0]
    if not port:
        sys.exit("no /dev/cu.usbmodem* found - is the Nucleo plugged in?")
    with serial.Serial(port, 115200, timeout=0.1) as s, open(a.out, "w") as f:
        # quiet the board and flush whatever it was streaming, then switch to raw mode
        s.write(b"q")
        time.sleep(0.3)
        s.reset_input_buffer()
        s.write(b"r")
        f.write("t_s,counts\n")
        buf, end, bad = b"", time.time() + a.seconds, 0
        while time.time() < end:
            buf += s.read(s.in_waiting or 1)
            while b"\n" in buf:
                ln, buf = buf.split(b"\n", 1)
                p = ln.decode(errors="replace").strip().split(",")
                # R,t_us,counts[,acc]; lines cut up by dropped bytes are counted and skipped
                if p[0] == "R" and len(p) >= 3 and p[1].isdigit() and p[2].lstrip("-").isdigit():
                    f.write(f"{int(p[1]) * 1e-6:.6f},{p[2]}\n")
                elif p[0].startswith("R"):
                    bad += 1
        s.write(b"s")
    print(f"saved {a.out}" + (f" ({bad} garbled R lines skipped)" if bad else ""))


if __name__ == "__main__":
    main()
