"""
logger.py - record the sensor's serial output with host timestamps.

    python tools/logger.py --port /dev/tty.usbmodemXXXX --out logs/run1.csv [--seconds 120]

Sends a mode command first ('r' = raw by default), writes every line prefixed
with the host receive time, and puts the board back in stream mode ('s') on
exit. The host time is time.time(), so a ground-truth logger on the same
machine shares the clock.

Output CSV columns: host_t,kind,f1,f2,...
  kind R, V, E  firmware raw-mode lines, copied as they arrive
  kind #        firmware status/comment line, quoted
  kind S        stream mode: one bare speed value per line
calibrate.py read_log() parses this format.
"""
import argparse
import os
import sys
import time

try:
    import serial
except ImportError:
    sys.exit("pip install pyserial")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--seconds", type=float, default=0, help="0 = until Ctrl-C")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--cmd", default="r", help="mode command to send first (r=raw, s=stream)")
    a = ap.parse_args()

    os.makedirs(os.path.dirname(os.path.abspath(a.out)), exist_ok=True)
    with serial.Serial(a.port, a.baud, timeout=0.1) as ser, open(a.out, "w") as f:
        ser.reset_input_buffer()
        ser.write(a.cmd.encode())
        f.write("host_t,kind,f1,f2,f3,f4,f5,f6\n")
        t_end = time.time() + a.seconds if a.seconds > 0 else float("inf")
        n = 0
        buf = b""
        try:
            while time.time() < t_end:
                buf += ser.read(ser.in_waiting or 1)
                while b"\n" in buf:
                    line, buf = buf.split(b"\n", 1)
                    t = time.time()
                    s = line.decode(errors="replace").strip()
                    if not s:
                        continue
                    if s[0] in "RVE":
                        f.write(f"{t:.6f},{s}\n")
                    elif s[0] == "#":
                        f.write(f"{t:.6f},#,\"{s[1:].strip()}\"\n")
                    else:                      # stream mode: bare float
                        f.write(f"{t:.6f},S,{s}\n")
                    n += 1
                    if n % 2000 == 0:
                        print(f"\r{n} lines", end="", flush=True)
        except KeyboardInterrupt:
            pass
        finally:
            ser.write(b"s")
    print(f"\nwrote {n} lines to {a.out}")


if __name__ == "__main__":
    main()
