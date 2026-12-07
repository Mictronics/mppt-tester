#!/usr/bin/env python3
"""
MPPT tester: acquisition and evaluation on the PC.
Michael Wolf, Mictronics (c) 2026

Live measurement: python3 mppt_tracer.py --port /dev/ttyACM0 --runs 3
Evaluation:       python3 mppt_tracer.py --replay mppt_20261125_120000.log

Setup (from the project root):
  python3 -m venv .venv && source .venv/bin/activate   # Windows: .venv\\Scripts\\activate
  pip install -r mppt_tracer/requirements.txt
"""
import argparse
import csv
import sys
import time
from dataclasses import dataclass
from datetime import datetime

import numpy as np


# ---------------------------------------------------------------- Protocol
@dataclass
class Sweep:
    temp: float
    voc: float
    up: np.ndarray      # columns: code, V, I
    down: np.ndarray


def parse_log(lines):
    """Splits the serial capture into individual measurements (BEGIN..END)."""
    sweeps, cur = [], None
    for raw in lines:
        line = raw.strip()
        if not line:
            continue
        if line == "BEGIN":
            cur = {"T": float("nan"), "VOC": float("nan"), "U": [], "D": []}
        elif line == "END" and cur is not None:
            if len(cur["U"]) >= 5 and len(cur["D"]) >= 5:
                sweeps.append(Sweep(cur["T"], cur["VOC"],
                                    np.array(cur["U"], float), np.array(cur["D"], float)))
            cur = None
        elif line.startswith("ERR"):
            print("Device reports:", line, file=sys.stderr)
            cur = None                  # ERR may arrive mid-sweep: drop the partial run
        elif cur is not None:
            parts = line.split(",")
            try:
                if parts[0] == "T":
                    cur["T"] = float(parts[1])
                elif parts[0] == "VOC":
                    cur["VOC"] = float(parts[1])
                elif parts[0] in ("U", "D"):
                    cur[parts[0]].append((float(parts[1]), float(parts[2]), float(parts[3])))
            except (ValueError, IndexError):
                pass        # ignore corrupt line
    return sweeps


def acquire(port, baud, runs, pause, logname):
    import serial  # only needed for live operation
    lines = []
    with serial.Serial(port, baud, timeout=0.5) as ser, open(logname, "w") as log:
        time.sleep(2.0)                      # wait for the board reset
        boot = ser.read(ser.in_waiting).decode(errors="replace")   # boot status, e.g. INA228 not found
        log.write(boot)
        lines.extend(boot.splitlines(keepends=True))
        for r in range(runs):
            ser.write(b"s\n")
            t_end = time.time() + 20
            got_end = False
            while time.time() < t_end:
                raw = ser.readline().decode(errors="replace")
                if not raw:
                    continue
                log.write(raw)
                lines.append(raw)
                if raw.startswith("ERR") or raw.strip() == "END":
                    got_end = True
                    break
            if not got_end:
                print(f"Run {r + 1}: timeout", file=sys.stderr)
            if r < runs - 1:
                time.sleep(pause)            # let the MOSFET cool down
    return lines


# ---------------------------------------------------------------- Evaluation
def evaluate(data, voc):
    """data: columns code, V, I. Returns: dict with Vmpp, Impp, Pmpp, Isc, FF, k."""
    d = data[np.isfinite(data[:, 1]) & np.isfinite(data[:, 2])]
    d = d[np.argsort(d[:, 1])]                 # sort by voltage
    v, i = d[:, 1], d[:, 2]
    p = v * i
    k = int(np.argmax(p))

    # contiguous window around the maximum (P >= 98 % of Pmax)
    thr = 0.98 * p[k]
    lo = k
    while lo > 0 and p[lo - 1] >= thr:
        lo -= 1
    hi = k
    while hi < len(p) - 1 and p[hi + 1] >= thr:
        hi += 1
    while hi - lo < 4:                         # at least 5 points for the fit
        if lo > 0:
            lo -= 1
        if hi - lo < 4 and hi < len(p) - 1:
            hi += 1
        if lo == 0 and hi == len(p) - 1:
            break
    vw, iw, pw = v[lo:hi + 1], i[lo:hi + 1], p[lo:hi + 1]

    # cubic, not parabola: the P-V curve is asymmetric, a parabola would be slightly offset
    deg_p = 3 if len(vw) >= 7 else 2
    cp = np.polyfit(vw, pw, deg_p)
    grid = np.linspace(vw.min(), vw.max(), 4001)
    vmpp = float(grid[np.argmax(np.polyval(cp, grid))])
    deg = 2 if len(vw) >= 5 else 1
    impp = float(np.polyval(np.polyfit(vw, iw, deg), vmpp))
    pmpp = vmpp * impp

    # Isc: line through the 5 lowest-voltage points, evaluated at V = 0
    n = min(5, len(v))
    isc = float(np.polyval(np.polyfit(v[:n], i[:n], 1), 0.0)) if n >= 2 else float(i[0])
    isc = max(isc, float(i.max()))

    return {"Vmpp": vmpp, "Impp": impp, "Pmpp": pmpp, "Isc": isc,
            "Voc": voc, "k": vmpp / voc, "FF": pmpp / (voc * isc)}


def summarize(sweeps):
    rows = []
    for n, s in enumerate(sweeps, 1):
        for name, data in (("up", s.up), ("down", s.down)):
            r = evaluate(data, s.voc)
            r.update({"run": n, "dir": name, "T": s.temp})
            rows.append(r)
    return rows


def print_summary(rows):
    print(f"{'Run':>4} {'Dir':>6} {'T/C':>6} {'Voc/V':>7} {'Vmpp/V':>7} {'Impp/A':>7} "
          f"{'Pmpp/W':>7} {'Isc/A':>7} {'k=Vmpp/Voc':>10} {'FF':>6}")
    for r in rows:
        print(f"{r['run']:>4} {r['dir']:>6} {r['T']:>6.1f} {r['Voc']:>7.3f} {r['Vmpp']:>7.3f} "
              f"{r['Impp']:>7.4f} {r['Pmpp']:>7.3f} {r['Isc']:>7.4f} {r['k']:>10.3f} {r['FF']:>6.3f}")
    print()
    for key, unit in (("Vmpp", "V"), ("Impp", "A"), ("Pmpp", "W"), ("Voc", "V"), ("Isc", "A"), ("k", "")):
        vals = np.array([r[key] for r in rows])
        print(f"{key:>5}: mean {vals.mean():.4f} {unit}   std dev (s) {vals.std(ddof=1) if len(vals) > 1 else 0:.4f}")
    up = np.array([r["Pmpp"] for r in rows if r["dir"] == "up"])
    dn = np.array([r["Pmpp"] for r in rows if r["dir"] == "down"])
    hyst = 100 * (dn.mean() - up.mean()) / up.mean()
    hint = "  (above 1 % -> module/light too slow, measure slower)" if abs(hyst) > 1 else ""
    print(f"Hysteresis Pmpp (down - up): {hyst:+.2f} %{hint}")


def save_csv(sweeps, rows, stem):
    with open(stem + "_raw.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["run", "dir", "T_C", "dac_code", "V", "I", "P"])
        for n, s in enumerate(sweeps, 1):
            for name, data in (("up", s.up), ("down", s.down)):
                for c, v, i in data:
                    w.writerow([n, name, s.temp, int(c), f"{v:.4f}", f"{i:.5f}", f"{v * i:.5f}"])
    with open(stem + "_summary.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["run", "dir", "T_C", "Voc", "Vmpp", "Impp", "Pmpp", "Isc", "k", "FF"])
        for r in rows:
            w.writerow([r["run"], r["dir"], r["T"]] +
                       [f"{r[k]:.5f}" for k in ("Voc", "Vmpp", "Impp", "Pmpp", "Isc", "k", "FF")])


def smooth(x, w=5):
    """Moving average in sweep order; edges padded so the end points stay put."""
    if len(x) < w:
        return x
    return np.convolve(np.pad(x, w // 2, mode="edge"), np.ones(w) / w, mode="valid")


def plot(sweeps, rows, png):
    import matplotlib
    if png:
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(figsize=(8, 5))
    ax2 = ax.twinx()
    for n, s in enumerate(sweeps, 1):
        for data, ls in ((s.up, "-"), (s.down, "--")):
            v, i = smooth(data[:, 1]), smooth(data[:, 2])  # display only, evaluation uses raw
            ax.plot(v, i, ls, color="tab:blue", lw=1, alpha=0.8)
            ax2.plot(v, v * i, ls, color="tab:red", lw=1, alpha=0.8)
    vm = np.mean([r["Vmpp"] for r in rows])
    im = np.mean([r["Impp"] for r in rows])
    ax.plot([vm], [im], "ko")
    ax.annotate(f"MPP {vm:.2f} V / {im:.3f} A\n{vm * im:.2f} W", (vm, im),
                textcoords="offset points", xytext=(-150, -40),
                arrowprops={"arrowstyle": "->"})
    ax.set_xlabel("Voltage V / V")
    ax.set_ylabel("Current I / A", color="tab:blue")
    ax2.set_ylabel("Power P / W", color="tab:red")
    ax.set_ylim(bottom=0)
    ax2.set_ylim(bottom=0)
    ax.grid(alpha=0.3)
    ax.set_title("I-V and P-V curves (solid: up, dashed: down)")
    fig.tight_layout()
    if png:
        fig.savefig(png, dpi=130)
        print("Plot:", png)
    else:
        plt.show()


# ---------------------------------------------------------------- calibration readout
def read_mode(port, baud, interval, load=False):
    """Poll 'v' and show calibrated + raw V/I/T; Ctrl+C to stop.

    load=True keeps the MOSFET fully on (current calibration) until Ctrl+C or the firmware's auto-off.
    """
    import serial
    print(f"{'V cal':>9} {'I cal':>10} {'T cal':>7} | {'V raw':>9} {'I raw':>10} {'T raw':>7}")
    with serial.Serial(port, baud, timeout=1.0) as ser:
        time.sleep(2.0)
        ser.reset_input_buffer()
        try:
            if load:
                ser.write(b"l\n")
                reply = ser.readline().decode(errors="replace").strip()
                if reply != "OK,load on":
                    sys.exit(f"Load not switched on: {reply or 'no reply (old firmware?)'}")
            while True:
                ser.write(b"v\n")
                f = ser.readline().decode(errors="replace").strip().split(",")
                if len(f) == 12 and f[0] == "V":
                    v, i, t, vr, ir, tr = (f[k] for k in (1, 3, 5, 7, 9, 11))
                    print(f"{v:>9} {i:>10} {t:>7} | {vr:>9} {ir:>10} {tr:>7}", flush=True)
                elif f != [""]:
                    print(",".join(f), flush=True)
                    if "load off" in ",".join(f):
                        break
                time.sleep(interval)
        except KeyboardInterrupt:
            pass
        finally:
            if load:
                ser.write(b"o\n")
                ser.flush()


# ---------------------------------------------------------------- main
def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", help="serial port, e.g. /dev/ttyACM0 or COM5")
    ap.add_argument("--baud", type=int, default=250000)
    ap.add_argument("--runs", type=int, default=3, help="number of measurements (default 3)")
    ap.add_argument("--pause", type=float, default=3.0, help="pause between measurements in s")
    ap.add_argument("--replay", help="evaluate a saved capture (.log) instead of hardware")
    ap.add_argument("--read", action="store_true",
                    help="calibration readout: live calibrated + raw V/I/T (load off), Ctrl+C to stop")
    ap.add_argument("--load", action="store_true",
                    help="like --read, with the MOSFET fully on for current calibration "
                         "(lab supply with current limit <= 2 A ONLY, never a battery)")
    ap.add_argument("--png", help="save plot as PNG instead of showing it")
    ap.add_argument("--no-plot", action="store_true")
    a = ap.parse_args()

    if a.read or a.load:
        if not a.port:
            ap.error("--read/--load needs --port")
        return read_mode(a.port, a.baud, 0.5, a.load)

    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    if a.replay:
        with open(a.replay) as f:
            lines = f.readlines()
        stem = a.replay.rsplit(".", 1)[0]
    elif a.port:
        stem = f"mppt_{stamp}"
        lines = acquire(a.port, a.baud, a.runs, a.pause, stem + ".log")
    else:
        ap.error("specify --port or --replay")

    sweeps = parse_log(lines)
    if not sweeps:
        sys.exit("No valid measurement received.")
    rows = summarize(sweeps)
    print_summary(rows)
    save_csv(sweeps, rows, stem)
    if not a.no_plot:
        plot(sweeps, rows, a.png)


if __name__ == "__main__":
    main()