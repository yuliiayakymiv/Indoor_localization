#!/usr/bin/env python3
"""
Distance calibration for cs_multi_initiator.

The firmware turns a raw CS estimate into a distance with
    distance = (raw - OFFSET) / SLOPE
for each method (IFFT, phase slope, RTT), see "Distance calibration" in src/main.c.
This script measures raw values at distances you know (tape measure) and fits
SLOPE and OFFSET again.

1) Capture (mobile node built with "-DCONFIG_IL_AUTO_LAYOUT=n" "-DCONFIG_IL_RAW_OUTPUT=y",
   one beacon switched on, mobile node on USB). Put the boards at a known distance and run:

       python calibrate.py capture --port COM8 --beacon 3 --dist 1.0

   It reads $RAW lines of that beacon until it has --n samples (default 30) and appends
   them to calib.csv. Repeat for every distance (e.g. 0.5 1 1.5 2 3 4 m).

2) Fit:

       python calibrate.py fit                # prints the new #define lines
       python calibrate.py fit --apply        # also writes them into src/main.c

Needs pyserial for capture:  python -m pip install pyserial
"""
import argparse
import csv
import math
import os
import re
import statistics
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
DEFAULT_CSV = os.path.join(HERE, "calib.csv")
MAIN_C = os.path.join(HERE, "src", "main.c")
METHODS = ("ifft", "phase", "rtt")

RAW_RE = re.compile(r"\$RAW,(\d+),(\d+),(-?\d+),(-?\d+),(-?\d+)\*([0-9A-Fa-f]{2})")


def checksum_ok(line):
    try:
        body = line[line.index("$") + 1:line.index("*")]
        want = int(line[line.index("*") + 1:line.index("*") + 3], 16)
    except ValueError:
        return False
    cs = 0
    for ch in body:
        cs ^= ord(ch)
    return cs == want


def capture(args):
    try:
        import serial
    except ImportError:
        sys.exit("pyserial is missing:  python -m pip install pyserial")

    new_file = not os.path.exists(args.csv)
    got = 0
    samples = []
    seen_any = False
    print(f"Distance {args.dist:.3f} m, beacon IL_B{args.beacon}, waiting for {args.n} $RAW lines "
          f"on {args.port} (Ctrl+C to stop)")
    with serial.Serial(args.port, 115200, timeout=1) as ser, \
            open(args.csv, "a", newline="") as f:
        w = csv.writer(f)
        if new_file:
            w.writerow(["true_m", "beacon", "ifft_mm", "phase_mm", "rtt_mm", "t"])
        last_data = time.time()
        while got < args.n:
            line = ser.readline().decode(errors="replace").strip()
            if not line:
                if time.time() - last_data > 30:
                    print("  nothing from that beacon for 30 s - is it on, and is this the "
                          "mobile node built with CONFIG_IL_RAW_OUTPUT=y?")
                    last_data = time.time()
                continue
            if line.startswith("$RNG") or line.startswith("$POS"):
                seen_any = True
            m = RAW_RE.search(line)
            if not m or not checksum_ok(m.group(0)):
                continue
            seen_any = True
            if int(m.group(2)) != args.beacon:
                continue
            ifft, phase, rtt = (int(m.group(i)) for i in (3, 4, 5))
            w.writerow([f"{args.dist:.3f}", args.beacon, ifft, phase, rtt, int(time.time())])
            f.flush()
            got += 1
            samples.append(ifft)
            last_data = time.time()
            print(f"  {got:3d}/{args.n}  ifft {ifft:6d}  phase {phase:6d}  rtt {rtt:6d} mm")
    print(f"Saved {got} samples to {args.csv}")
    if len(samples) >= 5:
        q = statistics.quantiles(samples, n=4)
        spread = (q[2] - q[0]) / 1000.0
        print(f"IFFT median {statistics.median(samples) / 1000:.2f} m, spread (IQR) {spread:.2f} m")
        if spread > 0.4:
            print("WARNING: the readings jump a lot (spread > 0.4 m). This distance is probably "
                  "spoiled by reflections or a weak signal - fix the setup and measure it again.")


def linfit(xs, ys):
    """Least squares y = a*x + b. Returns a, b."""
    n = len(xs)
    mx, my = sum(xs) / n, sum(ys) / n
    sxx = sum((x - mx) ** 2 for x in xs)
    sxy = sum((x - mx) * (y - my) for x, y in zip(xs, ys))
    a = sxy / sxx
    return a, my - a * mx


def fit(args):
    rows = []
    with open(args.csv, newline="") as f:
        for r in csv.DictReader(f):
            if args.beacon and int(r["beacon"]) != args.beacon:
                continue
            rows.append(r)
    if not rows:
        sys.exit(f"No samples in {args.csv}")

    dists = sorted({float(r["true_m"]) for r in rows})
    if len(dists) < 2:
        sys.exit("Need samples at 2 or more different distances (better 5-6, from 0.5 to 4 m)")

    print(f"{len(rows)} samples at {len(dists)} distances: "
          + ", ".join(f"{d:g} m" for d in dists))
    print()
    print(" true_m |   n | median raw ifft / phase / rtt (m)")
    cols = {"ifft": "ifft_mm", "phase": "phase_mm", "rtt": "rtt_mm"}
    med = {m: {} for m in METHODS}
    for d in dists:
        here = [r for r in rows if float(r["true_m"]) == d]
        line = f" {d:6.3f} | {len(here):3d} |"
        for m in METHODS:
            # 0 or -1 = the method gave nothing for that sample
            vals = [int(r[cols[m]]) / 1000.0 for r in here if int(r[cols[m]]) > 0]
            if len(vals) >= max(3, len(here) / 2):
                med[m][d] = statistics.median(vals)
                line += f" {med[m][d]:7.3f}"
            else:
                line += "     n/a"
        print(line)
    print()

    result = {}
    for m in METHODS:
        pts = sorted(med[m].items())
        if len(pts) < max(2, min(3, len(dists))) or len(pts) < len(dists) - 1:
            print(f"{m:5s}: no data at most distances, weight 0")
            continue
        xs, ys = [p[0] for p in pts], [p[1] for p in pts]
        slope, offset = linfit(xs, ys)
        if slope <= 0.05:
            print(f"{m:5s}: raw does not grow with distance (slope {slope:.3f}), weight 0")
            continue
        # error of the calibrated distance at every tape distance
        errs = [(y - offset) / slope - x for x, y in pts]
        rms = math.sqrt(sum(e * e for e in errs) / len(errs))
        # spread of single samples (how noisy one estimate is), in calibrated metres
        spread = []
        for d in dists:
            vals = [int(r[cols[m]]) / 1000.0 for r in rows
                    if float(r["true_m"]) == d and int(r[cols[m]]) > 0]
            if len(vals) >= 3 and d in med[m]:
                spread.append(statistics.pstdev(vals) / slope)
        noise = statistics.mean(spread) if spread else float("nan")
        result[m] = dict(slope=slope, offset=offset, rms=rms, noise=noise)
        print(f"{m:5s}: SLOPE {slope:.3f}  OFFSET {offset:+.3f} m   "
              f"fit error RMS {rms * 100:5.1f} cm, single-sample noise {noise * 100:5.1f} cm")
        print("        error per distance: "
              + ", ".join(f"{x:g} m: {e * 100:+.0f} cm" for (x, _), e in zip(pts, errs)))

    if not result:
        sys.exit("No method could be fitted")

    # Expected error of one firmware distance: fit error plus the noise left after the
    # median of 5 estimates the firmware takes (~ noise / sqrt(5)).
    for r in result.values():
        n = r["noise"] if math.isfinite(r["noise"]) else 0.0
        r["err"] = math.sqrt(r["rms"] ** 2 + n * n / 5)
    # weights: inverse of the squared error; drop methods much worse than the best
    best = min(r["err"] for r in result.values())
    weights = {}
    for m in METHODS:
        r = result.get(m)
        if r is None or r["err"] > max(3 * best, 0.10):
            weights[m] = 0.0
        else:
            weights[m] = 1.0 / max(r["err"], 0.02) ** 2
    total = sum(weights.values())
    weights = {m: round(w / total, 2) for m, w in weights.items()}

    old = {"ifft": (1.30, 0.70), "phase": (1.786, 1.307), "rtt": (2.35, 4.05)}
    names = {"ifft": ("IFFT_SLOPE", "IFFT_OFFSET_M", "IFFT_WEIGHT"),
             "phase": ("PHASE_SLOPE_SLOPE", "PHASE_SLOPE_OFFSET_M", "PHASE_WEIGHT"),
             "rtt": ("RTT_SLOPE", "RTT_OFFSET_M", "RTT_WEIGHT")}
    defines = {}
    for m in METHODS:
        s, o = (result[m]["slope"], result[m]["offset"]) if m in result else old[m]
        defines[names[m][0]] = f"{s:.3f}f"
        defines[names[m][1]] = f"{o:.3f}f"
        defines[names[m][2]] = f"{weights[m]:.2f}f"

    # how good the combined distance would have been
    print()
    print("Combined distance with these weights (median per distance):")
    for d in dists:
        num = den = 0.0
        for m in METHODS:
            if weights[m] > 0 and d in med[m]:
                num += weights[m] * (med[m][d] - result[m]["offset"]) / result[m]["slope"]
                den += weights[m]
        if den:
            print(f"  {d:5.2f} m -> {num / den:5.2f} m  ({(num / den - d) * 100:+.0f} cm)")

    print()
    print("New values for src/main.c:")
    for k, v in defines.items():
        print(f"#define {k:<20s} ({v[:-1]}f)")

    if args.apply:
        with open(MAIN_C, newline="") as f:
            src = f.read()
        for k, v in defines.items():
            src, n = re.subn(rf"(#define\s+{k}\s+)\([^)]*\)", rf"\g<1>({v})", src)
            if n != 1:
                sys.exit(f"Could not find #define {k} in {MAIN_C}, nothing written")
        bak = MAIN_C + ".bak"
        if not os.path.exists(bak):
            with open(bak, "w", newline="") as f, open(MAIN_C, newline="") as g:
                f.write(g.read())
        with open(MAIN_C, "w", newline="") as f:
            f.write(src)
        print(f"\nWritten into {MAIN_C} (old file kept as main.c.bak). "
              "Rebuild and reflash the mobile node AND all beacons.")


def main():
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = p.add_subparsers(dest="cmd", required=True)
    c = sub.add_parser("capture", help="read $RAW lines at one known distance")
    c.add_argument("--port", required=True, help="COM port of the mobile node, e.g. COM8")
    c.add_argument("--dist", type=float, required=True, help="tape distance in metres")
    c.add_argument("--beacon", type=int, default=3, help="beacon id that is switched on")
    c.add_argument("--n", type=int, default=30, help="samples to take")
    c.add_argument("--csv", default=DEFAULT_CSV)
    c.set_defaults(func=capture)
    f = sub.add_parser("fit", help="fit SLOPE/OFFSET from calib.csv")
    f.add_argument("--csv", default=DEFAULT_CSV)
    f.add_argument("--beacon", type=int, default=0, help="only this beacon (default: all)")
    f.add_argument("--apply", action="store_true", help="write the values into src/main.c")
    f.set_defaults(func=fit)
    args = p.parse_args()
    args.func(args)


if __name__ == "__main__":
    main()
