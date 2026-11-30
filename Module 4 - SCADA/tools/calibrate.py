#!/usr/bin/env python3
"""
THE CITADEL - DEPARTMENT OF ELECTRICAL & COMPUTER ENGINEERING
Engineer:  Thomas Bassett
Created:   2026-11-25
Modified:  2026-11-30

Project:   Smart Grid Test Bench
Module:    M4 - Supervisory Control and Data Acquisition (SCADA)
Level:     1C - Local Controllers
File:      Two-point Channel Calibration (CAP-M4-26).

Purpose:   Calibrates one channel of a node against reference meter. Node reading is taken w/o
           correction @ two levels, each beside a reference reading typed by operator; constants
           are solved, written to node, read back, and checked; and both points are recorded w/
           constants in calibration record.

Usage:     python3 tools/calibrate.py PORT NODE POINT {V|I} [--seconds 3] [--y1 REF --y2 REF]
               PORT    serial port of seg 1          NODE   e.g. NODE-SY1
               POINT   MP of channel, e.g. MP-29     V|I    voltage or current channel
           Record: results/calibration.csv (one row per calibration, appended).

Notes:     Host service must stopped first (bus can only have one master).
           Node applies y = gain * x + offset to every sample. On an AC channel, samples have
           zero mean, so offset would add to RMS reading non-linearly. AC channels
           are given gain only (least squares through both points) with offset 0, and residual @
           each point is recorded. Constants of Design Report equation (23) are printed for
           comparison. A DC channel is given gain and offset of equation (23).
           Previous constants are restored if run is stopped before new ones are written.
"""
import argparse
import csv
import statistics
import struct
import sys
import time
from datetime import datetime
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent  # package root
sys.path.insert(0, str(ROOT / "host"))
from sgtb_modbus import Master, load_tags  # noqa: E402

HR_CAL_BASE = 110      # first calibration reg; channel c @ 110 + 4c (gain, offset as f32)
STATUS_CAL_VALID = 2   # status bit: calibration constants valid
FIELDS = ["time", "node", "mp", "quantity", "channel", "kind", "x1", "y1", "x2", "y2", "gain", "offset",
          "residual1_pct", "residual2_pct", "eq23_gain", "eq23_offset", "check_reading", "check_error_pct"]

def solve(x1, y1, x2, y2, dc):
    """return gain, offset, and constants of equation (23), from two points."""
    g23 = (y2 - y1) / (x2 - x1)
    o23 = y1 - g23 * x1
    if dc:
        return g23, o23, g23, o23
    return (x1 * y1 + x2 * y2) / (x1 * x1 + x2 * x2), 0.0, g23, o23

class Channel:
    """one channel of node, over Modbus."""
    def __init__(self, port, node, mp, quantity):
        T = load_tags()
        tags = [t for t in T["tags"] if t["node"] == node and t["mp"] == mp]
        if not tags:
            raise SystemExit(f"no point {mp} on {node} in the register map")
        tag = [t for t in tags if t["tag"].rsplit(".", 1)[1] in ((("VRMS", "VDC") if quantity == "V" else ("IRMS", "IDC")))][0]
        self.slave, self.addr, self.name, self.unit = tag["slave"], tag["addr"], tag["tag"], tag["unit"]
        self.dc = tag["tag"].endswith("DC")                   # true = DC channel
        point = (min(t["addr"] for t in tags if t["addr"] < 80) - 4) // 16
        self.ch = 2 * point + (0 if quantity == "V" else 1)   # channel index
        self.m = Master(port, T["segments"]["seg1"]["baud"], 0.2)

    def reading(self, seconds):
        """return mean and standard deviation of node reading over given time."""
        vals, t_end = [], time.monotonic() + seconds
        while time.monotonic() < t_end:
            vals.append(struct.unpack(">f", self.m.read(self.slave, "IR", self.addr, 2))[0])
            time.sleep(0.1)
        return statistics.fmean(vals), statistics.pstdev(vals)

    def constants(self):
        """return gain and offset stored in node."""
        return struct.unpack(">ff", self.m.read(self.slave, "HR", HR_CAL_BASE + 4 * self.ch, 4))

    def write(self, gain, offset):
        """write gain and offset to node."""
        self.m.write_multiple(self.slave, HR_CAL_BASE + 4 * self.ch, list(struct.unpack(">4H", struct.pack(">ff", gain, offset))))

    def status(self):
        """return status word of node."""
        return struct.unpack(">H", self.m.read(self.slave, "IR", 0, 1))[0]

def main():
    """calibrate one channel."""
    ap = argparse.ArgumentParser(description="Two-point calibration of one node channel")
    ap.add_argument("port")
    ap.add_argument("node")
    ap.add_argument("point")
    ap.add_argument("quantity", choices=["V", "I"])
    ap.add_argument("--seconds", type=float, default=3.0, help="averaging time of each node reading")
    ap.add_argument("--y1", type=float, help="reference reading at point 1 (no prompt)")
    ap.add_argument("--y2", type=float, help="reference reading at point 2 (no prompt)")
    ap.add_argument("--force", action="store_true", help="write a gain outside 0.8 to 1.2")
    ap.add_argument("--record", default="results/calibration.csv")
    args = ap.parse_args()

    c = Channel(args.port, args.node, args.point, args.quantity)
    g0, o0 = c.constants()
    print(f"{args.node} {args.point} {args.quantity}: {c.name}, channel {c.ch}, {'DC' if c.dc else 'AC'}; stored gain {g0:.6f}, offset {o0:.6f}")
    c.write(1.0, 0.0)
    written = False
    try:
        time.sleep(0.5)
        pts = []
        for k, given in ((1, args.y1), (2, args.y2)):
            y = given if given is not None else float(input(f"Point {k}: apply the level, wait for a steady reference reading, and enter it ({c.unit}): "))
            x, sd = c.reading(args.seconds)
            print(f"point {k}: node {x:.5f} {c.unit} uncorrected (deviation {sd:.5f}), reference {y:.5f} {c.unit}")
            pts.append((x, y))
        (x1, y1), (x2, y2) = pts
        if min(x1, x2) <= 0 or abs(x2 - x1) < 0.2 * max(x1, x2):
            raise SystemExit("the two points are too close, or a reading is zero: no constants written")
        gain, offset, g23, o23 = solve(x1, y1, x2, y2, c.dc)
        r1, r2 = 100 * (gain * x1 + offset - y1) / y1, 100 * (gain * x2 + offset - y2) / y2
        print(f"gain {gain:.6f}, offset {offset:.6f}; residual {r1:+.3f}% at point 1, {r2:+.3f}% at point 2")
        print(f"equation (23) of the Design Report: gain {g23:.6f}, offset {o23:.6f}" + ("" if c.dc else " (not written to an AC channel)"))
        if not 0.8 <= gain <= 1.2 and not args.force:
            raise SystemExit("gain outside 0.8 to 1.2: wiring or nominal scaling is to be checked; no constants written (--force overrides)")
        c.write(gain, offset)
        written = True
        time.sleep(2.6)   # node stores constants 2 s after write
        gr, orr = c.constants()
        ok_store = abs(gr - gain) < 1e-6 * abs(gain) + 1e-9 and abs(orr - offset) < 1e-6
        check, _ = c.reading(1.0)
        err = 100 * (check - y2) / y2
        valid = bool(c.status() & STATUS_CAL_VALID)
        print(f"read back: gain {gr:.6f}, offset {orr:.6f} ({'as written' if ok_store else 'NOT AS WRITTEN'}); calibration-valid bit {'set' if valid else 'NOT SET'}")
        print(f"check at point 2: node {check:.5f} {c.unit} corrected, error {err:+.3f}% of the reference")

        path = Path(args.record)
        path.parent.mkdir(exist_ok=True)
        new = not path.exists()
        with open(path, "a", newline="") as f:
            w = csv.writer(f)
            if new:
                w.writerow(FIELDS)
            w.writerow([datetime.now().isoformat(timespec="seconds"), args.node, args.point, args.quantity, c.ch, "DC" if c.dc else "AC"] +
                       [f"{v:.6f}" for v in (x1, y1, x2, y2, gain, offset, r1, r2, g23, o23, check, err)])
        print(f"recorded in {path}")
        return 0 if ok_store and valid else 1
    finally:
        if not written:
            c.write(g0, o0)
            print(f"previous constants restored (gain {g0:.6f}, offset {o0:.6f})")

if __name__ == "__main__":
    sys.exit(main())
