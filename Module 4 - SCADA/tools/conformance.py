#!/usr/bin/env python3
"""
THE CITADEL - DEPARTMENT OF ELECTRICAL & COMPUTER ENGINEERING
Engineer:  Thomas Bassett
Created:   2026-11-27
Modified:  2026-11-30

Project:   Smart Grid Test Bench
Module:    M4 - Supervisory Control and Data Acquisition (SCADA)
Level:     1D - Controller Network (test)
File:      Conformance Harness of the Published Register Maps (CAP-M4-35).

Purpose:   Acts as third-party Modbus master that only knows the published register map
           (generated/tags.json and register tables of ICD-2 and ICD-6). Every register of each
           node and of LCU is read one tag at a time, and checked for type and range. Addresses
           just outside each map are checked for refusal.

Usage:     python3 tools/conformance.py [--config FILE] [--seg1 PORT] [--seg2 PORT] [--nodes NODE ...]
           Ports and nodes default to those of host configuration. A port given as "none" is skipped.
           Log: results/conformance_<date>-<time>.log

Notes:     Host service must stopped first; bus can't have multiple masters.
           Nothing is written to any slave.
"""
import argparse
import math
import struct
import sys
from datetime import datetime
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parent.parent  # package root
sys.path.insert(0, str(ROOT / "host"))
from sgtb_modbus import FMT, WORDS, Master, ModbusError, load_tags  # noqa: E402

# accepted range by tag suffix: low, high (engineering units)
RANGE = {"VRMS": (0, 40), "IRMS": (0, 10), "VDC": (-40, 40), "IDC": (-10, 10),
         "FREQ": (0, 70), "ANG": (-180, 180), "PF": (-1.001, 1.001), "P": (-400, 400), "Q": (-400, 400),
         "S": (0, 400), "E": (0, 4294967.295), "SEQ": (0, 65535), "TIME": (0, 4294967295),
         "STATUS": (0, 0x1F), "CONTACTS": (0, 0xFF), "FAULT": (0, 0x07), "SHED": (0, 0xFF)}

class Harness:
    """read registers and count verdicts."""
    def __init__(self, log):
        self.log = log
        self.n = self.bad = 0  # reads checked, reads failed

    def verdict(self, ok, text):
        """log one read as PASS or NO PASS."""
        self.n += 1
        self.bad += 0 if ok else 1
        self.log(("PASS     " if ok else "NO PASS  ") + text)

    def value(self, m, who, slave, table, addr, typ, scale, name, unit, lo, hi, exact=None):
        """read one value and check its type and range."""
        where = f"{who:9s} {table} {addr:3d}  {name:18s} {typ}"
        try:
            raw = m.read(slave, table, addr, WORDS[typ])
        except ModbusError as e:
            self.verdict(False, f"{where}  {e}")
            return None
        v = struct.unpack(FMT[typ], raw)[0] * scale
        ok = math.isfinite(v) and lo <= v <= hi and (exact is None or v == exact)
        shown = f"{v:.4f}" if typ == "f32" or scale != 1 else (f"0x{int(v):04X}" if unit == "bits" else f"{int(v)}")
        self.verdict(ok, f"{where}  {shown} {'' if unit == 'bits' else unit}".rstrip() + ("" if ok else f"  (expected {lo} to {hi}" + (f", value {exact}" if exact is not None else "") + ")"))
        return v

    def refused(self, m, who, slave, fc, addr, want):
        """check that request is refused w/ given exception."""
        where = f"{who:9s} FC {fc:2d} address {addr:3d}"
        try:
            m._txn(struct.pack(">BBHH", slave, fc, addr, 1), 7)
            self.verdict(False, f"{where}  answered; exception {want} expected")
        except ModbusError as e:
            self.verdict(f"exception {want} " in str(e), f"{where}  {e}")

def check_node(h, m, T, node):
    """check every register of one node."""
    plan = T["poll"][node]
    slave, tags = plan["slave"], [t for t in T["tags"] if t["node"] == node]
    major, minor = (int(x) for x in T["version"].split("."))
    points = len({t["mp"] for t in tags if t["mp"]})
    h.log(f"--- {node}, slave address {slave}: {len(tags)} tags, {points} points")
    for t in tags:
        suffix = t["tag"].rsplit(".", 1)[1]
        if suffix == "FWVER":
            h.value(m, node, slave, t["table"], t["addr"], t["type"], t["scale"], t["tag"], "bits", 0, 0xFFFF, exact=(major << 8) | minor)
        else:
            lo, hi = RANGE[suffix]
            h.value(m, node, slave, t["table"], t["addr"], t["type"], t["scale"], t["tag"], "bits" if suffix == "STATUS" else t["unit"], lo, hi)
    # holding registers of ICD-2 (not tags): read only
    h.value(m, node, slave, "HR", 100, "u32", 1, "TIME_SET", "ms", 0, 4294967295)
    h.value(m, node, slave, "HR", 102, "u16", 1, "ENERGY_RESET", "bits", 0, 0, exact=0)
    h.value(m, node, slave, "HR", 150, "u16", 1, "CTRL", "bits", 0, 0x03)
    ev = T["event"]   # event block and record window (provisional, D-28)
    h.value(m, node, slave, "HR", ev["page_hr"], "u16", 1, "REC_PAGE", "", 0, 0xFFFF)
    h.value(m, node, slave, "IR", ev["base"], "u16", 1, "EVT.REC_STATE", "", 0, 3)
    h.value(m, node, slave, "IR", [f["addr"] for f in ev["fields"] if f["name"] == "LINK_STATUS"][0], "u16", 1, "EVT.LINK_STATUS", "bits", 0, 0x03)
    for ch in range(8):
        h.value(m, node, slave, "HR", 110 + 4 * ch, "f32", 1, f"CAL gain, ch {ch}", "", 0.5, 2.0)
        h.value(m, node, slave, "HR", 112 + 4 * ch, "f32", 1, f"CAL offset, ch {ch}", "", -5.0, 5.0)
    # one block read each, as host makes them
    for name, addr, count in (("10 Hz block", 0, plan["fast_count"]), ("1 Hz block", plan["slow_addr"], plan["slow_count"]),
                              ("event block", ev["base"], ev["count"]), ("record window", ev["window"]["base"], ev["window"]["words"])):
        try:
            raw = m.read(slave, "IR", addr, count)
            h.verdict(len(raw) == 2 * count, f"{node:9s} IR {addr:3d}  {name}: {count} registers in one read, {1000 * m.last_txn_s:.1f} ms")
        except ModbusError as e:
            h.verdict(False, f"{node:9s} IR {addr:3d}  {name}: {e}")
    # addresses just outside map, and function outside it
    for fc, addr in ((4, plan["fast_count"]), (4, plan["slow_addr"] - 1), (4, plan["slow_addr"] + plan["slow_count"]), (3, 99), (3, 103), (3, ev["page_hr"] + 1),
                     (4, ev["base"] - 1), (4, ev["base"] + ev["count"]), (4, ev["window"]["base"] + ev["window"]["words"])):
        h.refused(m, node, slave, fc, addr, 2)
    h.refused(m, node, slave, 2, 0, 1)

def check_lcu(h, m, T):
    """check every register of LCU."""
    tags = [t for t in T["tags"] if t["segment"] == "seg2"]
    slave = tags[0]["slave"]
    h.log(f"--- load control unit, slave address {slave}: {len(tags)} tags")
    for t in tags:
        lo, hi = RANGE[t["tag"].rsplit(".", 1)[1]]
        h.value(m, "LCU", slave, t["table"], t["addr"], t["type"], t["scale"], t["tag"], "bits" if "SEQ" not in t["tag"] else "", lo, hi)
    for fc, addr in ((4, 0), (4, 4), (3, 0), (3, 2)):
        h.refused(m, "LCU", slave, fc, addr, 2)
    h.refused(m, "LCU", slave, 2, 0, 1)

def main():
    """run harness on both segments."""
    ap = argparse.ArgumentParser(description="Conformance harness of the published register maps")
    ap.add_argument("--config", default=str(ROOT / "host" / "config.yaml"))
    ap.add_argument("--seg1")
    ap.add_argument("--seg2")
    ap.add_argument("--nodes", nargs="*")
    args = ap.parse_args()
    cfg = yaml.safe_load(Path(args.config).read_text())
    seg1, seg2 = args.seg1 or cfg["ports"]["seg1"], args.seg2 or cfg["ports"]["seg2"]
    nodes = args.nodes or cfg["nodes"]
    T = load_tags()

    Path("results").mkdir(exist_ok=True)
    path = Path("results") / f"conformance_{datetime.now():%Y%m%d-%H%M%S}.log"
    f = open(path, "w")

    def log(text):
        """log one line."""
        print(text)
        f.write(text + "\n")

    h = Harness(log)
    log(f"SGTB conformance harness, register map {T['version']} ({T['date']}), {datetime.now():%Y-%m-%d %H:%M:%S}")
    if seg1 and seg1 != "none":
        log(f"segment 1 on {seg1}, {T['segments']['seg1']['baud']} bit/s")
        m = Master(seg1, T["segments"]["seg1"]["baud"], 0.2)
        for node in nodes:
            check_node(h, m, T, node)
        m.close()
    if seg2 and seg2 != "none":
        log(f"segment 2 on {seg2}, {T['segments']['seg2']['baud']} bit/s")
        m = Master(seg2, T["segments"]["seg2"]["baud"], 0.2)
        check_lcu(h, m, T)
        m.close()
    log(f"{h.n - h.bad} of {h.n} reads passed; log: {path}")
    f.close()
    return 1 if h.bad else 0

if __name__ == "__main__":
    sys.exit(main())
