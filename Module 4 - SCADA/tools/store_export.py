#!/usr/bin/env python3
"""
THE CITADEL - DEPARTMENT OF ELECTRICAL & COMPUTER ENGINEERING
Engineer:  Thomas Bassett
Created:   2026-11-27
Modified:  2026-11-30

Project:   Smart Grid Test Bench
Module:    M4 - Supervisory Control and Data Acquisition (SCADA)
Level:     2G - Applications (engineering tool)
File:      Export of the Historian Store (CAP-M4-58).

Purpose:   Copies whole historian store into one file that holds every table, for handover or
           analysis outside host. Audit log and command log are also printed from store, as
           evidence for testing plan Cases 7, 10, and 11.

Usage:     python3 tools/store_export.py [--db FILE] snapshot [OUT]     whole store into one file
           python3 tools/store_export.py [--db FILE] audit [--last N]   audit entries, newest last
           python3 tools/store_export.py [--db FILE] commands [--last N]
           --db defaults to database of host/config.yaml, in current folder.

Notes:     Host service may stay running; store is read through a second connection.
           The snapshot is entered in audit log.
"""
import argparse
import getpass
import sqlite3
import sys
import time
from datetime import datetime, timezone
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parent.parent  # package root

def iso(ms):
    """return time stamp (ms) as UTC text."""
    return "-" if ms is None else datetime.fromtimestamp(ms / 1000, timezone.utc).strftime("%Y-%m-%d %H:%M:%S.%f")[:-3] + "Z"

def snapshot(db, out):
    """copy whole store to one file; return row count of each table."""
    src = sqlite3.connect(db, timeout=5)
    src.execute("INSERT INTO audit (user_id, ts, action, target, old_value, new_value, result) VALUES (?,?,?,?,?,?,?)",
                (getpass.getuser(), int(time.time() * 1000), "snapshot", str(out), None, None, "started"))
    src.commit()
    dst = sqlite3.connect(out)
    src.backup(dst)
    src.close()
    tables = [r[0] for r in dst.execute("SELECT name FROM sqlite_master WHERE type='table' ORDER BY name")]
    counts = {t: dst.execute(f'SELECT COUNT(*) FROM "{t}"').fetchone()[0] for t in tables}
    ok = dst.execute("PRAGMA integrity_check").fetchone()[0]
    dst.close()
    return counts, ok

def main():
    """run one command on store."""
    ap = argparse.ArgumentParser(description="Export of the historian store")
    ap.add_argument("--db")
    sub = ap.add_subparsers(dest="command", required=True)
    s = sub.add_parser("snapshot")
    s.add_argument("out", nargs="?")
    for name in ("audit", "commands"):
        sub.add_parser(name).add_argument("--last", type=int, default=30)
    args = ap.parse_args()
    db = args.db or yaml.safe_load((ROOT / "host" / "config.yaml").read_text())["database"]
    if not Path(db).exists():
        print(f"no store at {db}")
        return 1

    if args.command == "snapshot":
        out = Path(args.out or f"sgtb_store_{datetime.now():%Y%m%d-%H%M%S}.db")
        if out.exists():
            print(f"{out} exists; not overwritten")
            return 1
        t0 = time.monotonic()
        counts, ok = snapshot(db, out)
        print(f"store {db} copied to {out} in {time.monotonic() - t0:.2f} s ({out.stat().st_size} bytes); integrity check: {ok}")
        for t, n in counts.items():
            print(f"  {t:14s} {n:8d} rows")
        return 0 if ok == "ok" else 1

    con = sqlite3.connect(f"file:{db}?mode=ro", uri=True, timeout=5)
    if args.command == "audit":
        rows = con.execute("SELECT ts, user_id, action, target, old_value, new_value, result FROM audit ORDER BY audit_id DESC LIMIT ?", (args.last,)).fetchall()
        print("time (UTC)                user        action              target                 old -> new                result")
        for ts, user, action, target, old, new, result in reversed(rows):
            print(f"{iso(ts)}  {str(user or '-'):10s}  {action:18s}  {str(target or '-'):21s}  {str(old or '-')} -> {str(new or '-'):14s}  {result or '-'}")
    else:
        rows = con.execute("SELECT issued_at, user_id, origin, register, value, acked_at, reported_state, result FROM command ORDER BY command_id DESC LIMIT ?", (args.last,)).fetchall()
        print("issued (UTC)              user        origin      register        value   ack (ms)  reported  result")
        sent = slow = 0
        for issued, user, origin, reg, value, acked, reported, result in reversed(rows):
            ack = None if acked is None else acked - issued
            if result != "no change":   # command was sent on bus
                sent += 1
                slow += ack is None or ack >= 500
            print(f"{iso(issued)}  {str(user or '-'):10s}  {origin:10s}  {reg:14s}  0x{value:02X}    {'-' if ack is None else ack:>7}   {'-' if reported is None else f'0x{reported:02X}':>7}   {result or '-'}")
        print(f"{sent} commands sent; {sent - slow} acknowledged within 500 ms (CAP-M4-37)")
    con.close()
    return 0

if __name__ == "__main__":
    sys.exit(main())
