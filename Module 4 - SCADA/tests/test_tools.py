#!/usr/bin/env python3
"""
THE CITADEL - DEPARTMENT OF ELECTRICAL & COMPUTER ENGINEERING
Engineer:  Thomas Bassett
Created:   2026-11-27
Modified:  2026-12-05

Project:   Smart Grid Test Bench
Module:    M4 - Supervisory Control and Data Acquisition (SCADA)
Level:     1D to 3I - Controller Network to Operations (test)
File:      Test of Bench Tools against the Simulator.

Purpose:   Runs conformance harness, calibration script, scripted ICD-3 client, and store export
           as bench operator would run them: as separate programs, against simulated nodes on
           virtual serial ports and against host service on a real network port.

Usage:     python3 tests/test_tools.py   (build/simnode is built first: make build/simnode)
"""
import json
import os
import signal
import sqlite3
import struct
import subprocess
import sys
import tempfile
import time
import urllib.request
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parent.parent  # package root
sys.path.insert(0, str(ROOT / "host"))
from sgtb_modbus import Master  # noqa: E402

S1, S2 = "/tmp/sgtb-tools-seg1", "/tmp/sgtb-tools-seg2"
PORT = 18431  # network port of API for test
URL = f"http://127.0.0.1:{PORT}"
fails = checks = 0  # failed checks, checks run

def check(cond, what):
    """count one check; print failure."""
    global fails, checks
    checks += 1
    if not cond:
        fails += 1
        print("FAIL", what)

def tool(name, *args, cwd, env=None, stdin=None, timeout=120):
    """run one tool to completion; return exit code and output."""
    r = subprocess.run([sys.executable, str(ROOT / "tools" / name), *args], cwd=cwd, env=env, input=stdin,
                       capture_output=True, text=True, timeout=timeout)
    return r.returncode, r.stdout + r.stderr

def read_until(proc, text):
    """return output of running program up to and including first line holding text."""
    out = ""
    while text not in out:
        line = proc.stdout.readline()
        if not line:  # program ended
            break
        out += line
    return out

def read_rest(proc, timeout=120):
    """return remaining output of program; wait until it ends."""
    out = proc.stdout.read()
    proc.wait(timeout=timeout)
    return out

def http(method, path, body=None, token=None):
    """send one request to API; return status code and reply."""
    req = urllib.request.Request(URL + path, method=method, data=None if body is None else json.dumps(body).encode(),
                                 headers={"Content-Type": "application/json", **({"Authorization": "Bearer " + token} if token else {})})
    try:
        with urllib.request.urlopen(req, timeout=5) as r:
            return r.status, json.loads(r.read())
    except urllib.error.HTTPError as e:
        return e.code, None

def main():
    """run test."""
    os.environ.pop("PYTHONUNBUFFERED", None)  # tools run w/ default output buffering, as at bench
    tmp = Path(tempfile.mkdtemp(prefix="sgtb-tools-"))
    sim = subprocess.Popen([str(ROOT / "build" / "simnode"), "--seg1", S1, "--seg2", S2, "--unwired"],
                           stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True)

    def cmd(c):
        """send command to simulator."""
        sim.stdin.write(c + "\n")
        sim.stdin.flush()

    host = None
    try:
        while "simnode:" not in sim.stdout.readline():
            pass
        time.sleep(1.0)

        # ---- conformance harness (host stopped)
        code, out = tool("conformance.py", "--seg1", S1, "--seg2", S2, cwd=tmp)
        check(code == 0 and "138 of 138 reads passed" in out and "NO PASS" not in out, "conformance harness: every read of both nodes and the LCU passes\n" + out[-300:])
        cmd("offline 2")
        time.sleep(0.2)
        code, out = tool("conformance.py", "--seg1", S1, "--seg2", "none", "--nodes", "NODE-SY1", cwd=tmp)
        check(code == 1 and "no reply from slave 2" in out, "conformance harness: a silent node is reported and the run fails")
        cmd("online 2")

        # ---- calibration (host stopped): reference set 3% above node reading
        m = Master(S1)
        amps = lambda: struct.unpack(">f", m.read(2, "IR", 4 + 16 + 2, 2))[0]
        cmd("load low")
        time.sleep(0.6)
        i_low = amps()
        cal = subprocess.Popen([sys.executable, str(ROOT / "tools" / "calibrate.py"), S1, "NODE-SY1", "MP-29", "I", "--seconds", "1"],
                               cwd=tmp, stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        cal.stdin.write(f"{1.03 * i_low}\n")
        cal.stdin.flush()
        out = read_until(cal, "point 1:")
        cmd("load high")
        time.sleep(0.6)
        cal.stdin.write(f"{1.03 * 144 / 22 / 12}\n")
        cal.stdin.close()
        out += read_rest(cal, 30)
        gain = struct.unpack(">ff", m.read(2, "HR", 110 + 4 * 3, 4))
        check(cal.returncode == 0 and abs(gain[0] - 1.03) < 0.002 and gain[1] == 0.0, f"calibration: gain 1.03 solved and stored, offset 0 on an AC channel ({gain})\n" + out[-400:])
        check(abs(amps() - 1.03 * 144 / 22 / 12) < 0.002, "calibration: corrected reading equals the reference")
        row = list(__import__("csv").DictReader(open(tmp / "results" / "calibration.csv")))
        check(len(row) == 1 and row[0]["mp"] == "MP-29" and abs(float(row[0]["check_error_pct"])) < 0.3 and float(row[0]["x1"]) < float(row[0]["x2"]),
              "calibration: both points, constants, and the check are in the record")
        code, out = tool("calibrate.py", S1, "NODE-SY1", "MP-29", "I", "--seconds", "0.5", "--y1", "0.5", "--y2", "0.5", cwd=tmp)
        again = struct.unpack(">ff", m.read(2, "HR", 110 + 4 * 3, 4))
        check(code != 0 and "no constants written" in out and abs(again[0] - gain[0]) < 1e-6, "calibration: two points at one level are refused and the stored constants are kept")
        m.write_multiple(2, 110 + 4 * 3, list(struct.unpack(">4H", struct.pack(">ff", 1.0, 0.0))))
        m.close()

        # ---- host service on a real network port
        cfg = yaml.safe_load((ROOT / "host" / "config.yaml").read_text())
        demo = yaml.safe_load((ROOT / "host" / "config_demo2.yaml").read_text())
        flat = lambda d, p="": {p + k: v for k, v in d.items() if not isinstance(v, dict)} | {x: y for k, v in d.items() if isinstance(v, dict) for x, y in flat(v, p + k + ".").items()}
        differ = sorted(k for k in flat(cfg) if flat(cfg)[k] != flat(demo).get(k))
        check(flat(cfg).keys() == flat(demo).keys() and differ == ["api.bind", "database", "derived.feeder_z_ohm.SY1", "ports.seg1", "ports.seg2"],
              f"Demo 2 configuration differs from the package configuration in the five bench settings only: {differ}")
        cfg["ports"] = {"seg1": S1, "seg2": S2}
        cfg["api"] = {"bind": "127.0.0.1", "port": PORT}
        (tmp / "config.yaml").write_text(yaml.safe_dump(cfg))
        db = tmp / "hist.db"
        env = dict(os.environ, SGTB_ADMIN_PASSWORD="admin-pass-1", SGTB_VIEWER_PW="viewer-pass", SGTB_OPERATOR_PW="oper-pass-1")
        host = subprocess.Popen([sys.executable, str(ROOT / "host" / "run_host.py"), "--config", str(tmp / "config.yaml"), "--db", str(db), "--quiet"],
                                cwd=tmp, env=env, stdout=subprocess.DEVNULL, stderr=subprocess.STDOUT)
        admin, t0 = None, time.monotonic()
        while admin is None and time.monotonic() - t0 < 15:
            try:
                code, r = http("POST", "/api/login", {"user": "admin", "password": "admin-pass-1"})
                admin = r["session"] if code == 200 else None
            except OSError:
                time.sleep(0.2)
        check(admin is not None, "host service answers on the network port")
        for name, role, pw in (("viewer1", "Viewer", "viewer-pass"), ("oper1", "Operator", "oper-pass-1")):
            http("POST", "/api/users", {"name": name, "role": role, "password": pw, "confirm": True}, admin)
        for k, v in (("restore_margin_s", 0.6), ("restore_interval_s", 0.3)):
            http("PUT", f"/api/config/{k}", {"value": v, "confirm": True}, admin)
        time.sleep(1.5)
        client = lambda *a, **kw: tool("icd3_client.py", "--url", URL, *a, cwd=tmp, env=env, **kw)

        code, out = client("snapshot")
        vrms = [float(l.split("=")[1].split()[0]) for l in out.splitlines() if "SY1.LOAD.VRMS =" in l]  # V
        check(code == 0 and len(vrms) == 1 and abs(vrms[0] - 12.0) < 0.02 and "67 tags" in out, "client: snapshot lists every tag\n" + out[-300:])
        code, out = client("case2")
        check(code == 0 and "8 criteria passed, 0 not passed" in out, "client Case 2: four commands acknowledged and reported\n" + out[-500:])
        code, out = client("case6", "--seconds", "5")
        check(code == 0 and "4 criteria passed, 0 not passed" in out, "client Case 6: stream at 10 Hz, tags good, balance consistent\n" + out[-500:])

        # Case 7: limit set between MEDIUM and HIGH source current; load dropped when client waits for restoration
        cur = lambda: [t["value"] for t in http("GET", "/api/snapshot", token=admin)[1]["tags"] if t["name"] == "SRC.MAINS.IRMS"][0]
        cmd("load medium")
        time.sleep(0.8)
        i_med = cur()
        cmd("load high")
        time.sleep(0.8)
        i_high = cur()
        c7 = subprocess.Popen([sys.executable, str(ROOT / "tools" / "icd3_client.py"), "--url", URL, "case7", "--i-medium", f"{i_med:.4f}",
                               "--i-high", f"{i_high:.4f}", "--no-prompt"], cwd=tmp, env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        out = read_until(c7, "waiting for restoration")
        cmd("load medium")
        out += read_rest(c7)
        check(c7.returncode == 0 and "7 criteria passed, 0 not passed" in out and "each of the seven steps issued" in out,
              "client Case 7, contacts not wired: seven steps in order, paced, then restored in reverse\n" + out[-900:])
        cmd("contacts wired")
        cmd("load high")
        time.sleep(0.8)
        c7 = subprocess.Popen([sys.executable, str(ROOT / "tools" / "icd3_client.py"), "--url", URL, "case7", "--i-medium", f"{i_med:.4f}",
                               "--i-high", f"{i_high:.4f}", "--no-prompt"], cwd=tmp, env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        out = read_until(c7, "waiting for restoration")
        cmd("load medium")
        out += read_rest(c7)
        check(c7.returncode == 0 and "8 criteria passed, 0 not passed" in out and "shedding stopped after 3 of 7 steps" in out,
              "client Case 7, contacts wired: three steps, held, then restored in reverse\n" + out[-1200:])
        cmd("contacts unwired")
        check(http("GET", "/api/config", token=admin)[1] is not None and cur() > 0 and
              [c for c in http("GET", "/api/config", token=admin)[1] if c["key"] == "i_s_max"][0]["value"] == 2.9, "client Case 7: I_S_MAX left at 2.9 A")

        code, out = client("case10")
        check(code == 0 and "3 criteria passed, 0 not passed" in out and "returns 401" in out and "returns 403, energy reset returns 403" in out,
              "client Case 10: 401 without login, 403 as Viewer, executed as Operator\n" + out[-600:])
        bad = dict(env, SGTB_OPERATOR_PW="wrong-password")
        code, out = tool("icd3_client.py", "--url", URL, "case2", cwd=tmp, env=bad)
        check(code == 1 and "NO PASS  Operator login" in out, "client: a refused login is reported and the run fails")

        w = subprocess.Popen([sys.executable, str(ROOT / "tools" / "icd3_client.py"), "--url", URL, "watch", "--seconds", "7", "--tags", "SY1.LOAD.VRMS"],
                             cwd=tmp, env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        time.sleep(1.0)
        cmd("offline 2")
        out = w.communicate(timeout=30)[0]
        cmd("online 2")
        check("ALARM RAISED  node offline at NODE-SY1" in out and "(stale)" in out, "client watch: node-offline alarm and stale value logged\n" + out[-500:])
        check(len(list((tmp / "results").glob("case*.log"))) >= 5, "client: one log file per run")

        # ---- store export (host running)
        code, out = tool("store_export.py", "--db", str(db), "snapshot", "whole.db", cwd=tmp)
        con = sqlite3.connect(tmp / "whole.db")
        tables = {r[0] for r in con.execute("SELECT name FROM sqlite_master WHERE type='table'")}
        check(code == 0 and "integrity check: ok" in out and {"tag", "sample_1hz", "trend_1min", "state_change", "command", "alarm", "audit", "user", "config", "meta"} <= tables
              and con.execute("SELECT COUNT(*) FROM command").fetchone()[0] >= 20, "store export: one file with every table and its rows")
        con.close()
        code, out = tool("store_export.py", "--db", str(db), "audit", "--last", "200", cwd=tmp)
        check(code == 0 and "snapshot" in out and "denied" in out and "energy reset" in out and "oper1" in out, "store export: audit entries listed")
        code, out = tool("store_export.py", "--db", str(db), "commands", "--last", "200", cwd=tmp)
        n = [int(x) for x in out.splitlines()[-1].replace(";", "").split() if x.isdigit()]
        check(code == 0 and "automatic" in out and n[0] >= 20 and n[0] == n[1], f"store export: every command acknowledged within 500 ms ({out.splitlines()[-1]})")
    finally:
        if host:
            host.send_signal(signal.SIGINT)
            try:
                host.wait(timeout=5)
            except subprocess.TimeoutExpired:
                host.kill()
        sim.stdin.write("quit\n")
        sim.stdin.flush()
        sim.wait(timeout=2)
    print(f"{checks} checks, {fails} failed")
    return 1 if fails else 0

if __name__ == "__main__":
    sys.exit(main())
