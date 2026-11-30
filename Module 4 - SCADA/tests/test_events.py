#!/usr/bin/env python3
"""
THE CITADEL - DEPARTMENT OF ELECTRICAL & COMPUTER ENGINEERING
Engineer:  Thomas Bassett
Created:   2026-11-26
Modified:  2026-11-30

Project:   Smart Grid Test Bench
Module:    M4 - Supervisory Control and Data Acquisition (SCADA)
Level:     1C to 3I - Local Controllers to Operations (test)
File:      End-to-end Test: Trip Event and Fault Record (testing plan Cases 8 and 9).

Purpose:   Follows one TRIP edge from simulated node to event list of API: event block and record
           window over Modbus, event listed by host, record read and stored, CSV exports, scripted
           client, and record held by node while host is stopped.

Usage:     python3 tests/test_events.py   (run by make test; build/simnode is needed)
"""
import json
import os
import signal
import struct
import subprocess
import sys
import tempfile
import time
import urllib.error
import urllib.request
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parent.parent  # package root
sys.path.insert(0, str(ROOT / "host"))
from events import parse_record  # noqa: E402
from sgtb_modbus import Master, ModbusError  # noqa: E402

S1, S2 = "/tmp/sgtb-events-seg1", "/tmp/sgtb-events-seg2"
PORT = 18432  # network port of API in this test
URL = f"http://127.0.0.1:{PORT}"
SY1 = 2       # slave address of NODE-SY1
EVT = ">HHIIHHHHHHHHHHII"  # event block, IR 200 to 219
NAMES = ("state", "count", "words", "trip_ms", "trips", "link", "seq", "sw", "trip_evt", "type", "flisr", "reason", "donor", "alarms",
         "restore_ms", "ctrl_ms")
fails = checks = 0  # failed checks, checks run

def check(cond, what):
    """count one check; print failure."""
    global fails, checks
    checks += 1
    if not cond:
        fails += 1
        print("FAIL", what)

def http(method, path, body=None, token=None):
    """send one request to API; return status code and reply (JSON decoded, or text)."""
    req = urllib.request.Request(URL + path, method=method, data=None if body is None else json.dumps(body).encode(),
                                 headers={"Content-Type": "application/json", **({"Authorization": "Bearer " + token} if token else {})})
    try:
        with urllib.request.urlopen(req, timeout=5) as r:
            raw = r.read()
            return r.status, json.loads(raw) if r.headers.get("content-type", "").startswith("application/json") else raw.decode()
    except urllib.error.HTTPError as e:
        return e.code, None

def wait_for(cond, timeout):
    """wait until cond() is true; return its value and time taken (s)."""
    t0 = time.monotonic()
    while time.monotonic() - t0 < timeout:
        v = cond()
        if v:
            return v, time.monotonic() - t0
        time.sleep(0.05)
    return None, timeout

def main():
    """run test."""
    os.environ.pop("PYTHONUNBUFFERED", None)  # tools run w/ default output buffering, as at bench
    tmp = Path(tempfile.mkdtemp(prefix="sgtb-events-"))
    sim = subprocess.Popen([str(ROOT / "build" / "simnode"), "--seg1", S1, "--seg2", S2],
                           stdin=subprocess.PIPE, stdout=subprocess.DEVNULL, text=True)

    def cmd(c):
        """send command to simulator."""
        sim.stdin.write(c + "\n")
        sim.stdin.flush()

    host = None
    try:
        time.sleep(1.5)

        # ---- node over Modbus (host stopped): event block, controller link, record window
        m = Master(S1)
        ev = lambda: dict(zip(NAMES, struct.unpack(EVT, m.read(SY1, "IR", 200, 20))))
        e = ev()
        check(e["state"] == 1 and e["count"] == 0 and e["words"] == 0 and e["trips"] == 0, f"start-up: record armed, none completed ({e})")
        check(e["link"] == 2, "start-up: no controller frame received, link stale")
        check(m.read(SY1, "IR", 256, 120) == bytes(240), "record window reads 0 w/ no record")
        for addr, count, what in ((220, 1, "IR after event block"), (199, 1, "IR before event block"), (376, 1, "IR after record window"),
                                  (250, 10, "read into record window from below")):
            try:
                m.read(SY1, "IR", addr, count)
                check(False, f"{what}: no exception")
            except ModbusError as x:
                check("exception 2" in str(x), f"{what}: exception 2 ({x})")
        m.write_single(SY1, 151, 7)
        check(struct.unpack(">H", m.read(SY1, "HR", 151, 1))[0] == 7, "record page reads back")
        m.write_single(SY1, 151, 0)

        cmd("icd4 2 1 3 1 2 5 0 0")   # short; switch states 0x0003; trip event 1; FLISR state 2; reason 5
        time.sleep(0.35)
        e = ev()
        check(e["link"] == 1 and (e["type"], e["sw"], e["trip_evt"], e["flisr"], e["reason"]) == (1, 3, 1, 2, 5) and e["seq"] >= 2,
              f"controller frame relayed in event block ({e})")
        cmd("icd4 2 off")
        time.sleep(0.6)
        e = ev()
        check(e["link"] == 3 and e["type"] == 1 and e["reason"] == 5, "link stale 300 ms after last frame; last state kept")
        cmd("icd4 2 1 3 1 2 5 0 0")
        time.sleep(0.3)

        cmd("trip 2")
        time.sleep(0.25)
        e = ev()
        check(e["trips"] == 1 and e["state"] == 2 and e["count"] == 0, f"TRIP edge counted; record in progress ({e})")
        trip_ms = e["trip_ms"]
        status = lambda: struct.unpack(">H", m.read(SY1, "IR", 0, 1))[0]
        check(not status() & 0x10, "REC_READY clear while recording")
        _, dt = wait_for(lambda: ev()["state"] == 3, 4)
        e = ev()
        check(1.5 < dt + 0.25 < 2.6 and e["count"] == 1 and e["trip_ms"] == trip_ms, f"record ready about 2 s after trip ({dt + 0.25:.2f} s)")
        check(status() & 0x10, "REC_READY set in status word")
        check(e["words"] == 16 + 2 * 132 * 12 + 2 * 768, f"record length {e['words']} words (header, 132 rows of 2 points, clip)")
        words, t0 = (), time.monotonic()
        pages = (e["words"] + 119) // 120
        for page in range(pages + 1):   # one page past end
            m.write_single(SY1, 151, page)
            words += struct.unpack(">120H", m.read(SY1, "IR", 256, 120))
        check(not any(words[e["words"]:]), "words past end of record read 0")
        rec = parse_record(words[:e["words"]])
        check(rec["npoints"] == 2 and [len(r) for r in rec["rows"]] == [132, 132] and len(rec["clip_v"]) == 768 and rec["clip_pre"] == 192,
              "record: 2 points, 132 rows each, clip of 768 samples w/ 192 before trip")
        check(rec["trip_ms"] == trip_ms and rec["fs"] == 3840.0, "record header: trip time of event block, sample rate")
        offs = [r[0] for r in rec["rows"][1]]
        check(offs == sorted(offs) and -768 <= offs[0] <= -704 and 7616 <= offs[-1] <= 7680, f"rows from 0.2 s before to 2.0 s after trip ({offs[0]}, {offs[-1]} samples)")
        v = [r[1] for r in rec["rows"][1]]
        check(all(abs(x - 12.0) < 0.1 for x in v) and all(abs(r[5] - 60.0) < 0.05 for r in rec["rows"][1]), "rows of MP-29: 12 V and 60 Hz in every cycle")
        rms = (sum((x * rec["v_lsb"]) ** 2 for x in rec["clip_v"][:768 - 768 % 64]) / (768 - 768 % 64)) ** 0.5
        v21 = sum(r[1] for r in rec["rows"][0]) / 132   # V, mean of rows
        check(abs(rms - v21) < 0.1 and 23.0 < v21 < 24.1, f"clip of MP-21: {rms:.2f} V rms from raw samples, {v21:.2f} V in rows")
        print(f"record of {e['words']} words read in {pages} pages in {time.monotonic() - t0:.2f} s")
        cmd("trip 2")
        time.sleep(0.2)
        e = ev()
        check(e["trips"] == 2 and e["state"] == 3 and e["trip_ms"] == trip_ms, "second TRIP edge counted; held record not overwritten")
        ctrl = struct.unpack(">H", m.read(SY1, "HR", 150, 1))[0]
        m.write_single(SY1, 150, ctrl & ~2)
        m.write_single(SY1, 150, ctrl | 2)
        time.sleep(0.1)
        e = ev()
        check(e["state"] == 1 and e["words"] == 0 and e["count"] == 1 and not status() & 0x10, "record discarded and armed again by control word")
        m.close()

        # ---- host service on a real network port
        cfg = yaml.safe_load((ROOT / "host" / "config.yaml").read_text())
        cfg["ports"] = {"seg1": S1, "seg2": S2}
        cfg["api"] = {"bind": "127.0.0.1", "port": PORT}
        (tmp / "config.yaml").write_text(yaml.safe_dump(cfg))
        db = tmp / "hist.db"
        env = dict(os.environ, SGTB_ADMIN_PASSWORD="admin-pass-1", SGTB_VIEWER_PW="viewer-pass", SGTB_OPERATOR_PW="oper-pass-1")

        def start_host():
            """start host service; return process and Administrator session."""
            h = subprocess.Popen([sys.executable, str(ROOT / "host" / "run_host.py"), "--config", str(tmp / "config.yaml"), "--db", str(db), "--quiet"],
                                 cwd=tmp, env=env, stdout=subprocess.DEVNULL, stderr=subprocess.STDOUT)
            admin, t0 = None, time.monotonic()
            while admin is None and time.monotonic() - t0 < 15:
                try:
                    code, r = http("POST", "/api/login", {"user": "admin", "password": "admin-pass-1"})
                    admin = r["session"] if code == 200 else None
                except OSError:
                    time.sleep(0.2)
            return h, admin

        def stop_host(h):
            """stop host service."""
            h.send_signal(signal.SIGINT)
            try:
                h.wait(timeout=5)
            except subprocess.TimeoutExpired:
                h.kill()

        host, admin = start_host()
        check(admin is not None, "host service answers on the network port")
        http("POST", "/api/users", {"name": "viewer1", "role": "Viewer", "password": "viewer-pass", "confirm": True}, admin)
        viewer = http("POST", "/api/login", {"user": "viewer1", "password": "viewer-pass"})[1]["session"]
        check(http("GET", "/api/events")[0] == 401 and http("GET", "/api/events/1/export")[0] == 401, "events refused w/o login")
        time.sleep(2.0)
        check(http("GET", "/api/events", token=viewer) == (200, []), "no event listed for TRIP edges counted before host start, w/ no record held")

        t_trip = time.time()
        cmd("trip 2")
        events, dt = wait_for(lambda: http("GET", "/api/events", token=viewer)[1], 5)
        e = events[0] if events else {}
        check(events and dt < 3.0 and len(events) == 1, f"event listed {dt:.2f} s after TRIP edge (3 s allowed; CAP-M4-36)")
        check(e.get("node") == "NODE-SY1" and e.get("branch") == "A" and e.get("type") == "short" and e.get("result") == "tripped"
              and "0x0003" in (e.get("location") or "") and e.get("reason") == 5 and e.get("link") == "good",
              f"event shows branch, type, location, result, and reason (CAP-M4-46): {e}")
        check(abs(e.get("ts", 0) - 1000 * t_trip) < 300 and 0 <= e.get("detected_at", 0) - e.get("ts", 0) < 3000,
              f"event time is node time of TRIP edge ({e.get('ts', 0) - 1000 * t_trip:+.0f} ms from command)")
        cmd("icd4 2 1 3 1 4 11 2 612")   # restoration reported by controller after trip
        full, dt = wait_for(lambda: (lambda r: r if r and r["event"]["capture_state"] != "pending" else None)(http("GET", f"/api/events/{e['event_id']}", token=viewer)[1]), 20)
        print(f"capture stored {time.time() - t_trip:.1f} s after trip")
        ev1 = full["event"] if full else {}
        check(ev1.get("capture_state") == "stored" and ev1["pre_s"] >= 0.2 - 1 / 60 and ev1["post_s"] >= 2.0 - 1 / 60,
              f"capture spans {ev1.get('pre_s')} s before and {ev1.get('post_s')} s after trip (CAP-M4-10)")
        check(ev1.get("result") == "restored from switchyard 2 in 612 ms" and ev1.get("reason") == 11 and ev1.get("flisr_state") == 4,
              f"restoration report added to event: {ev1.get('result')}")
        cap = full["capture"] if full else {}
        check(sorted(cap) == ["SY1.LOAD", "SY1.SUB"] and cap["SY1.LOAD"]["mp"] == "MP-29" and all(len(c["rows"]) == 132 for c in cap.values()),
              "capture: 132 rows of MP-21 and of MP-29")
        rows = cap.get("SY1.LOAD", {}).get("rows", [{}])
        check(all(abs(r["vrms"] - 12.0) < 0.1 for r in rows) and rows[0]["ts"] < ev1["ts"] < rows[-1]["ts"]
              and abs((rows[-1]["ts"] - rows[0]["ts"]) / 1000 - 2.18) < 0.05, "capture rows: 12 V at MP-29; time stamps span trip")
        clip = full["clip"] if full else None
        check(clip and clip["point"] == "SY1.SUB" and clip["samples"] == 768 == len(clip["v"]) and clip["samples_before_trip"] == 192
              and abs(max(clip["v"]) - cap["SY1.SUB"]["rows"][0]["vrms"] * 2 ** 0.5) < 0.3, "clip: 768 samples of MP-21 in V; peak agrees w/ rows")
        t0 = time.monotonic()
        code, text = http("GET", f"/api/events/{e['event_id']}/export", token=viewer)
        lines = text.splitlines() if code == 200 else []
        check(code == 200 and "event_id,1" in lines and sum(1 for x in lines if ",SY1." in x) == 264 and lines[-1] == f"clip,/api/events/{e['event_id']}/clip"
              and time.monotonic() - t0 < 30, f"event export: attributes, 264 capture rows, and clip reference ({len(lines)} lines; CAP-M4-14)")
        code, text = http("GET", f"/api/events/{e['event_id']}/clip", token=viewer)
        check(code == 200 and len(text.splitlines()) == 769 and text.startswith("ts,point,offset_samples,v_V,i_A"), "clip export: 768 samples")
        check(http("GET", "/api/events/99", token=viewer)[0] == 404 and http("GET", "/api/events/99/clip", token=viewer)[0] == 404, "unknown event: 404")

        # ---- scripted client, Case 8 (record armed again by host after first record)
        client = lambda *a: subprocess.Popen([sys.executable, str(ROOT / "tools" / "icd3_client.py"), "--url", URL, *a], cwd=tmp, env=env,
                                             stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        c8 = client("case8", "--no-prompt", "--timeout", "30")
        time.sleep(1.5)
        cmd("trip 2")
        out = c8.communicate(timeout=90)[0]
        check(c8.returncode == 0 and "7 criteria passed, 0 not passed" in out, "client Case 8: event, capture, and three CSV files\n" + out[-900:])
        check(all((tmp / "results" / n).exists() for n in ("event_2.json", "event_2.csv", "event_2_clip.csv", "SY1.LOAD.VRMS_10min.csv")),
              "client Case 8: event and CSV files saved")

        # ---- Case 9, step 2: trip w/ host stopped; record held by node is listed after restart
        _, _ = wait_for(lambda: http("GET", "/api/events/2", token=viewer)[1]["event"]["capture_state"] == "stored", 20)
        time.sleep(1.5)   # node armed again
        stop_host(host)
        time.sleep(0.5)
        t_trip = time.time()
        cmd("trip 2")
        time.sleep(3.0)
        host, admin = start_host()
        c9 = client("case9", "--timeout", "30")
        out = c9.communicate(timeout=90)[0]
        check(c9.returncode == 0 and "2 criteria passed, 0 not passed" in out, "client Case 9, step 2: held record listed after restart\n" + out[-600:])
        viewer = http("POST", "/api/login", {"user": "viewer1", "password": "viewer-pass"})[1]["session"]
        events = http("GET", "/api/events", token=viewer)[1]
        e3 = events[0]
        check(len(events) == 3 and e3["source"] == "record held by node" and abs(e3["ts"] - 1000 * t_trip) < 300,
              f"event of held record: time of trip, not of restart ({e3['ts'] - 1000 * t_trip:+.0f} ms from command)")
        check([x["ts"] for x in events] == sorted((x["ts"] for x in events), reverse=True), "no event time stamp out of order after restart (CST-M4-16)")
        c8v = client("case8", "--verify", "2")
        out = c8v.communicate(timeout=60)[0]
        check(c8v.returncode == 0 and "2 criteria passed, 0 not passed" in out, "client Case 8, step 3: event unchanged after restart (CAP-M4-54)\n" + out[-500:])
        time.sleep(1.5)
        cmd("trip 2")
        events, dt = wait_for(lambda: (lambda r: r if len(r) == 4 else None)(http("GET", "/api/events", token=viewer)[1]), 5)
        check(events is not None and dt < 3.0, "node armed again after held record: next trip listed")
    finally:
        if host:
            stop_host(host)
        sim.stdin.write("quit\n")
        sim.stdin.flush()
        sim.wait(timeout=2)
    print(f"{checks} checks, {fails} failed")
    return 1 if fails else 0

if __name__ == "__main__":
    sys.exit(main())
