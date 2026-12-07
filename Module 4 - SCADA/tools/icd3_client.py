#!/usr/bin/env python3
"""
THE CITADEL - DEPARTMENT OF ELECTRICAL & COMPUTER ENGINEERING
Engineer:  Thomas Bassett
Created:   2026-11-27
Modified:  2026-12-05

Project:   Smart Grid Test Bench
Module:    M4 - Supervisory Control and Data Acquisition (SCADA)
Level:     3I - Operations (test client)
File:      Scripted ICD-3 Client.

Purpose:   Stands in for HMI in stand-alone tests of Module 4. Supervisory API is driven over the
           network as HMI would drive it, and every request, reply, stream message, and alarm is
           logged w/ its time to 1 ms. Each command runs steps of one test case of testing plan and
           marks each criterion PASS or NO PASS.

Usage:     python3 tools/icd3_client.py [--url URL] [--viewer NAME] [--operator NAME] COMMAND
               snapshot                         every live tag, as Viewer
               watch [--seconds N] [--tags A,B] alarms and tag values as they change (Cases 4, 8, 9)
               case2                            load command and acknowledgment
               case6 [--seconds 60]             live stream and balance
               case7 --i-medium A --i-high A    automatic load shedding and restoration
               case8 [--verify EVENT]           trip event, capture, and CSV exports; --verify after host restart
               case9                            record held by node listed after host restart (step 2)
               case10 [--idle-min 15]           authorized access
           Passwords: SGTB_VIEWER_PW and SGTB_OPERATOR_PW, or typed when asked.
           Log: results/<command>_<date>-<time>.log (folder is created).

Notes:     Needs: pip install websockets (live stream only).
           Reference readings of 34401A and bus times of logic analyzer are not seen by client;
           criteria that need them are printed as values to compare by hand.
"""
import argparse
import getpass
import json
import os
import sys
import time
import urllib.error
import urllib.request
from datetime import datetime
from pathlib import Path

SEQUENCE = [0x01, 0x03, 0x07, 0x0F, 0x1F, 0x3F, 0x7F]  # automatic shed values, in order (ICD-6 bits 0 to 6)

class Log:
    """log to console and file, w/ time to 1 ms."""
    def __init__(self, name, folder="results"):
        Path(folder).mkdir(exist_ok=True)
        self.path = Path(folder) / f"{name}_{datetime.now():%Y%m%d-%H%M%S}.log"  # log file
        self.f = open(self.path, "w")
        self.passed = self.failed = 0  # criteria passed, criteria failed

    def __call__(self, text):
        """log one line."""
        line = f"{datetime.now():%H:%M:%S.%f}"[:-3] + "  " + text
        print(line, flush=True)
        self.f.write(line + "\n")
        self.f.flush()

    def verdict(self, ok, what):
        """log one criterion as PASS or NO PASS."""
        if ok:
            self.passed += 1
        else:
            self.failed += 1
        self(("PASS     " if ok else "NO PASS  ") + what)

    def close(self):
        """log summary; return exit code."""
        self(f"{self.passed} criteria passed, {self.failed} not passed; log: {self.path}")
        self.f.close()
        return 1 if self.failed else 0

class Api:
    """HTTP access to supervisory API."""
    def __init__(self, url, log):
        self.url, self.log = url.rstrip("/"), log
        self.token = None   # session token
        self.last_ms = 0.0  # duration of last request (ms)

    def call(self, method, path, body=None, token="own"):
        """send one request; return status code and decoded reply."""
        tok = self.token if token == "own" else token
        req = urllib.request.Request(self.url + path, method=method,
                                     data=None if body is None else json.dumps(body).encode(),
                                     headers={"Content-Type": "application/json", **({"Authorization": "Bearer " + tok} if tok else {})})
        t0 = time.monotonic()
        try:
            with urllib.request.urlopen(req, timeout=10) as r:
                code, raw, ctype = r.status, r.read(), r.headers.get("content-type", "")
        except urllib.error.HTTPError as e:
            code, raw, ctype = e.code, e.read(), e.headers.get("content-type", "")
        self.last_ms = 1000 * (time.monotonic() - t0)
        data = json.loads(raw) if ctype.startswith("application/json") and raw else raw.decode(errors="replace")
        return code, data

    def login(self, user, password):
        """log in; return status code."""
        code, data = self.call("POST", "/api/login", {"user": user, "password": password}, token=None)
        self.token = data["session"] if code == 200 else None
        self.log(f"login {user}: {code}" + ("" if code == 200 else f" {data}"))
        return code

    def tags(self):
        """return live tags, by name."""
        code, snap = self.call("GET", "/api/snapshot")
        if code != 200:
            raise SystemExit(f"snapshot refused: {code} {snap}")
        return {t["name"]: t for t in snap["tags"]}, snap

def password(role, user):
    """return password of role, from environment or keyboard."""
    return os.environ.get(f"SGTB_{role}_PW") or getpass.getpass(f"password of {user} ({role.capitalize()}): ")

def session(args, log, role):
    """return API logged in w/ given role."""
    api = Api(args.url, log)
    user = args.viewer if role == "VIEWER" else args.operator
    if api.login(user, password(role, user)) != 200:
        log.verdict(False, f"{role.capitalize()} login")
        raise SystemExit(log.close())
    return api

def fmt(t):
    """return tag as text."""
    v = t["value"]
    return f"{t['name']} = {v:.4f} {t['unit']} ({t['quality']})" if isinstance(v, float) else f"{t['name']} = {v} {t['unit']} ({t['quality']})"

# ------------------------------------------------------------------ commands
def cmd_snapshot(args, log):
    """print every live tag."""
    tags, snap = session(args, log, "VIEWER").tags()
    for name in sorted(tags):
        log(fmt(tags[name]))
    log(f"{len(tags)} tags; automatic control: {snap['auto']}")

def cmd_watch(args, log):
    """log alarms and chosen tags as they change."""
    api = session(args, log, "VIEWER")
    want = [t for t in args.tags.split(",") if t]
    active, last, t_end, t_print = {}, {}, time.monotonic() + args.seconds, 0.0
    log(f"watching alarms and {want or 'no tags'} for {args.seconds:g} s (Ctrl-C to stop)")
    try:
        while time.monotonic() < t_end:
            code, rows = api.call("GET", "/api/alarms")
            now = {a["alarm_id"]: a for a in rows} if code == 200 else active
            for i, a in now.items():
                if i not in active:
                    log(f"ALARM RAISED  {a['class']} at {a['target']}: {a.get('text', '')}")
            for i, a in active.items():
                if i not in now:
                    log(f"ALARM CLEARED {a['class']} at {a['target']}")
            active = now
            tags, _ = api.tags()
            for name in want:
                t = tags.get(name)
                if t and (last.get(name) != t["quality"] or time.monotonic() - t_print >= 1.0):
                    log(fmt(t))
                    last[name] = t["quality"]
            if time.monotonic() - t_print >= 1.0:
                t_print = time.monotonic()
            time.sleep(0.2)
    except KeyboardInterrupt:
        pass
    code, hist = api.call("GET", "/api/alarms?history=true")
    for a in hist if code == 200 else []:
        log(f"alarm {a['alarm_id']}: {a['class']} at {a['target']}, raised {a['raised_at']}, cleared {a.get('cleared_at')}")

def cmd_case2(args, log):
    """run Case 2: load command and acknowledgment."""
    api = session(args, log, "OPERATOR")
    for bit, state in ((1, "open"), (3, "open"), (1, "closed"), (3, "closed")):
        t0 = time.monotonic()
        code, r = api.call("POST", "/api/commands/shed", {"action": "contact", "bit": bit, "state": state, "confirm": True})
        log(f"contact {bit} {state}: {code} in {api.last_ms:.1f} ms, reply {r}")
        if code != 200:
            log.verdict(False, f"contact {bit} {state}: command accepted")
            continue
        log.verdict(r["result"] == "acknowledged" and r["ack_ms"] < 500, f"contact {bit} {state}: answered on the bus in {r['ack_ms']} ms (limit 500 ms, CAP-M4-37)")
        want, shown = (state == "open"), None
        while time.monotonic() - t0 < 2.0 and shown is None:
            tags, _ = api.tags()
            c = tags.get("LCU.STAT.CONTACTS")
            if c and c["quality"] == "good" and bool(int(c["value"]) >> bit & 1) == want:
                shown = time.monotonic() - t0
            else:
                time.sleep(0.02)
        log.verdict(shown is not None and shown <= 1.0 and r["reported_state"] == r["value"],
                    f"contact {bit} {state}: reported state equals command, shown in the API after {'-' if shown is None else f'{shown:.3f}'} s (limit 1 s, CAP-M4-52)")

def cmd_case6(args, log):
    """run Case 6: live stream and balance."""
    from websockets.sync.client import connect
    api = session(args, log, "VIEWER")
    tags, _ = api.tags()
    node_tags = [n for n in tags if n.split(".")[0] in args.nodes.split(",")]
    bad = [n for n in node_tags if tags[n]["quality"] != "good"]
    log.verdict(node_tags and not bad, f"{len(node_tags)} tags of {args.nodes} present with quality good" + (f"; not good: {bad[:8]}" if bad else "") + " (CAP-M4-42)")
    ws_url = api.url.replace("http", "ws", 1) + "/api/live?session=" + api.token
    times, first = [], None
    with connect(ws_url) as ws:
        first = json.loads(ws.recv())
        t0 = time.monotonic()
        log(f"stream open: first message {len(first['tags'])} tags; logging for {args.seconds:g} s")
        while time.monotonic() - t0 < args.seconds:
            ws.recv()
            times.append(time.monotonic() - t0)
    gaps = [b - a for a, b in zip(times, times[1:])]
    want = args.seconds * 10
    log(f"{len(times)} messages in {args.seconds:g} s; gap mean {1000 * sum(gaps) / len(gaps):.1f} ms, longest {1000 * max(gaps):.1f} ms")
    log.verdict(abs(len(times) - want) <= max(1, 0.01 * want), f"messages at 10 Hz: {len(times)} against {want:g} +/- {max(1, 0.01 * want):g} (CAP-M4-19)")
    log.verdict(len(first["tags"]) == len(tags), "first stream message is the full snapshot")
    code, b = api.call("GET", "/api/balance?window=live")
    log(f"balance: generation {b['generation']:.3f} W, consumption {b['consumption']:.3f} W, balance {b['balance']:.3f} W; by load {b['cons_by_load']}")
    log.verdict(code == 200 and abs(b["balance"] - (b["generation"] - b["consumption"])) < 0.0015, "balance equals generation minus consumption (CAP-M4-43)")
    log("to compare by hand: generation and consumption each within +/-4% of the reference V x I (CAP-M4-12)")

def follow_shed(api, log, done, timeout):
    """log each change of shed command and contact states until done(); return list of (time, command)."""
    steps, last_cmd, last_con, t0 = [], None, None, time.monotonic()
    while time.monotonic() - t0 < timeout:
        tags, snap = api.tags()
        cmd, con = int(tags["LCU.CTRL.SHED"]["value"]), int(tags["LCU.STAT.CONTACTS"]["value"])
        if cmd != last_cmd:
            steps.append((time.monotonic(), cmd))
            a = snap["auto"]
            cur = "stale" if a["current_a"] is None else f"{a['current_a']:.3f} A"
            log(f"shed command 0x{cmd:02X}  (controller state: {a['state']}; source current {cur}, limit {a['limit_a']:.3f} A)")
            last_cmd = cmd
        if con != last_con:
            log(f"contacts reported 0x{con:02X}")
            last_con = con
        if done(cmd, con, snap["auto"]):
            break
        time.sleep(0.05)
    return steps

def cmd_case7(args, log):
    """run Case 7: automatic load shedding and restoration."""
    api = session(args, log, "OPERATOR")
    i_s_max = (args.i_medium + args.i_high) / 2 / 0.80
    code, r = api.call("PUT", "/api/config/i_s_max", {"value": round(i_s_max, 4), "confirm": True})
    log(f"I_S_MAX set to {i_s_max:.4f} A (0.80 x I_S_MAX = {0.8 * i_s_max:.4f} A, midway between {args.i_medium} A and {args.i_high} A): {code} {r}")
    log.verdict(code == 200, "limit accepted")
    code, r = api.call("PUT", "/api/control/auto", {"shedding": True, "confirm": True})
    log(f"automatic shedding enabled: {code} {r}")
    hold = {}  # shed command during which controller has waited, and time since

    def stopped(c, k, a):
        """return True once shedding has stopped: sequence exhausted, or load shed and held for 3 s."""
        if a["state"] == "exhausted" and k == SEQUENCE[-1]:
            return True
        if a["state"] == "waiting" and c and k == c:
            if hold.get("cmd") != c:
                hold.update(cmd=c, t=time.monotonic())
            return time.monotonic() - hold["t"] >= 3.0
        hold.clear()
        return False

    steps = follow_shed(api, log, stopped, 30)
    opened = [s for s in steps if s[1]]   # steps that opened a contact
    values = [v for _, v in opened]
    gaps = [b[0] - a[0] for a, b in zip(opened, opened[1:])]
    log.verdict(bool(values) and values == SEQUENCE[:len(values)], f"contacts opened in sequence order: {[hex(v) for v in values]}; bit 7 not issued (CAP-M4-38)")
    log.verdict(len(values) == 1 or (bool(gaps) and min(gaps) >= 0.9), "no more than one step per second: " +
                (f"shortest gap {min(gaps):.2f} s" if gaps else "one step only"))
    tags, snap = api.tags()
    log.verdict(bool(values) and int(tags["LCU.STAT.CONTACTS"]["value"]) == values[-1], f"stand-in reports each commanded contact open: 0x{int(tags['LCU.STAT.CONTACTS']['value']):02X} (CAP-M4-56)")
    a = snap["auto"]
    relieved = a["current_a"] is not None and a["current_a"] <= a["limit_a"]   # true = shed load brought current to limit
    if relieved:
        log.verdict(a["state"] == "waiting", f"shedding stopped after {len(values)} of {len(SEQUENCE)} steps: source current {a['current_a']:.3f} A is at or below limit {a['limit_a']:.3f} A")
        code, cfg = api.call("GET", "/api/config")
        rt = {c["key"]: c["value"] for c in cfg}
        wait = rt["restore_margin_s"] + rt["restore_interval_s"] + 2.0
        log(f"test load unchanged: watching for {wait:g} s (restore margin + restore interval + 2 s)")
        still = follow_shed(api, log, lambda c, k, a: False, wait)
        log.verdict(len(still) == 1, "no step restored while load is unchanged (restored step would put current back above limit)")
    else:
        log.verdict(values == SEQUENCE and a["state"] == "exhausted", f"each of the seven steps issued; source current {a['current_a']} A still above limit {a['limit_a']:.3f} A "
                    "(contacts not wired to test load)")
    log("to compare by hand: every command answered within 500 ms on the bus (logic analyzer; tools/store_export.py commands)")
    if not args.no_prompt:
        input("Change the test load to MEDIUM, then press Enter: ")
    log("test load at MEDIUM: waiting for restoration")
    back = follow_shed(api, log, lambda c, k, a: c == 0 and k == 0 and a["state"] == "idle", 90)
    rvalues = [v for _, v in back][1:]
    rgaps = [b[0] - a[0] for a, b in zip(back[1:], back[2:])]
    log.verdict(bool(values) and rvalues == values[-2::-1] + [0], f"steps restored in reverse order: {[hex(v) for v in rvalues]}")
    log(f"restore gaps: {[round(g, 2) for g in rgaps]} s (one step every 5 s is expected)")
    api.call("PUT", "/api/control/auto", {"shedding": False, "confirm": True})
    code, r = api.call("PUT", "/api/config/i_s_max", {"value": 2.9, "confirm": True})
    log.verdict(code == 200, f"I_S_MAX restored to 2.9 A; automatic shedding switched off: {r}")

def cmd_case8(args, log):
    """run Case 8: trip event, its capture, and CSV exports; --verify compares stored event after host restart."""
    api = session(args, log, "VIEWER")
    out = Path("results")
    if args.verify:
        code, now = api.call("GET", f"/api/events/{args.verify}")
        before = json.loads((out / f"event_{args.verify}.json").read_text())
        log.verdict(code == 200 and now == before, f"event {args.verify} and its capture unchanged after restart (CAP-M4-54)")
        code, events = api.call("GET", "/api/events")
        ts = [e["ts"] for e in events]
        log.verdict(code == 200 and ts == sorted(ts, reverse=True), f"{len(ts)} events listed, latest first; no time stamp out of order (CST-M4-16)")
        return
    code, events = api.call("GET", "/api/events")
    known = {e["event_id"] for e in events} if code == 200 else set()
    log(f"{len(known)} events listed before trip")
    if not args.no_prompt:
        input("Start controller frames, send TRIP pulse, then press Enter: ")
    ev, t0 = None, time.monotonic()
    while ev is None and time.monotonic() - t0 < args.timeout:
        code, events = api.call("GET", "/api/events")
        new = [e for e in events if e["event_id"] not in known and e["node"] == args.node] if code == 200 else []
        ev = new[0] if new else None
        time.sleep(0.2)
    log.verdict(ev is not None, f"new event listed for {args.node}")
    if ev is None:
        return
    delay = (ev["detected_at"] - ev["ts"]) / 1000.0
    log(f"event {ev['event_id']}: time {ev['time']}, branch {ev['branch']}, type {ev['type']}, location {ev['location']}, "
        f"result {ev['result']}, reason {ev['reason']}; controller link {ev['link']}")
    log.verdict(0.0 <= delay <= 3.0, f"event listed {delay:.2f} s after TRIP edge time-stamped by node (3 s allowed; CAP-M4-36, CAP-M4-46)")
    log.verdict(ev["link"] == "good" and None not in (ev["branch"], ev["type"], ev["location"], ev["result"]),
                "event shows time, branch, type, location, and result" + ("" if ev["link"] == "good" else f" (controller link: {ev['link']})"))
    t0 = time.monotonic()
    while ev["capture_state"] == "pending" and time.monotonic() - t0 < args.timeout:
        time.sleep(0.5)
        ev = api.call("GET", f"/api/events/{ev['event_id']}")[1]["event"]
    cycle = 1.0 / 60.0   # rows end on cycle boundaries
    ok = ev["capture_state"] == "stored" and ev["pre_s"] >= 0.2 - cycle and ev["post_s"] >= 2.0 - cycle
    log.verdict(ok, f"capture {ev['capture_state']}: {ev['pre_s'] or 0:.3f} s before to {ev['post_s'] or 0:.3f} s after trip "
                    f"(0.2 s and 2.0 s, to within one cycle; CAP-M4-10)")
    code, full = api.call("GET", f"/api/events/{ev['event_id']}")
    out.mkdir(exist_ok=True)
    (out / f"event_{ev['event_id']}.json").write_text(json.dumps(full))
    rows = {p: len(c["rows"]) for p, c in full["capture"].items()} if code == 200 else {}
    log(f"capture rows per point: {rows}; clip: {full['clip']['samples'] if code == 200 and full['clip'] else 0} samples of {full['clip']['point'] if code == 200 and full['clip'] else '-'}")
    t_to = ev["ts"] + 5000
    for name, path in ((f"event_{ev['event_id']}.csv", f"/api/events/{ev['event_id']}/export"),
                       (f"event_{ev['event_id']}_clip.csv", f"/api/events/{ev['event_id']}/clip"),
                       (f"{args.tag}_10min.csv", f"/api/export?tags={args.tag}&t_from={t_to - 600000}&t_to={t_to}")):
        code, text = api.call("GET", path)
        if code == 200:
            (out / name).write_text(text)
        log.verdict(code == 200 and api.last_ms < 30000, f"{name}: {len(text.splitlines()) if code == 200 else 0} lines in {api.last_ms / 1000:.2f} s (30 s allowed; CAP-M4-14)")
    log(f"step 3: restart host, then run: case8 --verify {ev['event_id']}")

def cmd_case9(args, log):
    """run Case 9, step 2: fault record held by node while host was stopped is read and listed after restart."""
    api = session(args, log, "VIEWER")
    ev, t0 = None, time.monotonic()
    while time.monotonic() - t0 < args.timeout:
        code, events = api.call("GET", "/api/events")
        held = [e for e in events if e["node"] == args.node and e["source"] == "record held by node"] if code == 200 else []
        ev = held[0] if held else None
        if ev and ev["capture_state"] != "pending":
            break
        time.sleep(0.5)
    log.verdict(ev is not None, f"event of record held by {args.node} listed after restart" + (f": event {ev['event_id']}, time {ev['time']}" if ev else ""))
    log.verdict(ev is not None and ev["capture_state"] == "stored", f"its capture read from node: {ev['capture_state'] if ev else '-'} (CON-M4-02)")
    log("steps 3 and 4: watch --tags (node-offline alarm, stale values) and snapshot (energy before and after)")

def cmd_case10(args, log):
    """run Case 10: authorized access."""
    shed = {"action": "contact", "bit": 1, "state": "open", "confirm": True}
    reset = {"confirm": True}
    oper = session(args, log, "OPERATOR")
    before = int(oper.tags()[0]["LCU.STAT.CONTACTS"]["value"])
    anon = Api(args.url, log)
    code, _ = anon.call("POST", "/api/commands/shed", shed, token=None)
    after = int(oper.tags()[0]["LCU.STAT.CONTACTS"]["value"])
    log.verdict(code == 401 and after == before, f"step 1, no login: shed command returns {code}; contacts 0x{before:02X} then 0x{after:02X} (CST-M4-05)")
    viewer = session(args, log, "VIEWER")
    c1, _ = viewer.call("POST", "/api/commands/shed", shed)
    c2, _ = viewer.call("POST", f"/api/metering/{args.load}/reset", reset)
    after = int(oper.tags()[0]["LCU.STAT.CONTACTS"]["value"])
    log.verdict((c1, c2) == (403, 403) and after == before, f"step 2, Viewer: shed command returns {c1}, energy reset returns {c2}; nothing changed")
    c1, r1 = oper.call("POST", "/api/commands/shed", shed)
    c2, r2 = oper.call("POST", f"/api/metering/{args.load}/reset", reset)
    t0, zero = time.monotonic(), None
    while time.monotonic() - t0 < 2.0 and zero is None:
        _, m = oper.call("GET", "/api/metering")
        e = [x["e"] for x in m if x["load_id"] == args.load][0]
        if c2 == 200 and e < min(0.01, r2["previous_value"]):
            zero = time.monotonic() - t0
        else:
            time.sleep(0.02)
    log(f"Operator: shed command {c1} {r1}; energy reset {c2} {r2}")
    log.verdict(c1 == 200 and c2 == 200 and r1["result"] == "acknowledged" and zero is not None and zero <= 1.0,
                f"step 3, Operator: both executed; E of {args.load} reads zero after {'-' if zero is None else f'{zero:.3f}'} s (limit 1 s, CAP-M4-27)")
    oper.call("POST", "/api/commands/shed", {**shed, "state": "closed"})
    if args.idle_min > 0:
        log(f"step 4: Operator session left idle for {args.idle_min:g} min")
        time.sleep(60 * args.idle_min + 5)
        code, _ = oper.call("POST", "/api/commands/shed", shed)
        log.verdict(code == 401, f"step 4: command after {args.idle_min:g} min idle returns {code} (CAP-M4-50)")
    else:
        log("step 4 (15 min idle) not run; use --idle-min 15")
    log("step 5: audit entries are read with tools/store_export.py audit (CAP-M4-53)")

def main():
    """parse command line and run one command."""
    ap = argparse.ArgumentParser(description="Scripted ICD-3 client")
    ap.add_argument("--url", default="http://127.0.0.1:8000")
    ap.add_argument("--viewer", default="viewer1")
    ap.add_argument("--operator", default="oper1")
    sub = ap.add_subparsers(dest="command", required=True)
    sub.add_parser("snapshot")
    w = sub.add_parser("watch")
    w.add_argument("--seconds", type=float, default=3600)
    w.add_argument("--tags", default="")
    sub.add_parser("case2")
    c6 = sub.add_parser("case6")
    c6.add_argument("--seconds", type=float, default=60)
    c6.add_argument("--nodes", default="SRC,SY1", help="tag prefixes of nodes under test")
    c7 = sub.add_parser("case7")
    c7.add_argument("--i-medium", type=float, required=True, help="MP-01 current at MEDIUM (A), from Case 3")
    c7.add_argument("--i-high", type=float, required=True, help="MP-01 current at HIGH (A), from Case 3")
    c7.add_argument("--no-prompt", action="store_true", help="do not wait for Enter before restoration")
    c8 = sub.add_parser("case8")
    c8.add_argument("--node", default="NODE-SY1")
    c8.add_argument("--tag", default="SY1.LOAD.VRMS", help="tag exported over 10 min (MP-29 V_rms)")
    c8.add_argument("--timeout", type=float, default=60, help="time allowed for event, and for its capture (s)")
    c8.add_argument("--no-prompt", action="store_true", help="do not wait for Enter before watching for event")
    c8.add_argument("--verify", type=int, default=0, metavar="EVENT", help="step 3: compare stored event w/ results/event_EVENT.json")
    c9 = sub.add_parser("case9")
    c9.add_argument("--node", default="NODE-SY1")
    c9.add_argument("--timeout", type=float, default=60)
    c10 = sub.add_parser("case10")
    c10.add_argument("--load", default="SY1")
    c10.add_argument("--idle-min", type=float, default=0)
    args = ap.parse_args()
    log = Log(args.command)
    log(f"SGTB scripted ICD-3 client: {args.command} against {args.url}")
    try:
        globals()["cmd_" + args.command](args, log)
    except (urllib.error.URLError, ConnectionError) as e:
        log(f"no connection to {args.url}: {e}")
        log.failed += 1
    return log.close()

if __name__ == "__main__":
    sys.exit(main())
