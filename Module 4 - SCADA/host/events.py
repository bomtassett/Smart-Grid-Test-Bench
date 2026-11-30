#!/usr/bin/env python3
"""
THE CITADEL - DEPARTMENT OF ELECTRICAL & COMPUTER ENGINEERING
Engineer:  Thomas Bassett
Created:   2026-11-28
Modified:  2026-11-30

Project:   Smart Grid Test Bench
Module:    M4 - Supervisory Control and Data Acquisition (SCADA)
Level:     2F - Communication Servers
File:      Event Reader: Trip Events and Fault Records of Nodes (CAP-M4-10, CAP-M4-36, CAP-M4-46).

Purpose:   Reads event block of each node @ 1 Hz, lists trip as event when TRIP edge is counted,
           reads fault record through record window once it is ready, stores it, and arms node again.

Notes:     PROVISIONAL (D-28, D-58): event block, record window, and tables EVENT, CAPTURE, and CLIP.
           Record held by node from before host start is read and listed (CON-M4-02).
           Record layout: firmware/lib/capture/capture.h.
"""
import struct
import time

from sgtb_modbus import ModbusError

U32 = 1 << 32
MAGIC, LAYOUT = 0x5243, 2          # first word and layout version of record
HDR_WORDS, ROW_WORDS = 16, 12      # header length, row length (words)
REC_READY = 3                      # record state: ready
CTRL_HR, CTRL_REC_ARM = 150, 0x0002  # control word and its record-arm bit
FAULT_TYPES = {0: "none", 1: "short", 2: "open", 3: "intermittent", 4: "overload"}
UPDATE_S = 10.0                    # time after trip during which controller fields of event are updated (s)

FIELD_FMT = {"u16": "H", "u32": "I"}


def parse_record(words):
    """return fault record as dict from its words; raise ValueError when header is not valid."""
    if len(words) < HDR_WORDS or words[0] != MAGIC or words[1] != LAYOUT:
        raise ValueError("fault record header not valid")
    npoints, clip_point = words[2], words[3]
    trip_ms = (words[4] << 16) | words[5]
    fs, clip_n, clip_pre = float(words[6]), words[7], words[8]
    v_lsb, i_lsb = words[9] * 1e-6, words[10] * 1e-6  # V per count, A per count
    nrows = list(words[11:11 + npoints])
    need = HDR_WORDS + ROW_WORDS * sum(nrows) + 2 * clip_n
    if npoints > 4 or len(words) < need:
        raise ValueError("fault record shorter than its header states")
    raw = struct.pack(f">{len(words)}H", *words)
    pos, rows = 2 * HDR_WORDS, []
    for p in range(npoints):
        pts = []
        for _ in range(nrows[p]):
            pts.append(struct.unpack_from(">i5f", raw, pos))  # offset (samples), V, I, P, Q, f
            pos += 2 * ROW_WORDS
        rows.append(pts)
    clip_v = struct.unpack_from(f">{clip_n}h", raw, pos)
    clip_i = struct.unpack_from(f">{clip_n}h", raw, pos + 2 * clip_n)
    return dict(npoints=npoints, clip_point=clip_point, trip_ms=trip_ms, fs=fs, clip_pre=clip_pre,
                v_lsb=v_lsb, i_lsb=i_lsb, rows=rows, clip_v=clip_v, clip_i=clip_i, flags=words[15])


class EventReader:
    """event reader of poller."""
    def __init__(self, poller):
        """set up reader for poller's nodes."""
        self.p = poller
        self.E = poller.T["event"]                                   # event block and record window of register map
        self.fmt = ">" + "".join(FIELD_FMT[f["type"]] for f in self.E["fields"])
        self.cfg = poller.cfg.get("events", {})                      # settings
        self.pages_per_cycle = int(self.cfg.get("pages_per_cycle", 1))   # pages of record read per poll cycle
        self.rearm = set()                                           # nodes whose record is to be discarded and armed again
        self.trips = {n: None for n in poller.nodes}                 # TRIP count last seen, by node
        self.open = {}                                               # event being updated: node -> (event id, deadline)
        self.job = {}                                                # record being read: node -> dict
        self.stored = {n: None for n in poller.nodes}                # (record count, trip time) of record last stored, by node
        self.stats = dict(events=0, records=0, read_s=[])            # counts, and time taken to read each record (s)

    # ------------------------------------------------------------------ store
    def _find(self, node, node_trip_ms, ts):
        """return id of stored event of this trip, or None."""
        row = self.p.hist.db.execute(
            "SELECT event_id FROM event WHERE node=? AND node_trip_ms=? AND ABS(ts - ?) < 5000", (node, node_trip_ms, ts)).fetchone()
        return row[0] if row else None

    def _link_fields(self, e):
        """return controller fields of event from event block."""
        valid = bool(e["LINK_STATUS"] & 1)
        if not valid:
            return dict(link="none", fault_type=None, type=None, location=None, result=None, reason=None, sw_state=None,
                        trip_evt=None, flisr_state=None, donor=None, restore_ms=None, alarms=None)
        result = f"restored from switchyard {e['DONOR']} in {e['RESTORE_MS']} ms" if e["RESTORE_MS"] else "tripped"
        return dict(link="stale" if e["LINK_STATUS"] & 2 else "good", fault_type=e["FAULT_TYPE"],
                    type=FAULT_TYPES.get(e["FAULT_TYPE"], f"type {e['FAULT_TYPE']}"),
                    location=f"trip event {e['TRIP_EVT']}, switch states 0x{e['SW_STATE']:04X}",
                    result=result, reason=e["REASON"], sw_state=e["SW_STATE"], trip_evt=e["TRIP_EVT"],
                    flisr_state=e["FLISR_STATE"], donor=e["DONOR"], restore_ms=e["RESTORE_MS"], alarms=e["ALARMS"])

    def _create(self, node, e, ts, host_ms, source):
        """list event; return its id."""
        f = self._link_fields(e)
        cur = self.p.hist.db.execute(
            "INSERT INTO event (ts, node, branch, node_trip_ms, source, detected_at, capture_state, link, fault_type, type, location, "
            "result, reason, sw_state, trip_evt, flisr_state, donor, restore_ms, alarms) VALUES (?,?,?,?,?,?,?,?,?,?,?,?,?,?,?,?,?,?,?)",
            (ts, node, self.cfg.get("branch", {}).get(node), e["REC_TRIP_TIME"], source, host_ms, "pending", f["link"], f["fault_type"],
             f["type"], f["location"], f["result"], f["reason"], f["sw_state"], f["trip_evt"], f["flisr_state"], f["donor"],
             f["restore_ms"], f["alarms"]))
        self.stats["events"] += 1
        return cur.lastrowid

    def _update(self, event_id, e):
        """update controller fields of listed event."""
        f = self._link_fields(e)
        if f["link"] == "none":
            return
        self.p.hist.db.execute(
            "UPDATE event SET link=?, fault_type=?, type=?, location=?, result=?, reason=?, sw_state=?, trip_evt=?, flisr_state=?, "
            "donor=?, restore_ms=?, alarms=? WHERE event_id=?",
            (f["link"], f["fault_type"], f["type"], f["location"], f["result"], f["reason"], f["sw_state"], f["trip_evt"],
             f["flisr_state"], f["donor"], f["restore_ms"], f["alarms"], event_id))

    def _store_record(self, node, job):
        """store rows and clip of record read, w/ its event."""
        db = self.p.hist.db
        try:
            rec = parse_record(job["words"][:job["total"]])
        except ValueError as x:
            db.execute("UPDATE event SET capture_state=? WHERE event_id=?", (f"not valid: {x}", job["event_id"]))
            return
        points = [t for t in self.p.T["tags"] if t["node"] == node and t["tag"].endswith(".VRMS")]  # one tag per point, in point order
        points.sort(key=lambda t: t["addr"])
        names, mps = [t["tag"].rsplit(".", 1)[0] for t in points], [t.get("mp") for t in points]
        ts0 = job["ts"]
        for p, rows in enumerate(rec["rows"]):
            db.executemany(
                "INSERT OR REPLACE INTO capture (event_id, point, mp, off, ts, vrms, irms, p, q, freq) VALUES (?,?,?,?,?,?,?,?,?,?)",
                [(job["event_id"], names[p], mps[p], off, ts0 + round(1000.0 * off / rec["fs"]), v, i, pw, q, f)
                 for off, v, i, pw, q, f in rows])
        db.execute(
            "INSERT OR REPLACE INTO clip (event_id, point, fs, pre, n, v_lsb, i_lsb, v, i, flags) VALUES (?,?,?,?,?,?,?,?,?,?)",
            (job["event_id"], names[rec["clip_point"]], rec["fs"], rec["clip_pre"], len(rec["clip_v"]), rec["v_lsb"], rec["i_lsb"],
             struct.pack(f"<{len(rec['clip_v'])}h", *rec["clip_v"]), struct.pack(f"<{len(rec['clip_i'])}h", *rec["clip_i"]), rec["flags"]))
        offs = [r[0] for rows in rec["rows"] for r in rows]
        db.execute("UPDATE event SET capture_state='stored', pre_s=?, post_s=? WHERE event_id=?",
                   (-min(offs) / rec["fs"] if offs else 0.0, max(offs) / rec["fs"] if offs else 0.0, job["event_id"]))
        self.stats["records"] += 1
        self.stats["read_s"].append(time.monotonic() - job["t0"])

    # -------------------------------------------------------------------- bus
    def step(self, node, slow, host_ms):
        """read event block (1 Hz, or each cycle while record is read) and pages of record; return bus time used (s)."""
        m, plan = self.p.m1, self.p.T["poll"][node]
        slave, bus = plan["slave"], 0.0
        job = self.job.get(node)
        if not (slow or job or node in self.rearm):
            return 0.0
        try:
            if slow or not job:
                raw = m.read(slave, "IR", self.E["base"], self.E["count"])
                bus += m.last_txn_s
                e = dict(zip([f["name"] for f in self.E["fields"]], struct.unpack(self.fmt, raw)))
                ts = host_ms - ((host_ms - e["REC_TRIP_TIME"]) % U32)   # trip time (ms UTC); node time is host time modulo 2^32 ms
                self._events(node, e, ts, host_ms)
                job = self.job.get(node)
            if job:
                w = self.E["window"]
                for _ in range(self.pages_per_cycle):
                    if job["page"] * w["words"] >= job["total"]:
                        break
                    m.write_single(slave, self.E["page_hr"], job["page"])
                    bus += m.last_txn_s
                    raw = m.read(slave, "IR", w["base"], w["words"])
                    bus += m.last_txn_s
                    job["words"] += struct.unpack(f">{w['words']}H", raw)
                    job["page"] += 1
                if job["page"] * w["words"] >= job["total"]:
                    self._store_record(node, job)
                    self.stored[node] = job["key"]
                    del self.job[node]
                    self.rearm.add(node)
            if node in self.rearm:   # record discarded and node armed again
                ctrl = struct.unpack(">H", m.read(slave, "HR", CTRL_HR, 1))[0]
                m.write_single(slave, CTRL_HR, ctrl & ~CTRL_REC_ARM)
                m.write_single(slave, CTRL_HR, ctrl | CTRL_REC_ARM)
                bus += 3 * m.last_txn_s
                self.rearm.discard(node)
        except ModbusError:
            bus += m.last_txn_s   # node did not answer; record is read again from its first page
            if node in self.job:
                self.job[node].update(page=0, words=())
        return bus

    def _events(self, node, e, ts, host_ms):
        """act on one event block: list trip, update listed event, start reading of ready record."""
        first = self.trips[node] is None
        tripped = not first and e["TRIP_COUNT"] != self.trips[node]
        self.trips[node] = e["TRIP_COUNT"]
        held = e["REC_STATE"] == REC_READY and e["REC_WORDS"] > 0
        event_id = None
        if tripped:
            # TRIP edge w/ record armed: time of trip from node; w/o (record held or disarmed): time of detection
            fresh = e["REC_STATE"] in (2, REC_READY) and (e["REC_COUNT"], e["REC_TRIP_TIME"]) != self.stored[node]
            event_id = self._find(node, e["REC_TRIP_TIME"], ts) if fresh else None
            if event_id is None:
                event_id = self._create(node, e, ts if fresh else host_ms, host_ms, "TRIP")
                if not fresh:
                    self.p.hist.db.execute("UPDATE event SET capture_state='none: record not armed' WHERE event_id=?", (event_id,))
            self.open[node] = (event_id, time.monotonic() + UPDATE_S, fresh)
        elif node in self.open:
            event_id, deadline, _ = self.open[node]
            self._update(event_id, e)
            if time.monotonic() > deadline:
                del self.open[node]
        key = (e["REC_COUNT"], e["REC_TRIP_TIME"])
        if held and node not in self.job and key != self.stored[node]:
            event_id = self._find(node, e["REC_TRIP_TIME"], ts)
            if event_id is None:   # record held from before host start
                event_id = self._create(node, e, ts, host_ms, "record held by node")
            if self.p.hist.db.execute("SELECT capture_state FROM event WHERE event_id=?", (event_id,)).fetchone()[0] == "stored":
                self.stored[node] = key
                self.rearm.add(node)
                return
            self.job[node] = dict(event_id=event_id, total=e["REC_WORDS"], page=0, words=(), ts=ts, key=key, t0=time.monotonic())
