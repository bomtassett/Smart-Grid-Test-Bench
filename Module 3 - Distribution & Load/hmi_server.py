#!/usr/bin/env python3
"""
SGTB HMI server -- Module 3 deliverable (Design Report Final, 2026-11-03, Appendix F.M3.6).

    Python web server (FastAPI) with an HTML, CSS and JavaScript front end;
    an ICD-3 client to the Module 4 host.                        -- Table F.M3.11

What it does
    * Serves the HMI (SGTB_HMI.html, one self-contained page) to every browser on the lab network
      on TCP 8080. Opened directly as a file, the same page runs a demo bench instead.
    * Forwards every /api/... call and the /api/live WebSocket to the grid host (the Module 4
      host, 192.168.50.20 in Table F.M3.12). The browser only ever talks to this server; this
      server only ever talks to the host. Nothing here reaches the load controllers (ICD-6).
    * Keeps the grid host address in SQLite ("SQLite for local display settings only",
      Table F.M3.11), set from the Connection screen.

Run:  python hmi_server.py                    (listens on every interface, port 8080)
      python hmi_server.py --grid 127.0.0.1:8000   (preset the grid host address)
"""
from __future__ import annotations

import argparse
import asyncio
import inspect
import re
import socket
import sqlite3
import time
from contextlib import asynccontextmanager
from pathlib import Path
from typing import Dict, List, Optional

import httpx
import uvicorn
from fastapi import FastAPI, Request, WebSocket, WebSocketDisconnect
from fastapi.responses import FileResponse, JSONResponse, Response
from websockets.asyncio.client import connect as ws_connect

# The lab network is isolated (CON-M4-08): never route host traffic through a proxy from the
# environment. websockets 15+ reads proxy settings by default; older versions have no option.
WS_NO_PROXY = {"proxy": None} if "proxy" in inspect.signature(ws_connect.__init__).parameters else {}

HERE = Path(__file__).resolve().parent
PAGE = HERE / "SGTB_HMI.html"
DB_PATH = HERE / "hmi_settings.db"

DEFAULT_GRID_HOST = "192.168.50.20"   # Module 4 host, Table F.M3.12
DEFAULT_GRID_PORT = 8000              # not fixed in the report; confirm with Module 4
FORWARD_HEADERS = ("content-type", "cookie", "authorization", "accept")
HOST_RE = re.compile(r"^[A-Za-z0-9.\-]{1,253}$")


# ----------------------------------------------------------------------------------------------
# Local display settings (SQLite)
# ----------------------------------------------------------------------------------------------
def db() -> sqlite3.Connection:
    con = sqlite3.connect(DB_PATH)
    con.execute("CREATE TABLE IF NOT EXISTS settings (key TEXT PRIMARY KEY, value TEXT NOT NULL)")
    return con


def get_setting(key: str, default: str) -> str:
    with db() as con:
        row = con.execute("SELECT value FROM settings WHERE key = ?", (key,)).fetchone()
    return row[0] if row else default


def set_setting(key: str, value: str) -> None:
    with db() as con:
        con.execute("INSERT INTO settings (key, value) VALUES (?, ?) "
                    "ON CONFLICT(key) DO UPDATE SET value = excluded.value", (key, value))


def grid() -> Dict[str, object]:
    host = get_setting("grid_host", DEFAULT_GRID_HOST)
    port = int(get_setting("grid_port", str(DEFAULT_GRID_PORT)))
    return {"host": host, "port": port, "base": f"http://{host}:{port}"}


def local_addresses() -> List[str]:
    ips = set()
    try:
        for ip in socket.gethostbyname_ex(socket.gethostname())[2]:
            if not ip.startswith("127."):
                ips.add(ip)
    except OSError:
        pass
    for probe in ("192.168.50.1", "10.255.255.255"):
        try:
            s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            s.connect((probe, 1))          # no packet is sent; this only picks a route
            ip = s.getsockname()[0]
            s.close()
            if not ip.startswith("127."):
                ips.add(ip)
        except OSError:
            pass
    return sorted(ips)


# ----------------------------------------------------------------------------------------------
# App
# ----------------------------------------------------------------------------------------------
LISTEN_PORT = [8080]


@asynccontextmanager
async def lifespan(_app: FastAPI):
    db().close()
    yield


app = FastAPI(title="SGTB HMI (Module 3)", version="0.2-poc", lifespan=lifespan)


@app.get("/")
async def index():
    return FileResponse(PAGE, media_type="text/html", headers={"Cache-Control": "no-store"})


@app.get("/favicon.ico")
async def favicon():
    return Response(status_code=204)


@app.get("/hmi/config")
async def get_config():
    g = grid()
    return {**g, "hmi_urls": [f"http://{ip}:{LISTEN_PORT[0]}" for ip in local_addresses()]}


async def _probe(host: str, port: int) -> Dict[str, object]:
    """Reach the host the same way the HMI will: an ICD-3 GET. 200 or 401 means an ICD-3 host."""
    url = f"http://{host}:{port}/api/snapshot"
    t0 = time.perf_counter()
    try:
        async with httpx.AsyncClient(timeout=httpx.Timeout(2.0, connect=2.0), trust_env=False) as c:
            r = await c.get(url)
        ms = round((time.perf_counter() - t0) * 1000)
        icd3 = r.status_code in (200, 401)
        return {"reachable": True, "status": r.status_code, "latency_ms": ms, "icd3": icd3,
                "detail": ("ICD-3 host answered" + (" (sign-in required)" if r.status_code == 401 else ""))
                if icd3 else f"Something answered on {host}:{port} but not as an ICD-3 host (HTTP {r.status_code})"}
    except httpx.HTTPError as e:
        return {"reachable": False, "status": None, "latency_ms": None, "icd3": False,
                "detail": f"No answer from {host}:{port} ({e.__class__.__name__})"}


def _validate(host: object, port: object) -> Optional[str]:
    if not isinstance(host, str) or not HOST_RE.match(host.strip()):
        return "Enter an IP address such as 192.168.50.20 or a host name."
    try:
        p = int(port)  # type: ignore[arg-type]
    except (TypeError, ValueError):
        return "Port must be a number."
    if not 1 <= p <= 65535:
        return "Port must be 1 to 65535."
    return None


@app.post("/hmi/test")
async def test_host(request: Request):
    b = await request.json()
    err = _validate(b.get("host"), b.get("port"))
    if err:
        return JSONResponse({"detail": err}, status_code=422)
    return await _probe(b["host"].strip(), int(b["port"]))


@app.put("/hmi/config")
async def put_config(request: Request):
    b = await request.json()
    err = _validate(b.get("host"), b.get("port"))
    if err:
        return JSONResponse({"detail": err}, status_code=422)
    set_setting("grid_host", b["host"].strip())
    set_setting("grid_port", str(int(b["port"])))
    return await get_config()


# ----------------------------------------------------------------------------------------------
# ICD-3 forwarding
# ----------------------------------------------------------------------------------------------
@app.api_route("/api/{path:path}", methods=["GET", "POST", "PUT", "DELETE", "PATCH"])
async def forward(path: str, request: Request):
    g = grid()
    url = f'{g["base"]}/api/{path}'
    headers = {k: v for k, v in request.headers.items() if k.lower() in FORWARD_HEADERS}
    body = await request.body()
    try:
        # A fresh client per call so no session cookie is ever shared between browsers.
        async with httpx.AsyncClient(timeout=httpx.Timeout(5.0, connect=2.0), trust_env=False) as c:
            r = await c.request(request.method, url, params=request.query_params,
                                content=body, headers=headers)
    except httpx.HTTPError as e:
        return JSONResponse({"detail": f'Grid host unreachable at {g["host"]}:{g["port"]} '
                                       f'({e.__class__.__name__}).', "unreachable": True},
                            status_code=502)
    resp = Response(content=r.content, status_code=r.status_code,
                    media_type=r.headers.get("content-type"))
    for cookie in r.headers.get_list("set-cookie"):
        resp.headers.append("set-cookie", cookie)
    return resp


@app.websocket("/api/live")
async def live(ws: WebSocket):
    await ws.accept()
    g = grid()
    url = f'ws://{g["host"]}:{g["port"]}/api/live'
    cookie = ws.headers.get("cookie")
    code = 1000
    try:
        async with ws_connect(url, additional_headers={"Cookie": cookie} if cookie else {},
                              open_timeout=3, max_size=None, **WS_NO_PROXY) as up:

            async def browser_to_host():
                while True:
                    await up.send(await ws.receive_text())

            async def host_to_browser():
                async for m in up:
                    await ws.send_text(m if isinstance(m, str) else m.decode())

            tasks = [asyncio.create_task(browser_to_host()), asyncio.create_task(host_to_browser())]
            await asyncio.wait(tasks, return_when=asyncio.FIRST_COMPLETED)
            for t in tasks:
                t.cancel()
            code = up.close_code or 1000
    except WebSocketDisconnect:
        return
    except Exception:
        code = 4502                      # grid host unreachable
    try:
        await ws.close(code=code if code >= 3000 or code == 1000 else 1011)
    except Exception:
        pass


def main() -> None:
    ap = argparse.ArgumentParser(description="SGTB HMI server (Module 3)")
    ap.add_argument("--host", default="0.0.0.0", help="interface to listen on (default: all)")
    ap.add_argument("--port", type=int, default=8080, help="HMI port (Table F.M3.12: 8080)")
    ap.add_argument("--grid", help="grid host as ADDRESS:PORT, saved as the HMI setting")
    a = ap.parse_args()
    LISTEN_PORT[0] = a.port
    if a.grid:
        h, _, p = a.grid.rpartition(":")
        if not h:
            h, p = a.grid, str(DEFAULT_GRID_PORT)
        err = _validate(h, p)
        if err:
            raise SystemExit(f"--grid: {err}")
        set_setting("grid_host", h)
        set_setting("grid_port", str(int(p)))
    g = grid()
    print(f"\nSGTB HMI server on port {a.port}")
    for ip in ["localhost"] + local_addresses():
        print(f"  Open in a browser:  http://{ip}:{a.port}")
    print(f'  Grid host (ICD-3):  {g["host"]}:{g["port"]}   (change it on the Connection screen)\n')
    uvicorn.run(app, host=a.host, port=a.port, log_level="warning")


if __name__ == "__main__":
    main()
