#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Painel OBD Honda Fit - versao web (roda localmente, abre no navegador)

Requisitos:  pip install pyserial
             o arquivo obd_core.py deve estar na mesma pasta (comunicacao ELM327,
             sensores e base de codigos de falha)
Uso:         python obd_dashboard.py          -> abre http://127.0.0.1:8765
             python obd_dashboard.py --demo   -> abre ja com dados simulados
"""
import csv
import datetime
import json
import math
import mimetypes
import os
import re
import sys
import threading
import time
import urllib.request
import webbrowser
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, unquote, urlparse

from serial.tools import list_ports

import obd_core as core

HOST = "127.0.0.1"
SRV = None
BASE_DIR = os.path.dirname(os.path.abspath(__file__))
USER_DIR = os.path.join(os.path.expanduser("~"), "Documents", "PainelOBD")
VEH_DIRS = [os.path.join(USER_DIR, "veiculos"), os.path.join(BASE_DIR, "veiculos")]
for _d in (VEH_DIRS[0],):
    try:
        os.makedirs(_d, exist_ok=True)
    except OSError:
        pass
IMG_EXT = (".png", ".jpg", ".jpeg", ".webp", ".svg")


def list_vehicle_images():
    out, seen = [], set()
    for d in VEH_DIRS:
        if os.path.isdir(d):
            for f in sorted(os.listdir(d)):
                if f.lower().endswith(IMG_EXT) and f not in seen:
                    seen.add(f)
                    out.append({"file": f, "name": os.path.splitext(f)[0].replace("_", " ").replace("-", " ").strip().title()})
    return out


def find_vehicle_image(name):
    name = os.path.basename(name)
    for d in VEH_DIRS:
        f = os.path.join(d, name)
        if os.path.isfile(f):
            return f
    return None


def hexid(p):
    return f"{p:02X}" if isinstance(p, int) else p


# ----------------------------------------------------------------------------
# Modo demonstracao (dados simulados, sem adaptador)
# ----------------------------------------------------------------------------
class DemoELM(core.ELM327):
    SUP = {0x04, 0x05, 0x06, 0x07, 0x0B, 0x0C, 0x0D, 0x0E, 0x0F, 0x11, 0x14, 0x1C, 0x1F, 0x21, 0x24, 0x2C,
           0x2E, 0x2F, 0x30, 0x31, 0x33, 0x3C, 0x42, 0x43, 0x44, 0x45, 0x46, 0x47, 0x49, 0x4C, 0x51, 0x52, 0x5C}

    def __init__(self):
        super().__init__()
        self._on = False
        self.t0 = time.time()
        self.version = "ELM327 v1.5 (DEMONSTRAÇÃO)"
        self.protocol = "ISO 15765-4 CAN 11/500 (simulado)"
        self.supported = set(self.SUP)

    @property
    def connected(self):
        return self._on

    def init(self):
        self._on = True

    def close(self):
        self._on = False

    def query(self, cmd, timeout=3.0):
        time.sleep(0.004)
        return bytes(self._pid(int(cmd[2:4], 16)))

    def voltage(self):
        return 14.05 + 0.15 * math.sin(time.time())

    def read_dtcs(self, mode):
        return ["P0171", "P0420"] if mode == "03" else ["P0300"]

    def clear_dtcs(self):
        return True

    def vin(self):
        return "DEMOSIMULADO000000"[:17]

    def mil_status(self):
        return True, 2

    def _pid(self, p):
        t = time.time() - self.t0
        spd = max(0.0, 48 + 46 * math.sin(t / 7.0))
        rpm = max(780.0, 760 + spd * 31 + 260 * math.sin(t * 1.7))
        temp = min(91.0, 38 + t * 1.4)
        two = lambda v: [(int(v) >> 8) & 255, int(v) & 255]
        pct = lambda v: [int(max(0, min(100, v)) * 2.55)]
        m = {
            0x01: [0x82, 0x07, 0x65, 0x04],
            0x04: pct(18 + spd * 0.28 + 8 * math.sin(t * 2.1)), 0x05: [int(temp) + 40],
            0x06: [128 + int(3 * math.sin(t))], 0x07: [128 - 3], 0x0B: [int(30 + spd * 0.45)],
            0x0C: two(rpm * 4), 0x0D: [int(spd)], 0x0E: [int((12 + 64 + 6 * math.sin(t)) * 2)],
            0x0F: [38 + 40], 0x11: pct(14 + spd * 0.2), 0x14: [int((0.45 + 0.3 * math.sin(t * 3)) * 200), 0xFF],
            0x1C: [3], 0x1F: two(t + 600), 0x21: two(0), 0x24: two(32768 + 2000 * math.sin(t * 3)) + two(0),
            0x2C: [0], 0x2E: pct(10), 0x2F: pct(62 - t / 120), 0x30: [5], 0x31: two(120), 0x33: [100],
            0x3C: two((350 + spd * 2 + 40) * 10), 0x42: two(14050), 0x43: two(40 * 2.55),
            0x44: two(32768), 0x45: pct(20), 0x46: [35 + 40], 0x47: pct(30), 0x49: pct(18),
            0x4C: pct(25), 0x51: [11], 0x52: pct(27), 0x5C: [int(temp) + 5 + 40],
        }
        return m.get(p, [0])


# ----------------------------------------------------------------------------
# Controlador: conexao, leitura continua e comandos
# ----------------------------------------------------------------------------
class Dash:
    def __init__(self):
        self.elm = None
        self.cond = threading.Condition()
        self.version = 0
        self.polling = False
        self.gen = 0
        self.latest = {}
        self.plist = []
        self.meta = None
        self.mil = None
        self.dtcs = None
        self.last_diag = 0
        self.error = None
        self.csv = None
        self.csvw = None
        self.csvname = None

    # -- estado -------------------------------------------------------------
    def bump(self):
        with self.cond:
            self.version += 1
            self.cond.notify_all()

    def state(self):
        return {"connected": bool(self.elm and self.elm.connected), "polling": self.polling,
                "recording": bool(self.csv), "csv": self.csvname, "mil": self.mil, "dtcs": self.dtcs, "error": self.error,
                "protocol": self.elm.protocol if self.elm else ""}

    def payload(self):
        return {"v": dict(self.latest), "state": self.state()}

    def need(self):
        if not (self.elm and self.elm.connected):
            raise core.ELMError("Conecte ao adaptador primeiro.")
        return self.elm

    # -- conexao ------------------------------------------------------------
    def connect(self, port, baud=38400):
        self.disconnect()
        self.error = None
        if port == "DEMO":
            elm = DemoELM()
            elm.init()
        else:
            elm, last = core.ELM327(), None
            for b in [baud] + [x for x in (38400, 9600, 115200, 57600) if x != baud]:
                try:
                    elm.open(port, b)
                    elm.init()
                    break
                except Exception as e:
                    last = e
                    elm.close()
            else:
                raise core.ELMError(str(last))
        self.elm = elm
        self.latest = {}
        S = elm.supported
        plist = [p for p in sorted(S) if p not in core.SKIP_PIDS and p < 0x80] or [0x0C, 0x0D, 0x05]
        plist.sort(key=lambda p: (p not in core.FAST, p))
        self.plist = plist
        sensors = []
        for p in plist:
            info = core.PIDS.get(p)
            sensors.append({"id": hexid(p), "name": info[0] if info else f"PID {p:02X} (valor bruto)",
                            "unit": info[1] if info else "hex"})
        calc = ["c_lph", "c_kml"] if 0x10 in S else (["c_air", "c_lph", "c_kml"] if {0x0B, 0x0C, 0x0F} <= S else [])
        for k in calc:
            sensors.append({"id": k, "name": core.CALC[k][0], "unit": core.CALC[k][1]})
        try:
            self.mil = list(elm.mil_status() or []) or None
        except Exception:
            self.mil = None
        self.dtcs = None
        self.diag()
        self.meta = {"version": elm.version, "protocol": elm.protocol, "sensors": sensors, "demo": port == "DEMO"}
        self.start()
        return self.meta

    def disconnect(self):
        self.polling = False
        self.gen += 1
        self.stop_record()
        if self.elm:
            self.elm.close()
        self.elm, self.meta, self.mil, self.latest = None, None, None, {}
        self.dtcs = None
        self.bump()

    # -- leitura continua ---------------------------------------------------
    def start(self):
        self.gen += 1
        self.polling = True
        self.error = None
        threading.Thread(target=self.poll, args=(self.gen,), daemon=True).start()
        self.bump()

    def pause(self):
        self.polling = False
        self.gen += 1
        self.bump()

    def poll(self, gen):
        elm, plist = self.elm, self.plist
        hot = [p for p in (0x0C, 0x0D) if p in plist]
        mid = [p for p in plist if p in core.FAST and p not in hot]
        slow = [p for p in plist if p not in core.FAST]
        n = si = 0
        live = lambda: self.polling and self.gen == gen and elm.connected
        while live():
            others = list(mid)
            if slow:
                k = min(4, len(slow))
                others += [slow[(si + i) % len(slow)] for i in range(k)]
                si = (si + k) % len(slow)
            seq = []
            for o in others:
                seq += hot + [o]
            seq = seq or hot or plist
            try:
                for p in seq:
                    if not live():
                        return
                    d = elm.query(f"01{p:02X}", 2.5)
                    if d:
                        v = core.decode_pid(p, d)
                        if v is not None:
                            self.latest[hexid(p)] = v
                            self.calc()
                            self.bump()
                if n % 6 == 0:
                    b = elm.voltage()
                    if b is not None:
                        self.latest["bat"] = b
                n += 1
            except core.ELMError as e:
                self.error = str(e)
                self.polling = False
                self.bump()
                return
            if time.time() - self.last_diag > 30:
                self.diag()
            self.record()
            self.bump()
            time.sleep(0.02)

    def calc(self):
        L = self.latest
        g = lambda k: L[k] if isinstance(L.get(k), (int, float)) else None
        air = g("10")
        if air is None and None not in (g("0B"), g("0C"), g("0F")):
            air = g("0C") * g("0B") / (g("0F") + 273.15) / 120 * 0.85 * core.ENGINE_L * 28.97 / 8.314
            L["c_air"] = air
        if air is not None:
            e = (g("52") or 27) / 100
            afr = 14.7 * (1 - e) + 9.0 * e
            dens = 0.74 * (1 - e) + 0.789 * e
            lph = air * 3600 / afr / (dens * 1000)
            L["c_lph"] = lph
            if g("0D") is not None and g("0D") >= 3 and lph > 0:
                L["c_kml"] = g("0D") / lph
            else:
                L.pop("c_kml", None)

    # -- gravacao CSV -------------------------------------------------------
    def start_record(self):
        self.stop_record()
        os.makedirs(USER_DIR, exist_ok=True)
        self.csvname = os.path.join(USER_DIR, f"obd_log_{datetime.datetime.now():%Y%m%d_%H%M%S}.csv")
        self.csv = open(self.csvname, "w", newline="", encoding="utf-8")
        self.csvw = csv.writer(self.csv, delimiter=";")
        self.csvw.writerow(["hora"] + [s["name"] for s in self.meta["sensors"]] + ["Bateria (V)"])
        self.bump()

    def stop_record(self):
        if self.csv:
            self.csv.close()
        self.csv = self.csvw = None
        self.bump()

    def record(self):
        if self.csvw and self.meta:
            fmt = lambda v: f"{v:.3f}" if isinstance(v, float) else ("" if v is None else str(v))
            L = self.latest
            self.csvw.writerow([datetime.datetime.now().isoformat(timespec="milliseconds")]
                               + [fmt(L.get(s["id"])) for s in self.meta["sensors"]] + [fmt(L.get("bat"))])

    # -- diagnostico periodico (alimenta as luzes do painel) ----------------
    def diag(self):
        elm = self.elm
        if not elm or not elm.connected:
            return
        try:
            mk = lambda l: [{"code": c, "desc": core.lookup_offline(c)[0]} for c in l]
            self.dtcs = {"confirmed": mk(elm.read_dtcs("03")), "pending": mk(elm.read_dtcs("07"))}
            m = elm.mil_status()
            if m:
                self.mil = list(m)
        except Exception:
            pass
        self.last_diag = time.time()

    def monitors(self):
        d = self.need().query("0101", 4)
        if not d or len(d) < 4:
            return None
        A, B, C, D = d[:4]
        items = []
        for name, sb, ib in (("Falhas de ignição (misfire)", 0, 4), ("Sistema de combustível", 1, 5),
                             ("Componentes abrangentes", 2, 6)):
            sup = bool(B >> sb & 1)
            items.append({"name": name, "supported": sup, "complete": sup and not (B >> ib & 1)})
        for name, bit in (("Catalisador", 0), ("Catalisador aquecido", 1), ("Sistema EVAP", 2),
                          ("Ar secundário", 3), ("Ar-condicionado", 4), ("Sonda de oxigênio", 5),
                          ("Aquecedor da sonda", 6), ("Sistema EGR", 7)):
            sup = bool(C >> bit & 1)
            items.append({"name": name, "supported": sup, "complete": sup and not (D >> bit & 1)})
        return {"items": items, "diesel": bool(B & 0x08)}

    # -- comandos -----------------------------------------------------------
    def dtc(self, mode):
        elm = self.need()
        return {"codes": [{"code": c, "desc": core.lookup_offline(c)[0], "causes": core.lookup_offline(c)[1]}
                          for c in elm.read_dtcs(mode)]}

    def clear(self):
        ok = self.need().clear_dtcs()
        self.diag()
        self.bump()
        return {"ok": ok}

    def info(self):
        elm = self.need()
        mil = elm.mil_status()
        return {"version": elm.version, "protocol": elm.protocol, "vin": elm.vin(), "bat": elm.voltage(),
                "mil": list(mil) if mil else None,
                "sensors": [{"id": f"{p:02X}", "name": core.PIDS[p][0] if p in core.PIDS else "sem decodificação (hex)"}
                            for p in sorted(elm.supported) if p not in core.SKIP_PIDS],
                "monitors": self.monitors()}


dash = Dash()


def dtcinfo(q, b):
    code = q.get("code", "").strip().upper()
    if not re.fullmatch(r"[PCBU][0-3][0-9A-F]{3}", code):
        raise ValueError("Código inválido (exemplo: P0171)")
    desc, causes = core.lookup_offline(code)
    res = {"code": code, "desc": desc, "causes": causes, "online": None, "error": None}
    try:
        res["online"] = [{"title": t, "snippet": s, "url": u}
                         for t, s, u in core.search_online(code, q.get("car") or DEFAULT_CAR)]
    except Exception as e:
        res["error"] = str(e)
    return res


def set_live(q, b):
    dash.need()
    dash.start() if b.get("on") else dash.pause()
    return dash.state()


def set_record(q, b):
    dash.need()
    dash.start_record() if b.get("on") else dash.stop_record()
    return dash.state()


def quit_server(q, b):
    dash.disconnect()
    threading.Timer(0.4, lambda: SRV and SRV.shutdown()).start()
    return {"ok": True}


ROUTES = {
    ("POST", "/api/quit"): quit_server,
    ("GET", "/api/veiculos"): lambda q, b: list_vehicle_images(),
    ("GET", "/api/ports"): lambda q, b: [{"device": p.device, "desc": p.description} for p in list_ports.comports()],
    ("GET", "/api/status"): lambda q, b: {"state": dash.state(), "meta": dash.meta},
    ("POST", "/api/connect"): lambda q, b: dash.connect(b.get("port", ""), int(b.get("baud", 38400))),
    ("POST", "/api/disconnect"): lambda q, b: (dash.disconnect(), {"ok": True})[1],
    ("POST", "/api/live"): set_live,
    ("POST", "/api/record"): set_record,
    ("GET", "/api/dtc"): lambda q, b: dash.dtc("07" if q.get("mode") == "07" else "03"),
    ("POST", "/api/dtc/clear"): lambda q, b: dash.clear(),
    ("GET", "/api/dtcinfo"): dtcinfo,
    ("GET", "/api/info"): lambda q, b: dash.info(),
}


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *a):
        pass

    def send_bytes(self, data, ctype, code=200):
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(data)

    def send_json(self, obj, code=200):
        self.send_bytes(json.dumps(obj, ensure_ascii=False).encode("utf-8"), "application/json; charset=utf-8", code)

    def do_GET(self):
        self.route("GET")

    def do_POST(self):
        self.route("POST")

    def route(self, method):
        u = urlparse(self.path)
        q = {k: v[0] for k, v in parse_qs(u.query).items()}
        try:
            if method == "GET" and u.path == "/":
                return self.send_bytes(HTML.encode("utf-8"), "text/html; charset=utf-8")
            if method == "GET" and u.path.startswith("/veiculos/"):
                f = find_vehicle_image(unquote(u.path[len("/veiculos/"):]))
                if not f:
                    return self.send_json({"error": "imagem não encontrada"}, 404)
                with open(f, "rb") as fh:
                    return self.send_bytes(fh.read(), mimetypes.guess_type(f)[0] or "application/octet-stream")
            if method == "GET" and u.path == "/api/stream":
                return self.stream()
            fn = ROUTES.get((method, u.path))
            if not fn:
                return self.send_json({"error": "não encontrado"}, 404)
            body = {}
            n = int(self.headers.get("Content-Length") or 0)
            if n:
                body = json.loads(self.rfile.read(n) or b"{}")
            self.send_json(fn(q, body))
        except (BrokenPipeError, ConnectionResetError):
            pass
        except Exception as e:
            try:
                self.send_json({"error": str(e)}, 500)
            except Exception:
                pass

    def stream(self):
        self.send_response(200)
        self.send_header("Content-Type", "text/event-stream")
        self.send_header("Cache-Control", "no-cache")
        self.end_headers()
        last = -1
        try:
            while True:
                with dash.cond:
                    dash.cond.wait_for(lambda: dash.version != last, timeout=15)
                    ver = dash.version
                    data = json.dumps(dash.payload(), ensure_ascii=False) if ver != last else None
                self.wfile.write(f"data: {data}\n\n".encode("utf-8") if data else b": ping\n\n")
                self.wfile.flush()
                last = ver
                time.sleep(0.07)  # limita a ~14 atualizacoes por segundo
        except (BrokenPipeError, ConnectionResetError, OSError):
            pass


def already_running(port=8765):
    try:
        with urllib.request.urlopen(f"http://{HOST}:{port}/api/status", timeout=1.5) as r:
            return b'"state"' in r.read()
    except Exception:
        return False


def main():
    global SRV
    if sys.stdout is None or sys.stderr is None:  # pythonw: sem janela de console
        log = open("obd_painel.log", "a", encoding="utf-8")
        sys.stdout = sys.stdout or log
        sys.stderr = sys.stderr or log
    suffix = "#demo" if "--demo" in sys.argv else ""
    if already_running():  # ja esta aberto: so abre o navegador
        webbrowser.open(f"http://{HOST}:8765/{suffix}")
        return
    srv = None
    for port in range(8765, 8776):
        try:
            srv = ThreadingHTTPServer((HOST, port), Handler)
            break
        except OSError:
            continue
    if not srv:
        print("Não foi possível abrir uma porta local (8765-8775).")
        return
    srv.daemon_threads = True
    SRV = srv
    url = f"http://{HOST}:{port}/" + suffix
    print(f"Painel OBD Honda Fit rodando em {url}\nFeche esta janela (ou Ctrl+C) para encerrar.", flush=True)
    threading.Timer(0.8, lambda: webbrowser.open(url)).start()
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        dash.disconnect()


# ----------------------------------------------------------------------------
# Interface web (HTML + CSS + JS em um unico bloco)
# ----------------------------------------------------------------------------
HTML = r'''<!doctype html>
<html lang="pt-BR"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Painel OBD · Honda Fit</title>
<style>
:root{--bg:#05080f;--ink:#e8eef7;--mut:#7f8da3;--line:rgba(255,255,255,.08);--cy:#22d3ee;--in:#6366f1;--am:#fbbf24;--rd:#ff3b4e;--gn:#34d399}
*{box-sizing:border-box;margin:0}
body{background:radial-gradient(1100px 560px at 15% -10%,rgba(34,211,238,.11),transparent 60%),radial-gradient(900px 600px at 100% 0,rgba(99,102,241,.14),transparent 55%),var(--bg);color:var(--ink);font:15px/1.45 "Segoe UI",system-ui,-apple-system,sans-serif;min-height:100vh}
header.top{position:sticky;top:0;z-index:10;display:flex;flex-wrap:wrap;gap:10px 22px;align-items:center;padding:12px clamp(14px,3vw,32px);background:rgba(5,8,15,.74);backdrop-filter:blur(14px);border-bottom:1px solid var(--line)}
.brand{font-weight:800;letter-spacing:.2em;font-size:15px}.brand b{color:var(--cy)}
nav{display:flex;gap:2px;background:rgba(255,255,255,.04);padding:4px;border-radius:999px}
button,select,input{font:inherit;color:inherit}
button{border:0;cursor:pointer;background:rgba(255,255,255,.07);padding:9px 16px;border-radius:999px;transition:.2s}
button:hover{background:rgba(255,255,255,.13)}
nav button{background:none;color:var(--mut);padding:8px 18px}nav button.on{background:rgba(34,211,238,.14);color:#fff;box-shadow:inset 0 0 0 1px rgba(34,211,238,.35)}
.primary{background:linear-gradient(135deg,var(--cy),var(--in));color:#04101a;font-weight:700}.primary:hover{filter:brightness(1.12);background:linear-gradient(135deg,var(--cy),var(--in))}
.conn{display:flex;flex-wrap:wrap;gap:8px;align-items:center;margin-left:auto}
select,input[type=text]{background:rgba(255,255,255,.06);border:1px solid var(--line);border-radius:999px;padding:9px 14px;outline:0;max-width:260px}
select option{background:#0c121d}
.pill{padding:6px 12px;border-radius:999px;font-size:12px;letter-spacing:.08em;background:rgba(255,255,255,.06);color:var(--mut)}
.pill.ok{color:var(--gn);background:rgba(52,211,153,.12)}
main{padding:clamp(12px,2.4vw,30px);max-width:1560px;margin:0 auto}
.tab{display:none}.tab.on{display:block}
.panel{background:linear-gradient(180deg,rgba(255,255,255,.055),rgba(255,255,255,.015));border:1px solid var(--line);border-radius:22px;box-shadow:0 22px 60px rgba(0,0,0,.45),inset 0 1px 0 rgba(255,255,255,.05)}
.tools{display:flex;flex-wrap:wrap;gap:8px;justify-content:flex-end;margin-bottom:12px;min-height:38px;align-items:center}
.tools .hint{margin-right:auto;color:var(--mut)}
.cluster{display:grid;grid-template-columns:minmax(0,1.2fr) minmax(0,.95fr) minmax(0,1.2fr);gap:clamp(10px,2vw,26px);align-items:stretch}
.gw{padding:clamp(8px,1.4vw,20px);display:flex;align-items:center}
.center{padding:clamp(12px,1.6vw,22px);display:flex;flex-direction:column;gap:16px;justify-content:center}
@media(max-width:1000px){.cluster{grid-template-columns:1fr 1fr}.center{grid-column:1/-1;order:3}}
@media(max-width:620px){.cluster{grid-template-columns:1fr}header.top{padding:10px 14px}.conn{margin-left:0}}
svg.g{width:100%;height:auto;display:block;overflow:visible}
.face{fill:rgba(8,13,24,.92);stroke:rgba(255,255,255,.07);stroke-width:2}
.track{fill:none;stroke:rgba(255,255,255,.08);stroke-width:14;stroke-linecap:round}
.redz{fill:none;stroke:rgba(255,59,78,.5);stroke-width:14}
.prog{fill:none;stroke-width:14;stroke-linecap:round;stroke-dasharray:100 100;stroke-dashoffset:100;transition:stroke-dashoffset .3s ease-out}
.prog.glow{stroke:var(--cy);opacity:.22;stroke-width:28}
.g.warn .prog{stroke:var(--am)}.g.bad .prog{stroke:var(--rd)}
.tk{stroke:rgba(255,255,255,.32);stroke-width:2}.tk.m{stroke:#cfe0f5;stroke-width:3.2}.tk.r{stroke:var(--rd)}
.lbl{fill:#9fb0c8;font:600 17px "Segoe UI",system-ui,sans-serif;text-anchor:middle;dominant-baseline:central}.lbl.r{fill:var(--rd)}
.needle{transform-origin:200px 200px;transform-box:view-box;transform:rotate(135deg);transition:transform .3s cubic-bezier(.2,.8,.2,1)}
.nd{fill:#ff6a3d}.hub{fill:#0b111c;stroke:#2a3446;stroke-width:3}
.val{fill:#fff;font:700 50px "Segoe UI",system-ui,sans-serif;text-anchor:middle;font-variant-numeric:tabular-nums}
.mini .val{font-size:84px}.mini .unit{font-size:32px}.mini .ttl{font-size:28px;letter-spacing:.1em}
.unit{fill:var(--mut);font:600 20px "Segoe UI",system-ui,sans-serif;text-anchor:middle}
.ttl{fill:#6f7f97;font:700 15px "Segoe UI",system-ui,sans-serif;letter-spacing:.24em;text-anchor:middle}
.lights{display:flex;flex-wrap:wrap;gap:8px;justify-content:center}
.light{display:inline-flex;gap:7px;align-items:center;padding:6px 11px;border-radius:999px;font-size:11px;letter-spacing:.12em;color:#56647a;background:rgba(255,255,255,.04)}
.light i{width:8px;height:8px;border-radius:50%;background:#2a3446}
.light.w{color:var(--am)}.light.w i{background:var(--am);box-shadow:0 0 10px var(--am)}
.light.b{color:var(--rd)}.light.b i{background:var(--rd);box-shadow:0 0 10px var(--rd)}
.trend{margin-top:clamp(10px,2vw,26px);padding:14px 18px}.trh{display:flex;gap:18px;align-items:center;font-size:12px;letter-spacing:.1em;color:var(--mut)}.trh i{display:inline-block;width:10px;height:10px;border-radius:50%;margin-right:6px}.trh small{margin-left:auto}
.trend svg{width:100%;height:140px;display:block;margin-top:8px}.trend line{stroke:rgba(255,255,255,.06)}.trend polyline{fill:none;stroke-width:2.2;vector-effect:non-scaling-stroke;stroke-linejoin:round}
.minis{display:grid;grid-template-columns:repeat(3,1fr);gap:6px;width:100%;max-width:460px;margin:0 auto}
.tiles{display:grid;grid-template-columns:repeat(3,1fr);gap:8px}
.tile{padding:10px 12px;border-radius:14px;background:rgba(255,255,255,.04);border:1px solid var(--line)}
.tile small{display:block;color:var(--mut);font-size:11px;letter-spacing:.08em;text-transform:uppercase}
.tile b{font-size:21px;font-variant-numeric:tabular-nums}.tile span{color:var(--cy);font-size:12px;margin-left:3px}
@media(max-width:520px){.tiles{grid-template-columns:repeat(2,1fr)}}
.grid{display:grid;grid-template-columns:repeat(auto-fill,minmax(210px,1fr));gap:12px;margin-top:14px}
.card{padding:13px 15px}.card small{display:block;color:var(--mut);font-size:12px;min-height:2.4em}
.card b{font-size:26px;font-variant-numeric:tabular-nums}.card span{color:var(--cy);font-size:13px;margin-left:4px}
.card svg{width:100%;height:26px;margin-top:6px}.card polyline{fill:none;stroke:var(--cy);stroke-width:1.6;vector-effect:non-scaling-stroke}
.row{display:flex;flex-wrap:wrap;gap:8px;align-items:center}
.dtc{margin-top:10px;overflow:hidden}.dh{display:flex;gap:14px;align-items:center;width:100%;border-radius:0;background:none;padding:14px 18px;text-align:left}
.code{font-weight:800;font-size:18px;color:var(--am);letter-spacing:.06em}.dd{flex:1}.chev{transition:.2s;color:var(--mut)}.dtc.open .chev{transform:rotate(90deg)}
.db{display:none;padding:0 18px 16px}.dtc.open .db{display:block}
.db h4{margin:12px 0 6px;font-size:12px;letter-spacing:.14em;text-transform:uppercase;color:var(--mut)}
.db li{margin-left:20px}.db a{color:#58a6ff;word-break:break-all;font-size:13px}.res{margin:8px 0}.res p{color:var(--mut);font-size:13px}
dl{display:grid;grid-template-columns:max-content 1fr;gap:8px 22px;padding:18px}dt{color:var(--mut)}dd{word-break:break-word}
.muted{color:var(--mut)}.pad{padding:18px}
#toast{position:fixed;left:50%;bottom:22px;transform:translate(-50%,40px);opacity:0;background:#101826;border:1px solid var(--line);padding:12px 20px;border-radius:14px;transition:.3s;z-index:20;max-width:90vw}
#toast.show{opacity:1;transform:translate(-50%,0)}#toast.bad{border-color:var(--rd);color:#ffb3bb}

.case{position:relative;display:grid;grid-template-columns:minmax(0,1fr) minmax(0,1.32fr) minmax(0,1fr);align-items:center;gap:clamp(0px,1vw,14px);padding:clamp(10px,2vw,30px);border-radius:36px;background:radial-gradient(70% 90% at 50% 118%,#3b140a,transparent 70%),linear-gradient(180deg,#1b1c20,#08090b);border:1px solid #2d3036;box-shadow:inset 0 2px 0 rgba(255,255,255,.07),0 30px 80px rgba(0,0,0,.65)}
.dial svg{width:100%;height:auto;display:block;overflow:visible}
@media(max-width:860px){.case{grid-template-columns:1fr 1fr;border-radius:26px}.d-spd{grid-column:1/-1;order:-1}}
.dface{fill:url(#dg);stroke:url(#chrome);stroke-width:9}
.dtk{stroke:#ff9a2a;stroke-width:2}.dtk.m{stroke-width:4.2}.dtk.r{stroke:#ff3b2f}
.dnum{fill:#ffb347;font:700 24px "Segoe UI",system-ui,sans-serif;text-anchor:middle;dominant-baseline:central}.dnum.r{fill:#ff5a4a}
.dtxt{fill:#ff9a2a;font:600 15px "Segoe UI",system-ui,sans-serif;text-anchor:middle;letter-spacing:.06em}
.dneedle{transform-box:view-box;transition:transform .25s cubic-bezier(.2,.8,.2,1)}
.dnd{fill:#ff2d1f}.dhub{fill:#0c0c0e;stroke:#3a3d44;stroke-width:3}
.nodata .dneedle{opacity:.3}
.fscale{fill:none;stroke:#ff9a2a;stroke-width:3}
.pump *{fill:none;stroke:#ff9a2a;stroke-width:2.6;stroke-linecap:round;stroke-linejoin:round}
.ic{color:#3b2c24;opacity:.85}
.ic path,.ic circle,.ic rect{fill:none;stroke:currentColor;stroke-width:2.6;stroke-linecap:round;stroke-linejoin:round}
.ic text{fill:currentColor;font:800 11px "Segoe UI",sans-serif;text-anchor:middle;dominant-baseline:central}
.ic.on{opacity:1}.ic.eng.on,.ic.fuel.on,.ic.abs.on{color:#ffb020}.ic.cold.on{color:#3aa0ff}.ic.hot.on,.ic.bat.on,.ic.srs.on,.ic.brake.on{color:#ff3b2f}
.gear text{fill:#15422b;font:700 20px "Segoe UI",sans-serif;text-anchor:middle;dominant-baseline:central}
.gear text.blink{fill:#ffb020;animation:bl 1s steps(2) infinite}@keyframes bl{50%{opacity:.12}}
.lcdbg{fill:#0a1115;stroke:#27323a;stroke-width:2;cursor:pointer}
.lcdt{fill:#d9f4ff;font:700 15px Consolas,"Courier New",monospace}.lcdb{fill:#d9f4ff;font:700 28px Consolas,"Courier New",monospace;text-anchor:middle}
.lcds{fill:#8fb8c9;font:600 11px Consolas,"Courier New",monospace}.seg{fill:#16242b}.seg.on{fill:#d9f4ff}
.below{display:grid;grid-template-columns:minmax(0,1.4fr) minmax(0,1fr);gap:clamp(10px,2vw,26px);margin-top:clamp(10px,2vw,26px)}
@media(max-width:860px){.below{grid-template-columns:1fr}}
.tiles{grid-template-columns:repeat(4,1fr)}@media(max-width:520px){.tiles{grid-template-columns:repeat(2,1fr)}}
.alerts{padding:18px}.alerts h3{font-size:12px;letter-spacing:.16em;text-transform:uppercase;color:var(--mut);margin-bottom:6px}
.al{display:flex;gap:12px;align-items:flex-start;padding:10px 0;border-bottom:1px solid var(--line)}.al:last-of-type{border-bottom:0}
.al i{flex:none;width:10px;height:10px;border-radius:50%;margin-top:7px}.al i.am{background:var(--am);box-shadow:0 0 10px var(--am)}.al i.rd{background:var(--rd);box-shadow:0 0 10px var(--rd)}.al i.bl{background:#3aa0ff}.al i.gn{background:var(--gn)}
.al .muted{font-size:13px}.note{font-size:12px;margin-top:10px}
.chip{display:inline-block;margin:3px 6px 3px 0;padding:4px 11px;border-radius:999px;font-size:12px;background:rgba(255,255,255,.06);color:var(--mut)}
.chip.ok{color:var(--gn);background:rgba(52,211,153,.12)}.chip.pend{color:var(--am);background:rgba(251,191,36,.12)}

.view{display:none}.view.on{display:block}
.vswitch{display:flex;gap:6px;margin:0}body:not([data-tab="dash"]) .vswitch{display:none}.vswitch button{padding:7px 14px;font-size:13px}.vswitch button.on{background:rgba(34,211,238,.16);box-shadow:inset 0 0 0 1px rgba(34,211,238,.4)}
.lc{--ac:#2da8ff;--ac2:#1b5f9e;--bg1:#0b2e57;--bg2:#030f1e;--panel:#071b34;--line2:#1d4f86;--btn:#0b2a4d;--btn2:#103f6d;--mut:#8fb2d6;position:relative;max-width:1500px;margin:0 auto;border-radius:28px;padding:clamp(10px,1.5vw,22px);display:flex;flex-direction:column;gap:clamp(8px,1.1vw,16px);color:#fff;background:radial-gradient(90% 70% at 50% 38%,var(--bg1),var(--bg2));border:1px solid var(--line2);box-shadow:0 30px 80px rgba(0,0,0,.55)}
.lc.t-or{--ac:#ff9a2a;--ac2:#9a4d12;--bg1:#3a1b09;--bg2:#100704;--panel:#1d0e07;--line2:#6b3a15;--btn:#2d1608;--btn2:#4a2410;--mut:#d6a77a}
.lc.t-gr{--ac:#34d399;--ac2:#0f7a58;--bg1:#0a3a2c;--bg2:#031510;--panel:#06241b;--line2:#136a50;--btn:#08301f;--btn2:#0d4a33;--mut:#8fd6bd}
.lc button{border-radius:0;background:none;padding:0;color:inherit}
.lc-top{display:grid;grid-template-columns:1fr auto 1fr;align-items:center;gap:12px}
.lc-left{display:flex;align-items:center;gap:clamp(10px,1.6vw,22px)}
.lc-logo{display:flex;align-items:center;gap:8px;font-weight:800;letter-spacing:.14em;font-size:clamp(15px,1.6vw,22px);font-style:italic}.lc-logo i{color:var(--ac)}
.lc-logo .lg{width:34px;height:22px;border:3px solid var(--ac);border-radius:18px 18px 4px 4px;border-bottom:0;position:relative}.lc-logo .lg:after{content:"";position:absolute;left:50%;bottom:-2px;width:3px;height:14px;background:#fff;transform:rotate(35deg);transform-origin:bottom}
.lc [data-i]{display:inline-grid;width:22px;height:22px}.lc [data-i] svg{width:100%;height:100%}
.lc-ic{display:flex;align-items:center;gap:16px;color:#dbeaff}
.lc-ok{display:flex;align-items:center;gap:6px;font-size:12px;color:var(--ac)}.lc-ok i{width:12px;height:12px;border:2px solid var(--ac);border-radius:50%;display:inline-block}
.lc-clock{text-align:center;line-height:1.05}.lc-clock b{display:block;font-size:clamp(30px,3.6vw,50px);font-weight:700;letter-spacing:.02em}.lc-clock small{color:var(--mut);font-size:clamp(11px,1vw,13px)}
.lc-right{display:flex;align-items:center;gap:10px;justify-content:flex-end;flex-wrap:wrap}
.lc-chip,.lc-btn{display:inline-flex;align-items:center;gap:8px;border:1px solid var(--line2)!important;border-radius:12px!important;background:var(--panel)!important;padding:9px 14px!important;font-size:13px}
.lc-btn{border-color:var(--ac)!important;font-size:clamp(13px,1.2vw,16px);padding:11px 18px!important;color:#e8f4ff}.lc-btn [data-i]{color:var(--ac)}
.lc-temp{display:flex;align-items:center;gap:6px;font-size:clamp(18px,1.9vw,26px);font-weight:700;color:#cfe6ff}
.lc-main{display:grid;grid-template-columns:minmax(0,19%) minmax(0,1fr) minmax(0,19%);gap:clamp(6px,1vw,14px);align-items:stretch}
.lc-panel{display:flex;flex-direction:column;background:var(--panel);border:1px solid var(--line2);border-radius:12px;overflow:hidden}
.lc-panel .m{flex:1;padding:10px clamp(10px,1.3vw,18px);border-bottom:1px solid var(--line2);display:flex;flex-direction:column;justify-content:center;min-height:0}
.lc-panel .m:last-child{border-bottom:0;flex:1.5}
.m small{color:var(--mut);font-size:clamp(9px,.85vw,12px);letter-spacing:.16em}
.m div{white-space:nowrap}.m b{font-size:clamp(24px,min(3.5vw,6.2vh),54px);font-weight:700;line-height:1.1;font-variant-numeric:tabular-nums}
.m u{text-decoration:none;color:var(--ac);font-weight:700;font-size:clamp(13px,1.5vw,22px);margin-left:7px}
.lc-panel.right .m{text-align:right}
.lc-stage{position:relative;aspect-ratio:2.15/1;min-width:0}
.lc-arc,.lc-lines{position:absolute;inset:0;width:100%;height:100%}
.lc-arc path{fill:none;stroke:var(--ac2);stroke-width:9;stroke-dasharray:20 14}
.lc-lines polyline{fill:none;stroke:var(--ac);stroke-width:1.5;vector-effect:non-scaling-stroke}
.dot{position:absolute;width:11px;height:11px;border-radius:50%;background:var(--ac);border:2px solid #fff;transform:translate(-50%,-50%);box-shadow:0 0 12px var(--ac)}
.floor{position:absolute;left:50%;top:79%;width:82%;height:15%;transform:translateX(-50%);border-radius:50%;border:1px solid var(--line2);background:radial-gradient(ellipse at center,var(--ac2),transparent 72%);opacity:.7}
.carbox{position:absolute;left:50%;top:50%;width:68%;aspect-ratio:1.9/1;transform:translate(-50%,-55%);display:grid;place-items:center}
.carbox.gen{width:76%}
.carbox img,.carbox svg{width:100%;height:100%;object-fit:contain}
.lc-foot{position:absolute;left:0;right:0;bottom:0;display:flex;align-items:center;gap:clamp(10px,2vw,28px);flex-wrap:wrap}
.lc-foot button{font-style:italic;font-weight:800;font-size:clamp(15px,1.9vw,26px);text-align:left}
.lc-foot span{color:#dbeaff;font-size:clamp(12px,1.3vw,18px);display:flex;align-items:center;gap:8px}.lc-foot span i{width:10px;height:10px;border-radius:50%;background:#56657a}.lc-foot span i.ok{background:#37e08a;box-shadow:0 0 8px #37e08a}.lc-foot span i.pa{background:#ffc247}
.lc-apps{display:grid;grid-template-columns:repeat(5,minmax(0,1fr)) minmax(54px,.5fr);gap:clamp(6px,.9vw,12px)}
.lc .app{height:clamp(40px,min(5.2vw,7.2vh),62px);display:flex;align-items:center;justify-content:center;gap:10px;font-weight:700;letter-spacing:.07em;font-size:clamp(10px,1vw,14px);background:linear-gradient(180deg,var(--btn2),var(--btn));clip-path:polygon(7% 0,100% 0,93% 100%,0 100%);color:#e8f4ff}
.lc .app [data-i]{color:var(--ac)}.lc .app.last{background:var(--ac);color:#04101a}.lc .app.last [data-i]{color:#04101a}
.lc-media{display:flex;align-items:center;gap:clamp(8px,1.2vw,16px);background:var(--panel);border:1px solid var(--line2);border-radius:22px;padding:clamp(8px,1vw,14px)}
.lc-grp{display:flex;gap:clamp(6px,.9vw,12px);align-items:center}
.lc .rb{width:clamp(36px,min(4.2vw,6.8vh),56px);height:clamp(36px,min(4.2vw,6.8vh),56px);border-radius:50%;background:var(--btn);display:grid;place-items:center;color:#cfe6ff}.lc .rb [data-i]{width:55%;height:55%}.lc .rb.big{width:clamp(46px,min(5.4vw,8.8vh),72px);height:clamp(46px,min(5.4vw,8.8vh),72px);border:3px solid var(--ac);background:var(--panel);color:#fff}.lc .rb.acc{color:var(--ac)}
.lc-now{flex:1;display:flex;align-items:center;gap:14px;min-width:0;justify-content:center}.lc-now .alb{width:clamp(40px,4.4vw,60px);height:clamp(40px,4.4vw,60px);border-radius:8px;background:var(--btn2);display:grid;place-items:center;color:var(--ac);flex:none}
.lc-now b{display:block;font-size:clamp(13px,1.5vw,20px)}.lc-now small{color:var(--mut);font-size:clamp(10px,1vw,14px)}
@media(max-width:900px){.lc-lines,.dot{display:none}.carbox,.carbox.gen{width:84%}.lc-main{grid-template-columns:1fr 1fr}.lc-stage{grid-column:1/-1;order:-1}.lc-apps{grid-template-columns:repeat(3,minmax(0,1fr))}.lc .app.last{display:none}}
@media(max-width:700px){.lc{border-radius:20px}.lc-top{grid-template-columns:1fr auto}.lc-ic,.lc-chip,.lc-temp{display:none}.lc-right{grid-column:1/-1;justify-content:stretch}.lc-right .lc-btn{flex:1;justify-content:center}.lc-media .opt{display:none}.lc-now small{display:none}.lc-left{grid-column:1}}
.modal{position:fixed;inset:0;background:rgba(2,6,12,.75);display:none;place-items:center;z-index:30;padding:16px}.modal.on{display:grid}
.mbox{background:#0c121d;border:1px solid var(--line);border-radius:22px;padding:22px;max-width:940px;width:100%;max-height:90vh;overflow:auto}
.mbox h3{font-size:18px}.vgrid{display:grid;grid-template-columns:repeat(auto-fill,minmax(190px,1fr));gap:12px;margin:14px 0}
.vcard{cursor:pointer;border-radius:16px;border:1px solid var(--line);background:#0a2038;padding:10px;text-align:center;color:inherit;display:block;width:100%}.vcard.sel{border-color:var(--cy);box-shadow:0 0 0 1px var(--cy)}
.vcard .vi{height:92px;display:grid;place-items:center}.vcard img,.vcard svg{max-width:100%;max-height:92px}.vcard small{display:block;color:var(--mut);font-size:12px}
.mbox .row{margin-top:8px}
</style></head><body data-tab="dash">
<svg width="0" height="0" style="position:absolute"><defs>
<radialGradient id="dg" cx="50%" cy="45%" r="60%"><stop offset="0" stop-color="#1b1a1d"/><stop offset=".75" stop-color="#0a0a0c"/><stop offset="1" stop-color="#050506"/></radialGradient>
<linearGradient id="chrome" x1="0" y1="0" x2="1" y2="1"><stop offset="0" stop-color="#7b7f87"/><stop offset=".5" stop-color="#1e2024"/><stop offset="1" stop-color="#5a5e66"/></linearGradient></defs></svg>
<header class="top">
 <div class="brand">FIT<b>·OBD</b></div>
 <nav id="nav"><button data-tab="dash" class="on">Painel</button><button data-tab="sens">Sensores</button><button data-tab="dtc">Falhas</button><button data-tab="info">Veículo</button></nav>
 <div class="conn"><select id="port" title="Porta COM do adaptador"></select><button id="refresh" title="Atualizar portas">↻</button>
  <button id="connect" class="primary">Conectar</button><button id="demo">Demonstração</button><button id="quit" title="Encerrar o painel">Sair</button><span id="pill" class="pill">DESCONECTADO</span></div>
</header>
<main>
 <div class="tools" id="tools"><span class="hint" id="hint">Pareie o ELM327 no Windows, escolha a porta COM e clique em Conectar — ou veja a Demonstração.</span>
  <div class="vswitch"><button data-view="launcher" class="on">Launcher</button><button data-view="cluster">Instrumentos</button></div><button id="pause" hidden>Pausar</button><button id="rec" hidden>● Gravar CSV</button></div>
 <section id="tab-dash" class="tab on"><div id="view-launcher" class="view on"><div class="lc" id="lc">
  <div class="lc-top">
   <div class="lc-left"><div class="lc-logo"><span class="lg"></span><b>FIT</b><i>·OBD</i></div><div class="lc-ic"><i data-i="wifi"></i><i data-i="bt"></i><span class="lc-ok"><i></i><span id="lc-ok">off</span></span></div></div>
   <div class="lc-clock"><b id="lc-time">--:--</b><small id="lc-date">&nbsp;</small></div>
   <div class="lc-right"><button class="lc-chip" id="lc-theme"><i data-i="palette"></i><span id="lc-themename">Azul</span></button><button class="lc-btn" id="lc-car"><i data-i="car"></i>Meu Carro</button><button class="lc-btn" data-soon="Viagens"><i data-i="hist"></i>Viagens</button><span class="lc-temp"><i data-i="moon"></i><span id="lc-amb">--°</span></span></div>
  </div>
  <div class="lc-main">
   <div class="lc-panel left"><div class="m"><small>MOTOR</small><div><b id="m-temp">--</b><u>°C</u></div></div><div class="m"><small>GIRO</small><div><b id="m-rpm">--</b><u>rpm</u></div></div><div class="m"><small>VELOCIDADE</small><div><b id="m-spd">--</b><u>km/h</u></div></div></div>
   <div class="lc-stage" id="lc-stage">
    <svg class="lc-arc" viewBox="0 0 860 400" preserveAspectRatio="xMidYMid meet"><path d="M60 335A370 295 0 0 1 800 335"/></svg>
    <div class="floor"></div><div class="carbox" id="lc-carimg"></div>
    <svg class="lc-lines" viewBox="0 0 100 100" preserveAspectRatio="none"><polyline id="ln1" points=""/><polyline id="ln2" points=""/><polyline id="ln3" points=""/></svg>
    <i class="dot" id="dt1"></i><i class="dot" id="dt2"></i><i class="dot" id="dt3"></i>
    <div class="lc-foot"><button id="lc-vname" title="Trocar veículo">Honda Fit</button><span><i id="lc-dot"></i><b id="lc-stat" style="font-weight:400">OBD2 desconectado</b></span></div>
   </div>
   <div class="lc-panel right"><div class="m"><small>BATERIA</small><div><b id="m-bat">--</b><u>V</u></div></div><div class="m"><small>TRAJETO HOJE</small><div><b id="m-trip">--</b><u>km</u></div></div><div class="m"><small>CONSUMO</small><div><b id="m-cons">--</b><u id="m-consu">km/L</u></div></div></div>
  </div>
  <div class="lc-apps">
   <button class="app" data-soon="Waze"><i data-i="nav"></i>WAZE</button><button class="app" data-soon="Google Maps"><i data-i="pin"></i>GOOGLE MAPS</button><button class="app" data-soon="Spotify"><i data-i="note"></i>SPOTIFY</button><button class="app" data-soon="YouTube Music"><i data-i="ytm"></i>YOUTUBE MUSIC</button><button class="app" data-soon="Android Auto"><i data-i="aa"></i>ANDROID AUTO</button><button class="app last" data-soon="Todos os aplicativos"><i data-i="grid"></i></button>
  </div>
  <div class="lc-media">
   <div class="lc-grp"><button class="rb" data-soon="Comando de voz"><i data-i="mic"></i></button><button class="rb opt" data-soon="Volume"><i data-i="vold"></i></button><button class="rb" data-soon="Faixa anterior"><i data-i="prev"></i></button></div>
   <div class="lc-now"><span class="alb"><i data-i="note"></i></span><div><b>Música tocando no Spotify</b><small>Play, pausa e troca de faixa na tela</small></div></div>
   <div class="lc-grp"><button class="rb big" data-soon="Play / Pausa"><i data-i="pause"></i></button><button class="rb" data-soon="Próxima faixa"><i data-i="next"></i></button><button class="rb opt" data-soon="Volume"><i data-i="volu"></i></button><button class="rb acc opt" data-soon="Modo painel"><i data-i="gauge"></i></button><button class="rb opt" data-soon="Brilho"><i data-i="bright"></i></button><button class="rb opt" data-soon="Ajustes"><i data-i="sliders"></i></button></div>
  </div>
 </div></div>
 <div id="view-cluster" class="view">
 <div class="case"><div class="dial d-tach" id="d-tach"></div><div class="dial d-spd" id="d-spd"></div><div class="dial d-fuel" id="d-fuel"></div></div>
 <div class="below">
  <div class="panel center"><div class="minis mini"><div id="g-tmp"></div><div id="g-bat"></div><div id="g-fuel"></div></div><div class="tiles" id="tiles"></div></div>
  <div class="panel alerts"><h3>Alertas do painel</h3><div id="alerts"><p class="muted">Conecte para monitorar as luzes do painel.</p></div></div>
 </div>
 <div class="panel trend"><div class="trh"><span><i style="background:var(--cy)"></i>RPM</span><span><i style="background:#ff6a3d"></i>km/h</span><small>últimos segundos</small></div>
  <svg viewBox="0 0 600 120" preserveAspectRatio="none"><line x1="0" x2="600" y1="30" y2="30"/><line x1="0" x2="600" y1="60" y2="60"/><line x1="0" x2="600" y1="90" y2="90"/><polyline id="tr-rpm" stroke="#22d3ee" points=""/><polyline id="tr-spd" stroke="#ff6a3d" points=""/></svg></div></div></section>
 <section id="tab-sens" class="tab"><div class="row"><input type="text" id="filter" placeholder="Buscar sensor…"><span class="muted" id="count"></span></div><div class="grid" id="grid"></div></section>
 <section id="tab-dtc" class="tab">
  <div class="row"><button class="primary" id="d03">Ler códigos</button><button id="d07">Ler pendentes</button><button id="dclr">Apagar códigos</button>
   <input type="text" id="car" value="Honda Fit 2014 1.4" title="Veículo usado na pesquisa online"><input type="text" id="man" placeholder="Código, ex.: P0171" style="max-width:170px"><button id="dman">Pesquisar</button></div>
  <div id="dlist"></div></section>
 <section id="tab-info" class="tab"><div class="row"><button class="primary" id="binfo">Ler informações do veículo</button></div><div class="panel" style="margin-top:14px"><dl id="info"><dt>—</dt><dd class="muted">Conecte e clique em ler informações.</dd></dl></div></section>
</main><div class="modal" id="vmodal"><div class="mbox"><h3>Escolha o veículo</h3><div class="vgrid" id="vgrid"></div>
<p class="muted" style="font-size:13px">Para usar a foto do seu carro: coloque um arquivo PNG (de preferência com fundo transparente) na pasta <b>Documentos\PainelOBD\veiculos</b> (ela é criada automaticamente), e clique em Atualizar lista. O nome do arquivo vira o nome do veículo.</p>
<div class="row"><button id="vrefresh">Atualizar lista</button><button class="primary" id="vclose">Fechar</button></div></div></div>
<div id="toast"></div>
<script>
const $=s=>document.querySelector(s),$$=s=>[...document.querySelectorAll(s)];
const api=async(p,b)=>{const r=await fetch(p,b===undefined?{}:{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(b)});const j=await r.json().catch(()=>({}));if(!r.ok)throw new Error(j.error||r.statusText);return j};
const toast=(m,bad)=>{const t=$('#toast');t.textContent=m;t.className='show'+(bad?' bad':'');clearTimeout(toast.t);toast.t=setTimeout(()=>t.className='',5000)};
const f=(v,d)=>typeof v==='number'?(Math.abs(v)>=1000?Math.round(v).toLocaleString('pt-BR'):v.toFixed(d??(Math.abs(v)>=100?0:1))):(v??'--');
let gid=0;
function mkGauge(host,o){
 const id='gr'+(gid++),S=135,SW=270,cx=200,cy=200,R=o.mini?150:166,rad=Math.PI/180;
 const pt=(a,r)=>[cx+r*Math.cos(a*rad),cy+r*Math.sin(a*rad)];
 const arc=(a0,a1,r)=>{const[p,q]=pt(a0,r),[u,w]=pt(a1,r);return`M${p.toFixed(1)} ${q.toFixed(1)}A${r} ${r} 0 ${a1-a0>180?1:0} 1 ${u.toFixed(1)} ${w.toFixed(1)}`};
 const ang=v=>S+SW*(v-o.min)/(o.max-o.min);let t='';
 if(!o.mini){const n=Math.round((o.max-o.min)/o.step)*o.sub;
  for(let i=0;i<=n;i++){const v=o.min+i*o.step/o.sub,a=ang(v),mj=i%o.sub===0,rd=o.red!=null&&v>=o.red;
   const[x1,y1]=pt(a,R-24),[x2,y2]=pt(a,R-(mj?46:36));t+=`<line class="tk${mj?' m':''}${rd?' r':''}" x1="${x1.toFixed(1)}" y1="${y1.toFixed(1)}" x2="${x2.toFixed(1)}" y2="${y2.toFixed(1)}"/>`;
   if(mj){const[lx,ly]=pt(a,R-72);t+=`<text class="lbl${rd?' r':''}" x="${lx.toFixed(1)}" y="${ly.toFixed(1)}">${o.lab?o.lab(v):v}</text>`}}}
 const needle=o.mini?'':`<g class="needle"><path class="nd" d="M${cx-24} ${cy-4}L${cx+R-34} ${cy-1.2}L${cx+R-34} ${cy+1.2}L${cx-24} ${cy+4}Z"/><circle class="hub" cx="200" cy="200" r="15"/><circle cx="200" cy="200" r="5" fill="#ff6a3d"/></g>`;
 const vy=o.mini?225:316,uy=o.mini?268:346,ty=o.mini?345:414;
 host.innerHTML=`<svg class="g" viewBox="0 0 400 ${o.mini?380:428}"><defs><linearGradient id="${id}" x1="0" y1="1" x2="1" y2="0"><stop offset="0" stop-color="#22d3ee"/><stop offset="1" stop-color="#6366f1"/></linearGradient></defs>
 <circle class="face" cx="200" cy="200" r="${R+(o.mini?22:28)}"/><path class="track" d="${arc(S,S+SW,R)}"/>${o.red!=null?`<path class="redz" d="${arc(ang(o.red),S+SW,R)}"/>`:''}
 <path class="prog glow" pathLength="100" d="${arc(S,S+SW,R)}"/><path class="prog" pathLength="100" stroke="url(#${id})" d="${arc(S,S+SW,R)}"/>${t}${needle}
 <text class="val" x="200" y="${vy}">--</text><text class="unit" x="200" y="${uy}">${o.unit}</text><text class="ttl" x="200" y="${ty}">${o.title}</text></svg>`;
 const sv=host.querySelector('svg'),pr=[...host.querySelectorAll('.prog')],nd=host.querySelector('.needle'),vl=host.querySelector('.val');
 return v=>{const ok=typeof v==='number',fr=ok?Math.max(0,Math.min(1,(v-o.min)/(o.max-o.min))):0;
  pr.forEach(p=>p.style.strokeDashoffset=100*(1-fr));if(nd)nd.style.transform=`rotate(${S+SW*fr}deg)`;
  vl.textContent=ok?v.toFixed(o.dec||0):'--';sv.classList.remove('warn','bad');const s=ok&&o.state&&o.state(v);if(s)sv.classList.add(s)}}
const rd=Math.PI/180,P=(cx,cy,a,r)=>[cx+r*Math.cos(a*rd),cy+r*Math.sin(a*rd)];
const arcP=(cx,cy,a0,a1,r)=>{const[p,q]=P(cx,cy,a0,r),[u,w]=P(cx,cy,a1,r);return`M${p.toFixed(1)} ${q.toFixed(1)}A${r} ${r} 0 ${a1-a0>180?1:0} 1 ${u.toFixed(1)} ${w.toFixed(1)}`};
const ICON={eng:'<path d="M-14 -5h5v-6h10v-3h9v3h5l5 6h5v12h-5l-4 5h-21l-5-5h-4z"/>',
 cold:'<path d="M-3 -15a3 3 0 0 1 6 0v13a7 7 0 1 1-6 0z"/><path d="M8 -9h6M8 -3h6"/>',hot:'<path d="M-3 -15a3 3 0 0 1 6 0v13a7 7 0 1 1-6 0z"/><path d="M8 -9h6M8 -3h6"/>',
 bat:'<rect x="-15" y="-8" width="30" height="20" rx="2"/><path d="M-9 -12v4M9 -12v4M-8 2h6M5 -1v6M2 2h6"/>',
 fuel:'<rect x="-11" y="-14" width="15" height="28" rx="2"/><path d="M-8 -8h9M4 -6h5l4 4v11a2.5 2.5 0 0 0 5 0V-5l-4 -4"/>',
 abs:'<circle r="14"/><text y="1">ABS</text>',srs:'<circle cx="-4" cy="-9" r="4"/><path d="M-12 13l4-14h8l4 14"/><circle cx="11" cy="3" r="5"/>',
 brake:'<circle r="11"/><path d="M0 -5v6M0 5.5v.5M-16 -8a20 20 0 0 0 0 16M16 -8a20 20 0 0 1 0 16"/>'};
const LNAME={eng:'Luz do motor (check engine)',cold:'Motor frio',hot:'Temperatura alta',bat:'Sistema de carga (bateria)',fuel:'Combustível baixo',abs:'ABS — não monitorado via OBD',srs:'Airbag (SRS) — não monitorado via OBD',brake:'Freio/estacionamento — não monitorado via OBD'};
const ic=(k,x,y,sc)=>`<g class="ic ${k}" id="l-${k}" transform="translate(${x} ${y}) scale(${sc||1})"><title>${LNAME[k]}</title>${ICON[k]}</g>`;
function mkDial(host,o){
 const{cx,cy,R}=o,ang=o.map||(v=>o.start+o.sweep*(v-o.min)/(o.max-o.min));let t='';
 if(!o.noTicks){const n=Math.round((o.max-o.min)/o.step)*o.sub;
  for(let i=0;i<=n;i++){const v=o.min+i*o.step/o.sub,a=ang(v),mj=i%o.sub===0,r=o.red!=null&&v>=o.red;
   const[x1,y1]=P(cx,cy,a,R-16),[x2,y2]=P(cx,cy,a,R-(mj?40:30));
   t+=`<line class="dtk${mj?' m':''}${r?' r':''}" x1="${x1.toFixed(1)}" y1="${y1.toFixed(1)}" x2="${x2.toFixed(1)}" y2="${y2.toFixed(1)}"/>`;
   if(mj){const[lx,ly]=P(cx,cy,a,R-(o.numR||66));t+=`<text class="dnum${r?' r':''}" x="${lx.toFixed(1)}" y="${ly.toFixed(1)}" style="font-size:${o.fs||24}px">${o.lab?o.lab(v):v}</text>`}}}
 const nl=o.nlen||R-22,rest=o.rest!=null?o.rest:o.start;
 host.innerHTML=`<svg viewBox="0 0 ${o.w} ${o.h}"><circle class="dface" cx="${cx}" cy="${cy}" r="${R+6}"/>${o.pre||''}${t}<g class="dneedle" style="transform-origin:${cx}px ${cy}px;transform:rotate(${rest}deg)"><path class="dnd" d="M${cx-24} ${cy-5}L${cx+nl} ${cy-1.4}L${cx+nl} ${cy+1.4}L${cx-24} ${cy+5}Z"/><circle class="dhub" cx="${cx}" cy="${cy}" r="16"/><circle cx="${cx}" cy="${cy}" r="5.5" fill="#ff3b2a"/></g>${o.extra||''}</svg>`;
 const sv=host.querySelector('svg'),nd=host.querySelector('.dneedle');
 return v=>{const ok=typeof v==='number';sv.classList.toggle('nodata',!ok);nd.style.transform=`rotate(${ok?ang(Math.max(o.min,Math.min(o.max,v))):rest}deg)`}}
const TK='trip_'+new Date().toLocaleDateString('sv-SE');let trip=0;try{trip=parseFloat(localStorage.getItem(TK))||0}catch(e){}
let lastT=null,lastAl='',lastSave=0;
const D={};
D.rpm=mkDial($('#d-tach'),{w:400,h:400,cx:200,cy:205,R:170,start:135,sweep:200,min:0,max:8000,step:1000,sub:2,red:6500,lab:v=>v/1000,numR:72,fs:27,
 extra:`<text class="dtxt" x="200" y="262">x1000 r/min</text>`+ic('eng',200,314,1.5)+ic('cold',292,314,1.4)});
const segs=Array.from({length:20},(_,i)=>`<rect class="seg" x="${(176+i*6.5).toFixed(1)}" y="316" width="5" height="13" rx="1"/>`).join('');
D.spd=mkDial($('#d-spd'),{w:480,h:440,cx:240,cy:215,R:200,start:140,sweep:260,min:0,max:220,step:20,sub:2,numR:72,fs:23,
 extra:`<text class="dtxt" x="240" y="168">km/h</text><rect class="lcdbg" x="166" y="238" width="148" height="112" rx="12"><title>Clique para zerar a viagem</title></rect>
<text class="lcdt" id="lcd-t" x="178" y="260">--°C</text><text class="lcdt" id="lcd-b" x="302" y="260" style="text-anchor:end">--V</text>
<text class="lcdb" id="lcd-m" x="240" y="298">00.0 km</text>${segs}<text class="lcds" x="176" y="344">0</text><text class="lcds" x="240" y="344" style="text-anchor:middle">20</text><text class="lcds" x="304" y="344" style="text-anchor:end">40 km/L</text>`
 +ic('abs',62,62,1.5)+ic('srs',418,62,1.5)+ic('brake',418,378,1.4)});
const LCDSEG=[...$('#d-spd').querySelectorAll('.seg')];$('#d-spd .lcdbg').onclick=()=>{trip=0};
const FR=134;let fpre=`<path class="fscale" d="${arcP(200,205,-50,50,FR)}"/>`;
[0,25,50,75,100].forEach(p=>{const a=-50+100*(1-p/100),[x1,y1]=P(200,205,a,FR-9),[x2,y2]=P(200,205,a,FR+9);fpre+=`<line class="dtk m" x1="${x1.toFixed(1)}" y1="${y1.toFixed(1)}" x2="${x2.toFixed(1)}" y2="${y2.toFixed(1)}"/>`});
{const[a,b]=P(200,205,-50,FR+30),[c,d]=P(200,205,50,FR+30);fpre+=`<text class="dnum" x="${a.toFixed(1)}" y="${b.toFixed(1)}">F</text><text class="dnum" x="${c.toFixed(1)}" y="${d.toFixed(1)}">E</text><g class="pump" transform="translate(262 205)">${ICON.fuel}</g>`}
const gears=['P','R','N','D','D3','2','1'].map((g,i)=>`<text x="72" y="${112+i*30}"${g==='D'?' id="gD"':''}>${g}</text>`).join('');
D.fuel=mkDial($('#d-fuel'),{w:400,h:400,cx:200,cy:205,R:170,noTicks:1,min:0,max:100,map:v=>-50+100*(1-v/100),rest:50,nlen:118,pre:fpre,
 extra:`<g class="gear">${gears}</g>`+ic('hot',140,326,1.3)+ic('bat',200,326,1.3)+ic('fuel',260,326,1.3)});
const G={tmp:mkGauge($('#g-tmp'),{mini:1,min:40,max:120,unit:'°C',title:'TEMP.',state:v=>v>=108?'bad':v>=100?'warn':''}),
 bat:mkGauge($('#g-bat'),{mini:1,min:9,max:16,dec:1,unit:'V',title:'BATERIA',state:v=>v<11.8||v>15.2?'bad':v<12.4?'warn':''}),
 fuel:mkGauge($('#g-fuel'),{mini:1,min:0,max:100,unit:'%',title:'COMBUST.',state:v=>v<10?'bad':v<20?'warn':''})};
Object.values(G).forEach(g=>g());D.rpm();D.spd();D.fuel();
const VOLT=['P0562','P0563','P0620','P0621','P0622','P0623','P0624'];
const setLight=(k,on)=>{const e=$('#l-'+k);if(e)e.classList.toggle('on',!!on)};
function cluster(v,s){
 const now=performance.now();
 if(s.polling&&typeof v['0D']==='number'){if(lastT!=null)trip+=v['0D']*(now-lastT)/3.6e6;lastT=now}else lastT=null;
 if(now-lastSave>3000){lastSave=now;try{localStorage.setItem(TK,trip)}catch(e){}}
 const t=v['05'],b=v.bat??v['42'],lv=v['2F'],rpm=v['0C'];
 $('#lcd-t').textContent=typeof t==='number'?Math.round(t)+'°C':'--°C';$('#lcd-b').textContent=typeof b==='number'?b.toFixed(1)+'V':'--V';
 $('#lcd-m').textContent=trip.toFixed(1).padStart(4,'0')+' km';
 const n=typeof v.c_kml==='number'?Math.min(20,Math.round(v.c_kml/40*20)):0;LCDSEG.forEach((e,i)=>e.classList.toggle('on',i<n));
 const dt=(s.dtcs&&s.dtcs.confirmed)||[],pd=(s.dtcs&&s.dtcs.pending)||[],codes=dt.map(c=>c.code),run=typeof rpm==='number'&&rpm>500;
 const trans=codes.some(c=>/^P07/.test(c));
 const L={eng:!!(s.mil&&s.mil[0])||dt.length>0,bat:codes.some(c=>VOLT.includes(c))||(run&&typeof b==='number'&&(b<11.8||b>15.2)),
  hot:codes.includes('P0217')||t>=108,cold:typeof t==='number'&&t<55,fuel:typeof lv==='number'&&lv<12};
 for(const k in L)setLight(k,s.connected&&L[k]);
 $('#gD').classList.toggle('blink',!!(s.connected&&trans));
 const al=[];
 if(s.connected){
  if(dt.length)dt.forEach(c=>al.push(['am','Luz do motor acesa',c.code+' — '+c.desc]));
  else if(s.mil&&s.mil[0])al.push(['am','Luz do motor acesa','A ECU acusa falha, mas não retornou códigos legíveis.']);
  pd.forEach(c=>al.push(['bl','Falha pendente (a luz ainda não acende)',c.code+' — '+c.desc]));
  if(L.bat)al.push(['rd','Luz da bateria','Tensão fora da faixa ('+(typeof b==='number'?b.toFixed(1)+' V':'código de tensão')+'). Verifique alternador e bateria.']);
  if(L.hot)al.push(['rd','Temperatura alta','Motor acima de 108 °C ou código de superaquecimento. Pare e deixe esfriar.']);
  if(trans)al.push(['am','Câmbio','Código de transmissão (P07xx): o indicador D do painel pisca.']);
  if(L.fuel)al.push(['am','Combustível baixo','Nível abaixo de 12%.']);
  if(L.cold)al.push(['bl','Motor frio','Luz azul acesa até passar de 55 °C (normal).']);
  if(!al.some(a=>a[0]==='am'||a[0]==='rd'))al.push(['gn','Nenhuma falha ativa','As luzes monitoradas estão apagadas.']);
 }
 const html=al.length?al.map(a=>`<div class="al"><i class="${a[0]}"></i><div><b>${esc(a[1])}</b><div class="muted">${esc(a[2])}</div></div></div>`).join('')+'<p class="muted note">ABS, airbag (SRS), freio e pressão do óleo não são lidos pelo OBD padrão; essas luzes ficam apagadas aqui.</p>':'<p class="muted">Conecte para monitorar as luzes do painel.</p>';
 if(html!==lastAl){lastAl=html;$('#alerts').innerHTML=html}}
const TR={rpm:[],spd:[]};
function trend(v){if(!st.polling)return;for(const[k,id,mx]of[['rpm','0C',6000],['spd','0D',160]]){if(typeof v[id]!=='number')continue;const a=TR[k];a.push(v[id]);if(a.length>160)a.shift();
 $('#tr-'+k).setAttribute('points',a.map((y,i)=>`${((i+160-a.length)/159*600).toFixed(1)},${(116-Math.min(y/mx,1)*110).toFixed(1)}`).join(' '))}}
const TILES=[['0C','Rotação','rpm'],['0D','Velocidade','km/h'],['c_lph','Consumo','L/h'],['c_kml','Rendimento','km/L'],['04','Carga motor','%'],['11','Borboleta','%'],['0B','MAP','kPa'],['0F','Ar admissão','°C']];
$('#tiles').innerHTML=TILES.map(t=>`<div class="tile"><small>${t[1]}</small><b id="t-${t[0]}">--</b><span>${t[2]}</span></div>`).join('');
let meta=null,st={},hist={};
function buildCards(){hist={};$('#grid').innerHTML=(meta?meta.sensors:[]).map(s=>`<div class="panel card" data-n="${s.name.toLowerCase()}"><small>${s.name}</small><b id="c-${s.id}">--</b><span>${s.unit}</span><svg viewBox="0 0 100 24" preserveAspectRatio="none"><polyline id="s-${s.id}" points=""/></svg></div>`).join('');
 $('#count').textContent=meta?meta.sensors.length+' sensores do veículo':'';applyFilter()}
function applyFilter(){const q=$('#filter').value.trim().toLowerCase();$$('#grid .card').forEach(c=>c.style.display=c.dataset.n.includes(q)?'':'none')}
$('#filter').oninput=applyFilter;
const light=(id,c)=>$(id).className='light'+(c?' '+c:'');
function apply(d){const v=d.v||{},s=d.state||{};st=s;
 D.rpm(v['0C']);D.spd(v['0D']);D.fuel(v['2F']);G.tmp(v['05']);G.bat(v.bat??v['42']);G.fuel(v['2F']);trend(v);cluster(v,s);launcher(v,s);
 TILES.forEach(t=>{const e=$('#t-'+t[0]);if(e)e.textContent=f(v[t[0]])});
 if(meta)for(const x of meta.sensors){const val=v[x.id];if(val===undefined)continue;$('#c-'+x.id).textContent=f(val);
  if(typeof val==='number'){const h=hist[x.id]=hist[x.id]||[];h.push(val);if(h.length>60)h.shift();
   if(h.length>1){const lo=Math.min(...h),sp=(Math.max(...h)-lo)||1;$('#s-'+x.id).setAttribute('points',h.map((y,i)=>`${(i/(h.length-1)*100).toFixed(1)},${(22-(y-lo)/sp*20).toFixed(1)}`).join(' '))}}}
 const p=$('#pill');p.textContent=s.connected?(s.polling?'AO VIVO':'PAUSADO'):'DESCONECTADO';p.className='pill'+(s.connected?' ok':'');
 $('#connect').textContent=s.connected?'Desconectar':'Conectar';
 $('#pause').hidden=$('#rec').hidden=!s.connected;$('#pause').textContent=s.polling?'Pausar':'Retomar';$('#rec').textContent=s.recording?'■ Parar gravação ('+s.csv+')':'● Gravar CSV';
 $('#hint').hidden=s.connected;if(s.error)toast('Leitura interrompida: '+s.error,1)}
const es=new EventSource('/api/stream');es.onmessage=e=>apply(JSON.parse(e.data));
async function connect(port){try{$('#connect').disabled=$('#demo').disabled=true;toast('Conectando… (pode levar alguns segundos)');meta=await api('/api/connect',{port,baud:38400});buildCards();toast('Conectado: '+meta.protocol)}catch(e){toast(e.message,1)}finally{$('#connect').disabled=$('#demo').disabled=false}}
$('#connect').onclick=async()=>{if(st.connected){await api('/api/disconnect',{});meta=null;buildCards()}else{const p=$('#port').value;if(!p)return toast('Selecione uma porta COM.',1);connect(p)}};
$('#demo').onclick=()=>connect('DEMO');
$('#quit').onclick=async()=>{if(!confirm('Encerrar o painel? A leitura do carro será interrompida.'))return;es.close();try{await api('/api/quit',{})}catch(e){}document.body.innerHTML='<div style="min-height:100vh;display:grid;place-items:center;color:#7f8da3;font:18px Segoe UI,sans-serif">Painel encerrado. Você já pode fechar esta aba.</div>'};
$('#pause').onclick=()=>api('/api/live',{on:!st.polling}).catch(e=>toast(e.message,1));
$('#rec').onclick=()=>api('/api/record',{on:!st.recording}).catch(e=>toast(e.message,1));
async function ports(){try{const l=await api('/api/ports');$('#port').innerHTML=l.length?l.map(p=>`<option value="${p.device}">${p.device} — ${p.desc}</option>`).join(''):'<option value="">Nenhuma porta COM</option>'}catch(e){toast(e.message,1)}}
$('#refresh').onclick=ports;
$$('#nav button').forEach(b=>b.onclick=()=>{document.body.dataset.tab=b.dataset.tab;$$('#nav button').forEach(x=>x.classList.toggle('on',x===b));$$('.tab').forEach(t=>t.classList.toggle('on',t.id==='tab-'+b.dataset.tab))});
const esc=s=>String(s).replace(/[&<>"]/g,c=>({'&':'&amp;','<':'&lt;','>':'&gt;','"':'&quot;'}[c]));
function dtcCard(c){const el=document.createElement('div');el.className='panel dtc';
 el.innerHTML=`<button class="dh"><span class="code">${esc(c.code)}</span><span class="dd">${esc(c.desc)}</span><span class="chev">›</span></button><div class="db"><h4>Causas prováveis</h4>${c.causes&&c.causes.length?'<ul>'+c.causes.map(x=>`<li>${esc(x)}</li>`).join('')+'</ul>':'<p class="muted">Código fora da base local — veja os resultados da internet.</p>'}<h4>Pesquisa na internet</h4><div class="web muted">Abra para pesquisar…</div><p class="muted" style="margin-top:10px;font-size:12px">As causas são orientativas; confirme com testes ou um mecânico antes de trocar peças.</p></div>`;
 let done=0;el.querySelector('.dh').onclick=async()=>{el.classList.toggle('open');if(done)return;done=1;const w=el.querySelector('.web');w.textContent='Pesquisando…';
  try{const r=await api('/api/dtcinfo?code='+c.code+'&car='+encodeURIComponent($('#car').value));
   w.innerHTML=r.online&&r.online.length?r.online.map(x=>`<div class="res"><b>${esc(x.title)}</b><p>${esc(x.snippet)}</p><a href="${esc(x.url)}" target="_blank" rel="noopener">${esc(x.url)}</a></div>`).join(''):`<span class="muted">${r.error?'Sem acesso à pesquisa online agora. ':'Nenhum resultado. '}</span><a href="https://www.google.com/search?q=${encodeURIComponent(c.code+' '+$('#car').value+' causas')}" target="_blank" rel="noopener">Abrir no Google</a>`}
  catch(e){w.textContent=e.message}};return el}
const showDtc=l=>{const box=$('#dlist');box.innerHTML='';if(!l.length)box.innerHTML='<div class="panel pad" style="margin-top:12px">Nenhum código de falha armazenado.</div>';l.forEach(c=>box.appendChild(dtcCard(c)));if(l.length===1)box.firstChild.querySelector('.dh').click()};
for(const m of['03','07'])$('#d'+m).onclick=()=>api('/api/dtc?mode='+m).then(r=>showDtc(r.codes)).catch(e=>toast(e.message,1));
$('#dclr').onclick=()=>{if(confirm('Apagar os códigos de falha e reiniciar os monitores de emissões?'))api('/api/dtc/clear',{}).then(r=>toast(r.ok?'Códigos apagados.':'A ECU não confirmou. Tente com ignição ligada e motor desligado.',!r.ok)).catch(e=>toast(e.message,1))};
$('#dman').onclick=()=>{const c=$('#man').value.trim().toUpperCase();if(!/^[PCBU][0-3][0-9A-F]{3}$/.test(c))return toast('Digite um código válido, ex.: P0171',1);api('/api/dtcinfo?code='+c+'&car='+encodeURIComponent($('#car').value)+'&online=0').then(r=>{const b=$('#dlist');b.innerHTML='';const e=dtcCard(r);b.appendChild(e);e.querySelector('.dh').click()})};
const monHtml=m=>{if(!m)return'<span class="muted">A ECU não informou.</span>';const ok=m.items.filter(i=>i.supported),no=m.items.filter(i=>!i.supported);return ok.map(i=>`<span class="chip ${i.complete?'ok':'pend'}">${esc(i.name)} · ${i.complete?'concluído':'pendente'}</span>`).join('')+(no.length?`<div class="muted" style="font-size:12px;margin-top:6px">Não suportados: ${no.map(i=>esc(i.name)).join(', ')}</div>`:'')};
$('#binfo').onclick=()=>api('/api/info').then(r=>{$('#info').innerHTML=[['Adaptador',r.version],['Protocolo',r.protocol],['VIN',r.vin||'não informado pela ECU'],['Bateria',r.bat?r.bat.toFixed(1)+' V':'n/d'],['Luz MIL',r.mil?(r.mil[0]?'ACESA':'apagada')+' ('+r.mil[1]+' código(s))':'n/d'],['Testes de emissões',monHtml(r.monitors)],['Sensores suportados',r.sensors.map(s=>`<div>${s.id} — ${esc(s.name)}</div>`).join('')]].map(x=>`<dt>${x[0]}</dt><dd>${['Sensores suportados','Testes de emissões'].includes(x[0])?x[1]:esc(x[1])}</dd>`).join('')}).catch(e=>toast(e.message,1));

const ICO={wifi:'<path d="M2 9a15 15 0 0 1 20 0M5 12.5a10.5 10.5 0 0 1 14 0M8.5 16a5.5 5.5 0 0 1 7 0"/><circle cx="12" cy="19.5" r="1" fill="currentColor"/>',bt:'<path d="M7 7l10 10-5 5V2l5 5L7 17"/>',
 mic:'<rect x="9" y="3" width="6" height="12" rx="3"/><path d="M5 11a7 7 0 0 0 14 0M12 18v3"/>',vold:'<path d="M4 9v6h4l5 4V5L8 9z"/><path d="M16.5 9.5a4 4 0 0 1 0 5"/>',volu:'<path d="M4 9v6h4l5 4V5L8 9z"/><path d="M16.5 9.5a4 4 0 0 1 0 5M19 7a8 8 0 0 1 0 10"/>',
 prev:'<path d="M6 5v14"/><path d="M19 5L9 12l10 7z" fill="currentColor"/>',next:'<path d="M18 5v14"/><path d="M5 5l10 7-10 7z" fill="currentColor"/>',pause:'<path d="M8 5v14M16 5v14" stroke-width="3.5"/>',
 gauge:'<path d="M3 17a9 9 0 1 1 18 0"/><path d="M12 17l4-6"/>',bright:'<circle cx="12" cy="12" r="9"/><path d="M12 3a9 9 0 0 1 0 18z" fill="currentColor"/>',sliders:'<path d="M4 7h10M18 7h2M4 17h2M10 17h10"/><circle cx="16" cy="7" r="2"/><circle cx="8" cy="17" r="2"/>',
 grid:'<rect x="4" y="4" width="6" height="6" rx="1"/><rect x="14" y="4" width="6" height="6" rx="1"/><rect x="4" y="14" width="6" height="6" rx="1"/><rect x="14" y="14" width="6" height="6" rx="1"/>',
 car:'<path d="M4 16v-5l2-5h12l2 5v5M3 16h18M7 16v3M17 16v3"/><path d="M4 11h16"/>',hist:'<path d="M3 12a9 9 0 1 0 3-6.7M3 4v5h5M12 8v5l3 2"/>',
 palette:'<path d="M12 3a9 9 0 1 0 0 18c1.5 0 2-1 1.5-2s0-2 1.5-2h2a4 4 0 0 0 4-4 9 9 0 0 0-9-10z"/>',moon:'<path d="M20 14a8 8 0 1 1-10-10 6 6 0 0 0 10 10z"/>',
 note:'<path d="M9 18V6l10-2v12"/><circle cx="7" cy="18" r="2"/><circle cx="17" cy="16" r="2"/>',nav:'<path d="M12 3l7 17-7-4-7 4z" fill="currentColor"/>',
 pin:'<path d="M12 21s7-6 7-11a7 7 0 0 0-14 0c0 5 7 11 7 11z"/><circle cx="12" cy="10" r="2.5"/>',ytm:'<circle cx="12" cy="12" r="9"/><path d="M10 8.5l5 3.5-5 3.5z" fill="currentColor"/>',aa:'<path d="M12 4l8 15H4z"/><path d="M8 15h8"/>'};
$$('[data-i]').forEach(e=>e.innerHTML=`<svg viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2" stroke-linecap="round" stroke-linejoin="round">${ICO[e.dataset.i]||''}</svg>`);
$$('[data-soon]').forEach(b=>b.onclick=()=>toast('Em breve: '+b.dataset.soon+'. Vamos configurar este item depois.'));
const br=(x,d)=>typeof x==='number'?x.toLocaleString('pt-BR',{minimumFractionDigits:d,maximumFractionDigits:d}):'--';
function tick(){const d=new Date();$('#lc-time').textContent=d.toLocaleTimeString('pt-BR',{hour:'2-digit',minute:'2-digit'});const t=d.toLocaleDateString('pt-BR',{weekday:'long',day:'numeric',month:'long'});$('#lc-date').textContent=t.charAt(0).toUpperCase()+t.slice(1)}
tick();setInterval(tick,1000);
function launcher(v,s){
 $('#m-temp').textContent=br(v['05'],0);$('#m-rpm').textContent=br(v['0C'],0);$('#m-spd').textContent=br(v['0D'],0);
 $('#m-bat').textContent=br(v.bat??v['42'],1);$('#m-trip').textContent=br(trip,1);
 if(typeof v.c_kml==='number'){$('#m-cons').textContent=br(v.c_kml,1);$('#m-consu').textContent='km/L'}
 else if(typeof v.c_lph==='number'){$('#m-cons').textContent=br(v.c_lph,1);$('#m-consu').textContent='L/h'}
 else{$('#m-cons').textContent='--';$('#m-consu').textContent='km/L'}
 $('#lc-amb').textContent=typeof v['46']==='number'?Math.round(v['46'])+'°':'--°';
 const on=!!s.connected;$('#lc-stat').textContent=on?(s.polling?'OBD2 conectado · motor ao vivo':'OBD2 conectado · leitura pausada'):'OBD2 desconectado';
 $('#lc-dot').className=on?(s.polling?'ok':'pa'):'';$('#lc-ok').textContent=on?'ok':'off'}
const THEMES=[['Azul',''],['Laranja','t-or'],['Verde','t-gr']];let thI=0;
function setTheme(i){thI=i%THEMES.length;$('#lc').className='lc '+THEMES[thI][1];$('#lc-themename').textContent=THEMES[thI][0];try{localStorage.setItem('theme',thI)}catch(e){}}
$('#lc-theme').onclick=()=>setTheme(thI+1);try{setTheme(+localStorage.getItem('theme')||0)}catch(e){}
function setView(v){$$('[data-view]').forEach(b=>b.classList.toggle('on',b.dataset.view===v));$('#view-launcher').classList.toggle('on',v==='launcher');$('#view-cluster').classList.toggle('on',v==='cluster');try{localStorage.setItem('view',v)}catch(e){}}
$$('[data-view]').forEach(b=>b.onclick=()=>setView(b.dataset.view));try{setView(localStorage.getItem('view')||'launcher')}catch(e){}
/* ---- veiculos ---- */
let gcn=0;
const BODY={sedan:{d:'M40 172Q40 142 70 136L150 122Q200 74 270 66L392 66Q442 70 472 112L540 124Q566 132 566 160L566 182L40 182Z',w:['M172 120Q208 84 268 80L328 80L328 120Z','M344 80L390 80Q416 84 440 114L344 120Z'],fx:150,rx:450},
 hatch:{d:'M44 172Q44 142 74 136L158 120Q204 74 274 68L430 68Q498 74 520 126Q552 136 554 164L554 182L44 182Z',w:['M176 118Q208 84 270 82L330 82L330 118Z','M344 82L428 82Q470 86 488 118L344 120Z'],fx:150,rx:448},
 suv:{d:'M40 176Q40 138 72 130L150 114Q190 56 260 50L440 50Q500 56 520 112L545 122Q568 132 568 162L568 184L40 184Z',w:['M168 112Q196 68 258 64L326 64L326 112Z','M342 64L438 64Q480 68 498 112L342 114Z'],fx:152,rx:452},
 pickup:{d:'M40 176Q40 142 70 136L150 120Q190 68 250 62L340 62Q372 66 385 118L560 118Q576 124 576 148L576 184L40 184Z',w:['M170 118Q196 80 250 76L322 76L322 118Z'],fx:150,rx:480}};
function carSVG(body,color){const b=BODY[body]||BODY.hatch,id='cg'+(gcn++);
 const wheel=x=>`<circle cx="${x}" cy="184" r="54" fill="#071526"/><circle cx="${x}" cy="184" r="44" fill="#11181f"/><circle cx="${x}" cy="184" r="27" fill="#c9d0d7"/><circle cx="${x}" cy="184" r="9" fill="#5b636c"/>`;
 return `<svg viewBox="0 0 600 240"><defs><linearGradient id="${id}" x1="0" y1="0" x2="0" y2="1"><stop offset="0" stop-color="#fff" stop-opacity=".6"/><stop offset=".5" stop-color="#fff" stop-opacity="0"/><stop offset="1" stop-color="#000" stop-opacity=".3"/></linearGradient></defs>
 <ellipse cx="305" cy="214" rx="270" ry="12" fill="rgba(0,0,0,.5)"/><path d="${b.d}" fill="${color}"/><path d="${b.d}" fill="url(#${id})"/>${b.w.map(w=>`<path d="${w}" fill="#0d2238"/>`).join('')}${wheel(b.fx)}${wheel(b.rx)}</svg>`}
const VEH0=[{id:'fit',name:'Honda Fit',sub:'1.4 LX · 2014',file:'honda_fit.png',car:'Honda Fit 2014 1.4',dots:[[36.5,31],[46.3,68],[73,46.5]]},
 {id:'civic',name:'Honda Civic G9',body:'sedan',color:'#cfd3d8',car:'Honda Civic 2014'},{id:'argo',name:'Fiat Argo',body:'hatch',color:'#c3c8ce',car:'Fiat Argo'},
 {id:'g-hatch',name:'Hatch (genérico)',body:'hatch',color:'#c9ced4'},{id:'g-sedan',name:'Sedã (genérico)',body:'sedan',color:'#c9ced4'},{id:'g-suv',name:'SUV (genérico)',body:'suv',color:'#c9ced4'},{id:'g-pickup',name:'Picape (genérica)',body:'pickup',color:'#c9ced4'}];
let VEH=[...VEH0],curVeh='fit';
const vImg=v=>v.file?`<img src="/veiculos/${encodeURIComponent(v.file)}" alt="${esc(v.name)}">`:carSVG(v.body,v.color||'#c9ced4');
function dotsOf(v){if(v.dots)return v.dots;return v.file?[[37,34],[45,64],[74,50]]:[[26,46],[31,62.5],[78,48]]}
function setVeh(id){const v=VEH.find(x=>x.id===id)||VEH[0];curVeh=v.id;$('#lc-carimg').innerHTML=vImg(v);$('#lc-carimg').classList.toggle('gen',!v.file);
 $('#lc-vname').textContent=v.name+(v.sub?' '+v.sub.split(' · ').pop():'');const d=dotsOf(v);
 [1,2,3].forEach(i=>{$('#dt'+i).style.left=d[i-1][0]+'%';$('#dt'+i).style.top=d[i-1][1]+'%'});
 $('#ln1').setAttribute('points',`0,14 ${Math.max(4,d[0][0]-9)},14 ${d[0][0]},${d[0][1]}`);$('#ln2').setAttribute('points',`0,86 ${d[1][0]-2},86 ${d[1][0]},${d[1][1]}`);$('#ln3').setAttribute('points',`100,84 ${d[2][0]},${d[2][1]}`);
 $('#car').value=v.car||v.name;try{localStorage.setItem('veh',v.id)}catch(e){}}
function vGrid(){$('#vgrid').innerHTML=VEH.map(v=>`<button class="vcard${v.id===curVeh?' sel':''}" data-id="${esc(v.id)}"><div class="vi">${vImg(v)}</div><b>${esc(v.name)}</b><small>${v.file?(v.sub||'foto'):'imagem genérica'}</small></button>`).join('');
 $$('#vgrid .vcard').forEach(c=>c.onclick=()=>{setVeh(c.dataset.id);$('#vmodal').classList.remove('on')})}
async function loadVeh(){try{const l=await api('/api/veiculos');VEH=[...VEH0];l.forEach(f=>{if(!VEH.some(v=>v.file===f.file))VEH.push({id:'f_'+f.file,name:f.name,file:f.file,car:f.name})})}catch(e){}
 let sel='fit';try{sel=localStorage.getItem('veh')||'fit'}catch(e){}setVeh(sel)}
const openVeh=()=>{vGrid();$('#vmodal').classList.add('on')};
$('#lc-car').onclick=openVeh;$('#lc-vname').onclick=openVeh;$('#vclose').onclick=()=>$('#vmodal').classList.remove('on');
$('#vrefresh').onclick=async()=>{await loadVeh();vGrid();toast('Lista de veículos atualizada.')};
$('#vmodal').onclick=e=>{if(e.target.id==='vmodal')$('#vmodal').classList.remove('on')};
loadVeh();
(async()=>{await ports();try{const s=await api('/api/status');if(s.state.connected){meta=s.meta;buildCards()}else if(location.hash==='#demo')connect('DEMO')}catch(e){}})();
</script></body></html>
'''

if __name__ == "__main__":
    main()
