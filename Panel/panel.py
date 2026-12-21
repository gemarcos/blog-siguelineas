#!/usr/bin/env python3
"""Panel del robot siguelineas (P4 SETR).

Uso:   python3 panel.py            (la primera vez pregunta el numero de equipo)
       python3 panel.py 7          equipo 7
       python3 panel.py --demo     vueltas simuladas, sin robot

Abre el panel (panel.html) en el navegador. Para verlo en el movil, pulsa el boton del
movil en el panel y escanea el QR (misma WiFi que este ordenador).
Solo usa Python 3.8+, sin instalar nada mas.
"""

import csv
import json
import math
import os
import queue
import random
import secrets
import shutil
import subprocess
import re
import socket
import struct
import sys
import threading
import time
import webbrowser
from datetime import datetime
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

BROKER = ("193.147.79.117", 21883)
FIRST_PORT = 8013

if getattr(sys, "frozen", False):          # ejecutable de PyInstaller
    HERE = os.path.dirname(os.path.abspath(sys.executable))   # CSV y config junto al programa
    RES = sys._MEIPASS                                       # panel.html va dentro
else:
    HERE = os.path.dirname(os.path.abspath(__file__))
    RES = HERE
CONFIG_PATH = os.path.join(HERE, "panel_config.json")
DEMO = "--demo" in sys.argv
TEAM_RE = re.compile(r"^[A-Za-z0-9_-]{1,20}$")


def _load_config():
    try:
        with open(CONFIG_PATH, encoding="utf-8") as fh:
            saved = json.load(fh)
        saved = saved if isinstance(saved, dict) else {}
    except (OSError, ValueError):
        saved = {}
    team = str(saved.get("team", ""))
    args = [a for a in sys.argv[1:] if not a.startswith("-")]
    if args and TEAM_RE.match(args[0]):
        team = args[0]
    key = str(saved.get("movil", ""))
    if not re.match(r"^[0-9a-f]{24}$", key):
        key = secrets.token_hex(12)       # clave secreta del enlace del movil
    return {"team": team if TEAM_RE.match(team) else None, "movil": key}


def save_config():
    try:
        with open(CONFIG_PATH, "w", encoding="utf-8") as fh:
            json.dump(CONFIG, fh)
    except OSError as e:
        print("No se pudo guardar la configuracion:", e)


CONFIG = _load_config()               # equipo y clave del movil; se guardan en panel_config.json


def team():
    return CONFIG["team"]


def lap_topic():                      # mensajes evaluados
    return "/SETR/2026/%s/" % team()


def panel_topic():                    # telemetria extra del robot
    return "SETR-panel/2026/%s" % team()


def csv_path():
    return os.path.join(HERE, "vueltas_equipo%s.csv" % team())

PING_MS = 4000
LIMIT_MS = 20000           # mas de 20 s: suspenso
SEARCH_LIMIT_MS = 5000     # tiempo maximo para recuperar la linea
VALUE_FIELD = {"PING": "time", "END_LAP": "time",
               "OBSTACLE_DETECTED": "distance", "VISIBLE_LINE": "value"}
ACTIONS = {"START_LAP", "END_LAP", "OBSTACLE_DETECTED", "LINE_LOST", "PING",
           "INIT_LINE_SEARCH", "STOP_LINE_SEARCH", "LINE_FOUND", "VISIBLE_LINE"}


def now_ms():
    return int(time.time() * 1000)


# ---------------------------------------------------------------- vueltas

class Lap:
    """Una vuelta, construida a partir de los mensajes MQTT."""

    def __init__(self, number, demo):
        self.number = number
        self.demo = demo
        self.started = now_ms()
        self.status = "running"     # running, done, out, incomplete
        self.messages = []          # [ms desde el inicio, json, problema o ""]
        self.pings = []
        self.time_ms = None
        self.obstacle = None
        self.visible = None
        self.lost = 0
        self.found = 0
        self.search_since = None
        self.end_at = None
        self.last_msg = self.started
        self.cfg = None
        self.starts = 1
        self.ends = 0

    def add(self, action, msg, problem):
        t = now_ms()
        self.last_msg = t
        self.messages.append([t - self.started, msg, problem])
        value = msg.get(VALUE_FIELD.get(action, ""), None) if isinstance(msg, dict) else None
        if action == "PING" and isinstance(value, (int, float)):
            self.pings.append(int(value))
        elif action == "LINE_LOST":
            self.lost += 1
        elif action == "INIT_LINE_SEARCH":
            self.search_since = t
        elif action in ("STOP_LINE_SEARCH", "LINE_FOUND"):
            self.search_since = None
            if action == "LINE_FOUND":
                self.found += 1
        elif action == "OBSTACLE_DETECTED" and isinstance(value, (int, float)):
            self.obstacle = value
        elif action == "END_LAP":
            self.ends += 1
            self.end_at = t
            if isinstance(value, (int, float)):
                self.time_ms = int(value)
        elif action == "VISIBLE_LINE" and isinstance(value, (int, float)):
            self.visible = float(value)
        elif action == "START_LAP":
            self.starts += 1

    def checks(self):
        """Lo que mira el profesor: tiempo, distancia, PING y mensajes."""
        res = {}
        if self.obstacle is not None:
            d = self.obstacle
            res["penalty_pct"] = max(0, 5 - d) + max(0, d - 8)
        res["recovered"] = self.lost > 0 and self.found >= self.lost
        t = self.time_ms
        pings_ok = bool(self.pings) and self.pings[0] < 500
        for a, b in zip(self.pings, self.pings[1:]):
            if abs((b - a) - PING_MS) > 250:
                pings_ok = False
        if t is not None and pings_ok:
            pings_ok = abs(len(self.pings) - (t // PING_MS + 1)) <= 1
        res["ping_ok"] = pings_ok
        problems = [m[2] for m in self.messages if m[2]]
        if self.status == "done":
            if self.ends != 1:
                problems.append("END_LAP %d veces" % self.ends)
            if self.obstacle is None:
                problems.append("falta OBSTACLE_DETECTED")
        if self.starts != 1:
            problems.append("START_LAP %d veces" % self.starts)
        res["msgs_ok"] = not problems
        res["problems"] = problems
        if t is not None and self.status == "done":
            final = t * (1 + res.get("penalty_pct", 0) / 100.0)
            if res["recovered"]:
                final *= 0.98
            res["final_ms"] = int(round(final))
        return res

    def summary(self):
        c = self.checks()
        return {
            "number": self.number, "demo": self.demo, "started": self.started,
            "status": self.status, "time_ms": self.time_ms, "obstacle": self.obstacle,
            "visible": self.visible, "lost": self.lost, "recovered": c["recovered"],
            "ping_ok": c["ping_ok"], "msgs_ok": c["msgs_ok"], "problems": c["problems"],
            "final_ms": c.get("final_ms"), "penalty_pct": c.get("penalty_pct"),
            "cfg": self.cfg, "pings": self.pings, "messages": self.messages,
        }


CSV_FIELDS = ["fecha", "hora", "resultado", "tiempo_s", "tiempo_final_s", "distancia_cm",
              "linea_visible_pct", "perdidas", "recuperada", "ping_ok", "mensajes_ok",
              "base", "min", "kp", "kd"]
STATUS_CSV = {"done": "terminada", "out": "fuera", "incomplete": "incompleta"}


def num(x, decimals=2):
    return "" if x is None else ("%.*f" % (decimals, x)).replace(".", ",")


def lap_to_row(s):
    d = datetime.fromtimestamp(s["started"] / 1000)
    cfg = s["cfg"] or ["", "", "", ""]
    return {
        "fecha": d.strftime("%Y-%m-%d"), "hora": d.strftime("%H:%M:%S"),
        "resultado": STATUS_CSV.get(s["status"], s["status"]),
        "tiempo_s": num(s["time_ms"] / 1000 if s["time_ms"] is not None else None),
        "tiempo_final_s": num(s["final_ms"] / 1000 if s["final_ms"] is not None else None),
        "distancia_cm": num(s["obstacle"], 0), "linea_visible_pct": num(s["visible"]),
        "perdidas": s["lost"], "recuperada": "si" if s["recovered"] else "no",
        "ping_ok": "si" if s["ping_ok"] else "no", "mensajes_ok": "si" if s["msgs_ok"] else "no",
        "base": cfg[0], "min": cfg[1], "kp": num(cfg[2]) if cfg[2] != "" else "",
        "kd": num(cfg[3]) if cfg[3] != "" else "",
    }


def row_to_lap(r, number):
    def f(key, div=1.0):
        v = (r.get(key) or "").replace(",", ".")
        try:
            return float(v) * div
        except ValueError:
            return None
    started = datetime.strptime(r["fecha"] + " " + r["hora"], "%Y-%m-%d %H:%M:%S")
    t, fin = f("tiempo_s", 1000), f("tiempo_final_s", 1000)
    cfg = [f("base"), f("min"), f("kp"), f("kd")]
    d = f("distancia_cm")
    penalty = None if d is None else int(max(0, 5 - d) + max(0, d - 8))
    return {
        "number": number, "demo": False, "started": int(started.timestamp() * 1000),
        "status": {v: k for k, v in STATUS_CSV.items()}.get(r["resultado"], "done"),
        "time_ms": int(t) if t is not None else None,
        "final_ms": int(fin) if fin is not None else None,
        "obstacle": f("distancia_cm"), "visible": f("linea_visible_pct"),
        "lost": int(f("perdidas") or 0), "recovered": r.get("recuperada") == "si",
        "ping_ok": r.get("ping_ok") == "si", "msgs_ok": r.get("mensajes_ok") == "si",
        "problems": [], "penalty_pct": penalty, "pings": [], "messages": [],
        "cfg": cfg if cfg[0] is not None else None,
    }


def load_history():
    if team() is None or not os.path.exists(csv_path()):
        return []
    laps = []
    try:
        with open(csv_path(), newline="", encoding="utf-8") as fh:
            for row in csv.DictReader(fh, delimiter=";"):
                try:
                    laps.append(row_to_lap(row, len(laps) + 1))
                except (KeyError, ValueError):
                    pass
    except OSError:
        pass
    return laps


def save_lap(summary):
    new = not os.path.exists(csv_path())
    with open(csv_path(), "a", newline="", encoding="utf-8") as fh:
        w = csv.DictWriter(fh, fieldnames=CSV_FIELDS, delimiter=";")
        if new:
            w.writeheader()
        w.writerow(lap_to_row(summary))


# ---------------------------------------------------------------- estado

class Hub:
    """Recibe los mensajes, arma las vueltas y avisa a los navegadores."""

    def __init__(self):
        self.lock = threading.Lock()
        self.clients = []
        self.history = load_history()
        self.lap = None
        self.telem = None
        self.cfg = None
        self.broker_ok = False

    # --- navegadores
    def subscribe(self):
        q = queue.Queue(maxsize=200)
        with self.lock:
            self.clients.append(q)
            q.put(self._snapshot())
        return q

    def unsubscribe(self, q):
        with self.lock:
            if q in self.clients:
                self.clients.remove(q)

    def _send(self, kind, **data):
        data["type"] = kind
        data["now"] = now_ms()
        text = json.dumps(data, separators=(",", ":"))
        for q in list(self.clients):
            try:
                q.put_nowait(text)
            except queue.Full:
                pass

    def _snapshot(self, last=None):
        return json.dumps({
            "type": "snapshot", "now": now_ms(), "team": team(), "demo": DEMO,
            "broker": self.broker_ok, "telem": self.telem,
            "lap": self.lap.summary() if self.lap else None,
            "history": self.history[:last] if last else self.history,
        }, separators=(",", ":"))

    # --- borrar las vueltas guardadas (queda copia en .bak por si acaso)
    def clear_history(self):
        with self.lock:
            if team() and os.path.exists(csv_path()):
                os.replace(csv_path(), csv_path() + ".bak")
            self.history = []
            self._send("history", history=self.history)

    # --- cambiar de equipo desde el navegador
    def set_team(self, new_team):
        with self.lock:
            CONFIG["team"] = new_team
            save_config()
            self.lap = None
            self.telem = None
            self.cfg = None
            self.history = load_history()
            TEAM_CHANGED.set()
            snapshot = self._snapshot()
            for q in list(self.clients):
                try:
                    q.put_nowait(snapshot)
                except queue.Full:
                    pass

    # --- entradas
    def set_broker(self, ok):
        with self.lock:
            if ok != self.broker_ok:
                self.broker_ok = ok
                self._send("broker", ok=ok)

    def on_message(self, topic, payload, demo=False):
        with self.lock:
            if team() is None:
                return
            if topic == panel_topic():
                self._on_panel(payload)
            elif topic == lap_topic():
                self._on_lap_message(payload, demo)

    def _on_panel(self, payload):
        try:
            data = json.loads(payload)
        except ValueError:
            return
        if "cfg" in data and isinstance(data["cfg"], list) and len(data["cfg"]) == 4:
            self.cfg = data["cfg"]
            if self.lap and self.lap.status == "running":
                self.lap.cfg = self.cfg
                self._send("lap", lap=self.lap.summary())
        elif isinstance(data.get("t"), list) and len(data["t"]) == 6:
            ir0, ir1, ir2, cm, left, right = data["t"]
            self.telem = {"ir": [ir0, ir1, ir2], "cm": cm, "m": [left, right],
                          "st": str(data.get("st", "?"))[:1], "at": now_ms()}
            self._send("telem", telem=self.telem)

    def _on_lap_message(self, payload, demo):
        try:
            msg = json.loads(payload)
        except ValueError:
            msg = payload
        action, problem = self._validate(msg)
        if action == "START_LAP" and (self.lap is None or self.lap.status != "running"):
            number = len(self.history) + 1
            self.lap = Lap(number, demo)
            self.lap.cfg = self.cfg
            self.lap.messages.append([0, msg, problem])
            self._send("lap", lap=self.lap.summary())
            return
        if self.lap is None or self.lap.status != "running":
            return          # mensaje suelto fuera de una vuelta
        self.lap.add(action, msg, problem)
        self._send("lap", lap=self.lap.summary())

    @staticmethod
    def _validate(msg):
        if not isinstance(msg, dict):
            return None, "no es JSON"
        action = msg.get("action")
        if action not in ACTIONS:
            return None, "action desconocida: %s" % action
        if str(msg.get("id")) != team() or not msg.get("team_name"):
            return action, "falta team_name o id"
        field = VALUE_FIELD.get(action)
        if field and not isinstance(msg.get(field), (int, float)):
            return action, "%s sin %s numerico" % (action, field)
        return action, ""

    def tick(self):
        """Cierra la vuelta cuando toca."""
        with self.lock:
            lap = self.lap
            if lap is None or lap.status != "running":
                return
            t = now_ms()
            if lap.end_at and (lap.visible is not None or t - lap.end_at > 2000):
                lap.status = "done"
            elif lap.search_since and t - lap.search_since > SEARCH_LIMIT_MS + 1000:
                lap.status = "out"
                lap.time_ms = lap.search_since - lap.started
            elif t - lap.last_msg > 3 * PING_MS:
                lap.status = "incomplete"
            else:
                return
            summary = lap.summary()
            if not lap.demo:
                try:
                    save_lap(summary)
                except OSError as e:
                    print("No se pudo guardar la vuelta:", e)
            self.history.append({k: v for k, v in summary.items() if k != "messages"})
            self._send("lap", lap=summary)
            self._send("history", history=self.history)


TEAM_CHANGED = threading.Event()   # avisa al cliente MQTT para suscribirse al nuevo topic
HUB = Hub()


# ---------------------------------------------------------------- MQTT minimo

def _remaining_length(n):
    out = bytearray()
    while True:
        b, n = n % 128, n // 128
        out.append(b | (0x80 if n else 0))
        if not n:
            return bytes(out)


def _string(s):
    b = s.encode()
    return struct.pack("!H", len(b)) + b


def _packet(kind, body):
    return bytes([kind]) + _remaining_length(len(body)) + body


def _read_exact(sock, n):
    data = b""
    while len(data) < n:
        chunk = sock.recv(n - len(data))
        if not chunk:
            raise ConnectionError("cerrado")
        data += chunk
    return data


def _read_packet(sock):
    first = _read_exact(sock, 1)[0]
    length, mult = 0, 1
    while True:
        b = _read_exact(sock, 1)[0]
        length += (b & 127) * mult
        mult *= 128
        if not b & 128:
            break
    return first, _read_exact(sock, length) if length else b""


def mqtt_loop():
    """Suscriptor MQTT 3.1.1 (QoS 0) que se reconecta solo."""
    while True:
        if team() is None:                      # aun no se ha elegido equipo
            time.sleep(0.5)
            continue
        TEAM_CHANGED.clear()
        try:
            sock = socket.create_connection(BROKER, timeout=10)
            client_id = "panel-%s-%04x" % (team(), random.randrange(65536))
            body = _string("MQTT") + bytes([4, 2]) + struct.pack("!H", 30) + _string(client_id)
            sock.sendall(_packet(0x10, body))
            kind, data = _read_packet(sock)
            if kind != 0x20 or data[1] != 0:
                raise ConnectionError("el servidor rechazo la conexion")
            topics = b"".join(_string(t) + b"\x00" for t in (lap_topic(), panel_topic()))
            sock.sendall(_packet(0x82, struct.pack("!H", 1) + topics))
            HUB.set_broker(True)
            sock.settimeout(1.0)
            last_ping = time.time()
            while not TEAM_CHANGED.is_set():
                if time.time() - last_ping > 15:
                    sock.sendall(b"\xc0\x00")
                    last_ping = time.time()
                try:
                    kind, data = _read_packet(sock)
                except socket.timeout:
                    continue
                if kind >> 4 == 3:                          # PUBLISH
                    tlen = struct.unpack("!H", data[:2])[0]
                    topic = data[2:2 + tlen].decode(errors="replace")
                    start = 2 + tlen + (2 if kind & 0x06 else 0)
                    HUB.on_message(topic, data[start:].decode(errors="replace"))
            sock.close()                                # equipo cambiado: reconectar
        except (OSError, ConnectionError, IndexError, struct.error) as e:
            HUB.set_broker(False)
            print("Servidor MQTT no disponible (%s). Reintentando..." % e)
            time.sleep(3)


# --- reenvio al movil -------------------------------------------------------
# El servidor de la asignatura no acepta conexiones desde el navegador
# (WebSocket), asi que el panel reenvia lo que ve a un servidor MQTT publico
# que si las acepta. El movil abre la pagina con la clave secreta en el enlace.
RELAY = ("broker.hivemq.com", 1883)
MOBILE_PAGE = "https://gemarcos.github.io/"   # copia de panel.html en GitHub Pages


def relay_topic():
    return "setr-panel-movil/" + CONFIG["movil"]


def relay_loop():
    while True:
        q = HUB.subscribe()
        try:
            sock = socket.create_connection(RELAY, timeout=10)
            client_id = "panel-relay-%s" % secrets.token_hex(4)
            sock.sendall(_packet(0x10, _string("MQTT") + bytes([4, 2]) + struct.pack("!H", 60) + _string(client_id)))
            kind, data = _read_packet(sock)
            if kind != 0x20 or data[1] != 0:
                raise ConnectionError("rechazado")
            sock.settimeout(None)

            def publish(sub, text, retain=False):
                body = _string(relay_topic() + "/" + sub) + text.encode()
                sock.sendall(_packet(0x31 if retain else 0x30, body))

            last_snap = 0.0
            while True:
                if time.time() - last_snap > 3:          # foto completa, retenida
                    with HUB.lock:
                        snap = HUB._snapshot(last=40)
                    publish("s", snap, retain=True)
                    last_snap = time.time()
                try:
                    text = q.get(timeout=1)
                except queue.Empty:
                    sock.sendall(b"\xc0\x00")             # PINGREQ, mantiene viva la conexion
                    continue
                if not text.startswith('{"type":"snapshot"'):
                    publish("e", text)
        except (OSError, ConnectionError, IndexError) as e:
            print("Reenvio al movil no disponible (%s). Reintentando..." % e)
            time.sleep(5)
        finally:
            HUB.unsubscribe(q)
            try:
                sock.close()
            except (OSError, NameError):
                pass


def tick_loop():
    while True:
        HUB.tick()
        time.sleep(0.5)


# ---------------------------------------------------------------- demo

def demo_loop():
    """Simula vueltas completas, con los mismos mensajes que el robot."""
    def official(action, **extra):
        if team() is None:
            return
        msg = {"team_name": "Demo", "id": team(), "action": action}
        msg.update(extra)
        HUB.on_message(lap_topic(), json.dumps(msg), demo=True)

    def telem(ir, cm, left, right, st):
        HUB.on_message(panel_topic(), json.dumps({"t": [ir[0], ir[1], ir[2], cm, left, right], "st": st}))

    HUB.set_broker(True)
    while True:
        for _ in range(15):                                  # esperando la salida
            telem([5, 96, 8], 255, 0, 0, "W")
            time.sleep(0.2)
        HUB.on_message(panel_topic(), json.dumps({"cfg": [235, 70, 0.20, 1.20]}))
        official("START_LAP")
        t0 = time.time()
        next_ping, lost_done, phase = 0, False, "F"
        lap_ms = random.randint(10500, 12500)
        while True:
            ms = int((time.time() - t0) * 1000)
            if ms >= next_ping:
                official("PING", time=next_ping)
                next_ping += PING_MS
            cm = 255 if ms < lap_ms - 1500 else max(6, int(40 - (ms - (lap_ms - 1500)) / 1500 * 34))
            if not lost_done and 5200 < ms < 6000:
                if phase == "F":
                    official("LINE_LOST")
                    official("INIT_LINE_SEARCH")
                    phase = "S"
                telem([0, 0, 0], cm, 110, -110, "S")
            else:
                if phase == "S":
                    official("STOP_LINE_SEARCH")
                    official("LINE_FOUND")
                    phase, lost_done = "F", True
                err = math.sin(ms / 700.0) * 0.8
                ir = [max(0, min(100, int(60 * (-err) + 20))), max(0, min(100, int(95 - 70 * abs(err)))),
                      max(0, min(100, int(60 * err + 20)))]
                speed = 85 if cm <= 30 else int(235 - 165 * abs(err))
                turn = int(err * 120)
                telem(ir, cm, speed + turn, speed - turn, "F")
            if cm <= 6 and ms >= lap_ms:
                official("OBSTACLE_DETECTED", distance=6)
                official("END_LAP", time=ms)
                official("VISIBLE_LINE", value=round(random.uniform(93, 99), 2))
                break
            time.sleep(0.2)
        for _ in range(40):                                  # parado al final
            telem([4, 90, 6], 6, 0, 0, "E")
            time.sleep(0.2)


# ---------------------------------------------------------------- QR (sin librerias)

def _gf_mul(x, y):
    z = 0
    for i in reversed(range(8)):
        z = (z << 1) ^ ((z >> 7) * 0x11D)
        z ^= ((y >> i) & 1) * x
    return z


def _rs_remainder(data, degree):
    div = [0] * (degree - 1) + [1]
    root = 1
    for _ in range(degree):
        for j in range(degree):
            div[j] = _gf_mul(div[j], root)
            if j + 1 < degree:
                div[j] ^= div[j + 1]
        root = _gf_mul(root, 0x02)
    res = [0] * degree
    for b in data:
        factor = b ^ res.pop(0)
        res.append(0)
        for i, coef in enumerate(div):
            res[i] ^= _gf_mul(coef, factor)
    return res


# Version 1..6, nivel M: (codewords totales, ecc por bloque, bloques)
_QR_M = {1: (26, 10, 1), 2: (44, 16, 1), 3: (70, 26, 1), 4: (100, 18, 2), 5: (134, 24, 2), 6: (172, 16, 4)}


def qr_matrix(text):
    data = text.encode()
    for ver, (raw, ecc_len, nblocks) in _QR_M.items():
        data_cw = raw - ecc_len * nblocks
        if 4 + 8 + 8 * len(data) <= data_cw * 8:
            break
    else:
        return None
    bits = []

    def put(val, n):
        bits.extend((val >> i) & 1 for i in reversed(range(n)))
    put(4, 4)
    put(len(data), 8)
    for b in data:
        put(b, 8)
    cap = data_cw * 8
    put(0, min(4, cap - len(bits)))
    put(0, (-len(bits)) % 8)
    pad = 0xEC
    while len(bits) < cap:
        put(pad, 8)
        pad ^= 0xEC ^ 0x11
    cw = [int("".join(map(str, bits[i:i + 8])), 2) for i in range(0, cap, 8)]

    nshort = nblocks - raw % nblocks
    short_len = raw // nblocks
    blocks, k = [], 0
    for i in range(nblocks):
        n = short_len - ecc_len + (0 if i < nshort else 1)
        dat = cw[k:k + n]
        k += n
        ecc = _rs_remainder(dat, ecc_len)
        if i < nshort:
            dat = dat + [0]
        blocks.append(dat + ecc)
    final = []
    for i in range(len(blocks[0])):
        for j, blk in enumerate(blocks):
            if i != short_len - ecc_len or j >= nshort:
                final.append(blk[i])

    size = ver * 4 + 17
    mod = [[False] * size for _ in range(size)]
    fun = [[False] * size for _ in range(size)]

    def setf(x, y, dark):
        mod[y][x] = dark
        fun[y][x] = True
    for i in range(size):
        setf(6, i, i % 2 == 0)
        setf(i, 6, i % 2 == 0)
    for cx, cy in ((3, 3), (size - 4, 3), (3, size - 4)):
        for dy in range(-4, 5):
            for dx in range(-4, 5):
                x, y = cx + dx, cy + dy
                if 0 <= x < size and 0 <= y < size:
                    setf(x, y, max(abs(dx), abs(dy)) not in (2, 4))
    if ver >= 2:
        p = size - 7
        for dy in range(-2, 3):
            for dx in range(-2, 3):
                setf(p + dx, p + dy, max(abs(dx), abs(dy)) != 1)

    def format_bits(mask):
        d = mask                      # nivel M = 00
        rem = d
        for _ in range(10):
            rem = (rem << 1) ^ ((rem >> 9) * 0x537)
        b = (d << 10 | rem) ^ 0x5412
        bit = lambda i: (b >> i) & 1 == 1
        for i in range(6):
            setf(8, i, bit(i))
        setf(8, 7, bit(6))
        setf(8, 8, bit(7))
        setf(7, 8, bit(8))
        for i in range(9, 15):
            setf(14 - i, 8, bit(i))
        for i in range(8):
            setf(size - 1 - i, 8, bit(i))
        for i in range(8, 15):
            setf(8, size - 15 + i, bit(i))
        setf(8, size - 8, True)
    format_bits(0)

    i = 0
    right = size - 1
    while right >= 1:
        if right == 6:
            right = 5
        for vert in range(size):
            for j in range(2):
                x = right - j
                y = size - 1 - vert if ((right + 1) & 2) == 0 else vert
                if not fun[y][x] and i < len(final) * 8:
                    mod[y][x] = (final[i >> 3] >> (7 - (i & 7))) & 1 == 1
                    i += 1
        right -= 2

    masks = [lambda x, y: (x + y) % 2 == 0, lambda x, y: y % 2 == 0, lambda x, y: x % 3 == 0,
             lambda x, y: (x + y) % 3 == 0, lambda x, y: (x // 3 + y // 2) % 2 == 0,
             lambda x, y: x * y % 2 + x * y % 3 == 0, lambda x, y: (x * y % 2 + x * y % 3) % 2 == 0,
             lambda x, y: ((x + y) % 2 + x * y % 3) % 2 == 0]

    def apply(m):
        for y in range(size):
            for x in range(size):
                if not fun[y][x] and masks[m](x, y):
                    mod[y][x] = not mod[y][x]

    def penalty():
        score = 0
        finder_like = ("10111010000", "00001011101")    # se confunden con las esquinas
        for grid in (mod, list(zip(*mod))):
            for row in grid:
                run, prev = 0, None
                for c in row:
                    run = run + 1 if c == prev else 1
                    prev = c
                    if run == 5:
                        score += 3
                    elif run > 5:
                        score += 1
                line = "0000" + "".join("1" if c else "0" for c in row) + "0000"
                for pat in finder_like:
                    start = line.find(pat)
                    while start != -1:
                        score += 40
                        start = line.find(pat, start + 1)
        for y in range(size - 1):
            for x in range(size - 1):
                c = mod[y][x]
                if c == mod[y][x + 1] == mod[y + 1][x] == mod[y + 1][x + 1]:
                    score += 3
        dark = sum(map(sum, mod))
        score += abs(dark * 20 - size * size * 10) // (size * size) * 10
        return score

    best, best_mask = None, 0
    for m in range(8):
        apply(m)
        format_bits(m)
        s = penalty()
        if best is None or s < best:
            best, best_mask = s, m
        apply(m)
    apply(best_mask)
    format_bits(best_mask)
    return mod


def qr_svg(text):
    m = qr_matrix(text)
    if m is None:
        return '<svg xmlns="http://www.w3.org/2000/svg"/>'
    n = len(m) + 8
    rects = "".join('<rect x="%d" y="%d" width="1" height="1"/>' % (x + 4, y + 4)
                    for y, row in enumerate(m) for x, c in enumerate(row) if c)
    return ('<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 %d %d" shape-rendering="crispEdges">'
            '<rect width="100%%" height="100%%" fill="#fff"/><g fill="#000">%s</g></svg>' % (n, n, rects))


# ---------------------------------------------------------------- web

def lan_ip():
    try:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.connect(BROKER)
        ip = s.getsockname()[0]
        s.close()
        return ip
    except OSError:
        return "127.0.0.1"


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *args):
        pass

    def _send(self, body, ctype, extra=None):
        data = body.encode() if isinstance(body, str) else body
        self.send_response(200)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "no-store")
        for k, v in (extra or {}).items():
            self.send_header(k, v)
        self.end_headers()
        self.wfile.write(data)

    def do_GET(self):
        path = self.path.split("?")[0]
        if path == "/":
            self._send(PAGE, "text/html; charset=utf-8")
        elif path == "/qr.svg":
            self._send(qr_svg(PHONE_URL), "image/svg+xml")
        elif path == "/vueltas.csv":
            data = open(csv_path(), "rb").read() if os.path.exists(csv_path()) else b""
            self._send(data, "text/csv; charset=utf-8",
                       {"Content-Disposition": 'attachment; filename="%s"' % os.path.basename(csv_path())})
        elif path == "/events":
            self._events()
        else:
            self.send_error(404)

    def do_POST(self):
        if self.path == "/borrar":
            HUB.clear_history()
            self._send("{}", "application/json")
            return
        if self.path != "/equipo":
            self.send_error(404)
            return
        try:
            length = min(int(self.headers.get("Content-Length", 0)), 200)
            new_team = str(json.loads(self.rfile.read(length)).get("team", "")).strip()
        except (ValueError, AttributeError):
            new_team = ""
        if not TEAM_RE.match(new_team):
            self.send_error(400, "Equipo no valido")
            return
        HUB.set_team(new_team)
        self._send("{}", "application/json")

    def _events(self):
        self.send_response(200)
        self.send_header("Content-Type", "text/event-stream")
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        q = HUB.subscribe()
        try:
            while True:
                try:
                    msg = q.get(timeout=15)
                    self.wfile.write(("data: %s\n\n" % msg).encode())
                except queue.Empty:
                    self.wfile.write(b": sigo aqui\n\n")
                self.wfile.flush()
        except OSError:
            pass
        finally:
            HUB.unsubscribe(q)


PAGE_FILE = os.path.join(RES, "panel.html")
PAGE = ""
PHONE_URL = ""


def open_browser(url):
    """Abre el navegador; en Android (Termux) usa termux-open-url."""
    try:
        if webbrowser.open(url):
            return
    except Exception:
        pass
    if shutil.which("termux-open-url"):
        subprocess.Popen(["termux-open-url", url])


def main():
    global PAGE, PHONE_URL
    with open(PAGE_FILE, encoding="utf-8") as fh:
        PAGE = fh.read()
    server, port = None, FIRST_PORT
    while server is None:
        try:
            server = ThreadingHTTPServer(("0.0.0.0", port), Handler)
        except OSError:
            port += 1
    server.daemon_threads = True
    PHONE_URL = (MOBILE_PAGE + "#" + CONFIG["movil"]) if MOBILE_PAGE else "http://%s:%d" % (lan_ip(), port)
    save_config()
    local = "http://localhost:%d" % port

    threading.Thread(target=demo_loop if DEMO else mqtt_loop, daemon=True).start()
    threading.Thread(target=tick_loop, daemon=True).start()
    threading.Thread(target=relay_loop, daemon=True).start()

    print()
    print("  Panel del robot%s" % ("  (DEMO)" if DEMO else ""))
    print("  Este ordenador:  %s" % local)
    print("  Movil:           %s" % PHONE_URL)
    print("  Vueltas en:      %s" % HERE)
    print("  Para salir: Ctrl+C o cierra esta ventana")
    print()
    threading.Timer(0.8, open_browser, args=(local,)).start()
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
