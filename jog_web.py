#!/usr/bin/env python3
"""Web jog controller for a Prusa MINI+ (stdlib only + pyserial).

Run:  .venv/bin/python jog_web.py [--port /dev/cu.usbmodemXXXX] [--host 127.0.0.1] [--http 8765]
Then open http://127.0.0.1:8765  — hold on-screen buttons or WASD / arrow keys (page must be focused).

Safety: the page sends a heartbeat while you hold a control. If heartbeats stop for
HEARTBEAT_TIMEOUT seconds (tab hidden, connection lost, page closed) the printer is quick-stopped.
"""
import argparse
import glob
import json
import os
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import serial

BAUD = 115200
LIMITS = {"X": (0, 180), "Y": (-4, 180), "Z": (0, 180)}
SPEEDS = [5, 15, 40, 80, 120]   # XY mm/s
Z_MAX = 8                        # mm/s cap for Z
TICK = 0.05
SEG = 0.10                       # seconds of motion per queued G1
LOOKAHEAD = 0.25                 # keep about this much motion queued
HEARTBEAT_TIMEOUT = 0.5
VALID_KEYS = {"X+", "X-", "Y+", "Y-", "Z+", "Z-"}
HERE = os.path.dirname(os.path.abspath(__file__))


class Printer:
    def __init__(self, port):
        self.ser = serial.Serial(port, BAUD, timeout=1)
        time.sleep(2)
        self.ser.reset_input_buffer()
        self.lock = threading.Lock()
        self.pos = {"X": 0.0, "Y": 0.0, "Z": 0.0}
        self.homed, self.speed_i, self.busy = False, 2, ""
        self.keys, self.beat = set(), 0.0
        self.cmds = []
        self.running = True

    # ---- serial helpers (only the control thread calls these) ----
    def send(self, cmd, timeout=120):
        self.ser.write((cmd + "\n").encode())
        lines, end = [], time.time() + timeout
        while time.time() < end:
            line = self.ser.readline().decode(errors="ignore").strip()
            if line:
                lines.append(line)
            if line.startswith("ok"):
                break
        return lines

    def read_pos(self):
        time.sleep(0.1)
        self.ser.reset_input_buffer()
        seen = set()
        for line in self.send("M114", timeout=5):
            for tok in line.split():
                if tok[:2] in ("X:", "Y:", "Z:") and tok[0] not in seen:
                    try:
                        self.pos[tok[0]] = float(tok[2:])
                        seen.add(tok[0])
                    except ValueError:
                        pass

    # ---- API used by HTTP handlers ----
    def heartbeat(self, keys):
        with self.lock:
            self.keys = {k for k in keys if k in VALID_KEYS}
            self.beat = time.time()

    def command(self, cmd):
        with self.lock:
            if cmd == "stop":
                self.keys = set()
            self.cmds.append(cmd)

    def state(self):
        with self.lock:
            return {"pos": self.pos, "homed": self.homed, "speed": SPEEDS[self.speed_i],
                    "busy": self.busy, "moving": bool(self.keys)}

    # ---- control loop ----
    def loop(self):
        moving, busy_until = False, 0.0
        while self.running:
            with self.lock:
                cmds, self.cmds = self.cmds, []
                alive = time.time() - self.beat < HEARTBEAT_TIMEOUT
                keys = set(self.keys) if alive else set()
            for c in cmds:
                if c == "faster":
                    self.speed_i = min(len(SPEEDS) - 1, self.speed_i + 1)
                elif c == "slower":
                    self.speed_i = max(0, self.speed_i - 1)
                elif c == "stop":
                    self.send("M410", timeout=5)
                    self.read_pos()
                    moving, busy_until = False, 0.0
                elif c == "home":
                    self.busy = "Homing..."
                    self.send("G28")
                    self.send("G90")
                    self.read_pos()
                    self.homed, self.busy = True, ""
                    moving, busy_until = False, 0.0
                    keys = set()

            sp = SPEEDS[self.speed_i]
            vel = {"X": 0.0, "Y": 0.0, "Z": 0.0}
            for k in keys:
                vel[k[0]] += 1 if k[1] == "+" else -1
            for axis in vel:
                if vel[axis]:
                    vel[axis] *= sp if axis != "Z" else min(Z_MAX, max(1, sp / 12))
                lo, hi = LIMITS[axis]
                if (vel[axis] > 0 and self.pos[axis] >= hi) or (vel[axis] < 0 and self.pos[axis] <= lo):
                    vel[axis] = 0.0
            xy = (vel["X"] ** 2 + vel["Y"] ** 2) ** 0.5
            if xy > sp:
                vel["X"] *= sp / xy
                vel["Y"] *= sp / xy
            mag = sum(v * v for v in vel.values()) ** 0.5

            now = time.time()
            if self.homed and mag > 0:
                while max(busy_until, now) - now < LOOKAHEAD:
                    parts = []
                    for axis, v in vel.items():
                        if v:
                            lo, hi = LIMITS[axis]
                            with self.lock:
                                self.pos[axis] = round(min(hi, max(lo, self.pos[axis] + v * SEG)), 3)
                                parts.append(f"{axis}{self.pos[axis]}")
                    self.send(f"G1 {' '.join(parts)} F{round(mag * 60)}")
                    busy_until = max(busy_until, now) + SEG
                    moving = True
                    now = time.time()
            elif moving:
                self.send("M410", timeout=5)  # quick-stop: empty the planner
                self.read_pos()
                moving, busy_until = False, 0.0
            time.sleep(TICK)

    def shutdown(self):
        self.running = False
        try:
            self.send("M410", timeout=3)
            self.send("M84 X Y E", timeout=5)  # leave Z locked so the head doesn't drop
        except Exception:
            pass
        self.ser.close()


def make_handler(printer):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *a):
            pass

        def _json(self, obj, code=200):
            body = json.dumps(obj).encode()
            self.send_response(code)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            if self.path == "/api/state":
                return self._json(printer.state())
            if self.path in ("/", "/index.html"):
                with open(os.path.join(HERE, "index.html"), "rb") as f:
                    body = f.read()
                self.send_response(200)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)
                return
            self.send_error(404)

        def do_POST(self):
            try:
                data = json.loads(self.rfile.read(int(self.headers.get("Content-Length", 0))) or b"{}")
            except ValueError:
                return self._json({"error": "bad json"}, 400)
            if self.path == "/api/jog":
                printer.heartbeat(data.get("keys", []))
                return self._json({"ok": True})
            if self.path == "/api/cmd" and data.get("cmd") in ("home", "faster", "slower", "stop"):
                printer.command(data["cmd"])
                return self._json({"ok": True})
            self._json({"error": "bad request"}, 400)

    return Handler


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", help="serial port (default: first /dev/cu.usbmodem*)")
    ap.add_argument("--host", default="127.0.0.1", help="bind address (0.0.0.0 exposes it to your network!)")
    ap.add_argument("--http", type=int, default=8765)
    args = ap.parse_args()
    port = args.port or (glob.glob("/dev/cu.usbmodem*") or [None])[0]
    if not port:
        raise SystemExit("No printer found at /dev/cu.usbmodem*. Use --port.")

    printer = Printer(port)
    threading.Thread(target=printer.loop, daemon=True).start()
    server = ThreadingHTTPServer((args.host, args.http), make_handler(printer))
    print(f"Printer on {port}. Open http://{args.host}:{args.http}  (Ctrl+C to quit)")
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()
        printer.shutdown()


if __name__ == "__main__":
    main()
