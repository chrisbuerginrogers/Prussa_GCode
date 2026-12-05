#!/usr/bin/env python3
"""Smooth hold-to-move jogging for a Prusa MINI+ using real key-down/key-up events.

  w / s      Y + / -        a / d      X - / +
  Up / Down  Z + / -        [ / ]      slower / faster
  h          home (required first)      q   quit

Hold a key to glide; release to stop. Diagonals work (e.g. w + d).
NOTE: pynput listens system-wide, so keys act even if another window has focus.
macOS needs Input Monitoring (and Accessibility) permission for your terminal/VS Code.

Usage: .venv/bin/python jog_smooth.py [port]
"""
import glob
import sys
import termios
import threading
import time
import tty

import serial
from pynput import keyboard

BAUD = 115200
LIMITS = {"X": (0, 180), "Y": (-4, 180), "Z": (0, 180)}
SPEEDS = [5, 15, 40, 80, 120]   # XY mm/s
Z_MAX = 8                        # mm/s cap for Z
TICK = 0.05                      # control loop period (s)
SEG = 0.10                       # duration of each queued segment (s)
LOOKAHEAD = 0.25                 # keep about this much motion queued (s)

AXIS_KEYS = {"a": ("X", -1), "d": ("X", 1), "w": ("Y", 1), "s": ("Y", -1)}
ARROW_KEYS = {keyboard.Key.up: ("Z", 1), keyboard.Key.down: ("Z", -1)}

held, commands, lock = set(), [], threading.Lock()


def key_id(key):
    if key in ARROW_KEYS:
        return key
    ch = getattr(key, "char", None)
    return ch.lower() if ch else None


def on_press(key):
    k = key_id(key)
    if k is None:
        return
    with lock:
        if k in AXIS_KEYS or k in ARROW_KEYS:
            held.add(k)
        elif k in ("h", "[", "]", "q"):
            commands.append(k)


def on_release(key):
    k = key_id(key)
    with lock:
        held.discard(k)


def send(ser, cmd, timeout=120):
    ser.write((cmd + "\n").encode())
    lines, end = [], time.time() + timeout
    while time.time() < end:
        line = ser.readline().decode(errors="ignore").strip()
        if line:
            lines.append(line)
        if line.startswith("ok"):
            break
    return lines


def read_pos(ser, pos):
    """Resync from M114 using only the first X:/Y:/Z: values (later ones are step counts)."""
    time.sleep(0.1)
    ser.reset_input_buffer()
    seen = set()
    for line in send(ser, "M114", timeout=5):
        for tok in line.split():
            if tok[:2] in ("X:", "Y:", "Z:") and tok[0] not in seen:
                try:
                    pos[tok[0]] = float(tok[2:])
                    seen.add(tok[0])
                except ValueError:
                    pass


def status(pos, speed, homed, note=""):
    sys.stdout.write("\r\x1b[2K" + f"X {pos['X']:6.1f}  Y {pos['Y']:6.1f}  Z {pos['Z']:6.1f}  "
                     f"speed {speed} mm/s  {'homed' if homed else 'NOT HOMED (press h)'}  {note}")
    sys.stdout.flush()


def run(ser):
    pos = {"X": 0.0, "Y": 0.0, "Z": 0.0}
    homed, speed_i, moving, busy_until = False, 2, False, 0.0
    status(pos, SPEEDS[speed_i], homed)

    while True:
        with lock:
            cmds, keys = commands[:], set(held)
            commands.clear()
        for c in cmds:
            if c == "q":
                return
            if c == "[":
                speed_i = max(0, speed_i - 1)
            elif c == "]":
                speed_i = min(len(SPEEDS) - 1, speed_i + 1)
            elif c == "h":
                status(pos, SPEEDS[speed_i], homed, "homing...")
                send(ser, "G28")
                send(ser, "G90")
                read_pos(ser, pos)
                homed, moving, busy_until = True, False, 0.0

        # Desired velocity (mm/s) from held keys; opposite keys cancel.
        vel = {"X": 0.0, "Y": 0.0, "Z": 0.0}
        for k in keys:
            axis, sign = AXIS_KEYS.get(k) or ARROW_KEYS[k]
            vel[axis] += sign
        for axis in vel:
            if vel[axis]:
                vel[axis] *= SPEEDS[speed_i] if axis != "Z" else min(Z_MAX, max(1, SPEEDS[speed_i] / 12))
            lo, hi = LIMITS[axis]
            if (vel[axis] > 0 and pos[axis] >= hi) or (vel[axis] < 0 and pos[axis] <= lo):
                vel[axis] = 0.0
        # Keep diagonals from exceeding the chosen XY speed.
        xy = (vel["X"] ** 2 + vel["Y"] ** 2) ** 0.5
        if xy > SPEEDS[speed_i]:
            vel["X"] *= SPEEDS[speed_i] / xy
            vel["Y"] *= SPEEDS[speed_i] / xy
        mag = sum(v * v for v in vel.values()) ** 0.5

        now = time.time()
        if homed and mag > 0:
            # Top up the planner so there's always ~LOOKAHEAD of motion queued (smooth),
            # but never much more (so release stops quickly).
            while max(busy_until, now) - now < LOOKAHEAD:
                parts = []
                for axis, v in vel.items():
                    if v:
                        lo, hi = LIMITS[axis]
                        pos[axis] = round(min(hi, max(lo, pos[axis] + v * SEG)), 3)
                        parts.append(f"{axis}{pos[axis]}")
                send(ser, f"G1 {' '.join(parts)} F{round(mag * 60)}")
                busy_until = max(busy_until, now) + SEG
                moving = True
                now = time.time()
        elif moving:
            send(ser, "M410", timeout=5)  # quick-stop: empty the planner
            read_pos(ser, pos)
            moving, busy_until = False, 0.0
        status(pos, SPEEDS[speed_i], homed)
        time.sleep(TICK)


def main():
    port = sys.argv[1] if len(sys.argv) > 1 else (glob.glob("/dev/cu.usbmodem*") or [None])[0]
    if not port:
        sys.exit("No printer found at /dev/cu.usbmodem*. Pass the port as an argument.")
    ser = serial.Serial(port, BAUD, timeout=1)
    time.sleep(2)
    ser.reset_input_buffer()

    fd = sys.stdin.fileno()
    old = termios.tcgetattr(fd)
    listener = keyboard.Listener(on_press=on_press, on_release=on_release)
    listener.start()
    try:
        tty.setcbreak(fd)  # stop typed keys echoing into the terminal
        run(ser)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            send(ser, "M410", timeout=3)
            send(ser, "M84 X Y E", timeout=5)  # leave Z locked so the head doesn't drop
        except Exception:
            pass
        ser.close()
        listener.stop()
        termios.tcsetattr(fd, termios.TCSADRAIN, old)
        termios.tcflush(fd, termios.TCIFLUSH)
        print()


if __name__ == "__main__":
    main()
