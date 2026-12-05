#!/usr/bin/env python3
"""Jog a Prusa MINI+ from the keyboard over USB serial.

  w / s      Y + / -   (bed moves; w = toward back)
  a / d      X - / +
  Up / Down  Z + / -   (up = nozzle away from bed)
  [ / ]      smaller / larger step (0.1, 0.5, 1, 5, 10 mm)
  h          home all axes (required before any move)
  q          quit

Usage: python3 jog.py [port]
"""
import curses
import glob
import sys
import time

import serial

BAUD = 115200
LIMITS = {"X": (0, 180), "Y": (-4, 180), "Z": (0, 180)}  # MINI+ build volume
STEPS = [0.1, 0.5, 1, 5, 10]
FEED = {"X": 6000, "Y": 6000, "Z": 600}  # mm/min

KEYMAP = {
    ord("a"): ("X", -1), ord("d"): ("X", +1),
    ord("w"): ("Y", +1), ord("s"): ("Y", -1),
    curses.KEY_UP: ("Z", +1), curses.KEY_DOWN: ("Z", -1),
}


def send(ser, cmd, timeout=120):
    """Send one G-code line and wait for 'ok'. Returns the response lines."""
    ser.write((cmd + "\n").encode())
    lines, end = [], time.time() + timeout
    while time.time() < end:
        line = ser.readline().decode(errors="ignore").strip()
        if line:
            lines.append(line)
        if line.startswith("ok"):
            break
    return lines


def main(scr, ser):
    curses.curs_set(0)
    scr.nodelay(False)
    scr.keypad(True)
    pos = {"X": 0.0, "Y": 0.0, "Z": 0.0}
    homed, step_i, msg = False, 1, "Press h to home first."

    while True:
        scr.erase()
        scr.addstr(0, 0, "Prusa MINI+ jog   (q quits)")
        scr.addstr(2, 0, "w/s: Y+/-   a/d: X-/+   Up/Down: Z+/-   [ ]: step   h: home")
        scr.addstr(4, 0, f"Step: {STEPS[step_i]} mm   Homed: {homed}")
        scr.addstr(5, 0, "X {X:7.1f}   Y {Y:7.1f}   Z {Z:7.1f}".format(**pos))
        scr.addstr(7, 0, msg[: curses.COLS - 1] if hasattr(curses, "COLS") else msg)
        scr.refresh()

        k = scr.getch()
        if k in (ord("q"), 27):
            break
        elif k == ord("h"):
            msg = "Homing..."
            scr.addstr(7, 0, msg + " " * 40)
            scr.refresh()
            send(ser, "G28")
            send(ser, "G90")
            # Ask the printer where it actually is.
            for line in send(ser, "M114"):
                for tok in line.split():
                    if tok[:2] in ("X:", "Y:", "Z:"):
                        try:
                            pos[tok[0]] = float(tok[2:])
                        except ValueError:
                            pass
            homed, msg = True, "Homed."
        elif k == ord("["):
            step_i = max(0, step_i - 1)
        elif k == ord("]"):
            step_i = min(len(STEPS) - 1, step_i + 1)
        elif k in KEYMAP:
            if not homed:
                msg = "Home first (h)."
                continue
            axis, sign = KEYMAP[k]
            lo, hi = LIMITS[axis]
            new = min(hi, max(lo, pos[axis] + sign * STEPS[step_i]))
            if new == pos[axis]:
                msg = f"{axis} at limit."
                continue
            pos[axis] = round(new, 3)
            send(ser, f"G1 {axis}{pos[axis]} F{FEED[axis]}")
            send(ser, "M400")  # block until the move has actually finished
            curses.flushinp()
            scr.nodelay(True)  # drain every queued key-repeat event
            while scr.getch() != -1:
                pass
            scr.nodelay(False)
            msg = ""


if __name__ == "__main__":
    port = sys.argv[1] if len(sys.argv) > 1 else (glob.glob("/dev/cu.usbmodem*") or [None])[0]
    if not port:
        sys.exit("No printer found at /dev/cu.usbmodem*. Pass the port as an argument.")
    ser = serial.Serial(port, BAUD, timeout=1)
    time.sleep(2)
    ser.reset_input_buffer()
    try:
        curses.wrapper(main, ser)
    finally:
        try:
            send(ser, "M84 X Y E", timeout=5)  # leave Z locked so the head doesn't drop
        except Exception:
            pass
        ser.close()
