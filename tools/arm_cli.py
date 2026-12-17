#!/usr/bin/env python3
"""Interactive serial test for the ESP32 arm firmware (no ROS needed).

  pip install pyserial
  python3 tools/arm_cli.py /dev/ttyUSB0        # Windows: COM5

Commands (angles in DEGREES relative to the zero pose, joint index 1..6, 6 = gripper):
  zero            all joints -> 0 (servo 90 deg by default config)
  <i> <deg>       move one joint, e.g. "2 20"
  all <d1..d6>    set all 6 joints, e.g. "all 0 10 20 0 0 30"
  r               print last ultrasonic range
  s               print last state from ESP32
  sweep <i>       slowly move joint i -30..+30 deg and back (checks direction)
  relax           cut PWM, servos go limp (support the arm by hand first!)
  q               quit
"""
import math
import sys
import threading
import time

import serial

N = 6
NAMES = ["J1 base", "J2 shoulder", "J3 elbow", "J4 wrist pitch", "J5 wrist roll", "gripper"]


class Arm:
    def __init__(self, port):
        self.ser = serial.Serial(port, 115200, timeout=0.1)
        time.sleep(2.0)  # ESP32 resets on open
        self.ser.reset_input_buffer()
        self.q = [0.0] * N
        self.state = None
        self.range = None
        self.running = True
        self.lock = threading.Lock()
        self.active = False  # keep-alive only after the first command
        threading.Thread(target=self._rx, daemon=True).start()
        threading.Thread(target=self._keepalive, daemon=True).start()

    def _keepalive(self):
        # firmware watchdog freezes the arm if no J arrives for 0.5 s
        while self.running:
            if self.active:
                self.send()
            time.sleep(0.1)

    def _rx(self):
        buf = b""
        while self.running:
            buf += self.ser.read(256)
            while b"\n" in buf:
                line, buf = buf.split(b"\n", 1)
                text = line.decode(errors="ignore").strip()
                try:
                    if text.startswith("S,"):
                        self.state = [math.degrees(float(v)) for v in text[2:].split(",")]
                    elif text.startswith("R,"):
                        self.range = float(text[2:])
                except ValueError:
                    pass

    def send(self):
        cmd = "J," + ",".join(f"{math.radians(d):.4f}" for d in self.q) + "\n"
        with self.lock:
            self.ser.write(cmd.encode())
        self.active = True

    def relax(self):
        self.active = False
        with self.lock:
            self.ser.write(b"D\n")


def main():
    if len(sys.argv) < 2:
        print(__doc__)
        sys.exit(1)
    arm = Arm(sys.argv[1])
    print(__doc__)
    time.sleep(0.5)
    print("state:", arm.state, "range:", arm.range)
    if arm.state is None:
        print("!! no 'S,' lines received: check port / baud / firmware")
    try:
        while True:
            parts = input("arm> ").split()
            if not parts:
                continue
            c = parts[0]
            if c == "q":
                break
            elif c == "zero":
                arm.q = [0.0] * N
                arm.send()
            elif c == "all" and len(parts) == N + 1:
                arm.q = [float(v) for v in parts[1:]]
                arm.send()
            elif c == "relax":
                arm.relax()
                print("servos limp; any move command re-enables them")
            elif c == "r":
                print(f"range = {arm.range} m")
            elif c == "s":
                print("state (deg):", [f"{v:.1f}" for v in arm.state or []])
            elif c == "sweep" and len(parts) == 2:
                i = int(parts[1]) - 1
                print(f"sweeping {NAMES[i]}: + = should match RViz positive direction")
                for d in list(range(0, 31, 2)) + list(range(30, -31, -2)) + list(range(-30, 1, 2)):
                    arm.q[i] = float(d)
                    arm.send()
                    time.sleep(0.05)
            elif len(parts) == 2 and c.isdigit() and 1 <= int(c) <= N:
                arm.q[int(c) - 1] = float(parts[1])
                arm.send()
                print(f"{NAMES[int(c) - 1]} -> {parts[1]} deg")
            else:
                print("?  (see help above)")
    except (KeyboardInterrupt, EOFError):
        pass
    arm.running = False


if __name__ == "__main__":
    main()
