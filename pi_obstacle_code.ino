#!/usr/bin/env python3
"""
pi_obstacle.py  -  Raspberry Pi 3: obstacle sensing for the smart wheelchair.

Reads the HC-SR04 (TRIG GPIO23 / pin 16, ECHO GPIO24 / pin 18 through the
voltage divider) about 9 times a second and sends the result to the chair's
ESP8266 by UDP (10.219.101.133:8080):

    obstacle:front:<clear|warning|danger>:<cm>

  - The distance in cm is sent every time, also when clear (999 = nothing
    within range). The LOOK AROUND feature needs this.
  - Levels use the same limits as the ESP (STOP_CM / WARN_CM) with the same
    debounce, so both sides agree.
  - If the sensor stops working (no echo at all), the Pi reports "danger"
    so the chair refuses to drive forward instead of driving blind.

BUG ALGORITHM (advisory): a simple Bug-style state machine runs on the front
distance: GO -> AVOID when the front becomes "danger" (the hit point), and
AVOID -> GO once the path has been clear for BUG_CLEAR_HOLD seconds. While
avoiding, it logs which side to go around (BUG_TURN, flipped if you hit again
soon after, like a bug algorithm that gives up on one wall-following side).
It does NOT drive the chair: the ESP only accepts movement commands from the
PC (the blink controller), and a drive command from the Pi would take over
that role and break the stop/deadman logic. Use LOOK (menu item) to choose.

Install:
  sudo apt install python3-rpi.gpio        # on Raspberry Pi OS Bookworm: python3-rpi-lgpio
  sudo cp pi_obstacle.py /home/pi/pi_obstacle.py   (adjust the path/user below)

Run once to test:   python3 pi_obstacle.py

systemd service  (/etc/systemd/system/pi_obstacle.service):
  [Unit]
  Description=Wheelchair obstacle sensor
  After=network-online.target
  Wants=network-online.target

  [Service]
  ExecStart=/usr/bin/python3 -u /home/pi/pi_obstacle.py
  Restart=always
  RestartSec=2
  User=root

  [Install]
  WantedBy=multi-user.target

  sudo systemctl daemon-reload
  sudo systemctl enable --now pi_obstacle
  journalctl -u pi_obstacle -f              # live log
"""

import signal
import socket
import sys
import time
from collections import deque
from statistics import median

import RPi.GPIO as GPIO

# ------------------------- CONFIG -------------------------
ESP_IP = "10.219.101.133"      # same as CHAIR_IP in the ESP code
ESP_PORT = 8080

TRIG = 23                      # BCM numbering (pin 16)
ECHO = 24                      # BCM numbering (pin 18), through the divider

MEASURE_INTERVAL = 0.11        # s between readings (HC-SR04 needs > 60 ms)
STOP_CM = 40                   # closer than this = DANGER (same as the ESP)
WARN_CM = 90                   # closer than this = WARNING
HYSTERESIS_CM = 10             # leaving a level needs this much extra room
MAX_CM = 200                   # farther than this is reported as "open" (999)
OPEN_CM = 999
MEDIAN_N = 5                   # median filter length
FAULT_LIMIT = 10               # this many readings with no echo at all = sensor fault

BUG_TURN = "left"              # side the bug algorithm goes around first
BUG_CLEAR_HOLD = 1.5           # s of clear path before the obstacle counts as passed
BUG_RETRY_WINDOW = 20.0        # a new obstacle within this time flips the side
# ----------------------------------------------------------

CLEAR, WARNING, DANGER = 0, 1, 2
LEVEL_NAME = {CLEAR: "clear", WARNING: "warning", DANGER: "danger"}

sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)


def log(msg):
    print(time.strftime("[%H:%M:%S]"), msg, flush=True)


def send(text):
    try:
        sock.sendto((text + "\n").encode(), (ESP_IP, ESP_PORT))
    except OSError as e:
        log(f"Cannot send ({e}). Is the Pi on the phone's hotspot?")


# ---------------------- HC-SR04 ----------------------
def gpio_setup():
    GPIO.setmode(GPIO.BCM)
    GPIO.setwarnings(False)
    GPIO.setup(TRIG, GPIO.OUT, initial=GPIO.LOW)
    GPIO.setup(ECHO, GPIO.IN)
    time.sleep(0.2)


def measure_once():
    """Returns cm (int), OPEN_CM if nothing is in range, or None if the sensor gave no echo."""
    GPIO.output(TRIG, True)
    time.sleep(0.00001)
    GPIO.output(TRIG, False)

    t0 = time.perf_counter()
    while GPIO.input(ECHO) == 0:                 # wait for the echo pulse to start
        if time.perf_counter() - t0 > 0.03:
            return None                          # it never started: wiring / sensor fault
    start = time.perf_counter()
    while GPIO.input(ECHO) == 1:                 # measure how long it stays high
        if time.perf_counter() - start > 0.03:
            return OPEN_CM                       # pulse far too long: nothing in range
    cm = (time.perf_counter() - start) * 34300 / 2
    if cm > MAX_CM:
        return OPEN_CM
    return max(2, int(round(cm)))


# ---------------------- Level with hysteresis + debounce ----------------------
class LevelFilter:
    def __init__(self):
        self.level = CLEAR
        self.pending = CLEAR
        self.count = 0

    def update(self, cm):
        raw = DANGER if cm < STOP_CM else WARNING if cm < WARN_CM else CLEAR
        # leaving DANGER / WARNING needs a bit more room
        if self.level == DANGER and cm < STOP_CM + HYSTERESIS_CM:
            raw = DANGER
        if self.level == WARNING and raw == CLEAR and cm < WARN_CM + HYSTERESIS_CM:
            raw = WARNING
        if raw == self.pending:
            self.count = min(self.count + 1, 10)
        else:
            self.pending, self.count = raw, 1
        # worse needs 2 readings in a row, better needs 3 (same as the ESP)
        if self.count >= (2 if raw > self.level else 3):
            self.level = raw
        return self.level


# ---------------------- Bug algorithm (advisory) ----------------------
class BugAdvisor:
    GO, AVOID = "GO", "AVOID"

    def __init__(self):
        self.state = self.GO
        self.side = BUG_TURN
        self.clear_since = None
        self.last_pass = 0.0

    def update(self, level, cm, now):
        if self.state == self.GO:
            if level == DANGER:
                # hit point: flip the side if we ran into something again soon
                if now - self.last_pass < BUG_RETRY_WINDOW and self.last_pass > 0:
                    self.side = "right" if self.side == "left" else "left"
                self.state = self.AVOID
                self.clear_since = None
                keep = "right" if self.side == "left" else "left"
                log(f"[BUG] Obstacle at {cm} cm. Use LOOK, then go around on the "
                    f"{self.side.upper()} side (keep it on your {keep}).")
        else:
            if level == CLEAR:
                if self.clear_since is None:
                    self.clear_since = now
                elif now - self.clear_since >= BUG_CLEAR_HOLD:
                    self.state = self.GO
                    self.last_pass = now
                    log("[BUG] Path clear again: resume.")
            else:
                self.clear_since = None


# ---------------------- Main loop ----------------------
def main():
    gpio_setup()
    flt = LevelFilter()
    bug = BugAdvisor()
    readings = deque(maxlen=MEDIAN_N)
    faults = 0
    fault_reported = False
    last_level = None
    last_log = 0.0

    def stop(*_):
        GPIO.cleanup()
        log("Stopped")
        sys.exit(0)

    signal.signal(signal.SIGTERM, stop)
    signal.signal(signal.SIGINT, stop)

    log(f"Sending obstacle data to {ESP_IP}:{ESP_PORT}")
    next_t = time.perf_counter()
    while True:
        now = time.time()
        cm_raw = measure_once()

        if cm_raw is None:
            faults += 1
            if faults >= FAULT_LIMIT:
                if not fault_reported:
                    log("SENSOR FAULT: no echo. Check TRIG/ECHO wiring and the 5 V supply. "
                        "Reporting DANGER so the chair will not drive forward.")
                    fault_reported = True
                send(f"obstacle:front:danger")       # fail safe, distance unknown
            else:
                send("pi:hb")                          # still alive, no new reading
        else:
            if fault_reported:
                log("Sensor is working again.")
            faults = 0
            fault_reported = False
            readings.append(cm_raw)
            cm = int(median(readings))
            level = flt.update(cm)
            send(f"obstacle:front:{LEVEL_NAME[level]}:{cm}")
            bug.update(level, cm, now)

            if level != last_level or now - last_log > 5:
                log(f"front {cm if cm < OPEN_CM else 'open'} cm -> {LEVEL_NAME[level]}")
                last_level, last_log = level, now

        next_t += MEASURE_INTERVAL
        time.sleep(max(0.0, next_t - time.perf_counter()))
        if next_t < time.perf_counter() - 1:           # fell far behind: resync
            next_t = time.perf_counter()


if __name__ == "__main__":
    main()
