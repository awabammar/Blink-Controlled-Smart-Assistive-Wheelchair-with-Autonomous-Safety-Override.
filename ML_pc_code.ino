import math
import os
import socket
import statistics
import threading
import time
import urllib.request
from collections import deque

import cv2
import mediapipe as mp
import numpy as np
from mediapipe.tasks import python
from mediapipe.tasks.python import vision

try:
  import winsound          # Windows only: audio cues for the scanning menu
except ImportError:
  winsound = None

# =====================================================================
#  Wheelchair controller v3 (PC side, UDP over Wi-Fi to the ESP8266)
#
#  CONTROL_MODE = "scan"     (default, most reliable)
#     A menu highlights FORWARD / LEFT / RIGHT / AROUND / REVERSE one at a
#     time. ONE deliberate blink while your command is highlighted selects
#     it. While the chair moves, ANY deliberate blink stops it.
#     No counting, and a missed blink only costs one more cycle.
#  CONTROL_MODE = "pattern"
#     1 blink = forward, 2 = stop, 3 = reverse, 4 = left, 5 = right, 6 = around
#
#  Keys: q quit | SPACE or s = emergency stop | ENTER = acts as a blink
#        (also for a USB switch that sends ENTER) | c = recalibrate |
#        m = switch between scan and pattern mode | k = look around (test)
#
#  LOOK AROUND: the LOOK menu item makes the chair rotate about 45 degrees
#  each way (using the gyro), measure the free distance ahead on both sides
#  and turn back to the centre. The menu then starts on the clearer side.
#  Needs firmware with the "look" command and the Pi sending the front
#  distance in cm (obstacle:front:<level>:<cm>).
#
#  FALL ALERT: if the chair tips over and stays tilted, the chair stops, this
#  screen shows a 20 s countdown with a beep, and a blink or ENTER cancels it
#  (false alarm). When it runs out, the Android phone (Termux script) is told.
# =====================================================================

# ======================= CONFIG =======================
ESP_IP = "10.219.101.133"
ESP_PORT = 8080
SEND_INTERVAL = 0.1      # PC -> chair: 10 packets per second (UDP, nothing to disconnect)
LINK_TIMEOUT = 1.0       # s without any reply = link lost (the chair stops itself anyway)
WATCHDOG = 1.0           # s the camera loop may freeze before the chair is stopped

CONTROL_MODE = "scan"    # "scan" or "pattern"

# ----- scanning mode -----
SCAN_ITEMS = ["forward", "left", "right", "around", "reverse", "look"]
SCAN_DWELL = 1.3         # s each item stays highlighted (lower = faster, harder to time)
SCAN_OFFSET = 0.20       # s: your reaction time. The blink selects what was lit this long ago
SCAN_RESUME_DELAY = 0.8  # s after the chair stops before the menu starts again
SCAN_BEEP = True         # tick on each item, higher beep on selection (Windows)

# ----- look around (the LOOK menu item) -----
LOOK_CLEAR_CM = 60       # a side needs at least this much free room to be recommended
LOOK_MIN_DIFF_CM = 15    # sides closer than this count as equal
LOOK_RESULT_SECS = 20.0  # how long the result stays on screen
LOOK_SWAP_SIDES = True   # True = LOOK shows left and right the wrong way round, so swap them

# ----- pattern mode -----
BLINK_COMMANDS = {
    1: "forward",
    2: "stop",
    3: "reverse",   # back
    4: "left",      # turns 90 degrees left, then stops by itself
    5: "right",     # turns 90 degrees right, then stops by itself
    6: "around",    # rotates 180 degrees (U-turn), then stops by itself
}
REQUIRE_GAZE = True      # pattern mode only: blink must be made while looking at the camera

# Eye-closure signal (after calibration: 0 = eyes open, 1 = eyes closed)
CLOSE_TH = 0.60          # closed when the signal rises above this
OPEN_TH = 0.35           # open again when it falls below this (hysteresis)
SMOOTH_WINDOW = 3        # median filter length in frames
ADAPT_RATE = 0.003       # how fast the "eyes open" level follows lighting changes
QUALITY_GOOD = 5.0       # calibration signal quality thresholds
QUALITY_OK = 2.5

# Blink timing
MIN_CLOSE = 0.28         # s: shorter closures = natural blinks, IGNORED (calibration refines this)
MAX_CLOSE = 1.00         # s: eyes held shut this long = instant STOP
TIME_WINDOW = 0.65       # s: max gap between blinks of one pattern (pattern mode)
LOCKOUT_AFTER_STOP = 1.0 # s: ignore blinks right after a long-close stop
STOP_ON_BLINK_WHILE_MOVING = False   # pattern mode only (scan mode always stops on a blink)
DEBUG = True             # print why a blink was ignored

# Eye contact defaults (used until calibration measures your own values)
GAZE_TH_DEFAULT = 0.50
HEAD_TH_DEFAULT = 35.0
HEAD_MARGIN = 15.0
GAZE_MEMORY = 0.5

# Face tracking
FACE_GRACE = 0.5         # s: brief tracking dropouts are ignored (state is held)
FACE_LOST_STOP = 3.0     # s: face really gone this long -> chair stops (None = never, NOT recommended)

# Calibration
CAL_OPEN_SECS = 3.0
CAL_CLOSED_SECS = 2.5
CAL_BLINK_SECS = 6.0
CAL_SKIP = 0.7
CALIBRATE_ON_START = True

# Camera / lighting
ENHANCE_LIGHT = True
EXPOSURE_VALUE = None    # e.g. -5 on Windows to lock exposure (keeps FPS high in dim rooms)
DARK_LEVEL = 70
BRIGHT_LEVEL = 200
SHOW_GRAPH = True
GRAPH_SECS = 4.0

GAZE_KEYS = [
    "eyeLookDownLeft", "eyeLookDownRight",
    "eyeLookUpLeft", "eyeLookUpRight",
    "eyeLookInLeft", "eyeLookInRight",
    "eyeLookOutLeft", "eyeLookOutRight",
]
RIGHT_EYE = (33, 160, 158, 133, 153, 144)
LEFT_EYE = (362, 385, 387, 263, 373, 380)

TURN_COMMANDS = {"left", "right", "around", "look"}   # finish by themselves
MOVING = {"forward", "reverse", "spin_left", "spin_right"} | TURN_COMMANDS
BLOCK_MAP = {                                     # which commands an obstacle direction blocks
    "front": {"forward"},
    "rear": {"reverse"},
    "left": {"left", "spin_left", "around", "look"},
    "right": {"right", "spin_right", "around", "look"},
}
RESET_REASONS = {0: "power-on / brown-out", 1: "hardware watchdog", 2: "crash (exception)",
                 3: "software watchdog", 4: "software restart", 5: "deep-sleep wake",
                 6: "reset button"}
LEVEL_NAMES = {0: "clear", 1: "WARNING", 2: "DANGER"}

MODEL_PATH = "face_landmarker.task"
MODEL_URL = ("https://storage.googleapis.com/mediapipe-models/face_landmarker/"
             "face_landmarker/float16/1/face_landmarker.task")

FONT = cv2.FONT_HERSHEY_SIMPLEX


def beep(freq, ms):
  if SCAN_BEEP and winsound:
    threading.Thread(target=winsound.Beep, args=(freq, ms), daemon=True).start()


def blocks(direction, cmd):
  """Does an obstacle report/refusal for this direction apply to this command?"""
  if direction in ("safety", "pi"):
    return cmd != "stop"
  return cmd in BLOCK_MAP.get(direction, set())


# ======================= NETWORK THREAD (UDP) =======================
class ESPLink(threading.Thread):
  """UDP link. There is no connection to lose: the PC just sends the current
  command 10 times a second and the chair answers. If the answers stop, or
  the camera loop freezes, the command is reset to 'stop'."""

  def __init__(self, ip, port):
    super().__init__(daemon=True)
    self.addr = (ip, port)
    self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    self._sock.settimeout(0.02)
    self._lock = threading.Lock()
    self._wake = threading.Event()
    self._command = "stop"
    self._running = True
    self._last_rx = 0.0
    self._last_feed = time.monotonic()
    self._last_uptime = None
    self._status = {}
    self._done_until = 0.0
    self._blocked_until = 0.0
    self._blocked_dir = ""
    self._reboot_until = 0.0
    self._reboot_reason = ""
    self._last_err = 0.0
    self._look = None
    self._look_new = False
    self._fall = None

  # ----- API used by the main loop -----
  def set_command(self, cmd):
    with self._lock:
      self._command = cmd
    self._wake.set()          # send immediately instead of waiting for the next packet

  def get_command(self):
    with self._lock:
      return self._command

  def feed(self):
    """The camera loop calls this every frame. If it stops, the chair is stopped."""
    self._last_feed = time.monotonic()

  @property
  def connected(self):
    return self._last_rx > 0 and time.monotonic() - self._last_rx < LINK_TIMEOUT

  @property
  def turn_done_recent(self):
    return time.monotonic() < self._done_until

  @property
  def blocked_recent(self):
    return time.monotonic() < self._blocked_until

  @property
  def blocked_dir(self):
    return self._blocked_dir

  @property
  def rebooted_recent(self):
    return time.monotonic() < self._reboot_until

  @property
  def reboot_reason(self):
    return self._reboot_reason

  @property
  def status(self):
    with self._lock:
      return dict(self._status)

  def pop_look(self):
    """The newest look-around result (left_cm, right_cm), once. None if nothing new."""
    with self._lock:
      if not self._look_new:
        return None
      self._look_new = False
      return self._look

  @property
  def fall(self):
    """('countdown', seconds_left) or ('alert', phone_connected 0/1) while a fall is active, else None."""
    with self._lock:
      f = self._fall
    if f and f[0] in ("countdown", "alert") and time.monotonic() - f[2] < 3.0:
      return f[0], f[1]
    return None

  def send_cancel(self):
    """Cancel a fall countdown (a false alarm)."""
    self._send("cancel")

  # ----- internals -----
  def _send(self, text):
    try:
      self._sock.sendto((text + "\n").encode(), self.addr)
    except OSError as e:
      if time.monotonic() - self._last_err > 2.0:
        self._last_err = time.monotonic()
        print(f"[WARN] Cannot send: {e}. Is this PC joined to the chair's Wi-Fi?")

  def _receive(self):
    for _ in range(20):
      try:
        data, _addr = self._sock.recvfrom(512)
      except socket.timeout:
        return
      except OSError:           # Windows reports an ICMP "port unreachable" this way
        time.sleep(0.02)
        return
      self._last_rx = time.monotonic()
      for raw in data.decode(errors="ignore").splitlines():
        self._handle_line(raw.strip())

  # NOTE: this used to be called _handle, which clashes with an internal
  # attribute of threading.Thread in Python 3.13 and crashed this thread.
  def _handle_line(self, line):
    now = time.monotonic()
    if line == "done":
      if self.get_command() in TURN_COMMANDS:
        self.set_command("stop")          # the chair finished its turn by itself
        self._done_until = now + 1.5
    elif line.startswith("blocked:"):
      direction = line.split(":", 1)[1]
      if blocks(direction, self.get_command()):
        self.set_command("stop")          # never keep a command the chair refused
        self._blocked_dir = direction
        self._blocked_until = now + 2.5
        print(f"[OBSTACLE] Chair stopped / refused: {direction}")
    elif line.startswith("st,"):
      self._parse_status(line)
    elif line.startswith("look,"):
      self._parse_look(line)
    elif line.startswith("fall,"):
      self._parse_fall(line)

  def _parse_fall(self, line):
    p = line.split(",")
    if len(p) < 3:
      return
    try:
      n = int(p[2])
    except ValueError:
      return
    with self._lock:
      self._fall = (p[1], n, time.monotonic())
    if p[1] in ("clear", "cancelled"):
      print(f"[FALL] {p[1]}")

  def _parse_look(self, line):
    p = line.split(",")
    if len(p) < 3:
      return
    try:
      left, right = int(p[1]), int(p[2])
    except ValueError:
      return
    with self._lock:
      self._look = (left, right)
      self._look_new = True

  def _parse_status(self, line):
    p = line.split(",")
    if len(p) < 11:
      return
    try:
      st = {"uptime": int(p[1]), "heap_kb": int(p[2]), "cmd": p[3],
            "front": int(p[4]), "rear": int(p[5]), "left": int(p[6]), "right": int(p[7]),
            "front_cm": int(p[8]), "pi_age": int(p[9]), "reset": int(p[10])}
    except ValueError:
      return
    if self._last_uptime is not None and st["uptime"] < self._last_uptime - 1:
      self._reboot_reason = RESET_REASONS.get(st["reset"], f"code {st['reset']}")
      self._reboot_until = time.monotonic() + 8.0
      self.set_command("stop")
      print(f"[WARN] The ESP8266 REBOOTED ({self._reboot_reason}). "
            "Frequent reboots usually mean a weak power supply.")
    self._last_uptime = st["uptime"]
    with self._lock:
      self._status = st

  def run(self):
    next_send = 0.0
    while self._running:
      now = time.monotonic()
      if now >= next_send or self._wake.is_set():
        self._wake.clear()
        self._send(self.get_command())
        next_send = now + SEND_INTERVAL
      self._receive()

      # Safety: never keep (or resume) a movement command without a live link / live camera loop
      if self.get_command() != "stop":
        if not self.connected:
          self.set_command("stop")
        elif time.monotonic() - self._last_feed > WATCHDOG:
          self.set_command("stop")
          print("[WARN] Camera loop froze -> chair stopped")

  def shutdown(self):
    self._running = False
    self._wake.set()
    self.join(timeout=1.0)
    for _ in range(3):
      self._send("stop")
      time.sleep(0.02)
    self._sock.close()


# ======================= EYE SIGNAL =======================
def clamp01(x):
  return 0.0 if x < 0.0 else 1.0 if x > 1.0 else x


def percentile(values, p):
  s = sorted(values)
  return s[int(p * (len(s) - 1))]


def robust_sigma(values):
  """Spread that ignores a few outliers such as natural blinks."""
  return (percentile(values, 0.75) - percentile(values, 0.25)) / 1.349


class EyeSignal:
  """Turns two raw measurements into one 0..1 'eyes closed' value.
  Each is scaled so YOUR open eyes = 0 and YOUR closed eyes = 1."""

  def __init__(self):
    self.b_open, self.b_closed = 0.05, 0.80    # blendshape score
    self.e_open, self.e_closed = 0.28, 0.12    # eye aspect ratio
    self.wb, self.we = 1.0, 1.0
    self.calibrated = False

  def fuse(self, blend, ear):
    nb = clamp01((blend - self.b_open) / max(1e-3, self.b_closed - self.b_open))
    ne = clamp01((self.e_open - ear) / max(1e-3, self.e_open - self.e_closed))
    total = self.wb + self.we
    if total <= 0:
      return nb
    return (self.wb * nb + self.we * ne) / total

  def adapt(self, blend, ear):
    """Called while the eyes are clearly open: follow slow lighting changes."""
    if not self.calibrated:
      return
    if self.wb:
      self.b_open += ADAPT_RATE * (blend - self.b_open)
    if self.we:
      self.e_open += ADAPT_RATE * (ear - self.e_open)


class GazeGate:
  def __init__(self):
    self.gaze_th = GAZE_TH_DEFAULT
    self.head_th = HEAD_TH_DEFAULT

  def check(self, gaze, head):
    return gaze <= self.gaze_th and head <= self.head_th


# ======================= MEASUREMENTS =======================
def eye_aspect_ratio(lm, idx, w, h):
  pts = [(lm[i].x * w, lm[i].y * h) for i in idx]

  def d(a, b):
    return math.hypot(pts[a][0] - pts[b][0], pts[a][1] - pts[b][1])

  horizontal = d(0, 3)
  if horizontal < 1e-6:
    return 0.0
  return (d(1, 5) + d(2, 4)) / (2.0 * horizontal)


def head_angle(result):
  mats = getattr(result, "facial_transformation_matrixes", None)
  if mats is not None and len(mats) > 0:
    try:
      r22 = float(mats[0][2][2])
      return math.degrees(math.acos(min(1.0, abs(r22))))
    except (IndexError, TypeError, ValueError):
      pass
  return 0.0


def measure(result, w, h):
  """Returns (blendshape blink, eye aspect ratio, gaze offset, head angle)."""
  scores = {c.category_name: c.score for c in result.face_blendshapes[0]}
  blend = (scores.get("eyeBlinkLeft", 0.0) + scores.get("eyeBlinkRight", 0.0)) / 2.0
  gaze = max(scores.get(k, 0.0) for k in GAZE_KEYS)
  lm = result.face_landmarks[0]
  ear = (eye_aspect_ratio(lm, RIGHT_EYE, w, h) + eye_aspect_ratio(lm, LEFT_EYE, w, h)) / 2.0
  return blend, ear, gaze, head_angle(result)


# ======================= BLINK DECODER =======================
class BlinkDecoder:
  """Finds deliberate blinks in the 0..1 closure signal.
  - Every deliberate blink is queued as an event (close time, release time).
  - In pattern mode the blinks are also counted and turned into commands.
  - Eyes held shut MAX_CLOSE seconds = 'stop'. Short face-tracking dropouts
    are tolerated."""

  def __init__(self):
    self.min_close = MIN_CLOSE
    self.pattern_enabled = True
    self.closed = False
    self.close_start = 0.0
    self.count = 0
    self.last_release = 0.0
    self.face_lost_since = None
    self.lockout_until = 0.0
    self.last_open_looking = False
    self.last_open_time = 0.0
    self.close_looking = False
    self.last_score = 0.0
    self.events = deque(maxlen=10)
    self._buf = deque(maxlen=SMOOTH_WINDOW)

  def reset(self):
    self.closed = False
    self.count = 0
    self._buf.clear()
    self.events.clear()

  def pop_events(self):
    ev = list(self.events)
    self.events.clear()
    return ev

  @property
  def closed_for(self):
    return 0.0 if not self.closed else time.monotonic() - self.close_start

  def update(self, now, face_present, raw_score, moving, looking):
    if face_present:
      self.face_lost_since = None
      self._buf.append(raw_score)
      score = statistics.median(self._buf)   # kills single-frame glitches
      self.last_score = score
    else:
      if self.face_lost_since is None:
        self.face_lost_since = now
      lost = now - self.face_lost_since
      if lost > FACE_GRACE:                  # the face is really gone
        self.closed = False
        self.count = 0
        self._buf.clear()
        self.last_open_looking = False
        if FACE_LOST_STOP is not None and lost > FACE_LOST_STOP:
          return "stop"
        return None
      score = self.last_score                # brief dropout: hold the last reading
      looking = self.last_open_looking

    if not self.closed and score < OPEN_TH:
      self.last_open_looking = looking
      self.last_open_time = now

    if not self.closed and score > CLOSE_TH:
      self.closed = True
      self.close_start = now
      self.close_looking = (self.last_open_looking and
                            now - self.last_open_time <= GAZE_MEMORY)
    elif self.closed and score < OPEN_TH:
      self.closed = False
      duration = now - self.close_start
      if duration < self.min_close:
        if DEBUG:
          print(f"[Debug] Closure too short ({duration:.2f}s < {self.min_close:.2f}s)"
                " - natural blink")
      elif duration <= MAX_CLOSE and now >= self.lockout_until:
        if not self.close_looking:
          if DEBUG:
            print("[Ignored] Blink while not looking at the camera")
        else:
          self.events.append((self.close_start, now))
          if not self.pattern_enabled:
            print(f"[Blink] deliberate blink ({duration:.2f}s)")
          elif moving and STOP_ON_BLINK_WHILE_MOVING:
            self.count = 0
            self.lockout_until = now + LOCKOUT_AFTER_STOP
            return "stop"
          else:
            self.count = self.count + 1 if now - self.last_release <= TIME_WINDOW else 1
            self.last_release = now
            print(f"[Detected] Deliberate blink #{self.count} ({duration:.2f}s)")

    # Eyes held shut: instant stop (works in both modes, even without eye contact)
    if self.closed and now - self.close_start > MAX_CLOSE:
      self.count = 0
      self.lockout_until = now + LOCKOUT_AFTER_STOP
      return "stop"

    # Pattern mode: finalize only when the eyes are open and the window expired
    if (self.pattern_enabled and self.count > 0 and not self.closed
            and now - self.last_release > TIME_WINDOW):
      n, self.count = self.count, 0
      cmd = BLINK_COMMANDS.get(n)
      if cmd is None:
        print(f"[Ignored] {n} blinks is not a valid pattern")
      return cmd
    return None


# ======================= LOOK AROUND RESULT =======================
def look_summary(left, right):
  """left/right in cm: 0 = blocked, -1 = unknown, 999 = nothing close.
  Returns (text for the screen, 'left' / 'right' / None)."""
  def fmt(v):
    if v == 0:
      return "blocked"
    if v < 0:
      return "?"
    if v >= 999:
      return "open"
    return f"{v} cm"

  l, r = max(left, 0), max(right, 0)       # unknown or blocked = no usable room
  text = f"LOOK  left: {fmt(left)}   right: {fmt(right)}"
  if max(l, r) < LOOK_CLEAR_CM:
    return text + "  ->  no room either side", None
  if abs(l - r) < LOOK_MIN_DIFF_CM:
    return text + "  ->  both sides similar", None
  side = "left" if l > r else "right"
  return text + f"  ->  {side.upper()} is clearer", side


# ======================= SCANNING MENU =======================
class Scanner:
  """Highlights the items one after another, forever."""

  def __init__(self, items, dwell):
    self.items = list(items)
    self.dwell = dwell
    self.active = False
    self.index = 0
    self.index_since = 0.0
    self.resume_at = 0.0
    self.changed = False
    self.history = deque()           # (time, index)

  def start(self, now, first=0):
    self.active = True
    self.index = first
    self.index_since = now
    self.history.clear()
    self.history.append((now, first))
    self.changed = True

  def stop(self):
    self.active = False

  def update(self, now):
    self.changed = False
    if not self.active:
      return False
    if now - self.index_since >= self.dwell:
      self.index = (self.index + 1) % len(self.items)
      self.index_since = now
      self.history.append((now, self.index))
      self.changed = True
      while self.history and now - self.history[0][0] > 5.0:
        self.history.popleft()
    return self.changed

  def item_at(self, t):
    """The item that was highlighted at time t."""
    chosen = self.history[0][1] if self.history else self.index
    for ts, idx in self.history:
      if ts <= t:
        chosen = idx
      else:
        break
    return self.items[chosen]

  def progress(self, now):
    return min(1.0, max(0.0, (now - self.index_since) / self.dwell))


class ScanControl:
  """Decides what a blink means in scanning mode."""

  def __init__(self):
    self.scanner = Scanner(SCAN_ITEMS, SCAN_DWELL)
    self.prev_moving = False
    self.selected = None
    self.selected_at = 0.0
    self.look_text = ""
    self.look_at = 0.0
    self.start_item = None          # the menu starts on this item after a look

  def use_look(self, now, left, right):
    self.look_text, side = look_summary(left, right)
    self.look_at = now
    self.start_item = side
    print(f"[LOOK] {self.look_text}")

  def update(self, now, current, events):
    """current = the chair's current command, events = deliberate blinks.
    Returns the command to send, or None."""
    sc = self.scanner
    if current != "stop":                      # moving: any blink stops
      sc.stop()
      self.prev_moving = True
      return "stop" if events else None
    if self.prev_moving:                       # just stopped: let things settle
      self.prev_moving = False
      sc.resume_at = now + SCAN_RESUME_DELAY
    if not sc.active and now >= sc.resume_at:
      first = 0
      if self.start_item in sc.items:
        first = sc.items.index(self.start_item)
      self.start_item = None
      sc.start(now, first)
    if sc.active:
      sc.update(now)
      for t_close, _t_release in events:
        item = sc.item_at(t_close - SCAN_OFFSET)
        sc.stop()
        self.selected = item
        self.selected_at = now
        return item
    return None


# ======================= CALIBRATION =======================
class Calibrator:
  """3 steps: eyes open, eyes closed, then three deliberate blinks. Sets the eye
  signal, the eye-contact limits and the minimum blink length, and rates how
  usable the signal is (reflections on glasses show up here)."""

  def __init__(self, signal, gate, decoder):
    self.signal, self.gate, self.decoder = signal, gate, decoder
    self.active = False
    self.phase = "open"
    self.phase_start = 0.0
    self.message = ""
    self.quality = None
    self.quality_label = ""
    self._reset_samples()

  def _reset_samples(self):
    self.open_s = []      # (blend, ear, gaze, head)
    self.closed_s = []    # (blend, ear)
    self.durations = []
    self._was_closed = False
    self._closed_at = 0.0

  def start(self, now):
    self.active = True
    self.phase = "open"
    self.phase_start = now
    self.message = ""
    self._reset_samples()
    print("[CALIBRATION] 1/3: look at the screen with your eyes OPEN.")

  def prompt(self, now):
    if not self.active:
      return ""
    total = {"open": CAL_OPEN_SECS, "closed": CAL_CLOSED_SECS,
             "blinks": CAL_BLINK_SECS}[self.phase]
    remaining = max(0.0, total - (now - self.phase_start))
    if self.phase == "open":
      return f"CALIBRATING 1/3: eyes OPEN, look at the screen ({remaining:.0f}s)"
    if self.phase == "closed":
      return f"CALIBRATING 2/3: CLOSE your eyes and hold ({remaining:.0f}s)"
    return f"CALIBRATING 3/3: blink on purpose 3 times ({remaining:.0f}s)"

  def update(self, now, face, blend, ear, gaze, head):
    """Returns True on the frame calibration finishes."""
    if not self.active:
      return False
    elapsed = now - self.phase_start

    if self.phase == "open":
      if face and elapsed > CAL_SKIP:
        self.open_s.append((blend, ear, gaze, head))
      if elapsed >= CAL_OPEN_SECS:
        self.phase = "closed"
        self.phase_start = now
        print("[CALIBRATION] 2/3: close your eyes and hold them shut.")

    elif self.phase == "closed":
      if face and elapsed > CAL_SKIP:
        self.closed_s.append((blend, ear))
      if elapsed >= CAL_CLOSED_SECS:
        if not self._fit():
          self.active = False
          print(f"[CALIBRATION] {self.message}")
          return True
        self.phase = "blinks"
        self.phase_start = now
        self._was_closed = False
        print("[CALIBRATION] 3/3: blink on purpose 3 times, the way you will for commands.")

    else:  # blinks
      if face:
        s = self.signal.fuse(blend, ear)
        if not self._was_closed and s > CLOSE_TH:
          self._was_closed = True
          self._closed_at = now
        elif self._was_closed and s < OPEN_TH:
          self._was_closed = False
          d = now - self._closed_at
          if 0.12 <= d <= 1.2:
            self.durations.append(d)
      if elapsed >= CAL_BLINK_SECS:
        self._finish_blinks()
        return True
    return False

  def _fit(self):
    if len(self.open_s) < 10 or len(self.closed_s) < 10:
      self.message = "Calibration failed: face not visible. Using defaults."
      return False
    ob = statistics.median(s[0] for s in self.open_s)
    oe = statistics.median(s[1] for s in self.open_s)
    cb = percentile([s[0] for s in self.closed_s], 0.75)
    ce = percentile([s[1] for s in self.closed_s], 0.25)

    wb = 1.0 if cb - ob >= 0.20 else 0.0     # did closing the eyes change this signal?
    we = 1.0 if oe - ce >= 0.06 else 0.0
    if wb == 0.0 and we == 0.0:
      self.message = ("Calibration failed: closing your eyes barely changed the reading. "
                      "Improve the lighting and face the camera. Using defaults.")
      return False

    sig = self.signal
    sig.b_open, sig.b_closed, sig.e_open, sig.e_closed = ob, cb, oe, ce
    sig.wb, sig.we = wb, we
    sig.calibrated = True

    gaze_base = percentile([s[2] for s in self.open_s], 0.75)
    head_base = statistics.median(s[3] for s in self.open_s)
    self.gate.gaze_th = min(0.75, max(0.30, gaze_base + 0.25))
    self.gate.head_th = head_base + HEAD_MARGIN

    # How well do open and closed eyes separate compared with the noise?
    n_open = [sig.fuse(b, e) for b, e, _g, _h in self.open_s]
    n_closed = [sig.fuse(b, e) for b, e in self.closed_s]
    sep = statistics.median(n_closed) - statistics.median(n_open)
    noise = robust_sigma(n_open) + robust_sigma(n_closed)
    self.quality = sep / max(0.03, noise)
    self.quality_label = ("GOOD" if self.quality >= QUALITY_GOOD
                          else "OK" if self.quality >= QUALITY_OK else "POOR")
    return True

  def _finish_blinks(self):
    self.active = False
    if len(self.durations) >= 2:
      d = statistics.median(self.durations)
      self.decoder.min_close = min(0.40, max(0.20, 0.7 * d))
      self.message = (f"Calibrated ({self.quality_label} signal). Your blinks last ~{d:.2f}s, "
                      f"minimum blink {self.decoder.min_close:.2f}s")
    else:
      self.decoder.min_close = MIN_CLOSE
      self.message = (f"Calibrated ({self.quality_label} signal). Blinks not measured, "
                      "using the default minimum blink length.")
    print(f"[CALIBRATION] {self.message}  (quality {self.quality:.1f})")
    if self.quality_label == "POOR":
      print("[CALIBRATION] The signal is poor. With glasses this is usually reflections:\n"
            "  - lower the screen brightness / use a dark theme (the screen reflects in the lenses)\n"
            "  - put a lamp IN FRONT of you but off to one side, not behind the screen\n"
            "  - tilt the glasses slightly, or move the camera up/down a little\n"
            "  - calibrate once without glasses to compare\n"
            "  If it stays POOR, use a physical switch (ENTER key) for the chair instead.")


# ======================= CAMERA =======================
_clahe = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(8, 8))
_gamma_lut = np.array([((i / 255.0) ** 0.6) * 255 for i in range(256)], dtype="uint8")


def enhance(frame, brightness):
  if brightness < 90:
    frame = cv2.LUT(frame, _gamma_lut)
  lab = cv2.cvtColor(frame, cv2.COLOR_BGR2LAB)
  l, a, b = cv2.split(lab)
  l = _clahe.apply(l)
  return cv2.cvtColor(cv2.merge((l, a, b)), cv2.COLOR_LAB2BGR)


def open_camera():
  backend = cv2.CAP_DSHOW if os.name == "nt" else cv2.CAP_ANY
  cap = cv2.VideoCapture(0, backend)
  if not cap.isOpened():
    cap.release()
    cap = cv2.VideoCapture(0)
  cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
  cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
  cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
  cap.set(cv2.CAP_PROP_FPS, 30)
  cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
  if EXPOSURE_VALUE is not None:
    cap.set(cv2.CAP_PROP_AUTO_EXPOSURE, 0.25)
    cap.set(cv2.CAP_PROP_EXPOSURE, EXPOSURE_VALUE)
  return cap


class CameraStream(threading.Thread):
  """Reads the camera in its own thread so the main loop always gets the newest frame."""

  def __init__(self):
    super().__init__(daemon=True)
    self.cap = open_camera()
    self._lock = threading.Lock()
    self._frame = None
    self._seq = 0
    self._fails = 0
    self._running = True

  def run(self):
    while self._running:
      ok, frame = self.cap.read()
      if ok:
        with self._lock:
          self._frame = frame
          self._seq += 1
          self._fails = 0
      else:
        self._fails += 1
        time.sleep(0.03)

  def latest(self):
    with self._lock:
      return self._frame, self._seq

  @property
  def lost(self):
    return self._fails > 30

  def stop(self):
    self._running = False
    self.join(timeout=1.0)
    self.cap.release()


def ensure_model():
  if os.path.exists(MODEL_PATH):
    return
  print("[INFO] Downloading face landmarker model...")
  tmp = MODEL_PATH + ".part"
  urllib.request.urlretrieve(MODEL_URL, tmp)
  os.replace(tmp, MODEL_PATH)
  print("[INFO] Model ready.")


# ======================= DRAWING =======================
def draw_graph(frame, hist, now):
  x0, y0, w, h = 410, 15, 220, 80
  cv2.rectangle(frame, (x0, y0), (x0 + w, y0 + h), (50, 50, 50), -1)
  for th, col in ((CLOSE_TH, (0, 0, 255)), (OPEN_TH, (0, 200, 0))):
    y = int(y0 + h - th * h)
    cv2.line(frame, (x0, y), (x0 + w, y), col, 1)
  pts = []
  for t, s in hist:
    age = now - t
    if age > GRAPH_SECS:
      continue
    pts.append((int(x0 + w - age / GRAPH_SECS * w), int(y0 + h - clamp01(s) * h)))
  if len(pts) > 1:
    cv2.polylines(frame, [np.array(pts, dtype=np.int32)], False, (255, 255, 0), 1)
  cv2.putText(frame, "blink signal", (x0 + 4, y0 + h - 4), FONT, 0.4, (200, 200, 200), 1)


def draw_menu(frame, scan, now, moving):
  x0, y0, w, h = 410, 110, 220, 38
  sc = scan.scanner
  if moving:
    cv2.rectangle(frame, (x0, y0), (x0 + w, y0 + 2 * h), (0, 0, 200), -1)
    cv2.putText(frame, "BLINK = STOP", (x0 + 12, y0 + 49), FONT, 0.85, (255, 255, 255), 2)
    return
  for i, name in enumerate(sc.items):
    y = y0 + i * (h + 4)
    hot = sc.active and i == sc.index
    if hot:
      cv2.rectangle(frame, (x0, y), (x0 + w, y + h), (0, 255, 255), -1)
      pw = int(w * sc.progress(now))
      cv2.rectangle(frame, (x0, y + h - 6), (x0 + pw, y + h), (0, 0, 255), -1)
    else:
      cv2.rectangle(frame, (x0, y), (x0 + w, y + h), (90, 90, 90), 2)
    cv2.putText(frame, name.upper(), (x0 + 10, y + 27), FONT, 0.8,
                (0, 0, 0) if hot else (210, 210, 210), 2)
  if not sc.active:
    cv2.putText(frame, "menu starts in a moment...", (x0, y0 + len(sc.items) * (h + 4) + 22),
                FONT, 0.5, (200, 200, 200), 1)


# ======================= MAIN =======================
def main():
  global CONTROL_MODE
  ensure_model()

  detector = vision.FaceLandmarker.create_from_options(
      vision.FaceLandmarkerOptions(
          base_options=python.BaseOptions(model_asset_path=MODEL_PATH),
          running_mode=vision.RunningMode.VIDEO,
          output_face_blendshapes=True,
          output_facial_transformation_matrixes=True,
          num_faces=1,
          min_face_detection_confidence=0.3,
          min_face_presence_confidence=0.3,
          min_tracking_confidence=0.3,
      )
  )

  link = ESPLink(ESP_IP, ESP_PORT)
  link.start()
  signal = EyeSignal()
  gate = GazeGate()
  decoder = BlinkDecoder()
  calibrator = Calibrator(signal, gate, decoder)
  scan = ScanControl()
  cam = CameraStream()
  cam.start()

  print("[INFO] Running. q = quit | SPACE/s = emergency stop | ENTER = blink | "
        "c = recalibrate | m = switch mode | k = look")
  print(f"[INFO] Mode: {CONTROL_MODE}")

  hist = deque()
  gaze_s = None
  last_fall_beep = 0.0
  fall_seen = None
  last_seq, last_ts = -1, 0
  fps, last_frame_time = 0.0, time.monotonic()
  if CALIBRATE_ON_START:
    calibrator.start(time.monotonic())

  try:
    while True:
      if cam.lost:
        link.set_command("stop")
        print("[ERROR] Camera lost. Stopping.")
        break
      link.feed()

      frame, seq = cam.latest()
      new_frame = frame is not None and seq != last_seq
      if new_frame:
        last_seq = seq
        frame = cv2.flip(frame, 1)
        h, w = frame.shape[:2]
        brightness = float(frame[::8, ::8].mean())
        det_frame = enhance(frame, brightness) if ENHANCE_LIGHT else frame
        mp_image = mp.Image(image_format=mp.ImageFormat.SRGB,
                            data=cv2.cvtColor(det_frame, cv2.COLOR_BGR2RGB))
        now = time.monotonic()
        dt = now - last_frame_time
        last_frame_time = now
        if dt > 0:
          fps = 0.9 * fps + 0.1 * (1.0 / dt) if fps else 1.0 / dt

        ts = max(int(now * 1000), last_ts + 1)
        last_ts = ts
        result = detector.detect_for_video(mp_image, ts)

        face = bool(result.face_blendshapes) and bool(result.face_landmarks)
        blend = ear = gaze_raw = head = score = 0.0
        looking = False
        if face:
          blend, ear, gaze_raw, head = measure(result, w, h)
          gaze_s = gaze_raw if gaze_s is None else 0.5 * gaze_s + 0.5 * gaze_raw
          looking = gate.check(gaze_s, head)
          score = signal.fuse(blend, ear)
          hist.append((now, score))
        while hist and now - hist[0][0] > GRAPH_SECS:
          hist.popleft()

        # In scan mode you look at the menu, not at the camera: no eye-contact test
        gaze_needed = REQUIRE_GAZE and CONTROL_MODE == "pattern"
        looking_ok = looking or not gaze_needed

        current = link.get_command()
        if calibrator.active:
          if current != "stop":
            link.set_command("stop")
          if calibrator.update(now, face, blend, ear,
                               gaze_s if gaze_s is not None else 0.0, head):
            decoder.reset()
            scan.scanner.stop()
            scan.scanner.resume_at = now + 1.0
        else:
          res = link.pop_look()
          if res:
            left, right = (res[1], res[0]) if LOOK_SWAP_SIDES else (res[0], res[1])
            scan.use_look(now, left, right)
          decoder.pattern_enabled = (CONTROL_MODE == "pattern")
          out = decoder.update(now, face, score, current in MOVING, looking_ok)
          events = decoder.pop_events()
          fall = link.fall
          if fall:
            if fall[0] != fall_seen:
              fall_seen = fall[0]
              print(f"[FALL] {fall[0].upper()} - chair stopped")
            if link.get_command() != "stop":
              link.set_command("stop")
            if events and fall[0] == "countdown":
              link.send_cancel()
              print("[FALL] cancel sent")
            events = []                      # a blink must not pick a menu item now
            if fall[0] == "countdown" and now - last_fall_beep >= 1.0:
              last_fall_beep = now
              beep(1000, 300)
          else:
            fall_seen = None
          if out == "stop" and current != "stop":          # eyes held shut / face lost
            link.set_command("stop")
            print("[Command] stop (eyes held shut / face lost)")
            beep(400, 200)
            current = "stop"
          if CONTROL_MODE == "pattern":
            if out and out != current:
              link.set_command(out)
              print(f"[Command] {out}")
          else:
            action = scan.update(now, link.get_command(), events)
            if scan.scanner.changed and scan.scanner.active:
              beep(700, 25)
            if action and action != link.get_command():
              link.set_command(action)
              print(f"[Command] {action}")
              beep(1100 if action != "stop" else 400, 150)
          if face and not decoder.closed and score < 0.15:
            signal.adapt(blend, ear)

        # --- HUD ---
        current = link.get_command()
        st = link.status
        net_color = (0, 255, 0) if link.connected else (0, 0, 255)
        cv2.putText(frame, f"Command: {current.upper()}", (30, 40), FONT, 1, (0, 255, 0), 2)
        up = f"  up {st['uptime']}s" if st else ""
        cv2.putText(frame, f"ESP: {'OK' if link.connected else 'NO REPLY'}{up}   FPS: {fps:.0f}",
                    (30, 75), FONT, 0.6, net_color, 2)
        cv2.putText(frame, f"Mode: {CONTROL_MODE.upper()}   Eye closure: {score:.2f}   "
                           f"Min blink: {decoder.min_close:.2f}s",
                    (30, 105), FONT, 0.5, (255, 255, 0), 1)
        if CONTROL_MODE == "pattern":
          pending = f" -> {BLINK_COMMANDS.get(decoder.count, '?')}" if decoder.count else ""
          look_color = (0, 255, 0) if looking_ok else (0, 0, 255)
          cv2.putText(frame, f"Looking at camera: {'YES' if looking else 'NO'}   "
                             f"Pending blinks: {decoder.count}{pending}",
                      (30, 130), FONT, 0.5, look_color, 1)
        if calibrator.quality is not None:
          qc = ((0, 255, 0) if calibrator.quality_label == "GOOD"
                else (0, 200, 255) if calibrator.quality_label == "OK" else (0, 0, 255))
          cv2.putText(frame, f"Signal quality: {calibrator.quality_label} "
                             f"({calibrator.quality:.1f})", (30, 155), FONT, 0.5, qc, 1)
        y = 185
        if not face:
          cv2.putText(frame, "NO FACE", (30, y), FONT, 0.7, (0, 0, 255), 2); y += 30
        names = [("FRONT", st.get("front", 0)), ("REAR", st.get("rear", 0)),
                 ("LEFT", st.get("left", 0)), ("RIGHT", st.get("right", 0))]
        for nm, lv in names:
          if lv > 0:
            col = (0, 0, 255) if lv == 2 else (0, 165, 255)
            extra = f" {st['front_cm']} cm" if nm == "FRONT" and st.get("front_cm", -1) > 0 else ""
            cv2.putText(frame, f"OBSTACLE {nm}: {LEVEL_NAMES[lv]}{extra}", (30, y),
                        FONT, 0.6, col, 2)
            y += 26
        if link.blocked_recent:
          cv2.putText(frame, f"CHAIR REFUSED / STOPPED: {link.blocked_dir.upper()}", (30, y),
                      FONT, 0.6, (0, 0, 255), 2); y += 26
        if link.rebooted_recent:
          cv2.putText(frame, f"ESP REBOOTED: {link.reboot_reason}", (30, y),
                      FONT, 0.6, (0, 0, 255), 2); y += 26
        if link.turn_done_recent:
          cv2.putText(frame, "TURN COMPLETE", (30, y), FONT, 0.7, (0, 255, 0), 2); y += 28
        if brightness < DARK_LEVEL:
          cv2.putText(frame, "TOO DARK - add light in front of your face", (30, y),
                      FONT, 0.6, (0, 165, 255), 2); y += 26
        elif brightness > BRIGHT_LEVEL:
          cv2.putText(frame, "TOO BRIGHT / glare", (30, y), FONT, 0.6, (0, 165, 255), 2); y += 26
        if SHOW_GRAPH:
          draw_graph(frame, hist, now)
        if CONTROL_MODE == "scan" and not calibrator.active:
          draw_menu(frame, scan, now, current != "stop")
          if scan.selected and now - scan.selected_at < 1.2:
            cv2.putText(frame, f"SELECTED: {scan.selected.upper()}", (30, 400),
                        FONT, 0.9, (0, 255, 0), 2)
          if scan.look_text and now - scan.look_at < LOOK_RESULT_SECS:
            cv2.putText(frame, scan.look_text, (30, 425), FONT, 0.5, (0, 255, 255), 1)
        if calibrator.active:
          cv2.putText(frame, calibrator.prompt(now), (30, 440), FONT, 0.7, (0, 255, 255), 2)
        elif calibrator.message:
          cv2.putText(frame, calibrator.message[:70], (30, 465), FONT, 0.45, (200, 200, 200), 1)

        fall = link.fall
        if fall:
          cv2.rectangle(frame, (0, 372), (640, 480), (0, 0, 200), -1)
          cv2.putText(frame, "FALL DETECTED", (30, 410), FONT, 1.0, (255, 255, 255), 2)
          if fall[0] == "countdown":
            msg = f"Alert in {fall[1]}s.  BLINK or ENTER = cancel"
          elif fall[1]:
            msg = "ALERT SENT to the phone. Chair locked until upright."
          else:
            msg = "ALERT - NO PHONE LINK! Chair locked until upright."
          cv2.putText(frame, msg, (30, 445), FONT, 0.6, (255, 255, 255), 2)

        cv2.imshow("Wheelchair Controller", frame)

      key = cv2.waitKey(1 if new_frame else 3) & 0xFF
      if key == ord("q"):
        break
      if key in (ord(" "), ord("s")):
        link.set_command("stop")
        decoder.reset()
        print("[Command] MANUAL STOP")
      if key in (13, 10):               # ENTER = a blink (also a USB switch)
        decoder.events.append((time.monotonic(), time.monotonic()))
        if CONTROL_MODE == "pattern":
          print("[Switch] ENTER is only used in scan mode (press m to switch)")
      if key == ord("m"):
        CONTROL_MODE = "pattern" if CONTROL_MODE == "scan" else "scan"
        link.set_command("stop")
        decoder.reset()
        scan.scanner.stop()
        print(f"[INFO] Mode: {CONTROL_MODE}")
      if key == ord("k") and not calibrator.active and link.get_command() == "stop":
        link.set_command("look")
        print("[Command] look (key k)")
      if key == ord("c"):
        link.set_command("stop")
        decoder.reset()
        calibrator.start(time.monotonic())
  finally:
    link.set_command("stop")
    cam.stop()
    cv2.destroyAllWindows()
    detector.close()
    link.shutdown()
    print("[INFO] Stopped.")


if __name__ == "__main__":
  main()
