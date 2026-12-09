#!/usr/bin/env python3
"""
fall_alert_phone.py  -  runs in Termux on the Android phone (the hotspot host).

How it works with wheelchair_esp8266.ino:
  - Once a second this script sends the line "phone" by UDP to the chair
    (10.219.101.133, port 8080).
  - The chair answers:  phone,<ok|countdown|alert>,<tilt_deg>,<pi_ip>
  - ok         = chair upright
    countdown  = fall detected, the user can still cancel it on the PC
    alert      = countdown ran out -> this script sends the alert:
                 1) Telegram text  2) Telegram location pin  3) phone call
  - The polling also tells the chair that the phone is connected
    (the chair reports phone_connected=1 to the PC while we keep polling).

Setup (once, in Termux):
  pkg update && pkg install python termux-api
  Install the "Termux:API" app (same source as Termux, e.g. F-Droid)
  Allow Termux:API: Location and Phone
  termux-wake-lock            # keeps the script running with the screen off
  python fall_alert_phone.py

The phone needs mobile data for Telegram while its hotspot is on.
"""

import json
import socket
import subprocess
import threading
import time
import urllib.parse
import urllib.request

# ------------------------- CONFIG -------------------------
BOT_TOKEN = "PUT_YOUR_TELEGRAM_BOT_TOKEN_HERE"
CHAT_ID = "PUT_YOUR_CHAT_ID_HERE"
CALL_NUMBER = "+60XXXXXXXXX"

CHAIR_IP = "10.219.101.133"     # same as CHAIR_IP in the ESP code
CHAIR_PORT = 8080
POLL_S = 1.0                    # how often the chair is polled
REPLY_TIMEOUT_S = 0.8
OK_BEFORE_REARM = 3             # this many "ok" replies in a row re-arm the alert
CALL_DELAY_S = 3                # pause between the Telegram messages and the call
LOCATION_TIMEOUT_S = 25
USE_PHOTO = False               # Pi camera not detected: alerts stay text + location
# ----------------------------------------------------------


def log(msg):
    print(time.strftime("[%H:%M:%S]"), msg, flush=True)


# ---------------------- Telegram ----------------------
def telegram(method, params, retries=3):
    url = f"https://api.telegram.org/bot{BOT_TOKEN}/{method}"
    data = urllib.parse.urlencode(params).encode()
    for attempt in range(1, retries + 1):
        try:
            with urllib.request.urlopen(url, data=data, timeout=15) as r:
                return json.loads(r.read().decode())
        except Exception as e:
            log(f"Telegram {method} failed (try {attempt}/{retries}): {e}")
            time.sleep(2)
    return None


def send_text(text):
    return telegram("sendMessage", {"chat_id": CHAT_ID, "text": text})


def send_location(lat, lon):
    return telegram("sendLocation", {"chat_id": CHAT_ID, "latitude": lat, "longitude": lon})


# ---------------------- Termux ----------------------
def get_location():
    """GPS first, then network. Returns (lat, lon) or None."""
    for provider in ("gps", "network"):
        try:
            out = subprocess.run(
                ["termux-location", "-p", provider, "-r", "once"],
                capture_output=True, text=True, timeout=LOCATION_TIMEOUT_S,
            ).stdout
            loc = json.loads(out)
            if "latitude" in loc and "longitude" in loc:
                log(f"Location via {provider}: {loc['latitude']}, {loc['longitude']}")
                return loc["latitude"], loc["longitude"]
        except Exception as e:
            log(f"Location via {provider} failed: {e}")
    return None


def make_call():
    try:
        subprocess.run(["termux-telephony-call", CALL_NUMBER], timeout=15)
        log(f"Calling {CALL_NUMBER}")
    except Exception as e:
        log(f"Call failed: {e}")


# ---------------------- Alert sequence ----------------------
def run_alert(tilt):
    log("FALL ALERT")
    stamp = time.strftime("%Y-%m-%d %H:%M:%S")

    # text first, so it never waits for the GPS
    send_text(f"FALL DETECTED on the smart wheelchair at {stamp} "
              f"(tilt about {tilt} deg). Getting location...")

    loc = get_location()
    if loc:
        send_location(*loc)
        send_text(f"Map: https://maps.google.com/?q={loc[0]},{loc[1]}")
    else:
        send_text("Could not get a location fix.")

    time.sleep(CALL_DELAY_S)
    make_call()


# ---------------------- Poll the chair ----------------------
def main():
    if "PUT_YOUR" in BOT_TOKEN or "PUT_YOUR" in CHAT_ID:
        log("Set BOT_TOKEN and CHAT_ID at the top of the file first.")
        return

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.settimeout(REPLY_TIMEOUT_S)
    log(f"Polling the chair at {CHAIR_IP}:{CHAIR_PORT}")

    alerted = False       # an alert was already sent for this fall
    ok_streak = 0
    last_state = None
    last_reply = 0.0
    lost_logged = False

    while True:
        t0 = time.time()
        state, tilt = None, "?"
        try:
            sock.sendto(b"phone\n", (CHAIR_IP, CHAIR_PORT))
            deadline = t0 + REPLY_TIMEOUT_S
            while time.time() < deadline:      # skip anything that is not our reply
                data, _ = sock.recvfrom(256)
                parts = data.decode(errors="ignore").strip().split(",")
                if parts[0] == "phone" and len(parts) >= 3:
                    state, tilt = parts[1], parts[2]
                    break
        except socket.timeout:
            pass
        except OSError as e:
            log(f"Network error: {e}")

        if state is None:
            if time.time() - last_reply > 5 and not lost_logged:
                log("No reply from the chair (is it on and on the hotspot?)")
                lost_logged = True
        else:
            last_reply = time.time()
            lost_logged = False
            if state != last_state:
                log(f"Chair state: {state} (tilt {tilt} deg)")
                last_state = state

            if state == "ok":
                ok_streak += 1
                if ok_streak >= OK_BEFORE_REARM:
                    alerted = False
            else:
                ok_streak = 0

            if state == "alert" and not alerted:
                alerted = True
                # separate thread so polling keeps going during the alert
                threading.Thread(target=run_alert, args=(tilt,), daemon=True).start()

        time.sleep(max(0.0, POLL_S - (time.time() - t0)))


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        log("Stopped")
