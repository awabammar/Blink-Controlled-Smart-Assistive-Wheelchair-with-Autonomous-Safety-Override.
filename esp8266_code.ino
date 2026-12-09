#include <ESP8266WiFi.h>
#include <WiFiUdp.h>
#include <Wire.h>

// =====================================================================
//  Smart Wheelchair - ESP8266 firmware v3 (+ look around)
//
//  - UDP link: nothing to "disconnect". The PC and the Raspberry Pi both
//    just send text lines to port 8080 of this board (the chair's hotspot address, 10.219.101.133).
//  - MPU6050 gyro: straight-line driving (heading hold) + precise turns.
//  - Obstacles: local ultrasonic sensor (optional) + messages from the Pi.
//
//  PC  -> ESP (the controller):
//     forward | reverse | stop | ping
//     left | right        turn 90 deg, then stop by itself
//     around              turn 180 deg, then stop by itself
//     spin_left | spin_right   turn continuously until the next command
//     look                turn about 45 deg left and right, measure the free
//                         distance ahead on each side, return to the centre,
//                         then stop by itself
//     cancel              cancel a fall alert while its countdown is running
//  Phone -> ESP (Android, once a second, from the Termux script):
//     phone               answered with phone,<ok|countdown|alert>,<tilt_deg>,<pi_ip>
//  Pi  -> ESP (obstacle sensing, repeat at 5-10 Hz):
//     obstacle:<front|rear|left|right|all>:<clear|warning|danger>[:<cm>]
//        (for "look" the Pi must send the front distance in cm, also when clear)
//     pi:hb                    heartbeat with no obstacle info
//     safety:<safe|warning|danger>   global override (danger stops EVERYTHING)
//  ESP -> PC (to whoever sent the last controller command):
//     ack | done | blocked:<dir> | st,<uptime_s>,<heap_kb>,<cmd>,<front>,<rear>,
//                                    <left>,<right>,<front_cm>,<pi_age_s>,<reset_reason>
//     look,<left_cm>,<right_cm>   (0 = side blocked, -1 = unknown, 999 = nothing close)
//     fall,countdown,<seconds_left> | fall,alert,<phone_connected 0/1> |
//     fall,clear,0 | fall,cancelled,0
//     (levels: 0 = clear, 1 = warning, 2 = danger)
// =====================================================================

// ---------- Wi-Fi ----------

// The chair now JOINS the phone's hotspot (2.4 GHz) instead of making its own network.
const char *HOTSPOT_SSID = "Shima🌸";
const char *HOTSPOT_PASS = "haha1234";
// Fixed address so the PC, the Pi and the phone always find the chair.
// It must be in the same network as the phone's hotspot (see the instructions).
// false = let the hotspot hand out an address (use this once to find out your hotspot's range),
// true  = use the fixed address below.
const bool USE_STATIC_IP = true;
const IPAddress CHAIR_IP(10, 219, 101, 133);
const IPAddress HOTSPOT_GATEWAY(10, 219, 101, 95);   // the phone's own address on the hotspot
const IPAddress HOTSPOT_SUBNET(255, 255, 255, 0);
const uint16_t UDP_PORT = 8080;
WiFiUDP udp;

// ---------- Motor wiring layout ----------
// 1 = your original wiring: PWM on ENA/ENB (remove the ENA/ENB jumper caps).
//     No free pins for a local ultrasonic sensor (use the Pi for obstacles).
// 2 = PWM on the IN pins, ENA/ENB jumper caps LEFT ON (no ESP wires to ENA/ENB).
//     Frees D4 + D0 for the HC-SR04. Add 10k pull-downs on IN1..IN4.
#ifndef MOTOR_LAYOUT
#define MOTOR_LAYOUT 1
#endif

#if MOTOR_LAYOUT == 1
const int ENA = D5;  // Left  PWM
const int IN1 = D6;  // Left  dir 1
const int IN2 = D7;  // Left  dir 2
const int ENB = D8;  // Right PWM
const int IN3 = D0;  // Right dir 1
const int IN4 = D3;  // Right dir 2
const bool PWM_ON_IN = false;
const bool ENABLE_ULTRASONIC = false;
const int US_TRIG = -1;
const int US_ECHO = -1;
#else
const int ENA = -1;  // not connected (jumper cap on)
const int ENB = -1;  // not connected (jumper cap on)
const int IN1 = D5;  // Left  motor
const int IN2 = D6;
const int IN3 = D7;  // Right motor
const int IN4 = D8;
const bool PWM_ON_IN = true;
const bool ENABLE_ULTRASONIC = true;
const int US_TRIG = D4;   // HC-SR04 trigger (GPIO2)
const int US_ECHO = D0;   // HC-SR04 echo via a 1k/2k divider (GPIO16)
#endif

// ---------- MPU6050 (I2C) ----------
const int MPU_SDA = D2;   // GPIO4
const int MPU_SCL = D1;   // GPIO5
const uint8_t MPU_ADDR = 0x68;   // AD0 pin to GND

// ---------- Speeds ----------
const int PWM_MAX = 1023;
const int SPEED_NORMAL = 900;     // forward / reverse (leave headroom for corrections)
const int SPEED_TURN = 500;       // in-place turns
const int SPEED_WARNING = 450;    // forward / reverse when an obstacle is "warning"
const float LEFT_TRIM = 1.00f;    // keep both at 1.00 when heading hold is on
const float RIGHT_TRIM = 1.00f;
const int RAMP_STEP = 50;                       // PWM change per tick
const unsigned long RAMP_INTERVAL_MS = 20;      // control tick
const unsigned long COMMAND_TIMEOUT_MS = 1000;  // deadman: no controller message = stop
const size_t MAX_LINE = 64;

// ---------- Heading hold ----------
const bool USE_HEADING_HOLD = true;
const int GYRO_AXIS = 2;          // 0 = X, 1 = Y, 2 = Z (pointing UP when the board lies flat)
const float GYRO_SIGN = 1.0f;     // set to -1.0f if turning LEFT makes yaw go DOWN
const float HEADING_KP = 6.0f;    // PWM per degree of heading error. Lower if it wiggles
const float HEADING_KD = 1.0f;    // PWM per degree/second (damping)
const float HEADING_KI = 4.0f;    // learns the motor mismatch (removes leftover tilt). 0 = off
const int MAX_CORR = 150;         // largest correction added/removed per side
const float YAW_DEADBAND = 0.5f;  // degrees of error ignored
const bool DEBUG_YAW = false;     // print yaw to Serial every 0.5 s (115200 baud)

// ---------- Precise turns ----------
const float TURN_SIDE_DEG = 90.0f;        // angle for "left" and "right"
const float TURN_AROUND_DEG = 180.0f;     // angle for "around"
const bool AROUND_TURNS_LEFT = true;      // direction of the U-turn
const float TURN_STOP_EARLY_DEG = 3.0f;   // stop this many degrees early (the chair coasts)
const int TURN_MIN_PWM = 380;             // slowest speed that still turns the chair
const float TURN_SLOW_ZONE_DEG = 35.0f;   // start slowing down this far from the target
const unsigned long TURN_TIMEOUT_MS = 7000;   // give up if a turn takes longer
const float TURN_MS_PER_DEG = 9.0f;       // only used if the gyro is missing (timed turn)

// ---------- Look around ----------
const float LOOK_ANGLE_DEG = 45.0f;               // how far each way the chair turns to look
const unsigned long LOOK_SETTLE_MS = 500;         // let the chair stop rocking before measuring
const unsigned long LOOK_READ_TIMEOUT_MS = 1500;  // how long to wait for a fresh distance
const unsigned long LOOK_TIMEOUT_MS = 20000;      // abort the whole look after this long
const int LOOK_OPEN_CM = 999;                     // reported when nothing is close

// ---------- Fall detection ----------
// The chair is "fallen" when it stays tilted far from the level position it
// had at power-up. KEEP THE CHAIR LEVEL when you switch it on or reset it.
const bool USE_FALL_DETECT = true;
const float FALL_TILT_DEG = 40.0f;              // tilted at least this far from level...
const unsigned long FALL_HOLD_MS = 3000;        // ...for this long = fallen
const float FALL_RESET_DEG = 25.0f;             // upright again when below this
const unsigned long FALL_COUNTDOWN_MS = 20000;  // time to cancel before the phone is told
const unsigned long FALL_SUPPRESS_MS = 60000;   // after a cancel, do not re-trigger for this long
const unsigned long ACCEL_INTERVAL_MS = 50;     // accelerometer read rate (20 Hz)

// ---------- Obstacles ----------
const int STOP_CM = 40;                        // closer than this = DANGER (forward blocked)
const int WARN_CM = 90;                        // closer than this = WARNING (slow down)
const unsigned long ULTRA_INTERVAL_MS = 70;
const unsigned long OBSTACLE_TTL_MS = 1000;    // a Pi report expires if not refreshed
const unsigned long PI_SILENT_MS = 2000;       // the Pi counts as "gone" after this
#ifndef REQUIRE_PI
#define REQUIRE_PI 0       // 1 = forward only allowed while the Pi is talking to us
#endif

// ---------- Types / state ----------
enum Safety { SAFE, WARNING, DANGER };
Safety safety = SAFE;

enum Level { L_CLEAR = 0, L_WARN = 1, L_DANGER = 2 };
enum Direction { DIR_FRONT = 0, DIR_REAR = 1, DIR_LEFT = 2, DIR_RIGHT = 3 };

String currentCommand = "stop";
int targetL = 0, targetR = 0;  // signed PWM (-1023..1023)
int curL = 0, curR = 0;
unsigned long lastCmdMs = 0, lastRampMs = 0, lastDbgMs = 0, lastStatusMs = 0, lastUltraMs = 0;

// controller (the PC) = whoever sent the last controller command
IPAddress ctrlIP;
uint16_t ctrlPort = 0;
bool haveCtrl = false;

// obstacle sources
Level piLevel[4] = {L_CLEAR, L_CLEAR, L_CLEAR, L_CLEAR};
int piCm[4] = {-1, -1, -1, -1};
unsigned long piStamp[4] = {0, 0, 0, 0};
bool piHas[4] = {false, false, false, false};
unsigned long lastPiMs = 0;
bool piSeen = false;
IPAddress piIP;                  // the Pi's address, learned from its messages and passed on to the phone
Level localFront = L_CLEAR;
int localFrontCm = -1;
Level pendingLevel = L_CLEAR;
int pendingCount = 0;

// gyro
bool imuOK = false;
float gyroBias = 0.0f;       // deg/s
float yaw = 0.0f;            // degrees, positive = turning LEFT (counter-clockwise)
float yawRate = 0.0f;        // deg/s
float targetYaw = 0.0f;
bool needRelock = true;
float headingI = 0.0f;       // accumulated heading error (degree-seconds)
float ffFwd = 0.0f, ffRev = 0.0f;   // remembered correction for forward / reverse runs
bool straightActive = false, straightFwd = true;
unsigned long straightStartMs = 0;
unsigned long lastImuUs = 0;
int imuFails = 0;

// turns
bool turning = false;
float turnTargetDeg = 0.0f;   // signed: + = left (counter-clockwise), - = right
float turnStartYaw = 0.0f;
unsigned long turnStartMs = 0;
String consumedTurn = "";     // turn that just finished: repeats of it are ignored until another command

// look around
enum LookState { LOOK_IDLE, LOOK_TURN, LOOK_WAIT };
LookState lookState = LOOK_IDLE;
int lookStep = 0;                  // 0 = look left, 1 = look right, 2 = back to the centre
float lookStartYaw = 0.0f;         // heading the look started from (the "centre")
int lookLeftCm = -1, lookRightCm = -1;
unsigned long lookStartMs = 0, lookWaitMs = 0;

// fall detection
enum FallState { FALL_NONE, FALL_COUNTDOWN, FALL_ALERT };
FallState fallState = FALL_NONE;
bool accOK = false;
float accRef[3] = {0, 0, 1};     // "up" direction (unit vector) taken while the chair stood level
float accF[3] = {0, 0, 1};       // smoothed accelerometer reading in g
float tiltDeg = 0.0f;            // angle between "up" and the current gravity direction
unsigned long tiltSinceMs = 0;   // when the tilt limit was first exceeded (0 = not tilted)
unsigned long fallStartMs = 0, lastFallMsgMs = 0, fallSuppressUntil = 0, lastAccelMs = 0;

// phone (Android, Termux script) = whoever sent the last "phone" line
IPAddress phoneIP;
uint16_t phonePort = 0;
bool havePhone = false;
unsigned long lastPhoneMs = 0;

// ---------------------------------------------------------------------
// Sending to the controller (PC)
void sendCtrl(const char *msg) {
  if (!haveCtrl) return;
  udp.beginPacket(ctrlIP, ctrlPort);
  udp.print(msg);
  udp.endPacket();
}

void sendTo(IPAddress ip, uint16_t port, const char *msg) {
  udp.beginPacket(ip, port);
  udp.print(msg);
  udp.endPacket();
}

// ---------------------------------------------------------------------
// MPU6050
bool readGyro(float *g) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x43);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(MPU_ADDR, (uint8_t)6) != 6) return false;
  int16_t x = (int16_t)((Wire.read() << 8) | Wire.read());
  int16_t y = (int16_t)((Wire.read() << 8) | Wire.read());
  int16_t z = (int16_t)((Wire.read() << 8) | Wire.read());
  g[0] = x / 131.0f;   // +-250 deg/s range
  g[1] = y / 131.0f;
  g[2] = z / 131.0f;
  return true;
}

bool readAccel(float *a) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(MPU_ADDR, (uint8_t)6) != 6) return false;
  int16_t x = (int16_t)((Wire.read() << 8) | Wire.read());
  int16_t y = (int16_t)((Wire.read() << 8) | Wire.read());
  int16_t z = (int16_t)((Wire.read() << 8) | Wire.read());
  a[0] = x / 16384.0f;   // +-2 g range
  a[1] = y / 16384.0f;
  a[2] = z / 16384.0f;
  return true;
}

void mpuWrite(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(val);
  Wire.endTransmission();
}

bool imuInit() {
  Wire.begin(MPU_SDA, MPU_SCL);
  Wire.setClock(400000);
  Wire.beginTransmission(MPU_ADDR);
  if (Wire.endTransmission() != 0) return false;   // sensor not found
  mpuWrite(0x6B, 0x00);   // wake up
  mpuWrite(0x1B, 0x00);   // gyro +-250 deg/s
  mpuWrite(0x1C, 0x00);   // accelerometer +-2 g
  mpuWrite(0x1A, 0x03);   // low-pass filter ~42 Hz
  delay(100);

  // Measure the gyro's zero offset. The chair must stand STILL for about 1.5 s.
  float sum = 0, mn = 1000, mx = -1000;
  int n = 0;
  for (int i = 0; i < 300; i++) {
    float g[3];
    if (readGyro(g)) {
      float v = g[GYRO_AXIS];
      sum += v; n++;
      if (v < mn) mn = v;
      if (v > mx) mx = v;
    }
    delay(5);
  }
  if (n < 100) return false;
  gyroBias = sum / n;
  if (mx - mn > 4.0f) {
    Serial.println("[IMU] WARNING: chair moved during calibration. Reset the board while it stands still.");
  }

  // Remember which way "up" is (gravity direction) while the chair stands level.
  float sum3[3] = {0, 0, 0};
  int k = 0;
  for (int i = 0; i < 20; i++) {
    float a[3];
    if (readAccel(a)) {
      sum3[0] += a[0]; sum3[1] += a[1]; sum3[2] += a[2];
      k++;
    }
    delay(5);
  }
  float len = sqrtf(sum3[0] * sum3[0] + sum3[1] * sum3[1] + sum3[2] * sum3[2]);
  float g = (k > 0) ? len / k : 0.0f;
  if (k >= 10 && g > 0.7f && g < 1.3f) {
    for (int i = 0; i < 3; i++) {
      accRef[i] = sum3[i] / len;
      accF[i] = sum3[i] / k;
    }
    accOK = true;
    Serial.println("[FALL] Detection ready (reference taken: keep the chair LEVEL at power-up).");
  } else {
    Serial.println("[FALL] Accelerometer not usable -> fall detection OFF");
  }
  return true;
}

void updateIMU() {
  if (!imuOK) return;
  unsigned long nowUs = micros();
  if (nowUs - lastImuUs < 10000UL) return;   // 100 Hz
  float dt = (nowUs - lastImuUs) / 1000000.0f;
  lastImuUs = nowUs;
  if (dt > 0.1f) dt = 0.01f;                 // ignore long gaps

  float g[3];
  if (!readGyro(g)) {
    if (++imuFails > 50) {
      imuOK = false;
      Serial.println("[IMU] Lost the sensor -> heading hold disabled");
    }
    return;
  }
  imuFails = 0;

  float raw = g[GYRO_AXIS];
  float rate = (raw - gyroBias) * GYRO_SIGN;
  if (fabsf(rate) < 0.1f) rate = 0;
  yawRate = rate;
  yaw += rate * dt;

  // Keep the zero offset fresh while the chair is standing still
  if (curL == 0 && curR == 0 && fabsf(raw - gyroBias) < 1.0f) {
    gyroBias += 0.002f * (raw - gyroBias);
  }
}

// ---------------------------------------------------------------------
// Motors
void driveMotor(int en, int a, int b, int v, float trim) {
  int mag = constrain((int)(abs(v) * trim), 0, PWM_MAX);
  if (PWM_ON_IN) {
    // ENA/ENB jumper caps stay ON: speed = PWM on the active input pin.
    if (v > 0)      { analogWrite(a, mag); analogWrite(b, 0); }
    else if (v < 0) { analogWrite(a, 0);   analogWrite(b, mag); }
    else            { analogWrite(a, 0);   analogWrite(b, 0); }
    return;
  }
  if (v > 0) {
    digitalWrite(a, HIGH);
    digitalWrite(b, LOW);
  } else if (v < 0) {
    digitalWrite(a, LOW);
    digitalWrite(b, HIGH);
  } else {
    digitalWrite(a, LOW);
    digitalWrite(b, LOW);
    mag = 0;
  }
  analogWrite(en, mag);
}

void writeMotorsRaw(int l, int r) {
  driveMotor(ENA, IN1, IN2, l, LEFT_TRIM);
  driveMotor(ENB, IN3, IN4, r, RIGHT_TRIM);
}

// Immediate stop (no ramp) - used for danger, timeout, obstacle
void emergencyStop() {
  targetL = targetR = curL = curR = 0;
  needRelock = true;
  turning = false;
  writeMotorsRaw(0, 0);
}

int stepToward(int cur, int tgt) {
  if (cur < tgt) return min(cur + RAMP_STEP, tgt);
  if (cur > tgt) return max(cur - RAMP_STEP, tgt);
  return cur;
}

// ---------------------------------------------------------------------
// Obstacles
Level levelFor(int dir) {
  Level lvl = L_CLEAR;
  if (piHas[dir] && millis() - piStamp[dir] <= OBSTACLE_TTL_MS) lvl = piLevel[dir];
  if (dir == DIR_FRONT && localFront > lvl) lvl = localFront;
  return lvl;
}

bool piAlive() {
  return piSeen && (millis() - lastPiMs <= PI_SILENT_MS);
}

// Which direction (if any) currently blocks this command?
const char *blockingDir(const String &cmd) {
  if (cmd == "forward") {
    if (levelFor(DIR_FRONT) == L_DANGER) return "front";
    if (REQUIRE_PI && !piAlive()) return "pi";
  } else if (cmd == "reverse") {
    if (levelFor(DIR_REAR) == L_DANGER) return "rear";
  } else if (cmd == "left" || cmd == "spin_left" || (cmd == "around" && AROUND_TURNS_LEFT)) {
    if (levelFor(DIR_LEFT) == L_DANGER) return "left";
  } else if (cmd == "right" || cmd == "spin_right" || (cmd == "around" && !AROUND_TURNS_LEFT)) {
    if (levelFor(DIR_RIGHT) == L_DANGER) return "right";
  } else if (cmd == "look" && lookState == LOOK_TURN) {
    // while a look turn is running, stop if the side it is turning toward becomes blocked
    if (turnTargetDeg > 0 && levelFor(DIR_LEFT) == L_DANGER) return "left";
    if (turnTargetDeg < 0 && levelFor(DIR_RIGHT) == L_DANGER) return "right";
  }
  return nullptr;
}

void notifyBlocked(const char *dir) {
  char m[24];
  snprintf(m, sizeof m, "blocked:%s\n", dir);
  sendCtrl(m);
  Serial.printf("[OBSTACLE] blocked: %s\n", dir);
}

// Stop immediately if the running command just became blocked
void enforceObstacles() {
  if (currentCommand == "stop") return;
  const char *d = blockingDir(currentCommand);
  if (d) {
    emergencyStop();
    currentCommand = "stop";
    consumedTurn = "";
    notifyBlocked(d);
  }
}

long readDistanceCm() {
  digitalWrite(US_TRIG, LOW);
  delayMicroseconds(2);
  digitalWrite(US_TRIG, HIGH);
  delayMicroseconds(10);
  digitalWrite(US_TRIG, LOW);
  unsigned long dur = pulseIn(US_ECHO, HIGH, 12000UL);   // ~2 m max
  if (dur == 0) return -1;                               // no echo = nothing close
  return (long)(dur / 58);
}

void updateUltrasonic() {
  if (!ENABLE_ULTRASONIC) return;
  unsigned long now = millis();
  if (now - lastUltraMs < ULTRA_INTERVAL_MS) return;
  lastUltraMs = now;

  long d = readDistanceCm();
  localFrontCm = (int)d;
  long dist = (d < 0) ? 1000 : d;
  Level raw = dist < STOP_CM ? L_DANGER : (dist < WARN_CM ? L_WARN : L_CLEAR);
  // hysteresis: leaving DANGER / WARNING needs a bit more room
  if (localFront == L_DANGER && dist < STOP_CM + 10) raw = L_DANGER;
  if (localFront == L_WARN && raw == L_CLEAR && dist < WARN_CM + 10) raw = L_WARN;

  if (raw == pendingLevel) { if (pendingCount < 10) pendingCount++; }
  else { pendingLevel = raw; pendingCount = 1; }
  // getting more dangerous needs 2 readings in a row, getting safer needs 3
  if (pendingCount >= (raw > localFront ? 2 : 3)) localFront = raw;
}

// ---------------------------------------------------------------------
// Precise turns
void beginTurnDeg(float deg) {
  turnTargetDeg = deg;
  turnStartYaw = yaw;
  turnStartMs = millis();
  turning = true;
  needRelock = true;
}

void beginTurn(const String &cmd) {
  float deg = TURN_SIDE_DEG;
  if (cmd == "right") deg = -TURN_SIDE_DEG;
  else if (cmd == "around") deg = AROUND_TURNS_LEFT ? TURN_AROUND_DEG : -TURN_AROUND_DEG;
  beginTurnDeg(deg);
  Serial.printf("[TURN] %s: %.0f deg\n", cmd.c_str(), deg);
}

// ---------------------------------------------------------------------
// Look around: turn left, measure, turn right, measure, return to the centre.
// Each turn aims at an absolute heading (relative to where the look started),
// so small turning errors do not add up and the chair ends up facing the way
// it started.

// A front distance measured after time 'since' (ms). Returns false if there is none yet.
// The Pi's front sensor is used first, the local sensor (layout 2) as a fallback.
bool freshFront(unsigned long since, int *cm) {
  if (piHas[DIR_FRONT] && piStamp[DIR_FRONT] >= since) {
    int v = piCm[DIR_FRONT];
    if (v < 0) v = (piLevel[DIR_FRONT] == L_CLEAR) ? LOOK_OPEN_CM : -1;
    *cm = v;
    return true;
  }
  if (ENABLE_ULTRASONIC && lastUltraMs >= since) {
    *cm = (localFrontCm < 0) ? LOOK_OPEN_CM : localFrontCm;
    return true;
  }
  return false;
}

void startLookTurn() {
  // do not turn toward a side that is already blocked: report it as 0 cm and skip it
  if (lookStep == 0 && levelFor(DIR_LEFT) == L_DANGER)  { lookLeftCm = 0;  lookStep = 1; }
  if (lookStep == 1 && levelFor(DIR_RIGHT) == L_DANGER) { lookRightCm = 0; lookStep = 2; }
  float rel = (lookStep == 0) ? LOOK_ANGLE_DEG : (lookStep == 1) ? -LOOK_ANGLE_DEG : 0.0f;
  lookState = LOOK_TURN;
  beginTurnDeg(lookStartYaw + rel - yaw);
  Serial.printf("[LOOK] step %d\n", lookStep);
}

void finishLook() {
  lookState = LOOK_IDLE;
  consumedTurn = currentCommand;    // repeats of "look" are ignored until another command
  currentCommand = "stop";
  emergencyStop();
  char m[40];
  snprintf(m, sizeof m, "look,%d,%d\ndone\n", lookLeftCm, lookRightCm);
  sendCtrl(m);
  Serial.printf("[LOOK] left %d cm, right %d cm\n", lookLeftCm, lookRightCm);
}

void beginLook() {
  Serial.println("[LOOK] start");
  emergencyStop();                  // start from standstill
  lookLeftCm = lookRightCm = -1;
  lookStep = 0;
  lookStartMs = millis();
  lookStartYaw = yaw;
  startLookTurn();
}

// one look turn reached its target (called from updateTurn)
void endLookTurn() {
  emergencyStop();                  // stop rotating (also clears 'turning')
  if (lookStep >= 2) {              // back at the centre: done
    finishLook();
    return;
  }
  lookState = LOOK_WAIT;            // let the chair settle, then measure
  lookWaitMs = millis();
}

bool lookActive() {
  return lookState != LOOK_IDLE && currentCommand == "look";
}

void updateLook() {
  if (lookState == LOOK_IDLE) return;
  if (currentCommand != "look") {   // cancelled by stop / obstacle / failsafe / new command
    lookState = LOOK_IDLE;
    return;
  }
  unsigned long now = millis();
  if (now - lookStartMs > LOOK_TIMEOUT_MS) {
    Serial.println("[LOOK] timeout");
    finishLook();
    return;
  }
  if (lookState != LOOK_WAIT) return;

  unsigned long since = lookWaitMs + LOOK_SETTLE_MS;
  if (now < since) return;
  int cm = -1;
  bool got = freshFront(since, &cm);
  if (!got && now - since < LOOK_READ_TIMEOUT_MS) return;   // keep waiting for a reading
  if (!got) cm = -1;                                        // none arrived: unknown
  if (lookStep == 0) lookLeftCm = cm; else lookRightCm = cm;
  lookStep++;
  startLookTurn();
}

// ---------------------------------------------------------------------
void finishTurn() {
  consumedTurn = currentCommand;    // remember it so repeated messages don't restart the turn
  currentCommand = "stop";
  emergencyStop();                  // also clears 'turning'
  sendCtrl("done\n");
  Serial.println("[TURN] complete");
}

void updateTurn() {
  if (!turning) return;
  unsigned long elapsed = millis() - turnStartMs;
  float remaining;
  bool done;
  if (imuOK) {
    float progress = (yaw - turnStartYaw) * (turnTargetDeg > 0 ? 1.0f : -1.0f);
    remaining = fabsf(turnTargetDeg) - progress;
    done = remaining <= TURN_STOP_EARLY_DEG;
  } else {
    remaining = fabsf(turnTargetDeg) - elapsed / TURN_MS_PER_DEG;   // timed turn, no gyro
    done = remaining <= 0;
  }
  if (elapsed > TURN_TIMEOUT_MS) {
    Serial.println("[TURN] timeout");
    done = true;
  }
  if (done) {
    if (lookActive()) endLookTurn();    // one leg of a look
    else finishTurn();
    return;
  }

  int sp = SPEED_TURN;
  if (imuOK && remaining < TURN_SLOW_ZONE_DEG) {      // slow down near the target
    float r = remaining < 0 ? 0 : remaining;
    sp = TURN_MIN_PWM + (int)((SPEED_TURN - TURN_MIN_PWM) * (r / TURN_SLOW_ZONE_DEG));
  }
  if (turnTargetDeg > 0) { targetL = -sp; targetR =  sp; }   // left
  else                   { targetL =  sp; targetR = -sp; }   // right
}

// ---------------------------------------------------------------------
// Fall detection: the motors stop at once, the PC gets a countdown (a blink or
// ENTER cancels it) and when it runs out the phone is told.
bool motionLocked() {
  return safety == DANGER || fallState != FALL_NONE;
}

void cancelFall() {
  if (fallState != FALL_COUNTDOWN) return;      // only during the countdown
  fallState = FALL_NONE;
  tiltSinceMs = 0;
  fallSuppressUntil = millis() + FALL_SUPPRESS_MS;
  sendCtrl("fall,cancelled,0\n");
  Serial.println("[FALL] cancelled");
}

void updateFall() {
  if (!USE_FALL_DETECT || !imuOK || !accOK) return;
  unsigned long now = millis();

  if (now - lastAccelMs >= ACCEL_INTERVAL_MS) {
    lastAccelMs = now;
    float a[3];
    if (readAccel(a)) {
      for (int i = 0; i < 3; i++) accF[i] += 0.1f * (a[i] - accF[i]);   // smooth (~0.5 s)
      float mag = sqrtf(accF[0] * accF[0] + accF[1] * accF[1] + accF[2] * accF[2]);
      if (mag > 0.3f) {
        float dot = (accF[0] * accRef[0] + accF[1] * accRef[1] + accF[2] * accRef[2]) / mag;
        tiltDeg = acosf(constrain(dot, -1.0f, 1.0f)) * 57.29578f;
      }
    }
  }

  bool tilted = tiltDeg > FALL_TILT_DEG;
  bool upright = tiltDeg < FALL_RESET_DEG;

  if (fallState == FALL_NONE) {
    if (now < fallSuppressUntil || !tilted) {
      tiltSinceMs = 0;
    } else if (tiltSinceMs == 0) {
      tiltSinceMs = now;
    } else if (now - tiltSinceMs >= FALL_HOLD_MS) {
      fallState = FALL_COUNTDOWN;
      fallStartMs = now;
      lastFallMsgMs = 0;
      emergencyStop();
      currentCommand = "stop";
      consumedTurn = "";
      Serial.printf("[FALL] tilt %.0f deg held -> countdown\n", tiltDeg);
    }
    return;
  }

  if (upright) {                                 // the chair is back on its wheels
    fallState = FALL_NONE;
    tiltSinceMs = 0;
    sendCtrl("fall,clear,0\n");
    Serial.println("[FALL] chair upright again");
    return;
  }
  if (fallState == FALL_COUNTDOWN && now - fallStartMs >= FALL_COUNTDOWN_MS) {
    fallState = FALL_ALERT;
    lastFallMsgMs = 0;
    Serial.println("[FALL] ALERT: the phone will be told");
  }
  if (now - lastFallMsgMs >= 1000) {             // tell the PC once a second
    lastFallMsgMs = now;
    char m[32];
    if (fallState == FALL_COUNTDOWN) {
      int left = (int)((FALL_COUNTDOWN_MS - (now - fallStartMs) + 999) / 1000);
      snprintf(m, sizeof m, "fall,countdown,%d\n", left);
    } else {
      bool phoneOk = havePhone && (now - lastPhoneMs < 5000);
      snprintf(m, sizeof m, "fall,alert,%d\n", phoneOk ? 1 : 0);
    }
    sendCtrl(m);
  }
}

// ---------------------------------------------------------------------
void applyCommand() {
  if (safety == DANGER || fallState != FALL_NONE || currentCommand == "stop") {
    targetL = targetR = 0;
    return;
  }
  bool warnAll = (safety == WARNING);
  int sF = (warnAll || levelFor(DIR_FRONT) >= L_WARN) ? SPEED_WARNING : SPEED_NORMAL;
  int sR = (warnAll || levelFor(DIR_REAR) >= L_WARN) ? SPEED_WARNING : SPEED_NORMAL;
  int t = warnAll ? SPEED_TURN / 2 : SPEED_TURN;
  if (currentCommand == "forward")      { targetL =  sF; targetR =  sF; }
  else if (currentCommand == "reverse") { targetL = -sR; targetR = -sR; }
  else if (currentCommand == "spin_left")  { targetL = -t; targetR =  t; }
  else if (currentCommand == "spin_right") { targetL =  t; targetR = -t; }
  else if (currentCommand == "left" || currentCommand == "right" ||
           currentCommand == "around" || currentCommand == "look") { /* driven by updateTurn() */ }
  else                                  { targetL = targetR = 0; }
}

// Ramp + heading hold, once per control tick
void updateMotors() {
  unsigned long now = millis();
  if (now - lastRampMs < RAMP_INTERVAL_MS) return;
  lastRampMs = now;

  applyCommand();                 // speeds follow obstacle warnings
  curL = stepToward(curL, targetL);
  curR = stepToward(curR, targetR);

  int outL = curL, outR = curR;
  bool straight = (currentCommand == "forward" || currentCommand == "reverse") &&
                  safety != DANGER;

  if (USE_HEADING_HOLD && imuOK && straight && curL != 0 && curR != 0 &&
      ((curL > 0) == (curR > 0))) {
    if (needRelock) {          // lock onto the heading the chair has right now
      targetYaw = yaw;
      needRelock = false;
      straightFwd = (curL > 0);
      straightStartMs = now;
      straightActive = true;
      // start with the correction learned during earlier runs: no tilt at the start
      headingI = (HEADING_KI > 0) ? (straightFwd ? ffFwd : ffRev) / HEADING_KI : 0.0f;
    }
    float err = yaw - targetYaw;            // positive = turned left too far
    if (fabsf(err) < YAW_DEADBAND) err = 0;
    float scale = (float)abs(curL) / (float)SPEED_NORMAL;   // fade in while accelerating
    if (scale > 1.0f) scale = 1.0f;
    if (HEADING_KI > 0 && scale > 0.8f) {   // learn the steady mismatch between the motors
      headingI += err * (RAMP_INTERVAL_MS / 1000.0f);
      float lim = MAX_CORR / HEADING_KI;
      if (headingI > lim) headingI = lim;
      if (headingI < -lim) headingI = -lim;
    }
    float c = HEADING_KP * err + HEADING_KI * headingI + HEADING_KD * yawRate;
    c *= scale;
    if (c > MAX_CORR) c = MAX_CORR;
    if (c < -MAX_CORR) c = -MAX_CORR;
    // Too far left -> speed the left side up / slow the right side down (steer right)
    outL = curL + (int)c;
    outR = curR - (int)c;
  } else {
    if (straightActive) {      // a straight run just ended: remember what it learned
      if (HEADING_KI > 0 && now - straightStartMs > 1500) {
        float learned = HEADING_KI * headingI;
        if (learned > MAX_CORR) learned = MAX_CORR;
        if (learned < -MAX_CORR) learned = -MAX_CORR;
        if (straightFwd) ffFwd = learned; else ffRev = learned;
      }
      straightActive = false;
    }
    needRelock = true;         // not driving straight: keep the target fresh
  }

  outL = constrain(outL, -PWM_MAX, PWM_MAX);
  outR = constrain(outR, -PWM_MAX, PWM_MAX);
  writeMotorsRaw(outL, outR);
}

// ---------------------------------------------------------------------
// Messages
Level parseLevel(const String &s) {
  if (s == "danger" || s == "stop" || s == "2") return L_DANGER;
  if (s == "warning" || s == "warn" || s == "1") return L_WARN;
  return L_CLEAR;
}

void setPiLevel(int dir, Level lvl, int cm) {
  piLevel[dir] = lvl;
  piCm[dir] = cm;
  piStamp[dir] = millis();
  piHas[dir] = true;
}

// obstacle:<dir>:<level>[:<cm>]   (line is already lower-case)
void handleObstacle(const String &line) {
  int p1 = line.indexOf(':');
  if (p1 < 0) return;
  int p2 = line.indexOf(':', p1 + 1);
  if (p2 < 0) return;
  String dir = line.substring(p1 + 1, p2);
  int p3 = line.indexOf(':', p2 + 1);
  String lvl = (p3 < 0) ? line.substring(p2 + 1) : line.substring(p2 + 1, p3);
  int cm = (p3 < 0) ? -1 : (int)line.substring(p3 + 1).toInt();
  Level L = parseLevel(lvl);

  if (dir == "front")                    setPiLevel(DIR_FRONT, L, cm);
  else if (dir == "rear" || dir == "back") setPiLevel(DIR_REAR, L, cm);
  else if (dir == "left")                setPiLevel(DIR_LEFT, L, cm);
  else if (dir == "right")               setPiLevel(DIR_RIGHT, L, cm);
  else if (dir == "all") { for (int d = 0; d < 4; d++) setPiLevel(d, L, cm); }
  else return;
  lastPiMs = millis();
  piSeen = true;
}

void handleLine(String line, IPAddress ip, uint16_t port) {
  line.trim();
  line.toLowerCase();
  if (line.length() == 0) return;

  // ----- from the Raspberry Pi (or any external sensor): never refreshes the deadman -----
  if (line.startsWith("obstacle:")) { piIP = ip; handleObstacle(line); return; }
  if (line.startsWith("pi:")) { piIP = ip; lastPiMs = millis(); piSeen = true; return; }
  if (line.startsWith("safety:")) {
    String s = line.substring(7);
    if (s == "danger") {
      safety = DANGER;
      currentCommand = "stop";
      consumedTurn = "";
      emergencyStop();
      notifyBlocked("safety");     // the PC drops its latched command: a fresh one is needed
    } else if (s == "warning") {
      safety = WARNING;
    } else if (s == "safe") {
      safety = SAFE;   // does NOT auto-resume: a fresh command is required
    }
    lastPiMs = millis();
    return;
  }

  // ----- from the phone: never refreshes the deadman, never becomes the controller -----
  if (line.startsWith("phone")) {
    phoneIP = ip;
    phonePort = port;
    havePhone = true;
    lastPhoneMs = millis();
    const char *st = (fallState == FALL_ALERT) ? "alert"
                   : (fallState == FALL_COUNTDOWN) ? "countdown" : "ok";
    char m[64];
    snprintf(m, sizeof m, "phone,%s,%d,%s\n", st, (int)tiltDeg, piIP.toString().c_str());
    sendTo(ip, port, m);
    return;
  }

  // ----- from the controller (the PC) -----
  ctrlIP = ip;
  ctrlPort = port;
  haveCtrl = true;
  lastCmdMs = millis();

  String previous = currentCommand;
  bool isTurn = (line == "left" || line == "right" || line == "around");
  bool isLook = (line == "look");
  bool isDrive = (line == "forward" || line == "reverse" ||
                  line == "spin_left" || line == "spin_right");

  if (line == "ping") {
    // heartbeat only
  } else if (line == "cancel") {
    cancelFall();
  } else if (line == "stop") {
    currentCommand = "stop";
    turning = false;
    consumedTurn = "";
  } else if (isLook) {
    if (motionLocked()) {
      notifyBlocked("safety");
    } else if (lookState != LOOK_IDLE || line == consumedTurn) {
      // repeat of a look that is running or has just finished: ignore
    } else if (!imuOK) {
      sendCtrl("look,-1,-1\ndone\n");         // looking around needs the gyro
    } else {
      currentCommand = "look";
      consumedTurn = "";
      beginLook();
    }
  } else if (isTurn || isDrive) {
    if (motionLocked()) {
      notifyBlocked("safety");                // ignore motion while the global override is on
    } else if (isTurn && (line == consumedTurn || (turning && line == currentCommand))) {
      // repeat of a turn that is running or has just finished: ignore
    } else if (const char *d = blockingDir(line)) {
      notifyBlocked(d);                       // refuse to move toward an obstacle
    } else {
      currentCommand = line;
      consumedTurn = "";
      if (isTurn) beginTurn(line);
      else turning = false;
    }
  } else {
    Serial.println("[WARN] Unknown command: " + line);
    return;
  }

  if (currentCommand != "look") lookState = LOOK_IDLE;   // any other command cancels a look

  applyCommand();
  sendTo(ip, port, "ack\n");

  if (currentCommand != previous) {
    needRelock = true;
    Serial.println("[CMD] " + currentCommand);
  }
}

void readUdp() {
  int guard = 0;
  while (guard++ < 8) {
    int n = udp.parsePacket();
    if (n <= 0) break;
    char buf[128];
    int len = udp.read((char *)buf, sizeof(buf) - 1);
    if (len <= 0) continue;
    buf[len] = 0;
    IPAddress ip = udp.remoteIP();
    uint16_t port = udp.remotePort();
    char *p = buf;                       // a packet may hold several lines
    while (*p) {
      char *e = strchr(p, '\n');
      if (e) *e = 0;
      if (strlen(p) <= MAX_LINE) handleLine(String(p), ip, port);
      if (!e) break;
      p = e + 1;
    }
  }
}

void sendStatus() {
  if (!haveCtrl) return;
  unsigned long now = millis();
  if (now - lastStatusMs < 500) return;
  lastStatusMs = now;
  long piAge = piSeen ? (long)((now - lastPiMs) / 1000) : -1;
  char buf[110];
  snprintf(buf, sizeof buf, "st,%lu,%u,%s,%d,%d,%d,%d,%d,%ld,%d\n",
           now / 1000, (unsigned)(ESP.getFreeHeap() / 1024), currentCommand.c_str(),
           (int)levelFor(DIR_FRONT), (int)levelFor(DIR_REAR),
           (int)levelFor(DIR_LEFT), (int)levelFor(DIR_RIGHT),
           localFrontCm, piAge, (int)ESP.getResetInfoPtr()->reason);
  sendCtrl(buf);
}

// Deadman: if the controller goes silent, STOP
void checkFailsafe() {
  if (currentCommand != "stop" && millis() - lastCmdMs > COMMAND_TIMEOUT_MS) {
    emergencyStop();
    currentCommand = "stop";
    consumedTurn = "";
    Serial.println("[FAILSAFE] Controller silent -> STOP");
  }
}

// ---------------------------------------------------------------------
void setup() {
  // Motors off first, before anything else
  if (ENA >= 0) pinMode(ENA, OUTPUT);
  if (ENB >= 0) pinMode(ENB, OUTPUT);
  pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT);
  analogWriteRange(PWM_MAX);
  analogWriteFreq(1000);
  emergencyStop();

  if (ENABLE_ULTRASONIC) {
    pinMode(US_TRIG, OUTPUT);
    pinMode(US_ECHO, INPUT);
    digitalWrite(US_TRIG, LOW);
  }

  Serial.begin(115200);
  delay(200);
  Serial.printf("\n[INFO] Reset reason: %s\n", ESP.getResetReason().c_str());

  Serial.println("[INFO] Keep the chair still: calibrating the gyro...");
  imuOK = imuInit();
  Serial.println(imuOK ? "[IMU] Ready. Heading hold ON."
                       : "[IMU] Not found. Check wiring. Driving WITHOUT heading hold.");
  lastImuUs = micros();

  WiFi.persistent(false);
  WiFi.mode(WIFI_STA);
  WiFi.setSleepMode(WIFI_NONE_SLEEP);             // never let the radio doze
  WiFi.setAutoReconnect(true);
  if (USE_STATIC_IP) WiFi.config(CHAIR_IP, HOTSPOT_GATEWAY, HOTSPOT_SUBNET);
  WiFi.begin(HOTSPOT_SSID, HOTSPOT_PASS);
  Serial.print("[INFO] Joining the hotspot");
  for (int i = 0; i < 40 && WiFi.status() != WL_CONNECTED; i++) {
    delay(500);
    Serial.print(".");
  }
  Serial.println();
  if (WiFi.status() == WL_CONNECTED) {
    Serial.print("[INFO] Chair IP: ");
    Serial.println(WiFi.localIP());
    Serial.print("[INFO] Hotspot gateway (the phone): ");
    Serial.println(WiFi.gatewayIP());
  } else {
    Serial.println("[WARN] Hotspot not found yet. Is it on, on 2.4 GHz, with the right name and password? Retrying in the background.");
  }

  udp.begin(UDP_PORT);
  Serial.printf("[INFO] Listening for UDP on port %u (layout %d)\n", UDP_PORT, MOTOR_LAYOUT);
  lastCmdMs = millis();
}

void loop() {
  static uint32_t lastWifiTryMs = 0;
  if (WiFi.status() != WL_CONNECTED && millis() - lastWifiTryMs > 5000) {
    lastWifiTryMs = millis();
    WiFi.reconnect();                              // hotspot came back / was switched on late
  }
  readUdp();
  updateIMU();
  updateFall();
  updateUltrasonic();
  updateTurn();
  updateLook();
  enforceObstacles();
  checkFailsafe();
  updateMotors();
  sendStatus();

  if (DEBUG_YAW && imuOK && millis() - lastDbgMs > 500) {
    lastDbgMs = millis();
    Serial.printf("[IMU] yaw %.1f deg  rate %.1f deg/s  target %.1f\n", yaw, yawRate, targetYaw);
  }
}
