// AMR ESP driver v1 — the ESP32 side of docs/ESP_PROTOCOL.md (protocol v1, USB serial to the Raspberry Pi)
// ESP32 DevKit V1 + L298N + 2 hall encoders (yellow wire only) + MPU6050 + HC-SR04 ultrasonic (front)
//
// What it does:
//   Pi -> ESP : {"v":1,"type":"cmd","session":..,"seq":..,"enable":..,"v_mps":..,"w_radps":..,"ttl_ms":..} TAB crc32 LF
//   ESP -> Pi : feedback frame every 20 ms (50 Hz): signed ticks, gyro Z (rad/s), front distance, ack, timestamps
//   body speed (v, w) -> left/right wheel speed -> wheel PID (same gains as PID v2) -> L298N
//   WATCHDOG: no new accepted command for min(ttl_ms, 200) ms -> motors OFF at once.
//
// The serial port carries ONLY protocol frames. For a human check: Serial Monitor at 460800 baud,
// line ending "New Line", type  ?  + Enter -> one status line starting with "#".
// Keep the car STILL for the first 2 seconds after power-on (gyro calibration).
//
// Pi settings that must match this file (integration/system.hardware.task1.json AND task2.json):
//   "baudrate": 460800, "wheel_radius_m": 0.0425, "track_width_m": 0.20, "ticks_per_revolution": 1553

#include <Wire.h>
#include "esp_timer.h"
#include "esp_random.h"

// one parsed JSON field (must be declared before any function, for the Arduino IDE)
struct Field { char key[16]; char type; char str[101]; double num; bool isInt; long long ival; bool b; };
const int MAX_FIELDS = 12;
Field fields[MAX_FIELDS];
int nFields = 0;

// ---------- link ----------
const uint32_t BAUD = 460800;              // 115200 is too slow for 50 feedback frames per second
const unsigned long TICK_MS = 20;          // control + feedback period (50 Hz)
const int MAX_FRAME = 1024;                // bytes, including TAB, CRC and LF

// ---------- robot (measured) ----------
const float WHEEL_RADIUS_M = 0.0425;       // wheel diameter 8.5 cm
const float TRACK_M = 0.20;                // centre of left wheel to centre of right wheel
const float COUNTS_PER_TURN = 776.5;       // raw counts per wheel turn (amr_calibrate)
const int   TICK_SCALE = 2;                // ticks sent to the Pi = 2 x raw = 1553 per turn (Pi needs a whole number)

// ---------- safety limits (checked here, independent of the Pi) ----------
const float MAX_V = 1.0;                   // m/s, forward only (the Pi never sends reverse)   [was 0.30]
const float MAX_W = 2.0;                   // rad/s                                             [was 1.5]
const float MAX_WHEEL_CPS = 3000;          // raw counts/s per wheel (both scaled together above this) [was 1400]
const unsigned long WATCHDOG_MAX_MS = 200;

// ---------- pins (same as PID v2 / heading v1) ----------
const int L_EN = 13, L_A = 19, L_B = 27;   // ENB, IN3, IN4  (left  = OUT3/OUT4)
const int R_EN = 32, R_A = 33, R_B = 18;   // ENA, IN1, IN2  (right = OUT1/OUT2)
const bool INVERT_L = true;
const bool INVERT_R = true;
const int ENC_L = 16;                      // left  yellow -> GPIO16
const int ENC_R = 39;                      // right yellow -> GPIO39 (VN)
const int SDA_PIN = 21, SCL_PIN = 22;
const int US_TRIG = 25;                    // HC-SR04 TRIG (direct)
const int US_ECHO = 26;                    // HC-SR04 ECHO through a 10k (top) / 20k (bottom) divider: 5 V -> 3.3 V

// ---------- ultrasonic (read without blocking the 20 ms loop) ----------
const unsigned long US_PERIOD_MS = 60;     // HC-SR04 needs >= 60 ms between pings (old echoes die out)
const unsigned long US_DEAD_MS = 300;      // no echo pulse at all for this long -> sensor invalid (wiring/power)
const float US_MAX_M = 4.0;                // = Range max_range in the Pi's nodes.py
const uint32_t US_MIN_US = 120;            // < 2 cm: not a real echo
// shortcut: an echo pulse longer than 25 ms (> 4.3 m, the module's own "nothing heard" timeout) is reported as
// US_MAX_M and VALID, so an empty track does not fault the run. A clone that never ends its pulse stays invalid.
const uint32_t US_NONE_US = 25000;

// ---------- wheel PID (from PID v2, tested on the floor) ----------
const float Kp = 0.15, Ki = 1.0, Kd = 0.0;
const float ACCEL = 2000;                  // counts/s per second (soft start)
const int   PWM_SLEW = 8;                  // max PWM rise per 20 ms (protects the ESP from power dips)
const float SPEED_FILTER = 0.5;

// ---------- IMU ----------
const uint8_t MPU = 0x68;
const float GYRO_LSB = 131.0;              // +-250 deg/s
const bool INVERT_YAW = false;             // turning LEFT (counterclockwise) must give POSITIVE gyro_z

// ================= encoders =================
volatile long countL = 0, countR = 0;
portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
void IRAM_ATTR isrL() { portENTER_CRITICAL_ISR(&mux); countL = countL + 1; portEXIT_CRITICAL_ISR(&mux); }
void IRAM_ATTR isrR() { portENTER_CRITICAL_ISR(&mux); countR = countR + 1; portEXIT_CRITICAL_ISR(&mux); }
void readCounts(long &l, long &r) { portENTER_CRITICAL(&mux); l = countL; r = countR; portEXIT_CRITICAL(&mux); }

// ================= state =================
char bootId[17];
char session[101] = "";                    // "" = no session accepted yet
long long lastSeq = -1, lastAck = -1, fbSeq = 0;
long long lastAcceptMs = 0;
unsigned long ttlMs = WATCHDOG_MAX_MS;
bool enabled = false;
const char *fault = "";

float cmdL = 0, cmdR = 0, tgtL = 0, tgtR = 0, spdL = 0, spdR = 0;
float intL = 0, intR = 0, prevErrL = 0, prevErrR = 0;
int   pwmL = 0, pwmR = 0;
long  prevCntL = 0, prevCntR = 0;
long long ticksL = 0, ticksR = 0;          // signed, cumulative, never reset while running

bool imuOk = false;
float gzOffset = 0;                        // deg/s
float lastGzDps = 0;                       // last offset-corrected reading, for the ? status line

volatile uint32_t echoRise = 0, echoWidth = 0;
volatile bool echoNew = false;
void IRAM_ATTR isrEcho() {
  uint32_t t = micros();
  if (digitalRead(US_ECHO)) echoRise = t;
  else { echoWidth = t - echoRise; echoNew = true; }
}
float frontM = US_MAX_M;                   // median of the last 3 readings, sent to the Pi
float usLast[3] = {US_MAX_M, US_MAX_M, US_MAX_M};
unsigned long lastEchoMs = 0;              // 0 = no echo pulse seen since boot
bool rangeOk = false;

long long uptimeMs() { return (long long)(esp_timer_get_time() / 1000); }

// ================= CRC32 (same as Python zlib.crc32) =================
uint32_t crc32(const uint8_t *d, size_t n) {
  uint32_t c = 0xFFFFFFFFu;
  for (size_t i = 0; i < n; i++) {
    c ^= d[i];
    for (int k = 0; k < 8; k++) c = (c >> 1) ^ (0xEDB88320u & (0u - (c & 1u)));
  }
  return ~c;
}

// ================= small strict JSON reader (one flat object) =================
const char *skipWs(const char *p, const char *e) {
  while (p < e && (*p == ' ' || *p == '\t' || *p == '\n' || *p == '\r')) p++;
  return p;
}
const char *readString(const char *p, const char *e, char *out, int cap) {   // p at opening quote
  if (p >= e || *p != '"') return nullptr;
  p++;
  int n = 0;
  while (p < e && *p != '"') {
    unsigned char c = (unsigned char)*p;
    if (c < 0x20 || c >= 0x80 || c == '\\') return nullptr;   // our fields never need escapes or non-ASCII
    if (n >= cap - 1) return nullptr;
    out[n++] = (char)c; p++;
  }
  if (p >= e) return nullptr;
  out[n] = 0;
  return p + 1;
}
bool isDigit(char c) { return c >= '0' && c <= '9'; }
const char *readNumber(const char *p, const char *e, Field &f) {             // JSON number grammar
  const char *s = p;
  if (p < e && *p == '-') p++;
  if (p >= e) return nullptr;
  if (*p == '0') p++;
  else if (*p >= '1' && *p <= '9') { while (p < e && isDigit(*p)) p++; }
  else return nullptr;
  f.isInt = true;
  if (p < e && *p == '.') {
    f.isInt = false; p++;
    if (p >= e || !isDigit(*p)) return nullptr;
    while (p < e && isDigit(*p)) p++;
  }
  if (p < e && (*p == 'e' || *p == 'E')) {
    f.isInt = false; p++;
    if (p < e && (*p == '+' || *p == '-')) p++;
    if (p >= e || !isDigit(*p)) return nullptr;
    while (p < e && isDigit(*p)) p++;
  }
  char tmp[40];
  int n = p - s;
  if (n >= (int)sizeof(tmp)) return nullptr;
  memcpy(tmp, s, n); tmp[n] = 0;
  if (f.isInt) {
    if (n > 18) return nullptr;            // keeps strtoll far from overflow
    f.ival = strtoll(tmp, nullptr, 10);
    f.num = (double)f.ival;
  } else {
    f.num = strtod(tmp, nullptr);
    if (!isfinite(f.num)) return nullptr;
  }
  f.type = 'n';
  return p;
}
bool parseObject(const char *p, const char *e) {
  nFields = 0;
  p = skipWs(p, e);
  if (p >= e || *p != '{') return false;
  p = skipWs(p + 1, e);
  if (p < e && *p == '}') { p++; return skipWs(p, e) == e; }
  while (true) {
    if (nFields >= MAX_FIELDS) return false;
    Field &f = fields[nFields];
    p = readString(p, e, f.key, sizeof(f.key));
    if (!p) return false;
    for (int i = 0; i < nFields; i++) if (strcmp(fields[i].key, f.key) == 0) return false;   // duplicate key
    p = skipWs(p, e);
    if (p >= e || *p != ':') return false;
    p = skipWs(p + 1, e);
    if (p >= e) return false;
    if (*p == '"') { p = readString(p, e, f.str, sizeof(f.str)); f.type = 's'; }
    else if (e - p >= 4 && memcmp(p, "true", 4) == 0)  { f.type = 'b'; f.b = true;  p += 4; }
    else if (e - p >= 5 && memcmp(p, "false", 5) == 0) { f.type = 'b'; f.b = false; p += 5; }
    else if (e - p >= 4 && memcmp(p, "null", 4) == 0)  { f.type = 'z'; p += 4; }
    else p = readNumber(p, e, f);
    if (!p) return false;
    nFields++;
    p = skipWs(p, e);
    if (p >= e) return false;
    if (*p == ',') { p = skipWs(p + 1, e); continue; }
    if (*p == '}') { p++; break; }
    return false;
  }
  return skipWs(p, e) == e;
}
Field *getField(const char *key) {
  for (int i = 0; i < nFields; i++) if (strcmp(fields[i].key, key) == 0) return &fields[i];
  return nullptr;
}

// ================= motors and wheel PID =================
void setMotor(int en, int a, int b, int pwm, bool invert) {
  if (invert) pwm = -pwm;
  digitalWrite(a, pwm > 0);
  digitalWrite(b, pwm < 0);
  ledcWrite(en, abs(pwm));
}
float toward(float cur, float target, float step) {
  if (cur < target) return min(cur + step, target);
  if (cur > target) return max(cur - step, target);
  return cur;
}
int pidStep(float tgt, float spd, float &integ, float &prevErr, float dt) {
  if (tgt == 0) { integ = 0; prevErr = 0; return 0; }
  float err = tgt - spd;
  integ += err * dt;
  float iMax = 255.0 / max(Ki, 0.001f);
  integ = constrain(integ, -iMax, iMax);
  float deriv = (err - prevErr) / dt;
  prevErr = err;
  int out = (int)constrain(Kp * err + Ki * integ + Kd * deriv, -255.0f, 255.0f);
  if (tgt > 0 && out < 0) out = 0;         // one-signal encoder: never push against the target direction
  if (tgt < 0 && out > 0) out = 0;
  return out;
}
void stopDrive() {                         // motors OFF at once (coast), PID cleared
  enabled = false;
  cmdL = cmdR = tgtL = tgtR = 0;
  intL = intR = prevErrL = prevErrR = 0;
  pwmL = pwmR = 0;
  setMotor(L_EN, L_A, L_B, 0, INVERT_L);
  setMotor(R_EN, R_A, R_B, 0, INVERT_R);
}
void setBody(float v, float w) {           // body speed -> wheel speed (raw counts/s)
  const float k = COUNTS_PER_TURN / (2 * PI);
  float l = (v - w * TRACK_M / 2) / WHEEL_RADIUS_M * k;
  float r = (v + w * TRACK_M / 2) / WHEEL_RADIUS_M * k;
  float big = max(fabs(l), fabs(r));
  if (big > MAX_WHEEL_CPS) { l *= MAX_WHEEL_CPS / big; r *= MAX_WHEEL_CPS / big; }   // matched saturation
  if (l * cmdL < 0) { intL = 0; tgtL = 0; }                                         // direction change
  if (r * cmdR < 0) { intR = 0; tgtR = 0; }
  cmdL = l; cmdR = r;
}

// ================= IMU =================
bool writeReg(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU); Wire.write(reg); Wire.write(val);
  return Wire.endTransmission() == 0;
}
bool readRegs(uint8_t reg, uint8_t *buf, int n) {
  Wire.beginTransmission(MPU); Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(MPU, (uint8_t)n) != n) return false;
  for (int i = 0; i < n; i++) buf[i] = Wire.read();
  return true;
}
bool readGz(float &dps) {                  // deg/s without offset
  uint8_t b[2];
  if (!readRegs(0x47, b, 2)) return false;
  dps = (int16_t)((b[0] << 8) | b[1]) / GYRO_LSB;
  if (INVERT_YAW) dps = -dps;
  return true;
}
bool initImu() {
  uint8_t who = 0;
  if (!readRegs(0x75, &who, 1)) return false;
  bool ok = writeReg(0x6B, 0x00) && writeReg(0x1A, 0x03) && writeReg(0x1B, 0x00) && writeReg(0x1C, 0x00);
  delay(100);
  if (!ok) return false;
  float sum = 0, g; int n = 0;
  for (int i = 0; i < 400; i++) { if (readGz(g)) { sum += g; n++; } delay(5); }   // 2 s, car must be still
  if (n < 300) return false;
  gzOffset = sum / n;
  return true;
}

// ================= commands from the Pi =================
void handleCommand() {
  Field *fv = getField("v"), *ft = getField("type"), *fs = getField("session"), *fq = getField("seq");
  Field *fe = getField("enable"), *fV = getField("v_mps"), *fW = getField("w_radps"), *fT = getField("ttl_ms");
  if (!fv || !ft || !fs || !fq || !fe || !fV || !fW || !fT) return;
  if (fv->type != 'n' || !fv->isInt || fv->ival != 1) return;
  if (ft->type != 's' || strcmp(ft->str, "cmd") != 0) return;
  if (fs->type != 's' || fs->str[0] == 0) return;
  if (fq->type != 'n' || !fq->isInt || fq->ival < 0) return;
  if (fe->type != 'b' || fV->type != 'n' || fW->type != 'n') return;
  if (fT->type != 'n' || !fT->isInt || fT->ival < 1 || fT->ival > 1000) return;

  bool zero = !fe->b && fV->num == 0 && fW->num == 0;
  if (strcmp(fs->str, session) != 0) {     // new host session: must start with a disabled zero command
    if (!zero) return;
    stopDrive();
    strcpy(session, fs->str);
    lastSeq = -1;
  }
  if (fq->ival <= lastSeq) return;         // duplicate or old command
  if (fV->num < 0 || fV->num > MAX_V || fabs(fW->num) > MAX_W) { stopDrive(); return; }   // out of limits: stop, no ack

  lastSeq = lastAck = fq->ival;
  lastAcceptMs = uptimeMs();
  ttlMs = min((unsigned long)fT->ival, WATCHDOG_MAX_MS);
  if (fe->b && imuOk && fault[0] == 0) { enabled = true; setBody(fV->num, fW->num); }
  else if (enabled || pwmL || pwmR) stopDrive();
}

void printStatus() {                       // human check only (type ? in the Serial Monitor)
  Serial.printf("# AMR ESP driver v1 boot=%s imu=%s gz=%.3f deg/s ticksL=%lld ticksR=%lld front_m=%.3f range_valid=%s "
                "echo_age_ms=%ld session=%s enabled=%d fault=%s\n",
                bootId, imuOk ? "OK" : "FAILED", lastGzDps, ticksL, ticksR, frontM, rangeOk ? "yes" : "NO",
                lastEchoMs ? (long)(millis() - lastEchoMs) : -1L, session[0] ? session : "(none)", enabled, fault[0] ? fault : "none");
}

void handleFrame(char *buf, int len) {     // buf ends with '\n'
  if (len >= 2 && len <= 3 && buf[0] == '?') { printStatus(); return; }
  int tab = -1;
  for (int i = len - 2; i >= 0; i--) if (buf[i] == '\t') { tab = i; break; }
  if (tab < 0 || len - 1 - tab - 1 != 8) return;
  uint32_t want = 0;
  for (int i = tab + 1; i < len - 1; i++) {
    char c = buf[i];
    int d = (c >= '0' && c <= '9') ? c - '0' : (c >= 'a' && c <= 'f') ? c - 'a' + 10 : (c >= 'A' && c <= 'F') ? c - 'A' + 10 : -1;
    if (d < 0) return;
    want = (want << 4) | (uint32_t)d;
  }
  if (crc32((const uint8_t *)buf, tab) != want) return;
  if (!parseObject(buf, buf + tab)) return;
  handleCommand();
}

void readSerial() {                        // bounded line framer; drop an overlong line completely
  static char buf[MAX_FRAME + 1];
  static int len = 0;
  static bool dropping = false;            // a half line left from boot just fails its CRC check
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (dropping) { if (c == '\n') dropping = false; continue; }
    buf[len++] = c;
    if (len > MAX_FRAME) { len = 0; dropping = (c != '\n'); }
    else if (c == '\n') { handleFrame(buf, len); len = 0; }
  }
}

// ================= ultrasonic =================
float median3(float a, float b, float c) { return max(min(a, b), min(max(a, b), c)); }
void usTick() {                            // called every 20 ms
  static unsigned long lastTrig = 0;
  unsigned long now = millis();
  bool got = false; uint32_t w = 0;
  portENTER_CRITICAL(&mux);
  if (echoNew) { w = echoWidth; echoNew = false; got = true; }
  portEXIT_CRITICAL(&mux);
  if (got && w >= US_MIN_US) {
    float d = (w >= US_NONE_US) ? US_MAX_M : min(w * 0.0001715f, US_MAX_M);   // 343 m/s, there and back
    usLast[0] = usLast[1]; usLast[1] = usLast[2]; usLast[2] = d;
    frontM = median3(usLast[0], usLast[1], usLast[2]);                         // one wild echo cannot stop the car
    lastEchoMs = now;
  }
  if (now - lastTrig >= US_PERIOD_MS && !digitalRead(US_ECHO)) {             // never ping during an echo
    digitalWrite(US_TRIG, HIGH); delayMicroseconds(10); digitalWrite(US_TRIG, LOW);
    lastTrig = now;
  }
  rangeOk = lastEchoMs != 0 && now - lastEchoMs <= US_DEAD_MS;
}

// ================= feedback to the Pi =================
void sendFeedback(long long sampleMs, float gzRadps, bool imuValid) {
  if (session[0] == 0) return;             // nothing accepted yet: the Pi would ignore it anyway
  static char out[MAX_FRAME + 1];
  fbSeq++;
  int n = snprintf(out, MAX_FRAME - 10,
    "{\"v\":1,\"type\":\"feedback\",\"boot_id\":\"%s\",\"session\":\"%s\",\"seq\":%lld,\"ack\":%lld,"
    "\"uptime_ms\":%lld,\"sample_ms\":%lld,\"left_ticks\":%lld,\"right_ticks\":%lld,\"gyro_z_radps\":%.6f,"
    "\"imu_valid\":%s,\"sensor_kind\":\"range\",\"obstacle_detected\":false,\"obstacle_valid\":true,"
    "\"front_m\":%.3f,\"range_valid\":%s,\"estop\":false,\"fault\":\"%s\"}",
    bootId, session, fbSeq, lastAck, uptimeMs(), sampleMs, ticksL, ticksR, gzRadps,
    imuValid ? "true" : "false", frontM, rangeOk ? "true" : "false", fault);
  if (n <= 0 || n >= MAX_FRAME - 10) return;
  n += snprintf(out + n, 11, "\t%08lx\n", (unsigned long)crc32((const uint8_t *)out, n));
  Serial.write((const uint8_t *)out, n);
}

// ================= one 20 ms tick: sensors, PID, feedback =================
void tick(float dt) {
  // IMU (the sample time sent to the Pi)
  float g = 0;
  bool imuValid = imuOk && readGz(g);
  long long sampleMs = uptimeMs();
  if (imuValid) lastGzDps = g - gzOffset;
  float gzRadps = imuValid ? lastGzDps * (PI / 180.0f) : 0.0f;

  // encoders: one signal per wheel, so the sign comes from the direction we drive the wheel
  long l, r; readCounts(l, r);
  long dl = l - prevCntL, dr = r - prevCntR;
  prevCntL = l; prevCntR = r;
  float sgnL = (pwmL != 0) ? (pwmL > 0 ? 1 : -1) : (tgtL >= 0 ? 1 : -1);
  float sgnR = (pwmR != 0) ? (pwmR > 0 ? 1 : -1) : (tgtR >= 0 ? 1 : -1);
  ticksL += (long long)sgnL * dl * TICK_SCALE;
  ticksR += (long long)sgnR * dr * TICK_SCALE;
  spdL = SPEED_FILTER * spdL + (1 - SPEED_FILTER) * sgnL * dl / dt;
  spdR = SPEED_FILTER * spdR + (1 - SPEED_FILTER) * sgnR * dr / dt;

  usTick();

  // wheel PID
  if (enabled) {
    tgtL = toward(tgtL, cmdL, ACCEL * dt);
    tgtR = toward(tgtR, cmdR, ACCEL * dt);
    int wantL = pidStep(tgtL, spdL, intL, prevErrL, dt);
    int wantR = pidStep(tgtR, spdR, intR, prevErrR, dt);
    pwmL = (int)toward(pwmL, wantL, PWM_SLEW);
    pwmR = (int)toward(pwmR, wantR, PWM_SLEW);
    setMotor(L_EN, L_A, L_B, pwmL, INVERT_L);
    setMotor(R_EN, R_A, R_B, pwmR, INVERT_R);
  }

  sendFeedback(sampleMs, gzRadps, imuValid);
}

void setup() {
  // motors OFF first
  pinMode(L_A, OUTPUT); pinMode(L_B, OUTPUT);
  pinMode(R_A, OUTPUT); pinMode(R_B, OUTPUT);
  ledcAttach(L_EN, 1000, 8);
  ledcAttach(R_EN, 1000, 8);
  stopDrive();

  Serial.setRxBufferSize(2048);
  Serial.setTxBufferSize(2048);
  Serial.begin(BAUD);

  pinMode(ENC_L, INPUT_PULLUP);
  pinMode(ENC_R, INPUT);
  attachInterrupt(digitalPinToInterrupt(ENC_L), isrL, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_R), isrR, CHANGE);
  pinMode(US_TRIG, OUTPUT); digitalWrite(US_TRIG, LOW);
  pinMode(US_ECHO, INPUT);
  attachInterrupt(digitalPinToInterrupt(US_ECHO), isrEcho, CHANGE);

  snprintf(bootId, sizeof(bootId), "%08lx%08lx", (unsigned long)esp_random(), (unsigned long)esp_random());

  delay(300);
  Wire.begin(SDA_PIN, SCL_PIN, 400000);
  imuOk = initImu();                       // 2 s gyro calibration: keep the car still
  if (!imuOk) fault = "imu_init_failed";
  while (Serial.available()) Serial.read(); // throw away commands that arrived during calibration
}

void loop() {
  readSerial();

  if (enabled && uptimeMs() - lastAcceptMs > (long long)ttlMs) stopDrive();   // WATCHDOG

  static unsigned long lastTick = millis();
  unsigned long now = millis();
  if (now - lastTick >= TICK_MS) {
    tick((now - lastTick) / 1000.0f);
    lastTick = now;
  }
}
