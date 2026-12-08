// Thalattu: a thottil cradle that learns the swing a baby falls asleep to.
// Board: Arduino UNO R4 WiFi.  Status: compiles; not yet run on a real cradle.
//
// Modes:
//   IDLE   motor slack, listening.
//   WATCH  a parent is rocking: record swing + crying, learn if the baby settled faster than before.
//   HELP   baby upset and a pattern is learned: rock the parent's way, wind down when calm.
//   WAIT   cool-down after a stop, a safety trip or an alert. Motor slack.
// A parent pushing the cradle, or touching the stop pad, always makes the motor go slack.

#include <Adafruit_LSM6DSOX.h>
#include <Arduino_LED_Matrix.h>
#include <EEPROM.h>
#include <OPAMP.h>
#include <WiFiS3.h>

#include "arduino_secrets.h"  // copy arduino_secrets.example.h to arduino_secrets.h and fill it in
#include "thalattu_logic.h"

using namespace thalattu;

// ---------- Wiring ----------
// Mic: electret into the R4's built-in op-amp (+ on A1, - on A2), amplified output on A3.
const int MIC_PIN = A3;
// Stop pad: touch module (e.g. TTP223 set to active-low) or a button to GND.
const int STOP_PIN = 2;
// BTS7960 motor driver. Enable LOW = outputs off = motor freewheels (slack).
const int MOTOR_RPWM = 5, MOTOR_LPWM = 6, MOTOR_EN = 7;
// Which gyro axis the cradle swings around (0=x, 1=y, 2=z). Find it with tools/compare_swings.py.
const int SWING_AXIS = 0;

// ---------- Tuning ----------
// shortcut: every number here is a starting guess; tune each one on the real cradle with a weighted doll.
const float MOVE_MIN = 0.15f;             // rad/s: smaller swings aren't "rocking"
const int CALM_CYCLES = 8;                // calm for this many swings = settled
const float PUMP_GAIN = 1.5f;             // swing amplitude controller gain
const float MAX_DUTY = 0.6f;              // never drive the motor above 60 %
const uint32_t UPSET_BEFORE_HELP_MS = 10000;   // let a parent respond first
const uint32_t GIVE_UP_MS = 5UL * 60 * 1000;   // still crying after 5 min of rocking: call a parent
const uint32_t WAIT_MS = 60UL * 1000;
const uint32_t ALERT_WAIT_MS = 10UL * 60 * 1000;

enum Mode { IDLE, WATCH, HELP, WAIT };

Adafruit_LSM6DSOX imu;
ArduinoLEDMatrix matrix;
CycleDetector swing;
Recorder recorder;
Loudness loudness;
Pattern best;

Mode mode = IDLE;
CryState cry = CALM;
float cryDb = 0;
uint32_t modeSinceMs = 0, upsetSinceMs = 0, waitMs = 0;
int calmCycles = 0;

// ---------- LED matrix faces (8 x 12) ----------
uint8_t face[8][12];
void showFace(CryState c, bool rocking) {
  memset(face, 0, sizeof face);
  face[2][3] = face[2][8] = 1;  // eyes
  if (c == CALM) { face[5][4] = face[5][7] = 1; face[6][5] = face[6][6] = 1; }        // smile
  else { face[6][4] = face[6][7] = 1; face[5][5] = face[5][6] = 1; }                  // frown
  if (c == CRYING) face[3][3] = face[4][3] = face[3][8] = face[4][8] = 1;             // tears
  if (rocking) face[0][0] = face[0][11] = 1;                                           // rocking marker
  matrix.renderBitmap(face, 8, 12);
}

// ---------- Motor ----------
void motorSlack() {
  digitalWrite(MOTOR_EN, LOW);
  analogWrite(MOTOR_RPWM, 0);
  analogWrite(MOTOR_LPWM, 0);
}

void motorDrive(float u) {  // u in -1..1
  int duty = (int)(fabsf(u) * MAX_DUTY * 255);
  digitalWrite(MOTOR_EN, HIGH);
  analogWrite(MOTOR_RPWM, u > 0 ? duty : 0);
  analogWrite(MOTOR_LPWM, u < 0 ? duty : 0);
}

// ---------- Sensing ----------
float micRms() {  // 128 back-to-back samples, DC removed
  static int s[128];
  long sum = 0;
  for (int i = 0; i < 128; i++) { s[i] = analogRead(MIC_PIN); sum += s[i]; }
  float mean = sum / 128.0f, acc = 0;
  for (int i = 0; i < 128; i++) { float d = s[i] - mean; acc += d * d; }
  return sqrtf(acc / 128);
}

float swingRate() {
  sensors_event_t accel, gyro, temp;
  imu.getEvent(&accel, &gyro, &temp);
  return SWING_AXIS == 0 ? gyro.gyro.x : SWING_AXIS == 1 ? gyro.gyro.y : gyro.gyro.z;
}

// ---------- Alert (ntfy.sh-style HTTPS POST) ----------
void sendAlert(const char* msg) {
  if (WiFi.status() != WL_CONNECTED) {
    WiFi.begin(SECRET_SSID, SECRET_PASS);
    for (int i = 0; i < 20 && WiFi.status() != WL_CONNECTED; i++) delay(500);
  }
  WiFiSSLClient client;
  if (WiFi.status() != WL_CONNECTED || !client.connect(ALERT_HOST, 443)) {
    Serial.println("alert: could not reach the network");
    return;
  }
  client.print(String("POST ") + ALERT_PATH + " HTTP/1.1\r\nHost: " + ALERT_HOST +
               "\r\nContent-Type: text/plain\r\nContent-Length: " + strlen(msg) +
               "\r\nConnection: close\r\n\r\n" + msg);
  delay(500);
  client.stop();
}

void enter(Mode m, uint32_t now) {
  if (m != HELP) motorSlack();
  mode = m;
  modeSinceMs = now;
  calmCycles = 0;
  if (m == WATCH) recorder.reset();
}

// ---------- Setup / loop ----------
void setup() {
  Serial.begin(115200);
  pinMode(STOP_PIN, INPUT_PULLUP);
  pinMode(MOTOR_EN, OUTPUT);
  motorSlack();
  matrix.begin();
  OPAMP.begin(OPAMP_SPEED_HIGHSPEED);
  analogReadResolution(14);
  if (!imu.begin_I2C(LSM6DS_I2CADDR_DEFAULT, &Wire1)) {  // Qwiic connector is Wire1 on the R4 WiFi
    Serial.println("IMU not found on Qwiic: motor stays off");
    while (true) { motorSlack(); delay(1000); }
  }
  EEPROM.get(0, best);
  Serial.println(best.valid() ? "learned pattern loaded" : "no pattern yet: rock the baby by hand to teach me");
}

void loop() {
  uint32_t now = millis();
  bool stopTouched = digitalRead(STOP_PIN) == LOW;

  cryDb = loudness.update(micRms());
  cry = classifyCry(cryDb);
  if (cry == CALM) upsetSinceMs = now;

  float rate = swingRate();
  bool cycleDone = swing.update(rate, now);
  if (cycleDone) calmCycles = (cry == CALM) ? calmCycles + 1 : 0;

  if (stopTouched && mode != WAIT) { enter(WAIT, now); waitMs = WAIT_MS; }

  switch (mode) {
    case IDLE:
      if (cycleDone && swing.amplitude > MOVE_MIN) {
        enter(WATCH, now);
        recorder.add(swing.amplitude, swing.period, cry);
      } else if (best.valid() && now - upsetSinceMs > UPSET_BEFORE_HELP_MS) {
        enter(HELP, now);
      }
      break;

    case WATCH:
      if (cycleDone) recorder.add(swing.amplitude, swing.period, cry);
      if (swing.stoppedFor(now, 3000)) {  // the parent stopped rocking: did we learn something better?
        Pattern p;
        if (recorder.toPattern(p, CALM_CYCLES) && better(p, best)) {
          best = p;
          EEPROM.put(0, best);
          Serial.print("learned a better swing: settled in ");
          Serial.print(best.settleSec);
          Serial.println(" s");
        }
        enter(IDLE, now);
      }
      break;

    case HELP: {
      float target = targetAmplitude(best, cry, calmCycles);
      float measured = swing.amplitude;
      if (target == 0) { enter(IDLE, now); break; }                       // wind-down finished
      if (measured > MAX_AMPLITUDE * 1.1f) { enter(WAIT, now); waitMs = WAIT_MS; break; }  // safety trip
      if (cycleDone && externalPush(measured, target)) { enter(WATCH, now); break; }       // a parent took over
      if (now - modeSinceMs > GIVE_UP_MS && cry == CRYING) {
        enter(WAIT, now);
        waitMs = ALERT_WAIT_MS;
        sendAlert("Thalattu: baby still crying after 5 minutes of rocking. Probably hungry or needs changing.");
        break;
      }
      motorDrive(motorCommand(rate, measured, target, PUMP_GAIN));
      break;
    }

    case WAIT:
      if (stopTouched) modeSinceMs = now;
      if (cycleDone && swing.amplitude > MOVE_MIN) { enter(WATCH, now); break; }  // parents can still teach
      if (now - modeSinceMs > waitMs) enter(IDLE, now);
      break;
  }

  static uint32_t lastPrint = 0;
  if (now - lastPrint > 500) {  // for calibration over USB serial
    lastPrint = now;
    showFace(cry, mode == HELP);
    const char* names[] = {"IDLE", "WATCH", "HELP", "WAIT"};
    Serial.print(names[mode]);
    Serial.print(" cry_dB=");
    Serial.print(cryDb, 1);
    Serial.print(" swing=");
    Serial.println(swing.amplitude, 2);
  }
}
