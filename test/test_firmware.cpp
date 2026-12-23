// Runs the real sketch (thalattu.ino) on a laptop against a fake board and a simulated cradle.
// Checks what matters to the baby: when the motor is on, and when it must be off.  Run: make -C test
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/wait.h>
#include <unistd.h>

#include <functional>
#include <string>

#include "../firmware/thalattu/thalattu_logic.h"

#define CHECK(x) do { if (!(x)) { printf("    line %d: %s\n", __LINE__, #x); exit(1); } } while (0)

// ---------- Simulated world ----------
static uint64_t us = 0;           // board clock
static float angle = 0, vel = 0;  // cradle: rad, rad/s
static float period = 2.4f;       // s
static float handForce = 0;       // a person pushing, rad/s^2
static bool blocked = false;      // cradle held still
static bool cable = true, frozen = false, stopPad = false;
static float cryLevel = 10;       // mic amplitude in ADC counts: 10 = quiet room
static int hangMs = 0;            // next IMU read hangs this long
static int en = 0, rpwm = 0, lpwm = 0;
static int alerts = 0;
static float maxVel = 0;
static uint64_t lastRefreshUs = 0, wdtUs = 0, enOffUs = 0;
static bool wdtReset = false;
static void (*timerCb)(void*) = nullptr;

static float motor() { return en ? (rpwm - lpwm) / 255.0f : 0; }

static void advance(uint64_t dtUs) {
  while (dtUs) {
    uint64_t step = dtUs < 1000 ? dtUs : 1000 - us % 1000 < dtUs ? 1000 - us % 1000 : dtUs;
    float dt = step / 1e6f, w = 2 * (float)M_PI / period;
    vel += (-w * w * angle - 0.08f * vel + 2.0f * motor() + handForce) * dt;
    angle += vel * dt;
    if (blocked) angle = vel = 0;
    maxVel = fmaxf(maxVel, fabsf(vel));
    uint64_t before = us;
    us += step;
    dtUs -= step;
    if (timerCb && us / 50000 != before / 50000) timerCb(nullptr);
    if (!en) enOffUs = us;
    if (wdtUs && us - lastRefreshUs > wdtUs) wdtReset = true;
  }
}

// ---------- Fake Arduino core and libraries ----------
#define LOW 0
#define HIGH 1
#define OUTPUT 1
#define INPUT_PULLUP 2
static const int A3 = 17;
static uint32_t millis() { return (uint32_t)(us / 1000); }
static void delay(uint32_t ms) { advance(ms * 1000ull); }
static void pinMode(int, int) {}
static int digitalRead(int) { return stopPad ? LOW : HIGH; }
static void digitalWrite(int pin, int v) { if (pin == 7) en = v; }
static void analogWrite(int pin, int v) { (pin == 5 ? rpwm : lpwm) = v; }
static void analogReadResolution(int) {}
static int analogRead(int) {
  static int n = 0;
  advance(21);
  float level = us / 1000 % 1700 < 1000 ? cryLevel : 10;  // babies breathe between cries
  return 8192 + (int)(level * (n++ % 2 ? 1 : -1));
}
struct String : std::string { using std::string::string; String(const std::string& s) : std::string(s) {} };
static String operator+(const String& a, size_t n) { return String((const std::string&)a + std::to_string(n)); }
static String operator+(const String& a, const char* b) { return String((const std::string&)a + b); }
struct { void begin(int) {} template <class... A> void print(A...) {} template <class... A> void println(A...) {} } Serial;

struct vec { float x, y, z; };
struct sensors_event_t { vec gyro, acceleration; };
#define LSM6DS_I2CADDR_DEFAULT 0x6A
struct { void beginTransmission(int) {} int endTransmission() { advance(100); return cable ? 0 : 2; } } Wire1;
struct Adafruit_LSM6DSOX {
  sensors_event_t live{}, unused{};
  template <class W> bool begin_I2C(int, W*) { return cable; }
  bool getEvent(sensors_event_t* a, sensors_event_t* g, sensors_event_t*) {
    advance(2000 + hangMs * 1000ull);
    hangMs = 0;
    if (cable && !frozen) live = {{vel, 0, 0}, {0, 0, 9.8f + (rand() % 7) * 0.001f}};
    *a = *g = live;
    return true;  // like the real library, even when the read failed
  }
};
struct ArduinoLEDMatrix { bool begin() { return true; } void renderBitmap(uint8_t (&)[8][12], int, int) {} };
struct {
  uint8_t mem[1024];
  template <class T> void get(int, T& t) { memcpy((void*)&t, mem, sizeof t); }
  template <class T> void put(int, const T& t) { memcpy(mem, (const void*)&t, sizeof t); }
} EEPROM;
#define OPAMP_SPEED_HIGHSPEED 1
struct { void begin(int) {} } OPAMP;
struct { bool begin(uint32_t ms) { wdtUs = ms * 1000ull; lastRefreshUs = us; return true; } void refresh() { lastRefreshUs = us; } } WDT;
typedef void timer_callback_args_t;
enum { TIMER_MODE_PERIODIC };
struct FspTimer {
  void (*cb)(void*) = nullptr;
  static int8_t get_available_timer(uint8_t& t) { t = 0; return 0; }
  bool begin(int, uint8_t, uint8_t, float, float, void (*f)(void*)) { cb = f; return true; }
  bool setup_overflow_irq() { return true; }
  bool open() { return true; }
  bool start() { timerCb = cb; return true; }
};
#define WL_CONNECTED 3
#define SECRET_SSID ""
#define SECRET_PASS ""
#define ALERT_HOST "host"
#define ALERT_PATH "/path"
struct { int s = 0; int status() { return s; } void begin(const char*, const char*) { advance(9000000); s = WL_CONNECTED; } } WiFi;
struct WiFiSSLClient {  // a slow network: connecting blocks for 9 s
  bool connect(const char*, int) { CHECK(!motor()); advance(9000000); return true; }
  void print(const String&) { alerts++; }
  void stop() {}
};

#include "sketch.inc"

// ---------- Helpers ----------
static const float QUIET = 10, FUSS = 40, CRY = 300;

// Runs the sketch for some seconds; `each` sees the world after every loop().
static void run(float seconds, std::function<void()> each = [] {}) {
  uint64_t end = us + (uint64_t)(seconds * 1e6);
  while (us < end) { loop(); each(); }
}
static void motorStaysOff() { CHECK(motor() == 0 && en == LOW); }

static void boot() {
  Pattern p;  // an aunt who rocks at 1.0 rad/s while the baby cries, 0.7 when fussing, then winds down
  p.magic = MAGIC;
  p.period = 2.4f;
  p.settleSec = 60;
  p.ampFor[FUSSING] = 0.7f;
  p.ampFor[CRYING] = 1.0f;
  p.tailCycles = 12;
  for (int i = 0; i < ENV_N; i++) p.tail[i] = 0.6f - 0.4f * i / (ENV_N - 1);
  EEPROM.put(0, p);
  setup();
}
static void bootAndHelp() {
  boot();
  run(65);
  cryLevel = CRY;
  run(30);
  CHECK(en == HIGH && maxVel > 0.5f);
}

// ---------- Scenarios ----------
static void helpsThenWindsDown() {
  for (float p : {1.2f, 2.4f, 3.2f}) if (!fork()) { period = p; bootAndHelp(); _exit(0); }
  int st;
  while (wait(&st) > 0) CHECK(st == 0);  // starts any cradle, short or ceiling-hung

  bootAndHelp();
  run(60);
  CHECK(maxVel < TRIP_AMPLITUDE);
  cryLevel = QUIET;
  bool drove = false;
  run(20, [&] { drove |= en == HIGH; });
  CHECK(drove);  // follows the wind-down instead of mistaking it for a push
  run(60);
  run(60, motorStaysOff);
  CHECK(alerts == 0 && !wdtReset);
}
static void waitsForTheParentFirst() {
  boot();
  cryLevel = CRY;
  run(59, motorStaysOff);  // after power-up
}
static void stopPadHolds() {
  bootAndHelp();
  stopPad = true;
  loop();
  motorStaysOff();
  run(0.3f);
  stopPad = false;
  run(59, motorStaysOff);  // the baby still cries and the cradle still coasts: stop means stop
}
static void cableOut() {
  bootAndHelp();
  cable = false;
  loop();
  motorStaysOff();
  cable = true;
  run(200, motorStaysOff);  // stays off until restarted
  CHECK(alerts == 1 && !wdtReset);
}
static void sensorFrozen() {
  bootAndHelp();
  frozen = true;
  run(0.3f);
  run(200, motorStaysOff);
  CHECK(alerts == 1);
}
static void noSensorAtBoot() {
  cable = false;
  boot();
  cryLevel = CRY;
  run(200, motorStaysOff);
}
static void cradleBlocked() {
  bootAndHelp();
  blocked = true;
  run(4.5f);
  motorStaysOff();
  blocked = false;
  run(9 * 60, motorStaysOff);
  CHECK(alerts == 1 && !wdtReset);
}
static void blockedFromTheStart() {
  boot();
  blocked = true;
  cryLevel = CRY;
  run(65, motorStaysOff);
  uint64_t longest = 0;
  run(60, [&] { longest = longest > us - enOffUs ? longest : us - enOffUs; });
  CHECK(longest > 1000000 && longest < 6500000);
  CHECK(alerts == 1);
}
static void givesUpAndCallsAParent() {
  bootAndHelp();
  cryLevel = FUSS;  // never settles, never screams
  run(5 * 60);
  motorStaysOff();
  CHECK(alerts == 1);
  run(9 * 60, motorStaysOff);
  CHECK(alerts == 1 && !wdtReset);  // the slow Wi-Fi call did not reset the board
}
static void easesOffWithoutStopping() {
  bootAndHelp();
  cryLevel = FUSS;  // target drops from 1.0 to 0.7 rad/s: slow down, do not brake to a standstill
  run(60);
  CHECK(en == HIGH && alerts == 0);
  CHECK(swing.amplitude > 0.5f && swing.amplitude < 0.8f);
}
static void overSwingTripsMidSwing() {
  bootAndHelp();
  while (fabsf(angle) > 0.02f) loop();
  vel = vel > 0 ? 1.8f : -1.8f;  // a hard knock
  loop();
  motorStaysOff();
  run(55, motorStaysOff);
}
static void parentTakesOver() {
  bootAndHelp();
  cryLevel = FUSS;
  run(20);
  for (int i = 0; i < 20 && en; i++) run(1, [] { handForce = vel > 0 ? 1.2f : -1.2f; });
  motorStaysOff();
  run(20, [] { handForce = vel > 0 ? 0.3f : -0.3f; motorStaysOff(); });
  handForce = 0;
  blocked = true;           // parent stops the cradle and lifts the crying baby out
  run(12, motorStaysOff);
}
static void loopHangCutsTheMotor() {
  bootAndHelp();
  while (!motor()) loop();
  hangMs = 3000;
  uint64_t t = us;
  loop();
  CHECK(enOffUs > t + 2000000);  // still off at the end of the hang: the motor was cut
  CHECK(wdtReset);               // and the watchdog reset the board
}
static void tornPatternIsIgnored() {
  Pattern p;
  p.magic = MAGIC;
  p.settleSec = 60;
  p.ampFor[CRYING] = 1;
  p.tailCycles = 65535;
  EEPROM.put(0, p);
  setup();
  cryLevel = CRY;
  run(120, motorStaysOff);
}
static void learnsFromAPersonOnly() {
  setup();
  run(65);
  cryLevel = CRY;
  run(40, [] { handForce = vel > 0 ? 0.6f : -0.6f; motorStaysOff(); });
  cryLevel = QUIET;
  run(30, [] { handForce = vel > 0 ? 0.2f : -0.2f; motorStaysOff(); });
  handForce = 0;
  run(120);
  CHECK(best.valid());
  CHECK(best.settleSec > 25 && best.settleSec < 50 && best.period > 2.3f && best.period < 2.5f);
}

int main() {
  struct { const char* name; void (*fn)(); } tests[] = {
      {"helps, then winds down", helpsThenWindsDown},
      {"waits after power-up", waitsForTheParentFirst},
      {"stop pad keeps the motor off", stopPadHolds},
      {"sensor cable pulled", cableOut},
      {"sensor frozen", sensorFrozen},
      {"no sensor at power-up", noSensorAtBoot},
      {"cradle blocked while rocking", cradleBlocked},
      {"cradle blocked from the start", blockedFromTheStart},
      {"gives up and calls a parent", givesUpAndCallsAParent},
      {"eases off without stopping", easesOffWithoutStopping},
      {"over-swing trips mid-swing", overSwingTripsMidSwing},
      {"parent takes over", parentTakesOver},
      {"loop hang cuts the motor", loopHangCutsTheMotor},
      {"torn pattern is ignored", tornPatternIsIgnored},
      {"learns from a person", learnsFromAPersonOnly},
  };
  int failed = 0;
  for (auto& t : tests) {  // each in its own process, so every scenario starts from a fresh power-up
    fflush(stdout);
    if (!fork()) { t.fn(); exit(0); }
    int st;
    wait(&st);
    printf("  %s  %s\n", st ? "FAIL" : "ok  ", t.name);
    failed += st != 0;
  }
  printf(failed ? "%d firmware scenarios FAILED\n" : "all thalattu firmware scenarios passed\n", failed);
  return failed != 0;
}
