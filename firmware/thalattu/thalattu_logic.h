// Thalattu core logic: no Arduino dependencies, so it is unit-tested on a laptop (see test/).
#pragma once
#include <math.h>
#include <stdint.h>

namespace thalattu {

// ---------- Crying ----------

enum CryState : uint8_t { CALM = 0, FUSSING = 1, CRYING = 2 };

// shortcut: thresholds are guesses until measured with real cry recordings; calibrate on the cradle.
const float FUSS_DB = 8.0f;
const float CRY_DB = 16.0f;

inline CryState classifyCry(float dbAboveFloor) {
  if (dbAboveFloor >= CRY_DB) return CRYING;
  if (dbAboveFloor >= FUSS_DB) return FUSSING;
  return CALM;
}

// Tracks the room's noise floor so loudness is measured relative to this room, not an absolute level.
struct Loudness {
  float floorDb = 0;
  bool init = false;
  uint32_t lastMs = 0;
  // rms: microphone RMS in ADC counts. Returns dB above the noise floor.
  float update(float rms, uint32_t nowMs) {
    float db = 20.0f * log10f(rms + 1.0f);
    if (!init) { floorDb = db; init = true; }
    float follow = fminf(1.0f, (nowMs - lastMs) / 1000.0f * 0.01f);  // 1 % per second, whatever the loop rate
    lastMs = nowMs;
    if (db < floorDb) floorDb = db;                 // quiet moment: follow down fast
    else floorDb += follow * (db - floorDb);        // follow up very slowly, so crying never becomes "the floor"
    return db - floorDb;
  }
};

// Crying comes in bursts with breaths between them: a pause this short is still the same cry.
const uint32_t BREATH_MS = 3000;

struct CryHold {
  CryState state = CALM;
  uint32_t heardMs = 0;
  CryState update(CryState heard, uint32_t nowMs) {
    if (heard >= state || nowMs - heardMs > BREATH_MS) { state = heard; heardMs = nowMs; }
    return state;
  }
};

// ---------- Swing ----------

// No full swing for this long means the cradle stopped. A 2.5 m ceiling-hung thottil swings in about 3.2 s.
const uint32_t SWING_STOP_MS = 4000;

// The gyro is what keeps the motor safe, so a dead one must be noticed. A live accelerometer + gyro always
// shows some noise; six readings that never change mean the sensor lost power or stopped measuring.
struct SensorWatch {
  static constexpr uint32_t FROZEN_MS = 250;
  float last[6] = {0};
  uint32_t changedMs = 0, readMs = 0;
  bool alive(const float (&v)[6], uint32_t nowMs) {
    if (nowMs - readMs > FROZEN_MS) changedMs = nowMs;  // nobody was reading (a slow Wi-Fi call): start over
    readMs = nowMs;
    for (int i = 0; i < 6; i++) {
      if (v[i] != last[i]) changedMs = nowMs;
      last[i] = v[i];
    }
    return nowMs - changedMs <= FROZEN_MS;
  }
};

// Splits the swing-axis gyro rate (rad/s) into full swing cycles.
// A cycle ends at each upward zero crossing; hysteresis ignores sensor noise when the cradle is still.
struct CycleDetector {
  static constexpr float HYST = 0.05f;  // rad/s
  int8_t sign = 0;
  bool started = false;
  float peak = 0;
  uint32_t lastCrossMs = 0;
  float period = 0;     // last completed cycle, seconds
  float amplitude = 0;  // last completed cycle, peak |rate| in rad/s; 0 once the cradle stops
  float previous = 0;   // amplitude of the cycle before that

  // Returns true when a cycle just completed.
  bool update(float rate, uint32_t nowMs) {
    if (started && stoppedFor(nowMs, SWING_STOP_MS)) reset();  // the pause is not part of a swing
    float a = fabsf(rate);
    if (a > peak) peak = a;
    if (rate < -HYST) { sign = -1; return false; }
    if (rate <= HYST) return false;
    bool crossed = (sign == -1);
    sign = 1;
    if (!crossed) return false;
    bool done = started;
    if (started) {
      period = (nowMs - lastCrossMs) / 1000.0f;
      previous = amplitude;
      amplitude = peak;
    }
    started = true;
    lastCrossMs = nowMs;
    peak = 0;
    return done;
  }

  bool stoppedFor(uint32_t nowMs, uint32_t ms) const { return !started || nowMs - lastCrossMs > ms; }
  void reset() { *this = CycleDetector(); }
};

// ---------- Learning from the parent ----------

const int ENV_N = 32;         // points in the stored wind-down curve
const int MAX_CYCLES = 240;   // ~4 minutes of rocking at ~1 s per swing
const uint32_t MAGIC = 0x54484C31;  // "THL1": marks a valid pattern in flash

// What the cradle learns from one good demonstration by a parent.
struct Pattern {
  uint32_t magic = 0;
  float period = 0;          // the parent's mean swing period, s
  float settleSec = -1;      // how long the baby took to settle; lower is better
  float ampFor[3] = {0, 0, 0};  // how hard the parent rocked while the baby was calm / fussing / crying (peak rad/s)
  uint16_t tailCycles = 0;   // length of the wind-down after the baby settled
  float tail[ENV_N] = {0};   // the wind-down curve, resampled
  // Range checks too: a power cut while saving can leave the marker in front of garbage.
  bool valid() const {
    if (magic != MAGIC || !(settleSec >= 0) || tailCycles < 1 || tailCycles > MAX_CYCLES) return false;
    for (float a : ampFor) if (!(a >= 0 && a < 40)) return false;  // the gyro tops out at 35 rad/s
    for (float a : tail) if (!(a >= 0 && a < 40)) return false;
    return true;
  }
};

// Records one session of a parent rocking: swing strength and crying, one entry per swing.
struct Recorder {
  float amp[MAX_CYCLES];
  uint8_t cry[MAX_CYCLES];
  float periodSum = 0;
  int n = 0;

  void reset() { n = 0; periodSum = 0; }
  void add(float amplitude, float period, CryState c) {
    if (n >= MAX_CYCLES) return;
    amp[n] = amplitude;
    cry[n] = c;
    periodSum += period;
    n++;
  }

  // Index of the swing where the baby went calm and stayed calm for calmCycles swings,
  // or -1 if the baby was never upset (nothing to learn) or never settled.
  int settleIndex(int calmCycles) const {
    bool wasUpset = false;
    for (int i = 0; i + calmCycles <= n; i++) {
      if (cry[i] != CALM) { wasUpset = true; continue; }
      if (!wasUpset) continue;
      bool stays = true;
      for (int j = i; j < i + calmCycles; j++) if (cry[j] != CALM) { stays = false; break; }
      if (stays) return i;
    }
    return -1;
  }

  // A cradle coasting to a stop only ever swings less; a swing that grew means a person was rocking it.
  bool pushedByHand() const {
    for (int i = 1; i < n; i++) if (amp[i] > amp[i - 1] + 0.02f) return true;
    return false;
  }

  bool toPattern(Pattern& p, int calmCycles) const {
    if (n < 10 || !pushedByHand()) return false;
    int s = settleIndex(calmCycles);
    if (s < 0) return false;
    p = Pattern();
    p.magic = MAGIC;
    p.period = periodSum / n;
    p.settleSec = s * p.period;
    float sum[3] = {0, 0, 0};
    int cnt[3] = {0, 0, 0};
    for (int i = 0; i < s; i++) { sum[cry[i]] += amp[i]; cnt[cry[i]]++; }
    for (int k = 0; k < 3; k++) p.ampFor[k] = cnt[k] ? sum[k] / cnt[k] : 0;
    p.tailCycles = (uint16_t)(n - s);
    for (int k = 0; k < ENV_N; k++) {  // resample amp[s..n) to ENV_N points
      float pos = s + (float)k * (p.tailCycles - 1) / (ENV_N - 1);
      int i = (int)pos;
      float f = pos - i;
      p.tail[k] = (i + 1 < n) ? amp[i] * (1 - f) + amp[i + 1] * f : amp[n - 1];
    }
    return true;
  }
};

// The new pattern replaces the stored one only if the baby settled faster with it.
// shortcut: keeps one best pattern forever; if the baby's preference changes, keep the top few and age them out.
inline bool better(const Pattern& candidate, const Pattern& stored) {
  return candidate.valid() && (!stored.valid() || candidate.settleSec < stored.settleSec);
}

// ---------- Rocking on its own ----------

// shortcut: a guess for a ~±15° swing; measure the real cradle and lower it if anything feels strong.
const float MAX_AMPLITUDE = 1.5f;  // peak swing rate, rad/s

// How hard to rock right now, copying the parent: their crying/fussing strength while the baby is upset,
// then their wind-down once the baby is calm. Returns 0 when the wind-down is finished.
inline float targetAmplitude(const Pattern& p, CryState cry, int calmCyclesSoFar) {
  float t;
  if (cry == CRYING) t = p.ampFor[CRYING] > 0 ? p.ampFor[CRYING] : p.ampFor[FUSSING];
  else if (cry == FUSSING) t = p.ampFor[FUSSING] > 0 ? p.ampFor[FUSSING] : p.ampFor[CRYING];
  else {
    if (p.tailCycles == 0 || calmCyclesSoFar >= p.tailCycles) return 0;
    float pos = (float)calmCyclesSoFar / p.tailCycles * (ENV_N - 1);
    int i = (int)pos;
    float f = pos - i;
    t = (i + 1 < ENV_N) ? p.tail[i] * (1 - f) + p.tail[i + 1] * f : p.tail[ENV_N - 1];
  }
  return t > MAX_AMPLITUDE ? MAX_AMPLITUDE : t;
}

// Above this the motor lets go at once.
const float TRIP_AMPLITUDE = MAX_AMPLITUDE * 1.1f;

// Someone is pushing the cradle if it swings clearly harder than the motor is asking for, and still growing.
// (Shrinking is just the cradle slowing down after the target dropped.)
inline bool externalPush(float measured, float previous, float target) {
  return measured > target * 1.4f + 0.15f && measured > previous;
}

// Keeps the motor off for a while after a stop, a safety trip or an alert, whatever the cradle does meanwhile.
struct Hold {
  uint32_t sinceMs = 0, ms = 0;
  bool over(uint32_t nowMs) const { return nowMs - sinceMs >= ms; }
  void start(uint32_t nowMs, uint32_t forMs) {  // never shortens a hold that is already running
    if (over(nowMs) || nowMs - sinceMs + forMs > ms) { sinceMs = nowMs; ms = forMs; }
  }
};

// Swing amplitude control by energy pumping: push along the swing when it's too small,
// against it when too big. Returns a motor command in -1..1.
inline float motorCommand(float rate, float amplitude, float target, float gain) {
  float u = gain * (target - amplitude);
  if (u > 1) u = 1;
  if (u < -1) u = -1;
  if (u < 0) u *= fminf(1.0f, fabsf(rate) / amplitude);  // brake softer as it slows, never hold it off-centre
  return rate >= 0 ? u : -u;
}

}  // namespace thalattu
