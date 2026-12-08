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
  // rms: microphone RMS in ADC counts. Returns dB above the noise floor.
  float update(float rms) {
    float db = 20.0f * log10f(rms + 1.0f);
    if (!init) { floorDb = db; init = true; }
    if (db < floorDb) floorDb = db;                 // quiet moment: follow down fast
    else floorDb += 0.0005f * (db - floorDb);       // follow up very slowly, so crying never becomes "the floor"
    return db - floorDb;
  }
};

// ---------- Swing ----------

// Splits the swing-axis gyro rate (rad/s) into full swing cycles.
// A cycle ends at each upward zero crossing; hysteresis ignores sensor noise when the cradle is still.
struct CycleDetector {
  static constexpr float HYST = 0.05f;  // rad/s
  int8_t sign = 0;
  bool started = false;
  float peak = 0;
  uint32_t lastCrossMs = 0;
  float period = 0;     // last completed cycle, seconds
  float amplitude = 0;  // last completed cycle, peak |rate| in rad/s

  // Returns true when a cycle just completed.
  bool update(float rate, uint32_t nowMs) {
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
  bool valid() const { return magic == MAGIC; }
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

  bool toPattern(Pattern& p, int calmCycles) const {
    if (n < 10) return false;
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

// Someone is pushing the cradle if it swings clearly harder than the motor is asking for.
inline bool externalPush(float measured, float target) { return measured > target * 1.4f + 0.15f; }

// Swing amplitude control by energy pumping: push along the swing when it's too small,
// against it when too big. Returns a motor command in -1..1.
inline float motorCommand(float rate, float amplitude, float target, float gain) {
  float u = gain * (target - amplitude);
  if (u > 1) u = 1;
  if (u < -1) u = -1;
  return rate >= 0 ? u : -u;
}

}  // namespace thalattu
