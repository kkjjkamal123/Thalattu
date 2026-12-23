// Host tests for firmware/thalattu/thalattu_logic.h.  Run: make -C test
#include <assert.h>
#include <math.h>
#include <stdio.h>

#include <initializer_list>

#include "../firmware/thalattu/thalattu_logic.h"

using namespace thalattu;

static bool near(float a, float b, float tol) { return fabsf(a - b) <= tol; }

static void testClassify() {
  assert(classifyCry(2) == CALM);
  assert(classifyCry(10) == FUSSING);
  assert(classifyCry(20) == CRYING);
}

static void testLoudness() {
  for (int stepMs : {50, 5}) {                                 // whether loop() runs at 20 Hz or 200 Hz
    Loudness l;
    uint32_t ms = 0;
    for (; ms < 5000; ms += stepMs) l.update(10, ms);          // quiet room
    assert(near(l.update(10 * 31.6f, ms), 30, 1.5f));          // ~30 dB louder
    for (; ms < 35000; ms += stepMs) l.update(10 * 31.6f, ms);  // 30 s of crying
    assert(l.update(10 * 31.6f, ms) > 20);                     // crying must not become the floor
  }
}

static void testCryHold() {
  CryHold h;
  uint32_t ms = 0;
  for (; ms < 20000; ms += 10) {  // 1 s cries with 0.7 s breaths between them are one long cry
    CryState c = h.update(ms % 1700 < 1000 ? CRYING : CALM, ms);
    assert(c == CRYING);
  }
  for (; ms < 24000; ms += 10) h.update(CALM, ms);
  assert(h.state == CALM);
}

static void testSensorWatch() {
  SensorWatch w;
  float v[6] = {0, 0, 0, 0, 0, 9.8f};
  uint32_t ms = 1000;
  for (; ms < 2000; ms += 5) { v[5] = 9.8f + (ms / 10 % 3) * 0.001f; assert(w.alive(v, ms)); }  // still, but alive
  uint32_t froze = ms;
  while (w.alive(v, ms)) ms += 5;
  assert(ms - froze <= SensorWatch::FROZEN_MS + 5);
  assert(w.alive(v, ms + 18000));  // first look after a long Wi-Fi call: no verdict from one reading
}

static void testHold() {
  Hold h;
  assert(h.over(0));
  h.start(1000, 60000);
  assert(!h.over(60999) && h.over(61000));
  h.start(2000, 600000);
  h.start(3000, 60000);  // a short stop never cuts a long one short
  assert(!h.over(601999) && h.over(602000));
}

static void testCycles() {
  CycleDetector d;
  int cycles = 0;
  for (int ms = 0; ms <= 5000; ms += 10) {  // 1 Hz swing, peak 1.0 rad/s, sampled at 100 Hz
    if (d.update(sinf(2 * (float)M_PI * ms / 1000.0f), ms)) {
      cycles++;
      assert(near(d.period, 1.0f, 0.02f));
      assert(near(d.amplitude, 1.0f, 0.02f));
    }
  }
  assert(cycles == 3);  // crossings near 1,2,3,4 s; the first only starts timing

  CycleDetector still;  // sensor noise on a still cradle is not a swing
  for (int ms = 0; ms < 5000; ms += 10) assert(!still.update(((ms / 10) % 2 ? 0.02f : -0.02f), ms));
  assert(still.stoppedFor(5000, 3000));

  // The cradle rests for a minute, then swings again: the rest is not a swing, and the old strength is gone.
  d.update(0, 65000);
  assert(d.amplitude == 0);
  for (int ms = 0; ms <= 5000; ms += 10)
    if (d.update(sinf(2 * (float)M_PI * ms / 1000.0f), 65000 + ms)) assert(near(d.period, 1.0f, 0.02f));

  CycleDetector slow;  // a tall, ceiling-hung thottil: 3.2 s per swing
  cycles = 0;
  for (int ms = 0; ms <= 20000; ms += 10) cycles += slow.update(sinf(2 * (float)M_PI * ms / 3200.0f), ms);
  assert(cycles == 5);
}

// Parent rocks hard while crying, softer while fussing, then winds down from 0.8 to 0.1.
static Recorder demo() {
  static Recorder r;
  r.reset();
  for (int i = 0; i < 20; i++) r.add(i % 2 ? 1.3f : 1.1f, 1.0f, CRYING);  // no two pushes by hand are the same
  for (int i = 0; i < 10; i++) r.add(0.9f, 1.0f, FUSSING);
  for (int i = 0; i < 30; i++) r.add(0.8f - 0.7f * i / 29, 1.0f, CALM);
  return r;
}

static void testLearning() {
  Recorder r = demo();
  assert(r.settleIndex(5) == 30);
  Pattern p;
  assert(r.toPattern(p, 5));
  assert(p.valid() && near(p.period, 1.0f, 1e-4f) && near(p.settleSec, 30, 1e-3f));
  assert(near(p.ampFor[CRYING], 1.2f, 1e-4f) && near(p.ampFor[FUSSING], 0.9f, 1e-4f));
  assert(p.tailCycles == 30 && near(p.tail[0], 0.8f, 1e-3f) && near(p.tail[ENV_N - 1], 0.1f, 1e-3f));

  Recorder calm;  // baby never upset: nothing to learn
  calm.reset();
  for (int i = 0; i < 30; i++) calm.add(0.5f, 1.0f, CALM);
  Pattern q;
  assert(!calm.toPattern(q, 5));

  Recorder coast;  // cradle coasting to a stop after the motor let go: not a demonstration
  coast.reset();
  for (int i = 0; i < 20; i++) coast.add(1.0f - 0.04f * i, 1.0f, i < 4 ? CRYING : CALM);
  assert(!coast.toPattern(q, 5));

  Pattern torn = p;  // power cut while saving: right marker, garbage behind it
  torn.tailCycles = 65535;
  assert(!torn.valid() && better(p, torn));
  torn = p;
  torn.ampFor[CRYING] = NAN;
  assert(!torn.valid());

  Pattern faster = p;
  faster.settleSec = 20;
  assert(better(faster, p) && !better(p, faster) && better(p, Pattern()));
}

static void testReplay() {
  Pattern p;
  Recorder r = demo();
  assert(r.toPattern(p, 5));
  assert(near(targetAmplitude(p, CRYING, 0), 1.2f, 1e-4f));
  assert(near(targetAmplitude(p, FUSSING, 0), 0.9f, 1e-4f));
  assert(near(targetAmplitude(p, CALM, 0), 0.8f, 1e-3f));
  assert(targetAmplitude(p, CALM, 15) < 0.8f && targetAmplitude(p, CALM, 15) > 0.1f);
  assert(targetAmplitude(p, CALM, 30) == 0);  // wind-down finished

  p.ampFor[CRYING] = 5;  // never above the safety cap
  assert(targetAmplitude(p, CRYING, 0) == MAX_AMPLITUDE);

  assert(externalPush(1.5f, 1.0f, 0.6f) && !externalPush(0.7f, 0.6f, 0.6f));
  assert(!externalPush(1.1f, 1.2f, 0.4f));          // baby calmed, target dropped, cradle slowing down: no push
  assert(motorCommand(0.3f, 0.2f, 0.8f, 2) > 0);    // too small: push along the swing
  assert(motorCommand(-0.3f, 0.2f, 0.8f, 2) < 0);
  assert(motorCommand(0.3f, 1.2f, 0.8f, 2) < 0);    // too big: brake
  assert(motorCommand(0.01f, 1.2f, 0.8f, 2) > -0.01f);  // but let go as it slows: never hold it off-centre
  assert(motorCommand(0.3f, 0.0f, 5.0f, 2) == 1);   // clamped
}

int main() {
  testClassify();
  testLoudness();
  testCryHold();
  testSensorWatch();
  testHold();
  testCycles();
  testLearning();
  testReplay();
  printf("all thalattu logic tests passed\n");
  return 0;
}
