// Host tests for firmware/thalattu/thalattu_logic.h.  Run: make -C test
#include <assert.h>
#include <math.h>
#include <stdio.h>

#include "../firmware/thalattu/thalattu_logic.h"

using namespace thalattu;

static bool near(float a, float b, float tol) { return fabsf(a - b) <= tol; }

static void testClassify() {
  assert(classifyCry(2) == CALM);
  assert(classifyCry(10) == FUSSING);
  assert(classifyCry(20) == CRYING);
}

static void testLoudness() {
  Loudness l;
  for (int i = 0; i < 100; i++) l.update(10);           // quiet room
  float loud = l.update(10 * 31.6f);                    // ~30 dB louder
  assert(near(loud, 30, 1.5f));
  for (int i = 0; i < 600; i++) l.update(10 * 31.6f);   // 30 s of crying at 20 Hz
  assert(l.update(10 * 31.6f) > 20);                    // crying must not become the floor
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
}

// Parent rocks hard while crying, softer while fussing, then winds down from 0.8 to 0.1.
static Recorder demo() {
  static Recorder r;
  r.reset();
  for (int i = 0; i < 20; i++) r.add(1.2f, 1.0f, CRYING);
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

  assert(externalPush(1.5f, 0.6f) && !externalPush(0.7f, 0.6f));
  assert(motorCommand(0.3f, 0.2f, 0.8f, 2) > 0);    // too small: push along the swing
  assert(motorCommand(-0.3f, 0.2f, 0.8f, 2) < 0);
  assert(motorCommand(0.3f, 1.2f, 0.8f, 2) < 0);    // too big: brake
  assert(motorCommand(0.3f, 0.0f, 5.0f, 2) == 1);   // clamped
}

int main() {
  testClassify();
  testLoudness();
  testCycles();
  testLearning();
  testReplay();
  printf("all thalattu logic tests passed\n");
  return 0;
}
