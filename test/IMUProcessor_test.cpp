#define DOCTEST_CONFIG_IMPLEMENT_WITH_MAIN
#include "doctest.h"
#include "IMUProcessor.h"

static constexpr float DT = 0.02f;  // 50 Hz nominal

// Returns a processor calibrated at rest (gravity on Z, no motion) with
// the requested alpha and exponential-curve settings. Used by tests that
// need to compare two processors with one config knob varied.
static IMUProcessor buildCalibratedAtRest(float alpha, bool useExponential) {
  IMUProcessor::Config cfg;
  cfg.alpha = alpha;
  cfg.useExponential = useExponential;
  IMUProcessor p(cfg);
  IMUProcessor::IMUSample level{0, 0, 1, 0, 0, 0};
  for (int i = 0; i < 50; i++) p.addCalibrationSample(level);
  p.finalizeCalibration();
  return p;
}

TEST_CASE("change detection: identical repeated samples don't re-emit") {
  IMUProcessor processor;
  processor.finalizeCalibration();

  IMUProcessor::IMUSample s{0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f};

  IMUProcessor::MIDIOutput first = processor.convertIMUSampleToMIDIOutput(s, DT);
  CHECK(first.changed == true);  // first call is always "changed" (primes the cache)

  IMUProcessor::MIDIOutput second = processor.convertIMUSampleToMIDIOutput(s, DT);
  CHECK(second.changed == false);
}

TEST_CASE("calibrate: bias is averaged from supplied samples and subtracted on conversion") {
  IMUProcessor processor;

  // Constant offset: every sample reports the same non-zero accel.
  // After calibration, the bias should equal that offset, so converting
  // the same sample yields a near-zero (centered) tilt.
  IMUProcessor::IMUSample biased{0.3f, -0.2f, 1.0f, 0, 0, 0.5f};
  for (int i = 0; i < 50; i++) {
    processor.addCalibrationSample(biased);
  }
  processor.finalizeCalibration();

  // Seeding the EWMA filter with the bias is what makes this first-call test
  // land exactly on center — without seeding the filter would still be ramping
  // up from zero and ccX/ccY would be off-center.
  IMUProcessor::MIDIOutput out = processor.convertIMUSampleToMIDIOutput(biased, DT);
  CHECK(out.ccX == 64);
  CHECK(out.ccY == 64);
}

TEST_CASE("post-calibration sample → MIDI CC mapping") {
  // Linear config: bypass EWMA smoothing and exponential curve so each
  // subcase tests the raw mapping math from a single sample.
  IMUProcessor::Config cfg;
  cfg.alpha = 1.0f;
  cfg.useExponential = false;
  IMUProcessor processor(cfg);

  // Calibrate at rest (level glove, gravity on Z only).
  IMUProcessor::IMUSample level{0.0f, 0.0f, 1.0f, 0, 0, 0};
  for (int i = 0; i < 50; i++) {
    processor.addCalibrationSample(level);
  }
  processor.finalizeCalibration();

  SUBCASE("tilt right → ccX above center, ccY unchanged") {
    IMUProcessor::MIDIOutput out = processor.convertIMUSampleToMIDIOutput({0.5f, 0.0f, 1.0f, 0, 0, 0}, DT);
    CHECK(out.ccX > 64);
    CHECK(out.ccY == 64);
  }

  SUBCASE("0.5g tilt right pins ccX to the exact mapped value") {
    // tiltX = 0.5 / maxTilt(0.707) ≈ 0.70721
    // remap [-1,1] → [0,127] with half-up rounding:
    //   (int)((0.70721 + 1) / 2 * 127 + 0.5) = (int)108.908 = 108
    IMUProcessor::MIDIOutput out = processor.convertIMUSampleToMIDIOutput({0.5f, 0.0f, 1.0f, 0, 0, 0}, DT);
    CHECK(out.ccX == 108);
    CHECK(out.ccY == 64);
    CHECK(out.ccZ == 64);
  }

  SUBCASE("tilt left → ccX below center") {
    IMUProcessor::MIDIOutput out = processor.convertIMUSampleToMIDIOutput({-0.5f, 0.0f, 1.0f, 0, 0, 0}, DT);
    CHECK(out.ccX < 64);
  }

  SUBCASE("-0.5g tilt left pins ccX to the exact mapped value") {
    // Symmetric input to the +0.5g case, but not a symmetric output:
    // tiltX = -0.5 / maxTilt(0.707) ≈ -0.70721
    //   (int)((-0.70721 + 1) / 2 * 127 + 0.5) = (int)19.092 = 19
    // The +0.5g case lands on 108 (44 above 64); this one on 19
    // (45 below). The off-by-one is inherent — [0,127] has 128 slots
    // around a 64 center, so the half below center is one wider.
    IMUProcessor::MIDIOutput out = processor.convertIMUSampleToMIDIOutput({-0.5f, 0.0f, 1.0f, 0, 0, 0}, DT);
    CHECK(out.ccX == 19);
    CHECK(out.ccY == 64);
    CHECK(out.ccZ == 64);
  }

  SUBCASE("tilt forward → ccY above center") {
    IMUProcessor::MIDIOutput out = processor.convertIMUSampleToMIDIOutput({0.0f, 0.4f, 1.0f, 0, 0, 0}, DT);
    CHECK(out.ccY > 64);
  }

  SUBCASE("tilt back → ccY below center") {
    IMUProcessor::MIDIOutput out = processor.convertIMUSampleToMIDIOutput({0.0f, -0.4f, 1.0f, 0, 0, 0}, DT);
    CHECK(out.ccY < 64);
  }

  SUBCASE("0.4g tilt forward pins ccY to the exact mapped value") {
    // tiltY = 0.4 / maxTilt(0.707) ≈ 0.56577
    //   (int)((0.56577 + 1) / 2 * 127 + 0.5) = (int)99.927 = 99
    IMUProcessor::MIDIOutput out = processor.convertIMUSampleToMIDIOutput({0.0f, 0.4f, 1.0f, 0, 0, 0}, DT);
    CHECK(out.ccX == 64);
    CHECK(out.ccY == 99);
    CHECK(out.ccZ == 64);
  }

  SUBCASE("-0.4g tilt back pins ccY to the exact mapped value") {
    // tiltY = -0.4 / maxTilt(0.707) ≈ -0.56577
    //   (int)((-0.56577 + 1) / 2 * 127 + 0.5) = (int)28.074 = 28
    // Same off-by-one asymmetry as the X case: 99 + 28 = 127, not 128.
    IMUProcessor::MIDIOutput out = processor.convertIMUSampleToMIDIOutput({0.0f, -0.4f, 1.0f, 0, 0, 0}, DT);
    CHECK(out.ccX == 64);
    CHECK(out.ccY == 28);
    CHECK(out.ccZ == 64);
  }

  SUBCASE("tilt beyond maxTilt clamps to MIDI extremes") {
    IMUProcessor::MIDIOutput high = processor.convertIMUSampleToMIDIOutput({2.0f, 0.0f, 1.0f, 0, 0, 0}, DT);
    CHECK(high.ccX == 127);

    IMUProcessor::MIDIOutput low = processor.convertIMUSampleToMIDIOutput({-2.0f, 0.0f, 1.0f, 0, 0, 0}, DT);
    CHECK(low.ccX == 0);
  }

  SUBCASE("dead zone snaps tiny tilts to center") {
    IMUProcessor::MIDIOutput out = processor.convertIMUSampleToMIDIOutput({0.02f, 0.02f, 1.0f, 0, 0, 0}, DT);
    CHECK(out.ccX == 64);
    CHECK(out.ccY == 64);
  }

  SUBCASE("yaw integrates gyro Z over time into ccZ") {
    // dtSeconds=0.02, yawRange=45; ~50 steps of gz=20 accumulate to ~20°
    // → tiltZ ≈ 0.44 → ccZ comfortably above center.
    IMUProcessor::MIDIOutput out;
    for (int i = 0; i < 50; i++) {
      out = processor.convertIMUSampleToMIDIOutput({0.0f, 0.0f, 1.0f, 0, 0, 20.0f}, DT);
    }
    CHECK(out.ccZ > 64);
  }
}

TEST_CASE("exponential curve compresses sensitivity near center") {
  // Same input, same calibration, only the curve flag differs. Exponential
  // should pull mid-range tilts closer to center than linear does.
  IMUProcessor linProc = buildCalibratedAtRest(1.0f, false);
  IMUProcessor expProc = buildCalibratedAtRest(1.0f, true);

  IMUProcessor::MIDIOutput lin = linProc.convertIMUSampleToMIDIOutput({0.35f, 0, 1, 0, 0, 0}, DT);
  IMUProcessor::MIDIOutput exp = expProc.convertIMUSampleToMIDIOutput({0.35f, 0, 1, 0, 0, 0}, DT);

  CHECK(exp.ccX > 64);          // still above center
  CHECK(exp.ccX < lin.ccX);     // but less aggressive than linear
}

TEST_CASE("EWMA smoothing mutes the first-sample response") {
  // Calibrate both processors at rest, then send the same step input.
  // The smoothed one should lag — its first-call CC sits between center
  // and the unsmoothed result.
  IMUProcessor smProc = buildCalibratedAtRest(0.2f, false);
  IMUProcessor rawProc = buildCalibratedAtRest(1.0f, false);

  IMUProcessor::MIDIOutput sm = smProc.convertIMUSampleToMIDIOutput({0.5f, 0, 1, 0, 0, 0}, DT);
  IMUProcessor::MIDIOutput raw = rawProc.convertIMUSampleToMIDIOutput({0.5f, 0, 1, 0, 0, 0}, DT);

  CHECK(sm.ccX > 64);
  CHECK(sm.ccX < raw.ccX);
}

TEST_CASE("yaw decays toward center when gyro input stops") {
  IMUProcessor::Config cfg;
  cfg.alpha = 1.0f;
  cfg.useExponential = false;
  cfg.yawDecay = 0.9f;  // visible per-step decay so the test runs quickly
  IMUProcessor processor(cfg);

  IMUProcessor::IMUSample level{0, 0, 1, 0, 0, 0};
  for (int i = 0; i < 50; i++) processor.addCalibrationSample(level);
  processor.finalizeCalibration();

  // Spin yaw up.
  IMUProcessor::MIDIOutput spun;
  for (int i = 0; i < 40; i++) {
    spun = processor.convertIMUSampleToMIDIOutput({0, 0, 1, 0, 0, 50.0f}, DT);
  }
  CHECK(spun.ccZ > 64);

  // Drop input; yaw should leak back to center.
  IMUProcessor::MIDIOutput decayed;
  for (int i = 0; i < 200; i++) {
    decayed = processor.convertIMUSampleToMIDIOutput({0, 0, 1, 0, 0, 0.0f}, DT);
  }
  CHECK(decayed.ccZ < spun.ccZ);
  CHECK(decayed.ccZ == 64);
}

TEST_CASE("yaw integration pins ccZ to the exact mapped value") {
  // Run the integration with no decay so the math is exact, then check
  // the resulting MIDI CC against the analytical result.
  IMUProcessor::Config cfg;
  cfg.alpha = 1.0f;
  cfg.useExponential = false;
  cfg.yawDecay = 1.0f;  // no leak — accumulation is exact
  IMUProcessor processor(cfg);
  processor.finalizeCalibration();  // no samples added → bias = 0

  // 5 steps of gz=100 deg/s at dt=0.02 → yawAngle = 5 * 100 * 0.02 = 10°
  // tiltZ = 10 / yawRange(45) ≈ 0.22222
  //   (int)((0.22222 + 1) / 2 * 127 + 0.5) = (int)78.111 = 78
  IMUProcessor::MIDIOutput out;
  for (int i = 0; i < 5; i++) {
    out = processor.convertIMUSampleToMIDIOutput({0, 0, 1, 0, 0, 100.0f}, 0.02f);
  }
  CHECK(out.ccX == 64);
  CHECK(out.ccY == 64);
  CHECK(out.ccZ == 78);
}

TEST_CASE("flick: sharp Z impulse triggers Flick exactly once") {
  // alpha=1 makes the EWMA absorb a sample fully on the next call, so the
  // residual = s.az - prev_azFiltered_ is exactly the per-frame change in
  // az — easiest case to reason about analytically. Calibration at rest
  // parks azFiltered_ at +1g (the "level" sample).
  IMUProcessor p = buildCalibratedAtRest(1.0f, false);

  // s.az jumps from rest (~+1g) to +3g → residual = +2g, past threshold (1.5).
  IMUProcessor::MIDIOutput first = p.convertIMUSampleToMIDIOutput({0, 0, 3.0f, 0, 0, 0}, DT);
  CHECK(first.gesture == IMUProcessor::Gesture::Flick);

  // Same sample next frame: filter is now at 3.0, residual = 0. Even if it
  // weren't, rearm hasn't completed so the detector would still be disarmed.
  IMUProcessor::MIDIOutput second = p.convertIMUSampleToMIDIOutput({0, 0, 3.0f, 0, 0, 0}, DT);
  CHECK(second.gesture == IMUProcessor::Gesture::None);
}

TEST_CASE("flick: slow Z drift produces no false trigger") {
  IMUProcessor p = buildCalibratedAtRest(0.2f, false);

  // Ramp az at 0.005g/step over 200 steps. With alpha=0.2 the steady-state
  // EWMA lag is ~r/alpha = 0.025g — well below flickThreshold (1.5).
  for (int i = 0; i < 200; i++) {
    float target = 1.0f + i * 0.005f;
    IMUProcessor::MIDIOutput out = p.convertIMUSampleToMIDIOutput({0, 0, target, 0, 0, 0}, DT);
    CHECK(out.gesture == IMUProcessor::Gesture::None);
  }
}

TEST_CASE("flick: negative Z residual (lift away from palm-out) is ignored") {
  IMUProcessor p = buildCalibratedAtRest(1.0f, false);

  IMUProcessor::MIDIOutput hit = p.convertIMUSampleToMIDIOutput({0, 0, 3.0f, 0, 0, 0}, DT);
  REQUIRE(hit.gesture == IMUProcessor::Gesture::Flick);

  // Big negative swing — what the impact-bounce or a deliberate lift in
  // the opposite Z direction looks like. The detector only watches the
  // positive direction, so this must be silent regardless of rearm state.
  IMUProcessor::MIDIOutput rebound = p.convertIMUSampleToMIDIOutput({0, 0, -1.0f, 0, 0, 0}, DT);
  CHECK(rebound.gesture == IMUProcessor::Gesture::None);
}

TEST_CASE("flick: two Z smacks with the residual settling between both fire") {
  // Toggle semantics: each successful smack produces a Flick event.
  // Main.ino turns alternating events into note-on / note-off.
  IMUProcessor::Config cfg;
  cfg.alpha = 1.0f;
  cfg.useExponential = false;
  cfg.flickRearmSeconds = 0.05f;  // short so the test rearms in a few frames
  IMUProcessor p(cfg);
  IMUProcessor::IMUSample level{0, 0, 1, 0, 0, 0};
  for (int i = 0; i < 50; i++) p.addCalibrationSample(level);
  p.finalizeCalibration();

  IMUProcessor::MIDIOutput first = p.convertIMUSampleToMIDIOutput({0, 0, 3.0f, 0, 0, 0}, DT);
  REQUIRE(first.gesture == IMUProcessor::Gesture::Flick);

  // Hold at rest so the residual quiets and the detector re-arms.
  for (int i = 0; i < 5; i++) {
    p.convertIMUSampleToMIDIOutput({0, 0, 1.0f, 0, 0, 0}, DT);
  }

  IMUProcessor::MIDIOutput second = p.convertIMUSampleToMIDIOutput({0, 0, 3.0f, 0, 0, 0}, DT);
  CHECK(second.gesture == IMUProcessor::Gesture::Flick);
}

TEST_CASE("flick: rebound spike after a Z smack does not re-fire") {
  // Real-world double-bump on Z: smack accel (positive residual fires),
  // then impact rebound bounces the hand the opposite way (negative
  // residual), then the hand snaps back to rest — that snap is the decel
  // of the bounce and produces a second positive spike. The detector must
  // stay disarmed because the residual hasn't been quiet.
  IMUProcessor p = buildCalibratedAtRest(1.0f, false);

  IMUProcessor::MIDIOutput fire = p.convertIMUSampleToMIDIOutput({0, 0, 3.0f, 0, 0, 0}, DT);
  REQUIRE(fire.gesture == IMUProcessor::Gesture::Flick);

  // Bounce: filter is at 3.0, sample drops, residual goes very negative.
  IMUProcessor::MIDIOutput back = p.convertIMUSampleToMIDIOutput({0, 0, 0.5f, 0, 0, 0}, DT);
  CHECK(back.gesture == IMUProcessor::Gesture::None);

  // Snap-to-rest: filter is now at 0.5, sample jumps up to 2.5g, residual
  // is +2.0 — would fire if armed, but the rearm timer never accumulated.
  IMUProcessor::MIDIOutput rebound = p.convertIMUSampleToMIDIOutput({0, 0, 2.5f, 0, 0, 0}, DT);
  CHECK(rebound.gesture == IMUProcessor::Gesture::None);
}

TEST_CASE("yaw integration scales with dt") {
  // Same gyro reading, double the dt → double the accumulated angle.
  IMUProcessor::Config cfg;
  cfg.useExponential = false;
  cfg.yawDecay = 1.0f;  // no leak so the comparison is clean
  cfg.deadZone = 0.0f;  // don't snap small angles back to center
  IMUProcessor slow(cfg), fast(cfg);
  slow.finalizeCalibration();
  fast.finalizeCalibration();

  IMUProcessor::MIDIOutput a, b;
  for (int i = 0; i < 60; i++) {
    a = slow.convertIMUSampleToMIDIOutput({0, 0, 1, 0, 0, 30.0f}, 0.01f);
    b = fast.convertIMUSampleToMIDIOutput({0, 0, 1, 0, 0, 30.0f}, 0.02f);
  }
  CHECK(a.ccZ > 64);
  CHECK(b.ccZ > a.ccZ);
}
