#define DOCTEST_CONFIG_IMPLEMENT_WITH_MAIN
#include "doctest.h"
#include "IMUProcessor.h"

static constexpr float DT = 0.02f;  // 50 Hz nominal

// Returns a processor calibrated at rest (palm-down, fingers-forward) with
// the requested alpha and exponential-curve settings. The "level" sample
// uses az = -1g — the physical reading for that pose, matching how the
// device's accelerometer reports gravity. Tests rely on this convention
// because the twist detector projects the gyro onto the forearm axis,
// which is derived from the live accel direction.
static IMUProcessor buildCalibratedAtRest(float alpha, bool useExponential) {
  IMUProcessor::Config cfg;
  cfg.alpha = alpha;
  cfg.useExponential = useExponential;
  IMUProcessor p(cfg);
  IMUProcessor::IMUSample level{0, 0, -1, 0, 0, 0};
  for (int i = 0; i < 50; i++) p.addCalibrationSample(level);
  p.finalizeCalibration();
  return p;
}

TEST_CASE("change detection: identical repeated samples don't re-emit") {
  IMUProcessor processor;
  processor.finalizeCalibration();

  IMUProcessor::IMUSample s{0.0f, 0.0f, -1.0f, 0.0f, 0.0f, 0.0f};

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
  IMUProcessor::IMUSample biased{0.3f, -0.2f, -1.0f, 0, 0, 0.5f};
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

  // Calibrate at rest (level glove, gravity on the -z axis).
  IMUProcessor::IMUSample level{0.0f, 0.0f, -1.0f, 0, 0, 0};
  for (int i = 0; i < 50; i++) {
    processor.addCalibrationSample(level);
  }
  processor.finalizeCalibration();

  SUBCASE("tilt right → ccX above center, ccY unchanged") {
    IMUProcessor::MIDIOutput out = processor.convertIMUSampleToMIDIOutput({0.5f, 0.0f, -1.0f, 0, 0, 0}, DT);
    CHECK(out.ccX > 64);
    CHECK(out.ccY == 64);
  }

  SUBCASE("0.5g tilt right pins ccX to the exact mapped value") {
    // tiltX = 0.5 / maxTilt(0.707) ≈ 0.70721
    // remap [-1,1] → [0,127] with half-up rounding:
    //   (int)((0.70721 + 1) / 2 * 127 + 0.5) = (int)108.908 = 108
    IMUProcessor::MIDIOutput out = processor.convertIMUSampleToMIDIOutput({0.5f, 0.0f, -1.0f, 0, 0, 0}, DT);
    CHECK(out.ccX == 108);
    CHECK(out.ccY == 64);
    CHECK(out.ccZ == 64);
  }

  SUBCASE("tilt left → ccX below center") {
    IMUProcessor::MIDIOutput out = processor.convertIMUSampleToMIDIOutput({-0.5f, 0.0f, -1.0f, 0, 0, 0}, DT);
    CHECK(out.ccX < 64);
  }

  SUBCASE("-0.5g tilt left pins ccX to the exact mapped value") {
    // Symmetric input to the +0.5g case, but not a symmetric output:
    // tiltX = -0.5 / maxTilt(0.707) ≈ -0.70721
    //   (int)((-0.70721 + 1) / 2 * 127 + 0.5) = (int)19.092 = 19
    // The +0.5g case lands on 108 (44 above 64); this one on 19
    // (45 below). The off-by-one is inherent — [0,127] has 128 slots
    // around a 64 center, so the half below center is one wider.
    IMUProcessor::MIDIOutput out = processor.convertIMUSampleToMIDIOutput({-0.5f, 0.0f, -1.0f, 0, 0, 0}, DT);
    CHECK(out.ccX == 19);
    CHECK(out.ccY == 64);
    CHECK(out.ccZ == 64);
  }

  SUBCASE("tilt forward → ccY above center") {
    IMUProcessor::MIDIOutput out = processor.convertIMUSampleToMIDIOutput({0.0f, 0.4f, -1.0f, 0, 0, 0}, DT);
    CHECK(out.ccY > 64);
  }

  SUBCASE("tilt back → ccY below center") {
    IMUProcessor::MIDIOutput out = processor.convertIMUSampleToMIDIOutput({0.0f, -0.4f, -1.0f, 0, 0, 0}, DT);
    CHECK(out.ccY < 64);
  }

  SUBCASE("0.4g tilt forward pins ccY to the exact mapped value") {
    // tiltY = 0.4 / maxTilt(0.707) ≈ 0.56577
    //   (int)((0.56577 + 1) / 2 * 127 + 0.5) = (int)99.927 = 99
    IMUProcessor::MIDIOutput out = processor.convertIMUSampleToMIDIOutput({0.0f, 0.4f, -1.0f, 0, 0, 0}, DT);
    CHECK(out.ccX == 64);
    CHECK(out.ccY == 99);
    CHECK(out.ccZ == 64);
  }

  SUBCASE("-0.4g tilt back pins ccY to the exact mapped value") {
    // tiltY = -0.4 / maxTilt(0.707) ≈ -0.56577
    //   (int)((-0.56577 + 1) / 2 * 127 + 0.5) = (int)28.074 = 28
    // Same off-by-one asymmetry as the X case: 99 + 28 = 127, not 128.
    IMUProcessor::MIDIOutput out = processor.convertIMUSampleToMIDIOutput({0.0f, -0.4f, -1.0f, 0, 0, 0}, DT);
    CHECK(out.ccX == 64);
    CHECK(out.ccY == 28);
    CHECK(out.ccZ == 64);
  }

  SUBCASE("tilt beyond maxTilt clamps to MIDI extremes") {
    IMUProcessor::MIDIOutput high = processor.convertIMUSampleToMIDIOutput({2.0f, 0.0f, -1.0f, 0, 0, 0}, DT);
    CHECK(high.ccX == 127);

    IMUProcessor::MIDIOutput low = processor.convertIMUSampleToMIDIOutput({-2.0f, 0.0f, -1.0f, 0, 0, 0}, DT);
    CHECK(low.ccX == 0);
  }

  SUBCASE("dead zone snaps tiny tilts to center") {
    IMUProcessor::MIDIOutput out = processor.convertIMUSampleToMIDIOutput({0.02f, 0.02f, -1.0f, 0, 0, 0}, DT);
    CHECK(out.ccX == 64);
    CHECK(out.ccY == 64);
  }

  SUBCASE("yaw integrates gyro Z over time into ccZ") {
    // dtSeconds=0.02, yawRange=45; ~50 steps of gz=20 accumulate to ~20°
    // → tiltZ ≈ 0.44 → ccZ comfortably above center.
    IMUProcessor::MIDIOutput out;
    for (int i = 0; i < 50; i++) {
      out = processor.convertIMUSampleToMIDIOutput({0.0f, 0.0f, -1.0f, 0, 0, 20.0f}, DT);
    }
    CHECK(out.ccZ > 64);
  }
}

TEST_CASE("exponential curve compresses sensitivity near center") {
  // Same input, same calibration, only the curve flag differs. Exponential
  // should pull mid-range tilts closer to center than linear does.
  IMUProcessor linProc = buildCalibratedAtRest(1.0f, false);
  IMUProcessor expProc = buildCalibratedAtRest(1.0f, true);

  IMUProcessor::MIDIOutput lin = linProc.convertIMUSampleToMIDIOutput({0.35f, 0, -1, 0, 0, 0}, DT);
  IMUProcessor::MIDIOutput exp = expProc.convertIMUSampleToMIDIOutput({0.35f, 0, -1, 0, 0, 0}, DT);

  CHECK(exp.ccX > 64);          // still above center
  CHECK(exp.ccX < lin.ccX);     // but less aggressive than linear
}

TEST_CASE("EWMA smoothing mutes the first-sample response") {
  // Calibrate both processors at rest, then send the same step input.
  // The smoothed one should lag — its first-call CC sits between center
  // and the unsmoothed result.
  IMUProcessor smProc = buildCalibratedAtRest(0.2f, false);
  IMUProcessor rawProc = buildCalibratedAtRest(1.0f, false);

  IMUProcessor::MIDIOutput sm = smProc.convertIMUSampleToMIDIOutput({0.5f, 0, -1, 0, 0, 0}, DT);
  IMUProcessor::MIDIOutput raw = rawProc.convertIMUSampleToMIDIOutput({0.5f, 0, -1, 0, 0, 0}, DT);

  CHECK(sm.ccX > 64);
  CHECK(sm.ccX < raw.ccX);
}

TEST_CASE("yaw decays toward center when gyro input stops") {
  IMUProcessor::Config cfg;
  cfg.alpha = 1.0f;
  cfg.useExponential = false;
  cfg.yawDecay = 0.9f;  // visible per-step decay so the test runs quickly
  IMUProcessor processor(cfg);

  IMUProcessor::IMUSample level{0, 0, -1, 0, 0, 0};
  for (int i = 0; i < 50; i++) processor.addCalibrationSample(level);
  processor.finalizeCalibration();

  // Spin yaw up.
  IMUProcessor::MIDIOutput spun;
  for (int i = 0; i < 40; i++) {
    spun = processor.convertIMUSampleToMIDIOutput({0, 0, -1, 0, 0, 50.0f}, DT);
  }
  CHECK(spun.ccZ > 64);

  // Drop input; yaw should leak back to center.
  IMUProcessor::MIDIOutput decayed;
  for (int i = 0; i < 200; i++) {
    decayed = processor.convertIMUSampleToMIDIOutput({0, 0, -1, 0, 0, 0.0f}, DT);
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
    out = processor.convertIMUSampleToMIDIOutput({0, 0, -1, 0, 0, 100.0f}, 0.02f);
  }
  CHECK(out.ccX == 64);
  CHECK(out.ccY == 64);
  CHECK(out.ccZ == 78);
}

TEST_CASE("flick: sharp positive gy spike triggers Flick exactly once") {
  // Flick detector lives on gy (wrist pitch rate); a +gy sample past
  // flickThreshold (450) fires immediately.
  IMUProcessor p = buildCalibratedAtRest(1.0f, false);

  IMUProcessor::MIDIOutput first = p.convertIMUSampleToMIDIOutput({0, 0, -1.0f, 0, 700.0f, 0}, DT);
  CHECK(first.gesture == IMUProcessor::Gesture::Flick);

  // Same spike next frame: detector is disarmed and the rearm timer
  // hasn't accumulated, so this frame is silent.
  IMUProcessor::MIDIOutput second = p.convertIMUSampleToMIDIOutput({0, 0, -1.0f, 0, 700.0f, 0}, DT);
  CHECK(second.gesture == IMUProcessor::Gesture::None);
}

TEST_CASE("flick: sustained moderate pitch rotation does not fire") {
  IMUProcessor p = buildCalibratedAtRest(0.2f, false);

  // 200 deg/s sustained — clearly below flickThreshold. With no EWMA on
  // the gyro path, this is the analog of the old "slow drift" test: a
  // steady moderate rotation should never trip the detector.
  for (int i = 0; i < 200; i++) {
    IMUProcessor::MIDIOutput out = p.convertIMUSampleToMIDIOutput({0, 0, -1.0f, 0, 200.0f, 0}, DT);
    CHECK(out.gesture == IMUProcessor::Gesture::None);
  }
}

TEST_CASE("flick: negative gy (wrist back-pitch) is ignored") {
  IMUProcessor p = buildCalibratedAtRest(1.0f, false);

  // Big negative gy = the wrist pitching the hand back up, not the
  // intended downward smack. The detector is one-directional, so this
  // must be silent regardless of arm state.
  IMUProcessor::MIDIOutput out = p.convertIMUSampleToMIDIOutput({0, 0, -1.0f, 0, -700.0f, 0}, DT);
  CHECK(out.gesture == IMUProcessor::Gesture::None);
}

TEST_CASE("flick: two pitch-down spikes with quiet between both fire") {
  // Toggle semantics: each successful flick produces a Flick event.
  // Main.ino turns alternating events into note-on / note-off.
  IMUProcessor::Config cfg;
  cfg.alpha = 1.0f;
  cfg.useExponential = false;
  cfg.flickRearmSeconds = 0.05f;  // short so the test rearms in a few frames
  IMUProcessor p(cfg);
  IMUProcessor::IMUSample level{0, 0, -1, 0, 0, 0};
  for (int i = 0; i < 50; i++) p.addCalibrationSample(level);
  p.finalizeCalibration();

  IMUProcessor::MIDIOutput first = p.convertIMUSampleToMIDIOutput({0, 0, -1.0f, 0, 700.0f, 0}, DT);
  REQUIRE(first.gesture == IMUProcessor::Gesture::Flick);

  // Hold at rest so gy settles back inside the rearm band.
  for (int i = 0; i < 5; i++) {
    p.convertIMUSampleToMIDIOutput({0, 0, -1.0f, 0, 0, 0}, DT);
  }

  IMUProcessor::MIDIOutput second = p.convertIMUSampleToMIDIOutput({0, 0, -1.0f, 0, 700.0f, 0}, DT);
  CHECK(second.gesture == IMUProcessor::Gesture::Flick);
}

TEST_CASE("flick: counter-rotation rebound does not re-fire") {
  // Real wrist flicks decelerate with a counter-pitch — a negative gy
  // swing — and then the hand snaps back toward neutral, producing a
  // secondary positive gy spike. The detector must stay disarmed
  // because the rearm timer never accumulated.
  IMUProcessor p = buildCalibratedAtRest(1.0f, false);

  IMUProcessor::MIDIOutput fire = p.convertIMUSampleToMIDIOutput({0, 0, -1.0f, 0, 700.0f, 0}, DT);
  REQUIRE(fire.gesture == IMUProcessor::Gesture::Flick);

  // Counter-rotation: silent (negative direction, also detector is disarmed).
  IMUProcessor::MIDIOutput back = p.convertIMUSampleToMIDIOutput({0, 0, -1.0f, 0, -400.0f, 0}, DT);
  CHECK(back.gesture == IMUProcessor::Gesture::None);

  // Snap-back: positive gy of fire magnitude. Would trigger if armed,
  // but the rearm timer never accumulated.
  IMUProcessor::MIDIOutput rebound = p.convertIMUSampleToMIDIOutput({0, 0, -1.0f, 0, 700.0f, 0}, DT);
  CHECK(rebound.gesture == IMUProcessor::Gesture::None);
}

TEST_CASE("twist: pronation in rest pose (positive gx) fires TwistDown exactly once") {
  // Rest pose: accel ≈ (0, 0, -1), so the forearm axis lives along the
  // x direction. Doorknob rotation around it shows up as gx, and the
  // projection (s.ax*gzCorr - s.az*gxCorr) / |a_horiz| reduces to +gx
  // — sign convention: positive pronationRate → TwistDown.
  IMUProcessor p = buildCalibratedAtRest(1.0f, false);

  IMUProcessor::MIDIOutput hit = p.convertIMUSampleToMIDIOutput({0, 0, -1.0f, 400.0f, 0, 0}, DT);
  CHECK(hit.gesture == IMUProcessor::Gesture::TwistDown);

  // Same spike next frame: disarmed, quiet timer hasn't accumulated.
  IMUProcessor::MIDIOutput second = p.convertIMUSampleToMIDIOutput({0, 0, -1.0f, 400.0f, 0, 0}, DT);
  CHECK(second.gesture == IMUProcessor::Gesture::None);
}

TEST_CASE("twist: pronation in rest pose (negative gx) fires TwistUp") {
  IMUProcessor p = buildCalibratedAtRest(1.0f, false);

  // Negative pronation direction = TwistUp.
  IMUProcessor::MIDIOutput hit = p.convertIMUSampleToMIDIOutput({0, 0, -1.0f, -400.0f, 0, 0}, DT);
  CHECK(hit.gesture == IMUProcessor::Gesture::TwistUp);
}

TEST_CASE("twist: same gesture fires in the snapped pose (hand pitched 90°)") {
  // The whole reason we moved to a projected pronation rate: the gesture
  // should land the same way regardless of hand orientation. In the
  // snapped pose (fingers-down, +ax aligned with gravity-opposite) the
  // forearm axis has rotated to live along +az, so doorknob rotation
  // now shows up as gz instead of gx. The projection picks it up:
  // pronationRate = (ax*gzCorr - az*gxCorr) / |a_horiz| reduces to +gz.
  IMUProcessor p = buildCalibratedAtRest(1.0f, false);

  IMUProcessor::MIDIOutput hit = p.convertIMUSampleToMIDIOutput({1.0f, 0, 0, 0, 0, 400.0f}, DT);
  CHECK(hit.gesture == IMUProcessor::Gesture::TwistDown);
}

TEST_CASE("twist: slow rotation never fires") {
  IMUProcessor p = buildCalibratedAtRest(1.0f, false);

  // 50 deg/s sustained — well below the 300 deg/s twist threshold.
  for (int i = 0; i < 200; i++) {
    IMUProcessor::MIDIOutput out = p.convertIMUSampleToMIDIOutput({0, 0, -1.0f, 50.0f, 0, 0}, DT);
    CHECK(out.gesture == IMUProcessor::Gesture::None);
  }
}

TEST_CASE("twist: rearms after a quiet window and accepts the opposite direction") {
  IMUProcessor::Config cfg;
  cfg.alpha = 1.0f;
  cfg.useExponential = false;
  cfg.twistRearmSeconds = 0.05f;          // short so the test rearms in a few frames
  cfg.twistReboundLockSeconds = 0.05f;    // also short — this test is about *deliberate*
                                          // opposite-direction follow-up, not rebound
                                          // suppression (covered separately below).
  IMUProcessor p(cfg);
  IMUProcessor::IMUSample level{0, 0, -1, 0, 0, 0};
  for (int i = 0; i < 50; i++) p.addCalibrationSample(level);
  p.finalizeCalibration();

  IMUProcessor::MIDIOutput first = p.convertIMUSampleToMIDIOutput({0, 0, -1.0f, 400.0f, 0, 0}, DT);
  REQUIRE(first.gesture == IMUProcessor::Gesture::TwistDown);

  // Hold at rest so pronationRate settles back inside the rearm band.
  for (int i = 0; i < 5; i++) {
    p.convertIMUSampleToMIDIOutput({0, 0, -1.0f, 0, 0, 0}, DT);
  }

  IMUProcessor::MIDIOutput second = p.convertIMUSampleToMIDIOutput({0, 0, -1.0f, -400.0f, 0, 0}, DT);
  CHECK(second.gesture == IMUProcessor::Gesture::TwistUp);
}

TEST_CASE("twist: opposite-direction fire inside the rebound window is silently consumed") {
  // After a real twist fires, the wrist's natural counter-rotation can
  // peak past the firing threshold *after* the rearm timer has already
  // completed (for gradual decelerations). The rebound-lock catches
  // this case: if an opposite-direction fire candidate arrives within
  // twistReboundLockSeconds of the last fire, it's silently consumed
  // (no gesture emitted) instead of misfiring as the opposite gesture.
  IMUProcessor::Config cfg;
  cfg.alpha = 1.0f;
  cfg.useExponential = false;
  cfg.twistRearmSeconds = 0.05f;          // let rearm complete inside the lock window
  cfg.twistReboundLockSeconds = 0.4f;     // default-ish; the point of the test
  IMUProcessor p(cfg);
  IMUProcessor::IMUSample level{0, 0, -1, 0, 0, 0};
  for (int i = 0; i < 50; i++) p.addCalibrationSample(level);
  p.finalizeCalibration();

  IMUProcessor::MIDIOutput first = p.convertIMUSampleToMIDIOutput({0, 0, -1.0f, 400.0f, 0, 0}, DT);
  REQUIRE(first.gesture == IMUProcessor::Gesture::TwistDown);

  // Settle long enough for the rearm timer to complete, but stay well
  // inside the rebound lock window (5 frames × 20ms = 100ms < 400ms).
  for (int i = 0; i < 5; i++) {
    p.convertIMUSampleToMIDIOutput({0, 0, -1.0f, 0, 0, 0}, DT);
  }

  // Opposite-direction fire-magnitude input: this is exactly what the
  // wrist's counter-rotation looks like. Should be consumed, not emitted.
  IMUProcessor::MIDIOutput rebound = p.convertIMUSampleToMIDIOutput({0, 0, -1.0f, -400.0f, 0, 0}, DT);
  CHECK(rebound.gesture == IMUProcessor::Gesture::None);

  // Same-direction fire after another settle should still work — the
  // rebound lock only suppresses the *opposite* direction.
  for (int i = 0; i < 5; i++) {
    p.convertIMUSampleToMIDIOutput({0, 0, -1.0f, 0, 0, 0}, DT);
  }
  IMUProcessor::MIDIOutput sameDir = p.convertIMUSampleToMIDIOutput({0, 0, -1.0f, 400.0f, 0, 0}, DT);
  CHECK(sameDir.gesture == IMUProcessor::Gesture::TwistDown);
}

TEST_CASE("twist: counter-swing immediately after a fire does not re-trigger") {
  IMUProcessor p = buildCalibratedAtRest(1.0f, false);

  IMUProcessor::MIDIOutput fire = p.convertIMUSampleToMIDIOutput({0, 0, -1.0f, 400.0f, 0, 0}, DT);
  REQUIRE(fire.gesture == IMUProcessor::Gesture::TwistDown);

  // Real wrist twists decelerate with a counter-rotation. Even a fire-
  // magnitude counter must stay silent since the quiet timer never
  // accumulated.
  IMUProcessor::MIDIOutput rebound = p.convertIMUSampleToMIDIOutput({0, 0, -1.0f, -400.0f, 0, 0}, DT);
  CHECK(rebound.gesture == IMUProcessor::Gesture::None);
}

TEST_CASE("twist: flick wins when both detectors would fire on the same step") {
  IMUProcessor p = buildCalibratedAtRest(1.0f, false);

  // +700 deg/s gy (flick) and +400 deg/s gx (rest-pose twist) on the
  // same sample. Note-on/off is a more primary event than a pitch shift,
  // so flick wins.
  IMUProcessor::MIDIOutput out = p.convertIMUSampleToMIDIOutput({0, 0, -1.0f, 400.0f, 700.0f, 0}, DT);
  CHECK(out.gesture == IMUProcessor::Gesture::Flick);
}

TEST_CASE("cross-disarm: a flick fire suppresses an immediate twist") {
  // After a flick fires we expect the twist detector to also be disarmed
  // so any axis bleed from the wrist flick can't sneak in a TwistUp/Down
  // on a following frame.
  IMUProcessor p = buildCalibratedAtRest(1.0f, false);

  IMUProcessor::MIDIOutput flick = p.convertIMUSampleToMIDIOutput({0, 0, -1.0f, 0, 700.0f, 0}, DT);
  REQUIRE(flick.gesture == IMUProcessor::Gesture::Flick);

  // Next frame: a clean, fire-magnitude twist input. Should still be
  // silent because the flick's cross-disarm zeroed the twist arm.
  IMUProcessor::MIDIOutput twist = p.convertIMUSampleToMIDIOutput({0, 0, -1.0f, 400.0f, 0, 0}, DT);
  CHECK(twist.gesture == IMUProcessor::Gesture::None);
}

TEST_CASE("cross-disarm: a twist fire suppresses an immediate flick") {
  // Mirror of the above: a twist must disarm the flick detector too,
  // so a twist-then-pitch sequence can't double-fire either.
  IMUProcessor p = buildCalibratedAtRest(1.0f, false);

  IMUProcessor::MIDIOutput twist = p.convertIMUSampleToMIDIOutput({0, 0, -1.0f, 400.0f, 0, 0}, DT);
  REQUIRE(twist.gesture == IMUProcessor::Gesture::TwistDown);

  // Next frame: a fire-magnitude positive gy. Flick would normally fire
  // here; cross-disarm must hold it off.
  IMUProcessor::MIDIOutput flick = p.convertIMUSampleToMIDIOutput({0, 0, -1.0f, 0, 700.0f, 0}, DT);
  CHECK(flick.gesture == IMUProcessor::Gesture::None);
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
    a = slow.convertIMUSampleToMIDIOutput({0, 0, -1, 0, 0, 30.0f}, 0.01f);
    b = fast.convertIMUSampleToMIDIOutput({0, 0, -1, 0, 0, 30.0f}, 0.02f);
  }
  CHECK(a.ccZ > 64);
  CHECK(b.ccZ > a.ccZ);
}
