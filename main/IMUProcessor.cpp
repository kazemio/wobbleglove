#include "IMUProcessor.h"
#include <algorithm>
#include <cmath>

namespace {
constexpr int MIDI_MIN = 0;
constexpr int MIDI_MAX = 127;

// Local clamp because Arduino's toolchain is still pre-C++17 and lacks
// std::clamp; std::min/std::max have been available since C++98.
template <typename T>
T clamp(T v, T lo, T hi) { return std::max(lo, std::min(v, hi)); }

// Linearly remaps `value` from the input range to the integer output range,
// rounding half-up and clamping to the output bounds.
int remapClamped(float value, float inMin, float inMax, int outMin, int outMax) {
  float t = (value - inMin) / (inMax - inMin);
  return clamp((int)(outMin + t * (outMax - outMin) + 0.5f), outMin, outMax);
}
}

IMUProcessor::IMUProcessor() : IMUProcessor(Config{}) {}
IMUProcessor::IMUProcessor(Config cfg) : cfg_(cfg) {}

// Folds one sample into the running calibration sums. finalizeCalibration()
// later divides through to produce the per-axis bias.
void IMUProcessor::addCalibrationSample(const IMUSample& s) {
  sumAx_ += s.ax;
  sumAy_ += s.ay;
  sumGx_ += s.gx;
  sumGy_ += s.gy;
  sumGz_ += s.gz;
  calibCount_++;
}

// Computes the at-rest bias from accumulated samples and seeds the tilt
// EWMA filters from the per-axis bias. Without seeding, the first few
// conversion calls would produce a visible transient on CC_X/CC_Y as the
// filters ramped up from zero. Gyro biases (gy, gz) are subtracted on
// each sample, so they don't need their own filter seeding.
void IMUProcessor::finalizeCalibration() {
  if (calibCount_ > 0) {
    axBias_ = sumAx_ / calibCount_;
    ayBias_ = sumAy_ / calibCount_;
    gxBias_ = sumGx_ / calibCount_;
    gyBias_ = sumGy_ / calibCount_;
    gzBias_ = sumGz_ / calibCount_;

    axFiltered_ = axBias_;
    ayFiltered_ = ayBias_;
  }
}

// Runs the full smoothing → bias-correct → normalize → map pipeline for
// one sample and returns the resulting MIDI CC triple along with a
// "changed since last call" flag.
IMUProcessor::MIDIOutput IMUProcessor::convertIMUSampleToMIDIOutput(const IMUSample& s, float dtSeconds) {
  // Flick detector: a fast wrist pitch (fingers swinging from forward to
  // down) is a rotation around the pinky axis = +gy. Bias-correct first
  // so a small persistent gyro offset can't bring the detector closer to
  // its threshold. One-directional: negative gy = wrist back-pitch, not
  // the intended motion, so we only watch the positive side. Living on
  // gy (not the az residual) means pure arm translations don't trigger.
  float gyCorr = s.gy - gyBias_;

  // Track how long |gyCorr| has been "quiet". Anything above the rearm
  // band resets the counter, so wobble and rebound spikes don't count
  // toward re-arming the detector.
  if (std::abs(gyCorr) < cfg_.flickRearmThreshold) {
    quietTime_ += dtSeconds;
  } else {
    quietTime_ = 0;
  }
  if (!armed_ && quietTime_ >= cfg_.flickRearmSeconds) {
    armed_ = true;
  }

  // Gesture detectors are mutually exclusive in time: when either fires,
  // we disarm BOTH and reset BOTH quiet timers so the next gesture has
  // to wait for a real quiet window. With flick on gy and twist on gz
  // the signals are already orthogonal, but cross-disarm is the safety
  // net for real-world motions that always have some axis bleed.
  Gesture gesture = Gesture::None;
  if (armed_ && gyCorr > cfg_.flickThreshold) {
    armed_ = false;
    quietTime_ = 0;
    twistArmed_ = false;
    twistQuietTime_ = 0;
    gesture = Gesture::Flick;
  }

  // Twist detector: doorknob-style wrist roll (pronation/supination)
  // around the forearm axis. The forearm axis is perpendicular to both
  // the pinky direction (+ay in the body frame) and gravity (≈ -accel
  // when not accelerating). Cross-producting those gives the forearm
  // direction (-az, 0, ax) in the body frame. Projecting the bias-
  // corrected gyro onto that axis yields a single signed "pronation
  // rate" that captures the same wrist motion in any hand pose:
  //   rest pose (palm-down)   accel ≈ (0, 0, -1) → pronationRate = gxCorr
  //   snapped pose (fingers-down) accel ≈ (+1, 0, 0) → pronationRate = gzCorr
  // The projection blends smoothly in between, so the gesture fires
  // identically anywhere in the playing range.
  float gxCorr = s.gx - gxBias_;
  float gzCorr = s.gz - gzBias_;
  float aHoriz = std::sqrt(s.ax * s.ax + s.az * s.az);
  // Guard against the degenerate case where gravity sits entirely on
  // the pinky axis (hand on its side). In normal playing poses aHoriz
  // is close to 1g, so the divide is well-conditioned.
  float pronationRate = aHoriz > 0.05f
      ? (s.ax * gzCorr - s.az * gxCorr) / aHoriz
      : 0.0f;

  twistTimeSinceFire_ += dtSeconds;
  if (std::abs(pronationRate) < cfg_.twistRearmThreshold) {
    twistQuietTime_ += dtSeconds;
  } else {
    twistQuietTime_ = 0;
  }
  if (!twistArmed_ && twistQuietTime_ >= cfg_.twistRearmSeconds) {
    twistArmed_ = true;
  }
  if (twistArmed_ && std::abs(pronationRate) > cfg_.twistThreshold) {
    // Always consume the arm and cross-disarm flick — the wrist motion
    // has clearly crossed the threshold, whether it's a real gesture or
    // a recoil. Reporting the gesture is gated separately by the
    // rebound check below.
    twistArmed_ = false;
    twistQuietTime_ = 0;
    armed_ = false;
    quietTime_ = 0;
    int8_t candidateSign = pronationRate > 0 ? +1 : -1;
    bool isRebound = (lastTwistSign_ != 0
                      && candidateSign == -lastTwistSign_
                      && twistTimeSinceFire_ < cfg_.twistReboundLockSeconds);
    if (!isRebound) {
      lastTwistSign_ = candidateSign;
      twistTimeSinceFire_ = 0;
      // Flick takes priority on the rare step where both fire — note
      // on/off is a more "primary" event than a pitch shift.
      if (gesture == Gesture::None) {
        // Sign convention: positive pronationRate lowers the pitch,
        // negative raises it. Chosen so the snapped-pose mapping
        // (+gz → TwistDown) carries over from the player's prior tuning.
        gesture = pronationRate < 0 ? Gesture::TwistUp : Gesture::TwistDown;
      }
    }
  }

  // EWMA low-pass on the tilt axes to suppress accelerometer jitter
  // before they feed CC_X/CC_Y. Z isn't smoothed — it doesn't drive any
  // CC, and the flick detector now lives on gy (not the az residual),
  // so there's nothing left that depends on a filtered az baseline.
  axFiltered_ = cfg_.alpha * s.ax + (1 - cfg_.alpha) * axFiltered_;
  ayFiltered_ = cfg_.alpha * s.ay + (1 - cfg_.alpha) * ayFiltered_;

  // Subtract the at-rest bias so a level glove maps to MIDI center.
  float axCorr = axFiltered_ - axBias_;
  float ayCorr = ayFiltered_ - ayBias_;

  // Yaw differs from X/Y: rotation around the gravity vector doesn't change
  // where gravity sits in the body frame, so the accelerometer can't see it.
  // We integrate gz over time instead, and apply a small per-step decay so
  // residual gyro bias doesn't drift the channel to a rail and stick there.
  yawAngle_ = yawAngle_ * cfg_.yawDecay + (s.gz - gzBias_) * dtSeconds;

  // Normalize each axis into [-1, 1] before passing through the curve.
  float tiltX = clamp(axCorr / cfg_.maxTilt, -1.0f, 1.0f);
  float tiltY = clamp(ayCorr / cfg_.maxTilt, -1.0f, 1.0f);
  float tiltZ = clamp(yawAngle_ / cfg_.yawRange, -1.0f, 1.0f);

  uint8_t ccValX = mapTiltToCC(tiltX);
  uint8_t ccValY = mapTiltToCC(tiltY);
  uint8_t ccValZ = mapTiltToCC(tiltZ);

  // First call always reports "changed" so the caller emits an initial CC
  // state; subsequent calls report only real changes to avoid flooding the
  // host with duplicate messages.
  bool changed = !primed_ || ccValX != lastX_ || ccValY != lastY_ || ccValZ != lastZ_;
  if (changed) {
    primed_ = true;
    lastX_ = ccValX;
    lastY_ = ccValY;
    lastZ_ = ccValZ;
  }

  return {ccValX, ccValY, ccValZ, changed, gesture, pronationRate};
}

// Applies the dead zone and optional exponential curve to a normalized
// tilt in [-1, 1], then maps the result onto the 7-bit MIDI CC range.
uint8_t IMUProcessor::mapTiltToCC(float tilt) const {
  tilt = clamp(tilt, -1.0f, 1.0f);
  if (std::abs(tilt) < cfg_.deadZone) {
    tilt = 0;
  }
  if (cfg_.useExponential) {
    // Preserve sign so negative tilts curve symmetrically.
    tilt = tilt >= 0 ? std::pow(tilt, cfg_.exponentialCurve)
                     : -std::pow(-tilt, cfg_.exponentialCurve);
  }
  return (uint8_t)remapClamped(tilt, -1.0f, 1.0f, MIDI_MIN, MIDI_MAX);
}
