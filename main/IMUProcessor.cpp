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
  sumAz_ += s.az;
  sumGz_ += s.gz;
  calibCount_++;
}

// Computes the at-rest bias from accumulated samples and seeds the EWMA
// filter from it. Without seeding, the first few process() calls would
// produce a visible transient as the filter ramped up from zero.
void IMUProcessor::finalizeCalibration() {
  if (calibCount_ > 0) {
    axBias_ = sumAx_ / calibCount_;
    ayBias_ = sumAy_ / calibCount_;
    azBias_ = sumAz_ / calibCount_;
    gzBias_ = sumGz_ / calibCount_;

    axFiltered_ = axBias_;
    ayFiltered_ = ayBias_;
    azFiltered_ = azBias_;
  }
}

// Runs the full smoothing → bias-correct → normalize → map pipeline for
// one sample and returns the resulting MIDI CC triple along with a
// "changed since last call" flag.
IMUProcessor::MIDIOutput IMUProcessor::convertIMUSampleToMIDIOutput(const IMUSample& s, float dtSeconds) {
  // High-pass residual on Z: how much the new sample diverges from the
  // smoothed baseline before we fold it in. At rest, gravity sits on Z
  // and the filter tracks it, so residual ~ 0; a smack-down accelerates
  // the IMU in the palm-out direction (+raw_az = world-down at rest),
  // producing a positive residual spike during the throw phase. Computed
  // BEFORE the filter update so the EWMA hasn't absorbed the impulse.
  float residualZ = s.az - azFiltered_;

  // Track how long the residual has been "quiet". Anything above the
  // rearm band resets the counter, so wobble and rebound spikes don't
  // count toward re-arming the detector.
  if (std::abs(residualZ) < cfg_.flickRearmThreshold) {
    quietTime_ += dtSeconds;
  } else {
    quietTime_ = 0;
  }
  if (!armed_ && quietTime_ >= cfg_.flickRearmSeconds) {
    armed_ = true;
  }

  Gesture gesture = Gesture::None;
  if (armed_ && residualZ > cfg_.flickThreshold) {
    armed_ = false;
    quietTime_ = 0;
    gesture = Gesture::Flick;
  }

  // EWMA low-pass on the accelerometer to suppress sensor jitter. Z is
  // also smoothed even though it doesn't drive a CC, so the smack-detection
  // residual has a stable baseline to compare against.
  axFiltered_ = cfg_.alpha * s.ax + (1 - cfg_.alpha) * axFiltered_;
  ayFiltered_ = cfg_.alpha * s.ay + (1 - cfg_.alpha) * ayFiltered_;
  azFiltered_ = cfg_.alpha * s.az + (1 - cfg_.alpha) * azFiltered_;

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

  return {ccValX, ccValY, ccValZ, changed, gesture};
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
