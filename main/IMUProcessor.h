#pragma once
#include <cstdint>

// Pure signal-processing pipeline for the WobbleGlove. Takes raw IMU
// samples, applies smoothing and bias correction, and maps the resulting
// tilt to MIDI CC values in [0, 127]. Contains no Arduino dependencies so
// it can be compiled and unit-tested on a host machine.
class IMUProcessor {
public:
  // Tunables for the smoothing, dead-zone, and mapping stages. Defaults are
  // chosen for a 50 Hz update rate; if you change the loop rate, revisit
  // alpha and pass the new dt into convertIMUSampleToMIDIOutput().
  struct Config {
    // EWMA mixing factor for accel smoothing. alpha=0.2 at 50Hz gives a
    // ~90ms time constant: heavy enough to kill gyro/accel jitter, light
    // enough that fast wrist motion still tracks. Lower alpha = smoother
    // but laggier; raise it if motion feels mushy.
    float alpha = 0.2f;
    // Normalized tilt magnitude below which the output snaps to MIDI
    // center. Hides hand tremor when the glove is roughly still.
    float deadZone = 0.05f;
    // Accelerometer reading (in g) that maps to a MIDI extreme. 0.707
    // corresponds to a 45° tilt; readings past this clamp.
    float maxTilt = 0.707f;
    // Yaw angle (degrees) that maps to a MIDI extreme on the Z channel.
    float yawRange = 90.0f;
    // Per-step leak applied to the integrated yaw angle so unbounded gyro
    // bias doesn't drift the Z channel to a rail and stick there.
    float yawDecay = 0.999f;
    // Exponent applied to normalized tilt before mapping. Values >1
    // compress sensitivity near center; ignored when useExponential=false.
    float exponentialCurve = 1.5f;
    bool useExponential = true;
  };

  // One raw IMU reading: linear acceleration (g) and angular velocity
  // (deg/s) on each axis.
  struct IMUSample { float ax, ay, az, gx, gy, gz; };

  // Per-step result: the three CC values plus a flag indicating whether
  // any of them changed since the previous call. The caller uses `changed`
  // to suppress redundant CC messages.
  struct MIDIOutput { uint8_t ccX, ccY, ccZ; bool changed; };

  IMUProcessor();
  explicit IMUProcessor(Config cfg);

  // Accumulates one at-rest sample into the running calibration sums. Call
  // repeatedly, then call finalizeCalibration() once collection is done.
  void addCalibrationSample(const IMUSample& s);

  // Averages the accumulated samples into a bias and seeds the smoothing
  // filter from it so the first conversion call doesn't produce a startup
  // transient. Safe to call with no samples (no-op).
  void finalizeCalibration();

  // Runs the smoothing → bias-correct → map pipeline against one sample
  // and returns the corresponding MIDI CC triple. dtSeconds is the elapsed
  // time since the previous call, used to scale the yaw integration step
  // so it doesn't depend on loop jitter.
  MIDIOutput convertIMUSampleToMIDIOutput(const IMUSample& s, float dtSeconds);

private:
  Config cfg_;
  float axFiltered_ = 0, ayFiltered_ = 0;
  float axBias_ = 0, ayBias_ = 0, gzBias_ = 0;
  float yawAngle_ = 0;
  bool primed_ = false;
  uint8_t lastX_ = 0, lastY_ = 0, lastZ_ = 0;
  float sumAx_ = 0, sumAy_ = 0, sumGz_ = 0;
  int calibCount_ = 0;

  uint8_t mapTiltToCC(float tilt) const;
};
