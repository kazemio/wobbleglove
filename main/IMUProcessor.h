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
    // ±45° matches the effective tilt range of the X and Y axes and is
    // about as far as the wrist can comfortably twist in the playing pose.
    float yawRange = 45.0f;
    // Per-step leak applied to the integrated yaw angle so unbounded gyro
    // bias doesn't drift the Z channel to a rail and stick there.
    float yawDecay = 0.999f;
    // Exponent applied to normalized tilt before mapping. Values >1
    // compress sensitivity near center; ignored when useExponential=false.
    float exponentialCurve = 1.5f;
    bool useExponential = true;
    // Magnitude (in g) of the high-pass residual on the Z axis that counts
    // as a deliberate "smack." Sits on Z (palm-out / gravity axis) rather
    // than the tilt axes so it can't cross-trigger with CC modulation.
    // Default is sized for a downward smack: the throw-down phase produces
    // ~2 g residual, while slow lifts and ordinary pose changes stay well
    // below 1.5 g.
    float flickThreshold = 1.5f;
    // After a flick fires the detector goes "disarmed" and only re-arms
    // once |residualY| stays below flickRearmThreshold for at least
    // flickRearmSeconds. This rejects the secondary spike a hand makes
    // when it snaps back to rest (decel of the return motion produces a
    // positive impulse that a simple time-based cooldown can't catch).
    float flickRearmThreshold = 0.2f;
    float flickRearmSeconds = 0.3f;
  };

  // Discrete gesture event detected this step. The detector only signals
  // motion events; what the caller does with them (note-on vs note-off,
  // toggle, etc.) is application-level state managed in main.ino.
  enum class Gesture : uint8_t { None, Flick };

  // One raw IMU reading: linear acceleration (g) and angular velocity
  // (deg/s) on each axis.
  struct IMUSample { float ax, ay, az, gx, gy, gz; };

  // Per-step result: the three CC values, a flag for whether any of them
  // changed since the previous call, and any discrete gesture detected on
  // this step. The caller uses `changed` to suppress redundant CC messages
  // and `gesture` to fire note-on/note-off.
  struct MIDIOutput { uint8_t ccX, ccY, ccZ; bool changed; Gesture gesture; };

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
  float axFiltered_ = 0, ayFiltered_ = 0, azFiltered_ = 0;
  float axBias_ = 0, ayBias_ = 0, azBias_ = 0, gzBias_ = 0;
  float yawAngle_ = 0;
  bool primed_ = false;
  uint8_t lastX_ = 0, lastY_ = 0, lastZ_ = 0;
  float sumAx_ = 0, sumAy_ = 0, sumAz_ = 0, sumGz_ = 0;
  int calibCount_ = 0;
  // Flick gating: armed_ flips to false on each fire; quietTime_ tracks
  // how long the residual has stayed in the rearm band. Any wobble above
  // the band resets quietTime_, so a single noisy hand motion can only
  // produce one event no matter how long its rebound phase lasts.
  bool armed_ = true;
  float quietTime_ = 0;

  uint8_t mapTiltToCC(float tilt) const;
};
