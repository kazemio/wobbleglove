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
    // Bias-corrected angular velocity (deg/s) around the pinky axis that
    // counts as a deliberate downward wrist flick. One-directional:
    // positive gy = wrist pitching the hand toward fingers-down. Sized
    // well above casual pitch motions (a fast wrist flick peaks at
    // 600-900 deg/s; a casual lift is under 200). Living on gy keeps
    // the detector orthogonal to the twist detector on gz.
    float flickThreshold = 450.0f;
    // After a flick fires the detector goes "disarmed" and only re-arms
    // once |gy - gyBias_| stays below flickRearmThreshold for at least
    // flickRearmSeconds. Rejects the secondary spike a wrist makes when
    // it snaps back to rest (decel of the return motion produces a
    // positive impulse that a simple time-based cooldown can't catch).
    float flickRearmThreshold = 100.0f;
    float flickRearmSeconds = 0.18f;
    // Magnitude (deg/s) of the *pronation rate* — the rotation rate
    // around the forearm axis — that counts as a deliberate "twist."
    // Computed by projecting the bias-corrected gyro onto the forearm
    // axis, which is derived live from the accel reading so the gesture
    // detects the same physical wrist roll regardless of hand pose.
    // Bidirectional: sign of the projection picks TwistUp vs TwistDown.
    // Sized above casual wrist motion but reachable by a deliberate
    // doorknob-style twist.
    float twistThreshold = 300.0f;
    // Rearm gating mirrors the flick detector: after a twist fires,
    // |pronationRate| must stay below twistRearmThreshold for at least
    // twistRearmSeconds before another twist can register. Keeps a
    // single quick wrist motion from producing multiple events as the
    // hand decelerates.
    float twistRearmThreshold = 50.0f;
    float twistRearmSeconds = 0.12f;
    // Seconds after a twist fires during which opposite-direction fires
    // are silently consumed (treated as the wrist's natural counter-
    // rotation rebound, not a new gesture). Same-direction fires and
    // opposite-direction fires *after* this window are unaffected — so
    // a deliberate back-and-forth twist still works, just not at recoil
    // speed.
    float twistReboundLockSeconds = 0.4f;
  };

  // Discrete gesture event detected this step. The detector only signals
  // motion events; what the caller does with them (note-on vs note-off,
  // toggle, etc.) is application-level state managed in main.ino.
  enum class Gesture : uint8_t { None, Flick, TwistUp, TwistDown };

  // One raw IMU reading: linear acceleration (g) and angular velocity
  // (deg/s) on each axis.
  struct IMUSample { float ax, ay, az, gx, gy, gz; };

  // Per-step result: the three CC values, a flag for whether any of them
  // changed since the previous call, the discrete gesture detected on
  // this step (if any), and the pronation rate that the twist detector
  // saw this step. The caller uses `changed` to suppress redundant CC
  // messages, `gesture` to fire note-on/note-off, and `pronationRate`
  // for debug logging — exposed so main.ino can print the same number
  // the detector actually thresholded against.
  struct MIDIOutput {
    uint8_t ccX, ccY, ccZ;
    bool changed;
    Gesture gesture;
    float pronationRate;
  };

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
  float axBias_ = 0, ayBias_ = 0, gxBias_ = 0, gyBias_ = 0, gzBias_ = 0;
  float yawAngle_ = 0;
  bool primed_ = false;
  uint8_t lastX_ = 0, lastY_ = 0, lastZ_ = 0;
  float sumAx_ = 0, sumAy_ = 0, sumGx_ = 0, sumGy_ = 0, sumGz_ = 0;
  int calibCount_ = 0;
  // Flick gating: armed_ flips to false on each fire; quietTime_ tracks
  // how long |gy - gyBias_| has stayed in the rearm band. Any wobble
  // above the band resets quietTime_, so a single noisy hand motion can
  // only produce one event no matter how long its rebound phase lasts.
  bool armed_ = true;
  float quietTime_ = 0;
  // Twist gating: same shape as flick, but watches the forearm-axis
  // projection so either direction of rotation can trigger. Tracked
  // independently from the flick detector so a sharp smack and a sharp
  // twist don't share a cooldown.
  bool twistArmed_ = true;
  float twistQuietTime_ = 0;
  // Direction lock: the sign of the last twist fire (+1 for TwistDown,
  // -1 for TwistUp, 0 if no twist has fired yet) and the elapsed time
  // since that fire. Together they let the detector recognize the
  // wrist's recoil — an opposite-direction spike soon after a fire —
  // and silently consume it instead of treating it as a new gesture.
  int8_t lastTwistSign_ = 0;
  float twistTimeSinceFire_ = 1e6f;

  uint8_t mapTiltToCC(float tilt) const;
};
