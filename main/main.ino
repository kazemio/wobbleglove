#include <Arduino_BMI270_BMM150.h>
#include <BLEMIDI_Transport.h>
#include <hardware/BLEMIDI_ArduinoBLE.h>
#include "IMUProcessor.h"

// Defines the global `MIDI` and `BLEMIDI` instances. The board advertises
// over BLE under the name "WobbleGlove".
BLEMIDI_CREATE_INSTANCE("WobbleGlove", MIDI)

// Single global instance: holds the calibration biases, smoothing
// filters, yaw integrator, and gesture-detector state across loop
// iterations. Default-constructed with stock Config (50 Hz tuning).
IMUProcessor imuProcessor;

// Written from BLE callbacks (which may run on a separate context on mbed)
// and read from loop(), so it must be marked volatile.
volatile bool isMidiConnected = false;

// USB serial debug rate. 115200 is the standard "fast" Arduino baud:
// supported by every serial monitor, and fast enough that the per-frame
// log lines at 50 Hz never become the loop's bottleneck.
constexpr unsigned long SERIAL_BAUD = 115200;

// Channel 1 with CCs that map cleanly onto common synth/DAW parameters.
// Fixed pitch and velocity for the flick-triggered note. Only one note is
// ever active at a time (gated by IMUProcessor's IDLE/NOTE_ON state), so a
// single note number is sufficient.
constexpr uint8_t MIDI_CHANNEL   = 1;
constexpr uint8_t MIDI_CC_X      = 71;  // side-to-side
constexpr uint8_t MIDI_CC_Y      = 74;  // forward/back
constexpr uint8_t MIDI_CC_Z      = 76;  // twist/rotation
constexpr uint8_t MIDI_BASE_NOTE = 60;  // starting pitch (middle C); twists shift from here
constexpr uint8_t MIDI_VELOCITY  = 100;

// All unsigned long to match the Arduino API surface: millis() returns
// unsigned long and delay() takes unsigned long, so the *_MS values flow
// straight into those calls without promotion. NUM_CALIBRATION_SAMPLES would
// fit in any integer type but is unified to keep the group one type.
constexpr unsigned long NUM_CALIBRATION_SAMPLES      = 200;
constexpr unsigned long INTERVAL_IMU_READ_MS         = 20;   // 50 Hz
constexpr unsigned long INTERVAL_ERROR_BLINK_MS      = 100;  // 5 Hz blink
constexpr unsigned long INTERVAL_CALIBRATION_TICK_MS = 5;    // 200 Hz

// State for the millis()-based loop pacing. `haveFirstSample` lets the
// first real dt come from the elapsed window rather than the nominal 20ms.
unsigned long lastIMURead = 0;
bool haveFirstSample = false;

// Toggle state for the flick-driven note. Each detected forward flick
// flips this and sends the matching MIDI message. Lives in main.ino so
// IMUProcessor stays free of MIDI semantics.
bool flickNoteOn = false;

// Current pitch we're emitting. Starts at MIDI_BASE_NOTE and shifts by
// ±1 semitone on each Twist gesture, clamped to the valid MIDI range.
// Tracking the *currently-playing* pitch (not just the next one) is what
// lets a held note live-shift: on twist we noteOff(currentNote) then
// noteOn(newNote), then assign newNote.
uint8_t currentNote = MIDI_BASE_NOTE;

// Drive the built-in LED on/off.
void setLEDOn() { digitalWrite(LED_BUILTIN, HIGH); }
void setLEDOff() { digitalWrite(LED_BUILTIN, LOW); }

// Starts the USB serial console at SERIAL_BAUD for debug prints.
void setupSerial() {
  Serial.begin(SERIAL_BAUD);
}

// Configures the LED pin for output and ensures it starts off.
void setupLED() {
  pinMode(LED_BUILTIN, OUTPUT);
  setLEDOff();
}

// Reads one fresh accelerometer+gyroscope sample into `s`. Returns false
// if either sensor doesn't have new data yet so the caller can skip the
// frame instead of acting on stale or partial data.
//
// The BMI270 reports raw axes in its own body frame; how those map to a
// glove-on-hand "logical frame" depends entirely on how the board is
// mounted. For this glove the gravity check (palm-down, fingers-forward
// at rest → az ≈ -1g; fingers-down → ax = +1g; pinky-down → ay = -1g)
// reveals the raw frame:
//   raw +ax = wrist-ward (proximal)
//   raw +ay = pinky-ward
//   raw +az = palm-out (out of palm, down through floor at rest)
//   raw +gz = clockwise-from-above yaw
//
// The rest of the firmware expects a logical frame matching the README
// labels:
//   s.ax > 0  when tilted right (thumb-down)       → drives MIDI_CC_X (pitch bend)
//   s.ay > 0  when tilted forward (fingers-down)   → drives MIDI_CC_Y (timbre)
//   s.az      passes through; reads ~-1g at rest;  flick detection watches
//                                                  this axis for a downward
//                                                  smack impulse (palm-out)
//   s.gz > 0  yawing clockwise from above          → drives MIDI_CC_Z (pressure)
//
// Thumb-down makes raw ay = +1g and fingers-down makes raw ax = +1g, so
// the raw→logical conversion is just an ax↔ay swap with no sign flips.
// gz passes through. See axes.svg at the repo root for the diagram.
bool readSample(IMUProcessor::IMUSample& s) {
  if (!IMU.accelerationAvailable() || !IMU.gyroscopeAvailable()) {
    return false;
  }
  float rawAx, rawAy, rawAz;
  float rawGx, rawGy, rawGz;
  IMU.readAcceleration(rawAx, rawAy, rawAz);
  IMU.readGyroscope(rawGx, rawGy, rawGz);

  s.ax = rawAy;
  s.ay = rawAx;
  s.az = rawAz;
  s.gx = rawGx;
  s.gy = rawGy;
  s.gz = rawGz;
  return true;
}

// Pumps the BLE-MIDI stack. Even though we're mostly emitting CCs, the
// library needs frequent polling to service the BLE radio and fire the
// connect/disconnect callbacks that drive isMidiConnected — without it
// the connection stalls and we'd never notice a host going away.
void pumpBLEMIDI() {
  MIDI.read();
}

// Collects NUM_CALIBRATION_SAMPLES samples with the glove (presumably) at
// rest and hands them to the imuProcessor to compute the at-rest bias.
// Blocks for ~1 second; nothing else needs to run yet, but we still pump
// MIDI inside the loop so an in-flight pairing attempt isn't dropped.
void calibrateIMU() {
  Serial.println("Calibrating IMU...");
  for (unsigned long i = 0; i < NUM_CALIBRATION_SAMPLES; i++) {
    pumpBLEMIDI();
    delay(INTERVAL_CALIBRATION_TICK_MS);
    IMUProcessor::IMUSample s;
    if (readSample(s)) {
      imuProcessor.addCalibrationSample(s);
    }
  }
  imuProcessor.finalizeCalibration();
  Serial.println("IMU calibrated");
}

// Brings the onboard BMI270/BMM150 IMU up and runs the at-rest
// calibration. If initialization fails we can't recover, so we lock the
// board into a fast blink loop as a visible fault signal.
void setupIMU() {
  if (!IMU.begin()) {
    Serial.println("IMU init failed!");
    while (1) {
      setLEDOn();
      delay(INTERVAL_ERROR_BLINK_MS);
      setLEDOff();
      delay(INTERVAL_ERROR_BLINK_MS);
    }
  }
  calibrateIMU();
}

// Wires up the BLE-MIDI connect/disconnect callbacks and starts MIDI. The
// callbacks only flip `isMidiConnected`; the actual send gating happens
// in pollIMUAndEmitMIDI() before each CC message.
void setupMIDI() {
  BLEMIDI.setHandleConnected([]() {
    isMidiConnected = true;
    // Single-byte MIDI no-op right after subscription, before any IMU
    // tick can run. Some BLE-MIDI hosts (notably CoreBluetooth on macOS)
    // drop the link if no notification arrives on the MIDI characteristic
    // shortly after subscribing — one outbound byte confirms the channel
    // is live and lets the loop's normal CC traffic take over.
    MIDI.sendActiveSensing();
    Serial.println("BLE MIDI connected");
  });

  BLEMIDI.setHandleDisconnected([]() {
    isMidiConnected = false;
    Serial.println("BLE MIDI disconnected");
  });

  MIDI.begin();
}

// Serial debug: one line per CC frame, showing the raw accel + gyro
// values that drove the conversion alongside the emitted CC triple. F()
// keeps the format strings in flash, not SRAM.
void logCCFrame(const IMUProcessor::IMUSample& s, const IMUProcessor::MIDIOutput& out) {
  Serial.print(F("CC  ax="));   Serial.print(s.ax, 3);
  Serial.print(F(" ay="));      Serial.print(s.ay, 3);
  Serial.print(F(" az="));      Serial.print(s.az, 3);
  Serial.print(F(" gz="));      Serial.print(s.gz, 2);
  Serial.print(F("  ->  X="));  Serial.print(out.ccX);
  Serial.print(F(" Y="));       Serial.print(out.ccY);
  Serial.print(F(" Z="));       Serial.println(out.ccZ);
}

// Serial debug: one line per discrete flick event, showing which way the
// toggle just flipped and the gy reading (the signal the flick detector
// actually watches) at the moment of firing.
void logGesture(const IMUProcessor::IMUSample& s, bool nowOn) {
  if (nowOn) {
    Serial.print(F("NOTE ON  "));
    Serial.print(currentNote);
    Serial.print(F(" vel="));
    Serial.print(MIDI_VELOCITY);
  } else {
    Serial.print(F("NOTE OFF "));
    Serial.print(currentNote);
  }
  Serial.print(F("  (gy="));
  Serial.print(s.gy, 1);
  Serial.println(F(")"));
}

// Serial debug: one line per twist event, showing direction, the new
// pitch, and the pronation rate (the projected wrist-roll signal the
// detector actually thresholded). Sign of pronationRate decides
// TwistUp vs TwistDown inside IMUProcessor.
void logTwist(int delta, float pronationRate) {
  Serial.print(delta > 0 ? F("TWIST UP   ") : F("TWIST DOWN "));
  Serial.print(F("note="));
  Serial.print(currentNote);
  Serial.print(F("  (pron="));
  Serial.print(pronationRate, 1);
  Serial.println(F(")"));
}

// Throttled IMU → MIDI pipeline. Returns immediately if the next sample
// isn't due yet; otherwise reads one sample, converts it to CC values,
// and emits when those values have changed since the previous frame.
void pollIMUAndEmitMIDI() {
  unsigned long now = millis();

  // Throttle to the configured IMU interval. Unsigned subtraction is
  // rollover-safe across the ~50-day millis() wraparound. We deliberately
  // don't touch the LED on this return — it's "not yet time to evaluate,"
  // not "no data to send," and would thrash digitalWrite at loop speed.
  if (now - lastIMURead < INTERVAL_IMU_READ_MS) {
    return;
  }

  // Use actual elapsed time for dt; on the very first frame there's no
  // previous timestamp to subtract from, so fall back to the nominal.
  float dt = haveFirstSample ? (now - lastIMURead) / 1000.0f
                             : INTERVAL_IMU_READ_MS / 1000.0f;
  lastIMURead = now;
  haveFirstSample = true;

  IMUProcessor::IMUSample s;
  if (!readSample(s)) {
    setLEDOff();
    return;
  }

  IMUProcessor::MIDIOutput out = imuProcessor.convertIMUSampleToMIDIOutput(s, dt);

  if (!isMidiConnected) {
    setLEDOff();
    return;
  }

  // Each forward flick toggles the held note: first flick fires note-on,
  // next flick fires the matching note-off. A twist shifts the pitch by
  // ±1 semitone; if a note is currently held, we noteOff the old pitch
  // and noteOn the new one so the sustain transposes live. Gesture
  // detection lives in IMUProcessor; the MIDI bookkeeping lives here.
  if (out.gesture == IMUProcessor::Gesture::Flick) {
    flickNoteOn = !flickNoteOn;
    if (flickNoteOn) {
      MIDI.sendNoteOn(currentNote, MIDI_VELOCITY, MIDI_CHANNEL);
    } else {
      MIDI.sendNoteOff(currentNote, 0, MIDI_CHANNEL);
    }
    logGesture(s, flickNoteOn);
  } else if (out.gesture == IMUProcessor::Gesture::TwistUp ||
             out.gesture == IMUProcessor::Gesture::TwistDown) {
    int delta = (out.gesture == IMUProcessor::Gesture::TwistUp) ? 1 : -1;
    uint8_t newNote = (uint8_t)constrain((int)currentNote + delta, 0, 127);
    if (newNote != currentNote) {
      if (flickNoteOn) {
        MIDI.sendNoteOff(currentNote, 0, MIDI_CHANNEL);
        MIDI.sendNoteOn(newNote, MIDI_VELOCITY, MIDI_CHANNEL);
      }
      currentNote = newNote;
      logTwist(delta, out.pronationRate);
    }
  }
  
  // Only emit CCs when something actually changed; otherwise we'd flood the
  // connection with duplicate messages.
  if (!out.changed) {
    setLEDOff();
    return;
  }

  MIDI.sendControlChange(MIDI_CC_X, out.ccX, MIDI_CHANNEL);
  MIDI.sendControlChange(MIDI_CC_Y, out.ccY, MIDI_CHANNEL);
  MIDI.sendControlChange(MIDI_CC_Z, out.ccZ, MIDI_CHANNEL);
  //logCCFrame(s, out);
  setLEDOn();
}

// One-shot board bring-up. Order matters: setupMIDI must run before
// setupIMU because calibration (inside setupIMU) pumps the BLE stack.
void setup() {
  setupSerial();
  setupLED();
  setupMIDI();
  setupIMU();
}

// Main 50Hz pacing loop: pumps BLE-MIDI and runs one IMU → MIDI tick
// per window. The onboard LED stays on while CCs are being emitted and
// turns off as soon as a frame gates out of the send path.
void loop() {
  pumpBLEMIDI();
  pollIMUAndEmitMIDI();
}
