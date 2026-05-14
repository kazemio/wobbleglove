#include <Arduino_BMI270_BMM150.h>
#include <BLEMIDI_Transport.h>
#include <hardware/BLEMIDI_ArduinoBLE.h>
#include "IMUProcessor.h"

// Defines the global `MIDI` and `BLEMIDI` instances. The board advertises
// over BLE under the name "WobbleGlove".
BLEMIDI_CREATE_INSTANCE("WobbleGlove", MIDI)

IMUProcessor imuProcessor;

// Written from BLE callbacks (which may run on a separate context on mbed)
// and read from loop(), so it must be marked volatile.
volatile bool isMidiConnected = false;

constexpr unsigned long SERIAL_BAUD = 115200;

// Channel 1 with CCs that map cleanly onto common synth/DAW parameters.
constexpr uint8_t MIDI_CHANNEL = 1;
constexpr uint8_t CC_X = 71;  // side-to-side
constexpr uint8_t CC_Y = 74;  // forward/back
constexpr uint8_t CC_Z = 76;  // twist/rotation

constexpr int CALIBRATION_SAMPLES = 200;
constexpr unsigned long IMU_INTERVAL_MS = 20;        // 50 Hz
constexpr unsigned long ERROR_BLINK_MS = 100;
constexpr unsigned long CALIBRATION_TICK_MS = 5;

// State for the millis()-based loop pacing. `haveFirstSample` lets the
// first real dt come from the elapsed window rather than the nominal 20ms.
unsigned long lastIMURead = 0;
bool haveFirstSample = false;

// Drives the built-in LED on.
void setLEDOn() { digitalWrite(LED_BUILTIN, HIGH); }

// Drives the built-in LED off.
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
bool readSample(IMUProcessor::IMUSample& s) {
  if (!IMU.accelerationAvailable() || !IMU.gyroscopeAvailable()) {
    return false;
  }
  IMU.readAcceleration(s.ax, s.ay, s.az);
  IMU.readGyroscope(s.gx, s.gy, s.gz);
  return true;
}

// Pumps the BLE-MIDI stack. Even though we're mostly emitting CCs, the
// library needs frequent polling to service the BLE radio and fire the
// connect/disconnect callbacks that drive isMidiConnected — without it
// the connection stalls and we'd never notice a host going away.
void pumpBLEMIDI() {
  MIDI.read();
}

// Collects CALIBRATION_SAMPLES samples with the glove (presumably) at
// rest and hands them to the imuProcessor to compute the at-rest bias.
// Blocks for ~1 second; nothing else needs to run yet, but we still pump
// MIDI inside the loop so an in-flight pairing attempt isn't dropped.
void calibrateIMU() {
  Serial.println("Calibrating IMU...");
  for (int i = 0; i < CALIBRATION_SAMPLES; i++) {
    pumpBLEMIDI();
    delay(CALIBRATION_TICK_MS);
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
      delay(ERROR_BLINK_MS);
      setLEDOff();
      delay(ERROR_BLINK_MS);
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
    Serial.println("BLE MIDI connected");
  });

  BLEMIDI.setHandleDisconnected([]() {
    isMidiConnected = false;
    Serial.println("BLE MIDI disconnected");
  });

  MIDI.begin();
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
  if (now - lastIMURead < IMU_INTERVAL_MS) {
    return;
  }

  // Use actual elapsed time for dt; on the very first frame there's no
  // previous timestamp to subtract from, so fall back to the nominal.
  float dt = haveFirstSample ? (now - lastIMURead) / 1000.0f
                             : IMU_INTERVAL_MS / 1000.0f;
  lastIMURead = now;
  haveFirstSample = true;

  IMUProcessor::IMUSample s;
  if (!readSample(s)) {
    setLEDOff();
    return;
  }

  IMUProcessor::MIDIOutput out = imuProcessor.convertIMUSampleToMIDIOutput(s, dt);

  // Only emit when something actually changed and there's a host listening;
  // otherwise we'd flood the connection with duplicate CCs.
  if (!out.changed || !isMidiConnected) {
    setLEDOff();
    return;
  }

  MIDI.sendControlChange(CC_X, out.ccX, MIDI_CHANNEL);
  MIDI.sendControlChange(CC_Y, out.ccY, MIDI_CHANNEL);
  MIDI.sendControlChange(CC_Z, out.ccZ, MIDI_CHANNEL);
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
