#include <Arduino_BMI270_BMM150.h>
#include <BLEMIDI_Transport.h>
#include <hardware/BLEMIDI_ArduinoBLE.h>

BLEMIDI_CREATE_INSTANCE("WobbleGlove", MIDI)

bool isConnected = false;

// ---------------- IMU config ----------------
float alpha = 0.9;
const float deadZone = 0.05;
const float maxTilt = 0.707;
const int calibrationSamples = 200;

// ---------------- IMU smoothing & bias ----------------
float axFiltered = 0, ayFiltered = 0, azFiltered = 0;
float axBias = 0, ayBias = 0, azBias = 0;

// ---------------- MIDI CC ----------------
const uint8_t ccX = 71;  // side-to-side
const uint8_t ccY = 74;  // forward/back
const uint8_t ccZ = 76;  // twist/rotation
int lastCCX = -1;
int lastCCY = -1;
int lastCCZ = -1;

// ---------------- Curve config ----------------
enum CurveType { LINEAR, EXPONENTIAL };
CurveType curve = EXPONENTIAL; // toggle between LINEAR or EXPONENTIAL

// ---------------- Timing ----------------
unsigned long lastIMURead = 0;
const unsigned long imuInterval = 20; // 50 Hz

unsigned long ledOffTime = 0;
const unsigned long ledFlashDuration = 25;

void setup() {
  Serial.begin(115200);

  if (!IMU.begin()) {
    Serial.println("IMU init failed!");
    while (1);
  }

  Serial.println("Calibrating IMU...");
  calibrateIMU(calibrationSamples);
  Serial.println("IMU calibrated");

  pinMode(LED_BUILTIN, OUTPUT);
  digitalWrite(LED_BUILTIN, LOW);

  BLEMIDI.setHandleConnected([]() {
    isConnected = true;
    Serial.println("BLE MIDI connected");
  });

  BLEMIDI.setHandleDisconnected([]() {
    isConnected = false;
    Serial.println("BLE MIDI disconnected");
  });

  MIDI.begin();
}

// ---------------- Mapping function ----------------
int mapTiltToCC(float tilt) {
  tilt = constrain(tilt, -1.0, 1.0);

  if (abs(tilt) < deadZone) tilt = 0;

  if (curve == LINEAR) {
    return constrain(map(tilt * 100, -100, 100, 0, 127), 0, 127);
  } else if (curve == EXPONENTIAL) {
    float t = tilt >= 0 ? pow(tilt, 1.5) : -pow(-tilt, 1.5);
    return constrain(map(t * 100, -100, 100, 0, 127), 0, 127);
  }

  return 0;
}

void loop() {
  // 🔥 service BLE MIDI stack
  MIDI.read();

  unsigned long now = millis();

  // ---- IMU update (non-blocking) ----
  if (now - lastIMURead >= imuInterval) {
    lastIMURead = now;

    float ax, ay, az, gx, gy, gz;

    if (IMU.accelerationAvailable() && IMU.gyroscopeAvailable()) {
      IMU.readAcceleration(ax, ay, az);
      IMU.readGyroscope(gx, gy, gz);

      // smoothing
      axFiltered = alpha * ax + (1 - alpha) * axFiltered;
      ayFiltered = alpha * ay + (1 - alpha) * ayFiltered;
      azFiltered = alpha * az + (1 - alpha) * azFiltered;

      float axCorr = axFiltered - axBias;
      float ayCorr = ayFiltered - ayBias;
      float gzCorr = gz; // we can skip bias for now; optional

      // tilt normalized
      float tiltX = constrain(axCorr / maxTilt, -1.0, 1.0);
      float tiltY = constrain(ayCorr / maxTilt, -1.0, 1.0);
      float tiltZ = constrain(gzCorr / 180.0, -1.0, 1.0); // gz in deg/sec, normalize roughly

      // map to MIDI
      int ccValX = mapTiltToCC(tiltX);
      int ccValY = mapTiltToCC(tiltY);
      int ccValZ = mapTiltToCC(tiltZ);

      if (ccValX != lastCCX || ccValY != lastCCY || ccValZ != lastCCZ) {
        lastCCX = ccValX;
        lastCCY = ccValY;
        lastCCZ = ccValZ;

        if (isConnected) {
          MIDI.sendControlChange(ccX, ccValX, 1);
          MIDI.sendControlChange(ccY, ccValY, 1);
          MIDI.sendControlChange(ccZ, ccValZ, 1);

          digitalWrite(LED_BUILTIN, HIGH);
          ledOffTime = now + ledFlashDuration;
        }
      }
    }
  }

  // ---- Non-blocking LED off ----
  if (digitalRead(LED_BUILTIN) == HIGH && now >= ledOffTime) {
    digitalWrite(LED_BUILTIN, LOW);
  }
}

// ---------------- IMU calibration ----------------
void calibrateIMU(int samples) {
  float sumAx = 0, sumAy = 0, sumAz = 0;

  for (int i = 0; i < samples; i++) {
    MIDI.read();  // keep BLE alive

    float ax, ay, az;
    if (IMU.accelerationAvailable()) {
      IMU.readAcceleration(ax, ay, az);
      sumAx += ax;
      sumAy += ay;
      sumAz += az;
    }

    delay(5); // only during startup
  }

  axBias = sumAx / samples;
  ayBias = sumAy / samples;
  azBias = sumAz / samples;
}