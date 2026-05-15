# WobbleGlove

WobbleGlove turns an **Arduino Nano 33 BLE Rev2** into a wireless motion controller that streams its tilt as **BLE-MIDI CC messages**. The onboard IMU's accelerometer readings are smoothed, bias-calibrated, and mapped to MIDI CCs 71 / 74 / 76 (X / Y / Z), so any BLE-MIDI-aware DAW or synth can use glove motion to modulate parameters.

## Hardware

- Arduino Nano 33 BLE Rev2 (uses the BMI270 + BMM150 IMU)
- USB cable for flashing

## Setup

### 1. Install the Arduino IDE

Download and install the Arduino IDE 2.x from [arduino.cc/en/software](https://www.arduino.cc/en/software).

### 2. Install the board package

1. Open the IDE → **Tools → Board → Boards Manager...**
2. Search for **"Mbed OS Nano"**
3. Install **Arduino Mbed OS Nano Boards** (by Arduino)
4. Select **Tools → Board → Arduino Mbed OS Nano Boards → Arduino Nano 33 BLE**
5. Plug in the board and pick its port under **Tools → Port**

### 3. Install the libraries

Open **Sketch → Include Library → Manage Libraries...** and install:

- **Arduino_BMI270_BMM150** (by Arduino) — onboard IMU driver
- **BLE-MIDI** (by lathoub) — BLE-MIDI transport
  - When prompted, accept its dependencies (this pulls in **MIDI Library** by Forty Seven Effects and **ArduinoBLE**)

### 4. Patch the BLE-MIDI library

The BLE-MIDI library ships with a small bug in its ArduinoBLE backend that prevents the sketch from compiling. You'll see this error:

```
error: 'SERVICE_UUID' was not declared in this scope
   suggested alternative: 'bleMidi::SERVICE_UUID'
error: 'CHARACTERISTIC_UUID' was not declared in this scope
   suggested alternative: 'bleMidi::CHARACTERISTIC_UUID'
```

Open this file in any text editor:

```
~/Documents/Arduino/libraries/BLE-MIDI/src/hardware/BLEMIDI_ArduinoBLE.h
```

Near the top, change:

```cpp
BLEService midiService(SERVICE_UUID);
BLEStringCharacteristic midiChar(CHARACTERISTIC_UUID,
```

to:

```cpp
BLEService midiService(bleMidi::SERVICE_UUID);
BLEStringCharacteristic midiChar(bleMidi::CHARACTERISTIC_UUID,
```

Save the file and re-compile.

> **Note:** If you ever update or reinstall the BLE-MIDI library through the Library Manager, this patch will be overwritten and you'll need to reapply it.

### 5. Upload

Open `main/main.ino` and click **Upload**. If the upload hangs, double-tap the board's reset button to force bootloader mode and try again.

## Project layout

```
main/
  main.ino              Arduino entrypoint: hardware setup + 50Hz loop, MIDI mapping
  IMUProcessor.h/.cpp   Pure signal processing (smoothing, bias, yaw integration, tilt → CC mapping)
test/
  doctest.h             Single-header test framework
  IMUProcessor_test.cpp Unit tests for the pure logic
  Makefile              `make test` builds & runs on host
```

The `main/*.cpp` and `main/*.h` files compile both as part of the Arduino sketch (the IDE picks up siblings automatically) and as plain C++ on a host machine — they avoid Arduino headers and use `<cmath>` / `<algorithm>`.

## Tests

The pure signal-processing logic can be tested on your laptop with no Arduino dependency:

```sh
cd test
make test
```

Requires `clang++` (or set `CXX=g++`) and C++17.

## Usage

Once flashed, the board advertises over BLE as **"WobbleGlove"**. Pair it with any BLE-MIDI receiver (e.g. macOS Audio MIDI Setup → MIDI Studio → Bluetooth, or a DAW with native BLE-MIDI support) and tilting the glove will emit MIDI CC values on channel 1:

| Axis | CC | Motion | MPE role |
| ---- | -- | ------ | -------- |
| X    | 71 | side-to-side | Pitch Bend |
| Y    | 74 | forward / back | Timbre |
| Z    | 76 | twist / rotation | Aftertouch / Channel Pressure |

CCs 71 / 74 / 76 are the standard MPE-style "three dimensions of expression" — most synths and DAWs already map them to those roles by default.

### Flick gesture

Each downward smack of the glove toggles a note (note 60, channel 1): the first smack fires **note-on**, the next smack fires **note-off**, and so on. While the note is held, rotation keeps driving the three CCs on the same channel, so you can modulate the sustained note with tilt and yaw. The detector uses the high-pass residual between raw and smoothed Z-axis accel (palm-out direction), so only sharp impulses past `flickThreshold` (~1.5 g) count — tilt-axis CC modulation can't cross-trigger it because it lives on a separate axis. After each fire the detector stays disarmed until the residual stays inside `flickRearmThreshold` (±0.2 g) for at least `flickRearmSeconds` (0.3 s), which rejects the secondary spike a hand produces during the impact bounce. All knobs are in `IMUProcessor::Config`.
