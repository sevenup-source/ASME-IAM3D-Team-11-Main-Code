# ASME-IAM3D-Team-11-Main-Code
ASME-IAM3D-Team-11-Main-Code

# 6WD Rover – ESP32 Firmware V4

**Six-Wheel Drive | Front-Wheel Steering | RC Control | FPV-Ready**

ESP32-based firmware for a six-wheel-drive competition rover featuring front-wheel servo steering, radio receiver integration, motor control, battery monitoring, and FPV hardware integration.

The project is designed around modular firmware so additional hardware and functionality can be integrated as the rover develops.

> **Development status:** Firmware foundation / hardware integration in progress. The motor-driver model and radio receiver protocol have not yet been confirmed. Do not connect or operate the complete drivetrain until the hardware interfaces have been verified.

---

## 1. Project Overview

The objective is to develop a remotely operated rover capable of navigating challenging competition environments, including:

- Ice
- Sand
- Rocky terrain
- Obstacles approximately 4 inches (101.6 mm) high

The rover must also complete a pickup, towing, reverse drop-off, and parking sequence while operating through FPV video and radio control.

### Main Features

| Feature | Description | Status |
|---|---|---|
| Six-wheel drive | Independent control of six motors | Firmware foundation |
| Front steering | Servo-controlled steering | Implemented |
| Radio control | Six-channel receiver interface | PPM provisional |
| Forward/reverse | Bidirectional motor commands | Implemented |
| Emergency stop | Dedicated receiver channel | Implemented |
| Signal-loss protection | Stops motors when receiver signal disappears | Implemented |
| Battery monitoring | Battery voltage measurement | Disabled pending calibration |
| FPV integration | Camera, video switcher and VTX | Hardware integration pending |
| Lighting | Brake lights, indicators and hazards | Planned |
| Horn | Buzzer control | Planned |
| Trailer integration | Towing and drop-off support | Planned |

---

## 2. Hardware Components

### Main Electronics

| Component | Specification | Quantity |
|---|---|---:|
| Microcontroller | ESP32 Dev Module | 1 |
| Battery | 4S LiPo, 14.8 V nominal, 2200 mAh | 1 |
| Motor drivers | Dual-channel bidirectional drivers | 3 |
| DC motors | 12 V, 550 RPM, 37 mm gearbox | 6 |
| Steering servo | 25 kg, 180-degree digital servo | 1 |
| Voltage regulator | 5 V regulator, advertised 1.8 A | 1 |
| Radio system | 6-channel 2.4 GHz transmitter/receiver | 1 |

### FPV System

| Component | Description | Quantity |
|---|---|---:|
| FPV Camera | Caddx Ratel 2 | 1 |
| Video Transmitter | AKK FX2, 5.8 GHz | 1 |
| Video Switcher | Three-channel video switcher | 1 |

### Additional Components

- Inline fuse holders and blade fuses
- Power switches
- Wiring and electrical connectors
- Battery voltage divider
- Status LEDs
- Buzzer

---

## 3. Software Requirements

### Development Environment

- Arduino IDE
- ESP32 Arduino Board Package
- ESP32 Dev Module board selection
- ESP32Servo library

### Libraries

```cpp
#include <Arduino.h>
#include <ESP32Servo.h>
```

The current firmware uses Arduino's `analogWrite()` functionality for motor control.

The receiver implementation currently assumes a PPM signal. Bluepad32 is not required by this version.

---

## 4. Pin Configuration

The following pin assignments are defined in `Rover_Firmware_V4.ino`.

### Motor Control

| Motor | Position | IN1 | IN2 |
|---|---|---:|---:|
| FL | Front Left | GPIO 4 | GPIO 13 |
| FR | Front Right | GPIO 14 | GPIO 16 |
| ML | Middle Left | GPIO 17 | GPIO 18 |
| MR | Middle Right | GPIO 19 | GPIO 21 |
| RL | Rear Left | GPIO 22 | GPIO 23 |
| RR | Rear Right | GPIO 25 | GPIO 26 |

### Other Connections

| Component | ESP32 Pin |
|---|---:|
| Shared motor-driver STBY | GPIO 32 |
| Steering servo | GPIO 27 |
| PPM receiver input | GPIO 35 |
| Battery voltage input | GPIO 34 |
| Status LED | GPIO 33 |

**Motor driver requirements:**

The current implementation assumes TB6612FNG-compatible drivers.

For this configuration:
- Each driver must provide two bidirectional motor channels.
- PWMA and PWMB must be held HIGH for both channels.
- All three STBY inputs are assumed to share GPIO 32.
- Each motor channel uses two direction inputs.

The six direction-input pairs are not a universal motor-driver interface. The final wiring must be revised if different drivers arrive.

GPIO 4 is a boot-strapping pin on the ESP32. Its electrical loading must be checked to ensure reliable startup.

---

## 5. Radio Receiver Configuration

The initial firmware uses a six-channel PPM receiver interface.

### Channel Assignments

| Channel | Function | Purpose |
|---|---|---|
| CH1 | Steering | Front servo |
| CH2 | Throttle | Forward and reverse |
| CH3 | Arm | Enables rover operation |
| CH4 | Emergency stop | Disables motor operation |
| CH5 | Auxiliary 1 | Reserved |
| CH6 | Auxiliary 2 | Reserved |

### Receiver Input Values

The firmware initially assumes:

| Signal | Value |
|---|---:|
| Minimum | 1000 µs |
| Center | 1500 µs |
| Maximum | 2000 µs |

These values must be verified against the actual transmitter and receiver.

**Important:** Six-channel receivers do not necessarily provide PPM output. If the arriving receiver uses individual PWM, iBUS, SBUS, or another protocol, the receiver interface must be adapted.

---

## 6. Steering System

The rover uses front-wheel servo steering.

Initial configuration:

```cpp
#define SERVO_CENTER 90
#define SERVO_LEFT_LIMIT 55
#define SERVO_RIGHT_LIMIT 125
```

These are provisional software limits.

The actual steering center and endpoints must be calibrated mechanically to prevent excessive steering travel or linkage binding.

The servo requires an appropriately rated external power supply. Do not assume the listed 1.8 A regulator can support it.

---

## 7. Motor Control

The firmware defines six independent motor channels.

```cpp
enum MotorPosition {
    FRONT_LEFT = 0,
    FRONT_RIGHT,
    MIDDLE_LEFT,
    MIDDLE_RIGHT,
    REAR_LEFT,
    REAR_RIGHT
};
```

Motor control is organized around:

```cpp
void setMotor(int index, int speed);

void driveRover(int speed);

void stopAllMotors();
```

### Speed Configuration

```cpp
#define MAX_PWM 100
#define MAX_PWM_REVERSE 100
```

The initial speed limit is deliberately conservative.

The motor direction and PWM behavior must be tested with the actual driver boards before increasing the limits.

---

## 8. FPV System Architecture

The FPV video system operates separately from the ESP32's motor-control processing.

### Video Signal Path

```text
Caddx Ratel 2 Camera
         |
         v
   Video Switcher
         |
         v
    AKK FX2 VTX
         |
         v
   FPV Receiver
         |
         v
    Video Display
```

The ESP32 does not decode or process the analog video signal.

The video switcher and VTX may be controlled through the ESP32 if their actual control interfaces support it.

The exact switcher control protocol and VTX configuration interface remain to be identified.

---

## 9. Battery Monitoring

The firmware includes an optional battery voltage monitoring function.

Current configuration:

```cpp
#define BATTERY_MONITOR_ENABLED 0
#define BATTERY_DIVIDER_RATIO 0.0f
```

Battery monitoring is disabled until the voltage divider is selected, measured, and calibrated.

The battery is a 4S LiPo:

| Battery Condition | Voltage |
|---|---:|
| Nominal | 14.8 V |
| Fully charged | 16.8 V |

The existing example thresholds are:

```cpp
#define BATTERY_WARNING 14.0f
#define BATTERY_CUTOFF 13.2f
```

These are provisional thresholds, not validated battery-management settings. A proper low-voltage strategy must consider individual cell voltages, load sag, and manufacturer specifications.

Never connect the battery directly to an ESP32 ADC pin.

---

## 10. Safety Features

The firmware includes basic protective behavior.

### Receiver Signal Loss

If the receiver signal becomes invalid or times out:

- The rover disarms.
- Motor commands are set to zero.
- Motor-driver standby is disabled.
- Steering returns to its configured center.

### Emergency Stop

A dedicated receiver channel is used for emergency-stop control.

The rover must be deliberately re-armed after an emergency-stop event.

### Low Battery

The battery-monitoring function can disarm the rover when the configured cutoff is reached.

This feature remains disabled until voltage measurement is calibrated.

**Note:** These software protections do not replace a physical emergency disconnect, appropriate fusing, or hardware-level motor safety.

---

## 11. Installation

### Step 1: Install Arduino IDE

Download:

https://www.arduino.cc/en/software

### Step 2: Install ESP32 Board Support

In Arduino IDE:

1. Open Preferences.
2. Locate Additional Boards Manager URLs.
3. Add the Espressif ESP32 board package URL:

https://espressif.github.io/arduino-esp32/package_esp32_index.json

4. Open Boards Manager.
5. Search for ESP32.
6. Install the Espressif Systems package.

### Step 3: Install ESP32Servo

1. Open Library Manager.
2. Search for `ESP32Servo`.
3. Install the library.

### Step 4: Configure the Board

Select:

```text
Board: ESP32 Dev Module
Upload Speed: 115200
Monitor Speed: 115200
```

### Step 5: Upload Firmware

Open:

```text
Rover_Firmware_V4.ino
```

Compile and upload after verifying that the hardware is disconnected or safely isolated during initial firmware testing.

---

## 12. Project Development Roadmap

### Phase 1 – Firmware Foundation

- [x] ESP32 initialization
- [x] Six motor software channels
- [x] Front servo steering
- [x] PPM receiver interface
- [x] Basic receiver failsafe
- [x] Emergency-stop logic
- [x] Optional battery-monitoring implementation

### Phase 2 – Hardware Integration

- [ ] Identify motor-driver models
- [ ] Verify motor-driver electrical ratings
- [ ] Identify receiver protocol
- [ ] Verify six motor outputs
- [ ] Calibrate steering
- [ ] Verify battery monitoring
- [ ] Finalize GPIO allocation

### Phase 3 – FPV Integration

- [ ] Verify camera video output
- [ ] Verify video transmitter
- [ ] Verify video switcher
- [ ] Implement switcher control if supported
- [ ] Integrate auxiliary transmitter controls if supported

### Phase 4 – Additional Rover Features

- [ ] Brake lights
- [ ] Left and right indicators
- [ ] Hazard lights
- [ ] Horn
- [ ] Adjustable driving profiles
- [ ] Trailer-related auxiliary controls
- [ ] Improved motor calibration
- [ ] Additional diagnostics

### Phase 5 – Competition Testing

- [ ] Verify starting dimensions
- [ ] Test ice traction
- [ ] Test sand traction
- [ ] Test 4-inch rock obstacles
- [ ] Test trailer pickup
- [ ] Test 250 g payload towing
- [ ] Test reverse drop-off
- [ ] Test final parking

---

## 13. Known Limitations

This firmware is a development foundation, not a fully validated competition release.

The following issues must be resolved:

1. The exact motor-driver models are unknown.
2. The PPM receiver protocol has not been confirmed.
3. Motor-driver PWM-enable wiring must be established.
4. The 4S battery voltage must be made compatible with the motor drivers and 12 V motors.
5. The steering servo requires an appropriately rated power supply.
6. Battery ADC calibration has not been completed.
7. FPV switcher control has not been implemented.
8. Lighting and horn functionality from the earlier firmware have not yet been ported.
9. Actual motor direction and steering calibration remain untested.

Do not consider the firmware ready for autonomous or unattended operation.

---

## 14. Project Goals

The long-term goal is a reliable, modular six-wheel-drive rover that can:

- Operate through radio control and FPV.
- Navigate ice, sand, and rocky terrain.
- Fit inside the required 38.1 cm starting cube.
- Tow the supplied 250 g trailer payload.
- Complete pickup, towing, reverse drop-off, and parking.
- Use an additively manufactured chassis and modular mechanical components.
- Maintain reliable operation throughout the competition.

The software and mechanical designs will be developed together to ensure that the final rover's electronics, drivetrain, steering, and auxiliary systems work as one integrated platform.

---

**Project:** 6WD Competition Rover  
**Controller:** ESP32 Dev Module  
**Firmware:** V4 – Development Foundation  
**Programming Language:** C++ / Arduino  
**CAD Software:** SolidWorks  
**3D Printer:** Bambu Lab  
**Development Status:** In Progress