
/*
==============================================================
  ROVER FIRMWARE V4
  ESP32 Dev Module
  6WD Rover - Front Wheel Steering - FPV Ready

  Hardware architecture:
  - ESP32 Dev Module
  - 3 x dual-channel TB6612-compatible motor drivers
  - 6 x 12V DC gearmotors
  - 1 x 25kg steering servo
  - 4S LiPo battery
  - 6-channel radio receiver (PPM interface initially)
  - Analog FPV camera and VTX (independent video path)

  IMPORTANT:
  This version assumes TB6612FNG-compatible drivers.
  PWM is applied to AIN/BIN direction inputs.
  PWMA/PWMB must be held HIGH.
  All three STBY inputs share GPIO 32.

  Receiver input currently assumes PPM.
  Verify receiver protocol before connecting.

  Created: December 2026
==============================================================
*/

#include <Arduino.h>
#include <ESP32Servo.h>

// ============================================================
// 1. CONFIGURATION
// ============================================================

// Motor driver configuration
#define DRIVER_TB6612_COMPATIBLE 1

// Receiver configuration
#define RECEIVER_PPM 1

// Battery monitoring is disabled until the divider is measured.
#define BATTERY_MONITOR_ENABLED 0

// ============================================================
// 2. PIN DEFINITIONS
// ============================================================

// FRONT LEFT
#define FL_IN1 4
#define FL_IN2 13

// FRONT RIGHT
#define FR_IN1 14
#define FR_IN2 16

// MIDDLE LEFT
#define ML_IN1 17
#define ML_IN2 18

// MIDDLE RIGHT
#define MR_IN1 19
#define MR_IN2 21

// REAR LEFT
#define RL_IN1 22
#define RL_IN2 23

// REAR RIGHT
#define RR_IN1 25
#define RR_IN2 26

// Shared motor-driver standby
#define PIN_STBY 32

// Steering
#define PIN_SERVO 27

// Receiver
#define PIN_RECEIVER 35

// Battery monitoring
#define PIN_BATTERY 34

// Status indicator
#define PIN_STATUS_LED 33

// ============================================================
// 3. TUNING SETTINGS
// ============================================================

// Servo calibration
#define SERVO_CENTER 90
#define SERVO_LEFT_LIMIT 55
#define SERVO_RIGHT_LIMIT 125

#define SERVO_MIN_US 1200
#define SERVO_MAX_US 1800

// Motor speed
// Begin testing with limited power.
#define MAX_PWM 100
#define MAX_PWM_REVERSE 100

// Input calibration
#define RC_MIN 1000
#define RC_CENTER 1500
#define RC_MAX 2000

#define RC_DEADBAND 40

// Receiver failsafe
#define RECEIVER_TIMEOUT_MS 150

// Battery thresholds
#define BATTERY_WARNING 14.0f
#define BATTERY_CUTOFF 13.2f

// Battery divider ratio MUST be measured.
// Example: 2.0 means the divider reduces voltage by 2.
#define BATTERY_DIVIDER_RATIO 0.0f

// Receiver channel mapping (zero-based)
#define CH_STEERING 0
#define CH_THROTTLE 1
#define CH_ARM 2
#define CH_ESTOP 3
#define CH_AUX1 4
#define CH_AUX2 5

// ============================================================
// 4. MOTOR STRUCTURE
// ============================================================

struct Motor {
  uint8_t in1;
  uint8_t in2;
  int currentSpeed;
};

// Six independently addressable motors
Motor motors[6] = {
  {FL_IN1, FL_IN2, 0},
  {FR_IN1, FR_IN2, 0},
  {ML_IN1, ML_IN2, 0},
  {MR_IN1, MR_IN2, 0},
  {RL_IN1, RL_IN2, 0},
  {RR_IN1, RR_IN2, 0}
};

enum MotorPosition {
  FRONT_LEFT = 0,
  FRONT_RIGHT,
  MIDDLE_LEFT,
  MIDDLE_RIGHT,
  REAR_LEFT,
  REAR_RIGHT
};

// ============================================================
// 5. GLOBAL OBJECTS
// ============================================================

Servo steeringServo;

bool roverArmed = false;
bool receiverConnected = false;
bool emergencyStop = false;
bool lowBattery = false;

int currentThrottle = 0;
int currentSteering = SERVO_CENTER;

float batteryVoltage = 0.0f;

unsigned long lastStatusUpdate = 0;
unsigned long lastBatteryUpdate = 0;
unsigned long lastDebugUpdate = 0;

// ============================================================
// 6. PPM RECEIVER
// ============================================================

#if RECEIVER_PPM

#define PPM_CHANNEL_COUNT 6
#define PPM_SYNC_GAP 3000

volatile uint16_t ppmChannels[PPM_CHANNEL_COUNT] = {
  1500, 1500, 1000, 1000, 1000, 1000
};

volatile uint8_t ppmIndex = 0;
volatile uint32_t lastValidFrame = 0;
volatile uint32_t previousEdge = 0;

void IRAM_ATTR ppmInterrupt() {

  uint32_t now = micros();
  uint32_t pulse = now - previousEdge;

  previousEdge = now;

  if (pulse > PPM_SYNC_GAP) {

    if (ppmIndex >= PPM_CHANNEL_COUNT) {
      lastValidFrame = now;
    }

    ppmIndex = 0;
    return;
  }

  if (pulse >= 800 && pulse <= 2200) {

    if (ppmIndex < PPM_CHANNEL_COUNT) {
      ppmChannels[ppmIndex] = pulse;
      ppmIndex++;
    }
  }
}

bool readReceiver(uint16_t output[]) {

  noInterrupts();

  uint32_t frameTime = lastValidFrame;

  for (int i = 0; i < PPM_CHANNEL_COUNT; i++) {
    output[i] = ppmChannels[i];
  }

  interrupts();

  uint32_t now = micros();

  if (frameTime == 0) {
    return false;
  }

  if ((now - frameTime) > RECEIVER_TIMEOUT_MS * 1000UL) {
    return false;
  }

  for (int i = 0; i < PPM_CHANNEL_COUNT; i++) {

    if (output[i] < 900 || output[i] > 2100) {
      return false;
    }
  }

  return true;
}

#endif

// ============================================================
// 7. MOTOR CONTROL
// ============================================================

// TB6612-compatible control.
//
// PWMA/PWMB must be held HIGH.
// Direction pins receive PWM.
//
// This method is NOT compatible with every dual H-bridge.

void initializeMotor(Motor &motor) {

  pinMode(motor.in1, OUTPUT);
  pinMode(motor.in2, OUTPUT);

  analogWrite(motor.in1, 0);
  analogWrite(motor.in2, 0);

  motor.currentSpeed = 0;
}

void setMotor(int index, int speed) {

  if (index < 0 || index >= 6) return;

  speed = constrain(speed, -255, 255);

  Motor &motor = motors[index];

  if (!roverArmed || emergencyStop || lowBattery) {
    speed = 0;
  }

  int pwm = abs(speed);

  if (speed > 0) {

    analogWrite(motor.in1, pwm);
    analogWrite(motor.in2, 0);

  } else if (speed < 0) {

    analogWrite(motor.in1, 0);
    analogWrite(motor.in2, pwm);

  } else {

    analogWrite(motor.in1, 0);
    analogWrite(motor.in2, 0);
  }

  motor.currentSpeed = speed;
}

void stopAllMotors() {

  for (int i = 0; i < 6; i++) {

    analogWrite(motors[i].in1, 0);
    analogWrite(motors[i].in2, 0);

    motors[i].currentSpeed = 0;
  }
}

// ============================================================
// 8. SIX-WHEEL DRIVE
// ============================================================

void driveRover(int speed) {

  speed = constrain(speed, -MAX_PWM_REVERSE, MAX_PWM);

  if (!roverArmed || emergencyStop || lowBattery) {
    stopAllMotors();
    return;
  }

  // All six wheels receive the same base speed.
  // Individual calibration can be added later.

  for (int i = 0; i < 6; i++) {
    setMotor(i, speed);
  }

  currentThrottle = speed;
}

// ============================================================
// 9. STEERING
// ============================================================

void initializeSteering() {

  steeringServo.setPeriodHertz(50);

  steeringServo.attach(
    PIN_SERVO,
    500,
    2400
  );

  steeringServo.write(SERVO_CENTER);

  currentSteering = SERVO_CENTER;
}

void setSteering(int receiverValue) {

  receiverValue = constrain(
    receiverValue,
    RC_MIN,
    RC_MAX
  );

  int angle;

  if (abs(receiverValue - RC_CENTER) < RC_DEADBAND) {

    angle = SERVO_CENTER;

  } else {

    angle = map(
      receiverValue,
      RC_MIN,
      RC_MAX,
      SERVO_LEFT_LIMIT,
      SERVO_RIGHT_LIMIT
    );
  }

  angle = constrain(
    angle,
    SERVO_LEFT_LIMIT,
    SERVO_RIGHT_LIMIT
  );

  int pulse = map(
    angle,
    0,
    180,
    SERVO_MIN_US,
    SERVO_MAX_US
  );

  steeringServo.writeMicroseconds(pulse);

  currentSteering = angle;
}

// ============================================================
// 10. SAFETY SYSTEM
// ============================================================

void disarmRover() {

  roverArmed = false;
  currentThrottle = 0;

  stopAllMotors();

  digitalWrite(PIN_STBY, LOW);

  steeringServo.write(SERVO_CENTER);

  currentSteering = SERVO_CENTER;
}

void emergencyStopRover() {

  emergencyStop = true;

  disarmRover();

  Serial.println("[SAFETY] EMERGENCY STOP");
}

void updateSafety() {

  uint16_t channels[PPM_CHANNEL_COUNT];

  receiverConnected = readReceiver(channels);

  if (!receiverConnected) {

    disarmRover();

    Serial.println("[SAFETY] Receiver signal lost");

    return;
  }

  bool armSwitch = channels[CH_ARM] > 1700;
  bool stopSwitch = channels[CH_ESTOP] > 1700;

  if (stopSwitch) {

    emergencyStopRover();

    return;
  }

  // Require the emergency-stop switch to be released
  // and the arming switch to be deliberately activated.

  if (emergencyStop) {

    if (channels[CH_ESTOP] < 1300) {
      emergencyStop = false;
    }

    disarmRover();

    return;
  }

  if (!armSwitch) {

    disarmRover();

    return;
  }

  if (lowBattery) {

    disarmRover();

    return;
  }

  if (!roverArmed) {

    stopAllMotors();

    digitalWrite(PIN_STBY, HIGH);

    roverArmed = true;

    Serial.println("[SAFETY] Rover armed");
  }
}

// ============================================================
// 11. BATTERY MONITORING
// ============================================================

void updateBattery() {

#if BATTERY_MONITOR_ENABLED

  if (BATTERY_DIVIDER_RATIO <= 0.0f) {
    return;
  }

  if (millis() - lastBatteryUpdate < 1000) {
    return;
  }

  lastBatteryUpdate = millis();

  uint32_t total = 0;

  for (int i = 0; i < 10; i++) {
    total += analogRead(PIN_BATTERY);
  }

  float average = total / 10.0f;

  float adcVoltage = average * (3.3f / 4095.0f);

  batteryVoltage = adcVoltage * BATTERY_DIVIDER_RATIO;

  Serial.printf(
    "[BATTERY] Voltage: %.2f V\n",
    batteryVoltage
  );

  if (batteryVoltage <= BATTERY_CUTOFF) {

    lowBattery = true;

    disarmRover();

    Serial.println("[BATTERY] LOW VOLTAGE CUTOFF");

  } else if (batteryVoltage <= BATTERY_WARNING) {

    Serial.println("[BATTERY] WARNING: LOW BATTERY");
  }

#endif
}

// ============================================================
// 12. STATUS INDICATOR
// ============================================================

void updateStatusLED() {

  if (millis() - lastStatusUpdate < 250) {
    return;
  }

  lastStatusUpdate = millis();

  if (!receiverConnected || emergencyStop || lowBattery) {

    digitalWrite(PIN_STATUS_LED, LOW);

  } else if (roverArmed) {

    digitalWrite(PIN_STATUS_LED, HIGH);

  } else {

    digitalWrite(
      PIN_STATUS_LED,
      !digitalRead(PIN_STATUS_LED)
    );
  }
}

// ============================================================
// 13. DEBUGGING
// ============================================================

void printDiagnostics(uint16_t channels[]) {

  if (millis() - lastDebugUpdate < 500) {
    return;
  }

  lastDebugUpdate = millis();

  Serial.printf(
    "[ROVER] Armed:%d Receiver:%d "
    "Throttle:%d Steering:%d "
    "Battery:%.2fV\n",
    roverArmed,
    receiverConnected,
    currentThrottle,
    currentSteering,
    batteryVoltage
  );

  Serial.printf(
    "[RC] Steering:%d Throttle:%d "
    "Arm:%d EStop:%d\n",
    channels[CH_STEERING],
    channels[CH_THROTTLE],
    channels[CH_ARM],
    channels[CH_ESTOP]
  );
}

// ============================================================
// 14. CONTROLLER PROCESSING
// ============================================================

void processController() {

  uint16_t channels[PPM_CHANNEL_COUNT];

  if (!readReceiver(channels)) 
  {
    receiverConnected = false;
    disarmRover();
    return;
  }

  receiverConnected = true;

  // Safety checks before accepting driving commands.
  updateSafety();

  if (!roverArmed) {

    stopAllMotors();

    return;
  }

  // Steering
  setSteering(channels[CH_STEERING]);

  // Throttle
  int throttleInput = channels[CH_THROTTLE];

  int throttle = 0;

  if (abs(throttleInput - RC_CENTER) > RC_DEADBAND) {

    throttle = map(
      throttleInput,
      RC_MIN,
      RC_MAX,
      -MAX_PWM_REVERSE,
      MAX_PWM
    );
  }

  throttle = constrain(
    throttle,
    -MAX_PWM_REVERSE,
    MAX_PWM
  );

  driveRover(throttle);

  printDiagnostics(channels);
}

// ============================================================
// 15. SETUP
// ============================================================

void setup() {

  Serial.begin(115200);

  Serial.println();
  Serial.println("=================================");
  Serial.println("      ROVER FIRMWARE V4");
  Serial.println("=================================");

  // Status LED
  pinMode(PIN_STATUS_LED, OUTPUT);
  digitalWrite(PIN_STATUS_LED, LOW);

  // Motor drivers
  pinMode(PIN_STBY, OUTPUT);

  // Keep all motor drivers disabled during initialization.
  digitalWrite(PIN_STBY, LOW);

  for (int i = 0; i < 6; i++) {
    initializeMotor(motors[i]);
  }

  stopAllMotors();

  // Servo
  initializeSteering();

  // Receiver
  pinMode(PIN_RECEIVER, INPUT);

  attachInterrupt(
    digitalPinToInterrupt(PIN_RECEIVER),
    ppmInterrupt,
    RISING
  );

#if BATTERY_MONITOR_ENABLED
  pinMode(PIN_BATTERY, INPUT);
#endif

  // Ensure motors remain disabled.
  digitalWrite(PIN_STBY, LOW);

  Serial.println("[INIT] Six motor channels initialized");
  Serial.println("[INIT] Front steering initialized");
  Serial.println("[INIT] PPM receiver initialized");

#if !BATTERY_MONITOR_ENABLED
  Serial.println("[INIT] Battery monitor disabled");
#endif

  Serial.println("[INIT] Waiting for receiver signal");
  Serial.println("[INIT] Rover remains DISARMED");
}

// ============================================================
// 16. MAIN LOOP
// ============================================================

void loop() {

  processController();

  updateBattery();

  updateStatusLED();

  // No blocking delays.
}

//Cameras
//TestTestTest











