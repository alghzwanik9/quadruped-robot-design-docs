/**
 * @file servo_zero_calibration.ino
 * @brief Servo 90-Degree Zero-Position Calibration Sketch for Quadruped Robot
 * @details Centers all servo actuators (SG90 / MG90S) to 90 degrees prior to mechanical linkage mounting.
 *          Supports both Direct GPIO PWM pins and PCA9685 I2C 16-Channel PWM Drivers.
 *
 * Calibration Protocol:
 * 1. Power the microcontroller and servo driver with an external 5V/3A+ power supply (common GND).
 * 2. Upload this sketch.
 * 3. Observe all servos rotating smoothly to 90 degrees (mid-point).
 * 4. Mount servo horns, leg linkages, and brackets perpendicularly at this exact 90-degree position.
 */

#include <Arduino.h>

// Set to 1 to use PCA9685 I2C Driver, or 0 for direct Arduino GPIO pins
#define USE_PCA9685 0

#if USE_PCA9685
  #include <Wire.h>
  #include <Adafruit_PWMServoDriver.h>

  Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver(0x40);

  #define SERVOMIN  125 // Minimum pulse length count (out of 4096) for 0 deg (~500us)
  #define SERVOMAX  575 // Maximum pulse length count (out of 4096) for 180 deg (~2500us)
  #define SERVO_FREQ 50 // Standard analog servo update rate (50Hz)

  const int TOTAL_SERVOS = 8; // Adjust to 8 or 12 depending on DoF configuration
#else
  #include <Servo.h>

  const int SERVO_PINS[] = {2, 3, 4, 5, 6, 7, 8, 9}; // Digital PWM pins for 8-DoF setup
  const int TOTAL_SERVOS = sizeof(SERVO_PINS) / sizeof(SERVO_PINS[0]);
  Servo servos[TOTAL_SERVOS];
#endif

const int CALIBRATION_ANGLE = 90; // Default zero reference (mid-point)

void setup() {
  Serial.begin(115200);
  while (!Serial) { delay(10); }

  Serial.println(F("=================================================="));
  Serial.println(F("   QUADRUPED ROBOT - SERVO ZERO CALIBRATION       "));
  Serial.println(F("=================================================="));
  Serial.print(F("[INFO] Total Servos to calibrate: "));
  Serial.println(TOTAL_SERVOS);
  Serial.print(F("[INFO] Target Mid-Point Angle: "));
  Serial.print(CALIBRATION_ANGLE);
  Serial.println(F(" deg"));

#if USE_PCA9685
  Serial.println(F("[INIT] Initializing PCA9685 I2C Servo Driver..."));
  pwm.begin();
  pwm.setOscillatorFrequency(27000000);
  pwm.setPWMFreq(SERVO_FREQ);
  delay(100);

  int pulseWidth = map(CALIBRATION_ANGLE, 0, 180, SERVOMIN, SERVOMAX);
  for (int i = 0; i < TOTAL_SERVOS; i++) {
    Serial.print(F("[PCA9685] Centering Channel "));
    Serial.print(i);
    Serial.print(F(" to pulse length: "));
    Serial.println(pulseWidth);
    pwm.setPWM(i, 0, pulseWidth);
    delay(100); // Progressive staggering to avoid power supply current spikes
  }
#else
  Serial.println(F("[INIT] Attaching servos directly to Arduino GPIO pins..."));
  for (int i = 0; i < TOTAL_SERVOS; i++) {
    Serial.print(F("[GPIO] Attaching Servo "));
    Serial.print(i);
    Serial.print(F(" on Pin "));
    Serial.println(SERVO_PINS[i]);
    
    servos[i].attach(SERVO_PINS[i], 500, 2500);
    servos[i].write(CALIBRATION_ANGLE);
    delay(100); // Soft start to prevent current inrush
  }
#endif

  Serial.println(F("--------------------------------------------------"));
  Serial.println(F("[SUCCESS] All servos centered at 90 degrees."));
  Serial.println(F("[ACTION] You may now attach horns and leg linkages"));
  Serial.println(F("         in their mechanical neutral/orthogonal pose."));
  Serial.println(F("=================================================="));
}

void loop() {
  // Maintain holding torque at 90 degrees
  delay(1000);
}
