
#include <Arduino.h>

// ===================================
// GANTRY CRANE MOTOR CONTROL
// F = Accelerate to 100% PWM
// S = Decelerate to 0% PWM
// No automatic stop
// ===================================

// MOTOR DRIVER PINS
const byte M1A = 5;
const byte M1B = 6;
const byte M2A = 9;
const byte M2B = 10;

// PWM SETTINGS
const int MAX_PWM = 255;

// RAMP TIMES (milliseconds)
const unsigned long ACCEL_TIME = 2000;
const unsigned long DECEL_TIME = 2000;

// MOTOR STATES
enum MotorState {
  STOPPED,
  ACCELERATING,
  RUNNING,
  DECELERATING
};

MotorState state = STOPPED;

// VARIABLES
int currentPWM = 0;
int rampStartPWM = 0;

unsigned long rampStartTime = 0;

// ===================================
// MOTOR CONTROL
// ===================================

void setMotorPWM(int pwm) {

  pwm = constrain(pwm, 0, 255);

  // All four motors forward
  analogWrite(M1A, pwm);
  analogWrite(M1B, 0);

  analogWrite(M2A, pwm);
  analogWrite(M2B, 0);
}

// ===================================
// START MOTOR
// ===================================

void startMotor() {

  if (state == RUNNING ||
      state == ACCELERATING) {
    return;
  }

  rampStartPWM = currentPWM;
  rampStartTime = millis();

  state = ACCELERATING;

  Serial.println();
  Serial.println("ACCELERATING TO 100% PWM");
}

// ===================================
// STOP MOTOR
// ===================================

void stopMotor() {

  if (state == STOPPED ||
      state == DECELERATING) {
    return;
  }

  rampStartPWM = currentPWM;
  rampStartTime = millis();

  state = DECELERATING;

  Serial.println();
  Serial.println("DECELERATING TO 0% PWM");
}

// ===================================
// UPDATE MOTOR
// ===================================

void updateMotor() {

  unsigned long elapsed =
    millis() - rampStartTime;

  // ACCELERATION
  if (state == ACCELERATING) {

    if (elapsed >= ACCEL_TIME) {

      currentPWM = MAX_PWM;
      state = RUNNING;

      Serial.println(
        "100% PWM REACHED - RUNNING"
      );

    } else {

      currentPWM =
        rampStartPWM +
        (long)(MAX_PWM - rampStartPWM) *
        elapsed / ACCEL_TIME;
    }

    setMotorPWM(currentPWM);
  }

  // RUNNING CONTINUOUSLY
  else if (state == RUNNING) {

    currentPWM = MAX_PWM;
    setMotorPWM(currentPWM);
  }

  // DECELERATION
  else if (state == DECELERATING) {

    if (elapsed >= DECEL_TIME) {

      currentPWM = 0;
      state = STOPPED;

      setMotorPWM(0);

      Serial.println(
        "MOTOR DRIVE OFF"
      );

    } else {

      currentPWM =
        rampStartPWM -
        (long)rampStartPWM *
        elapsed / DECEL_TIME;

      setMotorPWM(currentPWM);
    }
  }
}

// ===================================
// SETUP
// ===================================

void setup() {

  Serial.begin(115200);

  pinMode(M1A, OUTPUT);
  pinMode(M1B, OUTPUT);
  pinMode(M2A, OUTPUT);
  pinMode(M2B, OUTPUT);

  setMotorPWM(0);

  Serial.println();
  Serial.println("======================");
  Serial.println("GANTRY CRANE READY");
  Serial.println("======================");

  Serial.println("F = Start");
  Serial.println("S = Stop");

  Serial.println();
  Serial.println("Acceleration: 2 seconds");
  Serial.println("Deceleration: 2 seconds");
  Serial.println("No automatic stop");
}

// ===================================
// MAIN LOOP
// ===================================

void loop() {

  // SERIAL COMMANDS
  while (Serial.available() > 0) {

    char command = Serial.read();

    if (command == 'F' ||
        command == 'f') {

      startMotor();
    }

    else if (command == 'S' ||
             command == 's') {

      stopMotor();
    }
  }

  // NON-BLOCKING MOTOR UPDATE
  updateMotor();
}
