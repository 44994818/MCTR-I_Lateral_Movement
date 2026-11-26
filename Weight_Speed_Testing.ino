
#include <Arduino.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include <ctype.h>

// ============================================
// GANTRY CRANE - 100% PWM SPEED TEST
//
// 1. Gradually accelerate to 100% PWM
// 2. Reset encoder and timer
// 3. Measure next 1 metre at 100% PWM
// 4. Record maximum speed using 16 counts
// 5. Gradually decelerate
// ============================================

// ---------- HALL SENSORS ----------
const byte HALL_A = 2;
const byte HALL_B = 3;

// ---------- MOTOR DRIVER PINS ----------
const byte M1A = 5;
const byte M1B = 6;
const byte M2A = 9;
const byte M2B = 10;

// ---------- WHEEL ----------
const float WHEEL_DIAMETER_M = 0.070;
const long COUNTS_PER_REV = 64;

const float WHEEL_CIRCUMFERENCE_M =
  PI * WHEEL_DIAMETER_M;

const float DISTANCE_PER_COUNT =
  WHEEL_CIRCUMFERENCE_M / COUNTS_PER_REV;

// ---------- TEST ----------
const float TEST_DISTANCE_M = 1.0;
const float TARGET_SPEED_MS = 1.0;

const long TARGET_COUNTS =
  (long)ceil(TEST_DISTANCE_M /
             DISTANCE_PER_COUNT);

// ---------- SPEED MEASUREMENT ----------
const byte SPEED_WINDOW_COUNTS = 16;
const byte HISTORY_SIZE = 17;

const unsigned long PASS_WINDOW_US =
  (unsigned long)(
    SPEED_WINDOW_COUNTS *
    DISTANCE_PER_COUNT *
    1000000.0 / TARGET_SPEED_MS
  );

// ---------- MOTOR SETTINGS ----------
const int FULL_PWM = 255;

// Adjustable acceleration time
unsigned long rampUpMs = 2000;

// Fixed deceleration time
const unsigned long RAMP_DOWN_MS = 1500;

const unsigned long MAX_MEASURE_MS = 8000;
const unsigned long NO_PULSE_TIMEOUT_US =
  1500000UL;

const unsigned long PRINT_INTERVAL_MS = 250;

// ---------- ENCODER ----------
volatile long encoderCount = 0;
volatile byte previousState = 0;

const int8_t transitionTable[16] = {
   0,  1, -1,  0,
  -1,  0,  0,  1,
   1,  0,  0, -1,
   0, -1,  1,  0
};

// ---------- SPEED HISTORY ----------
volatile unsigned long eventTimes[HISTORY_SIZE];
volatile long eventCounts[HISTORY_SIZE];

volatile byte nextEventIndex = 0;
volatile byte storedEvents = 0;

// ---------- INTERRUPT RESULTS ----------
volatile bool measuring = false;
volatile bool metreReached = false;

volatile unsigned long lastEventUs = 0;
volatile unsigned long latestWindowUs = 0;

volatile unsigned long fastestWindowUs =
  0xFFFFFFFFUL;

volatile long fastestAtCount = 0;

volatile bool speedTargetReached = false;
volatile long firstTargetCount = 0;

volatile unsigned long metreTimeUs = 0;
volatile long metreCount = 0;

// ---------- STATES ----------
enum TestState {
  IDLE,
  ACCELERATING,
  MEASURING,
  DECELERATING
};

TestState state = IDLE;

// ---------- TEST VARIABLES ----------
int direction = 1;
int addedLoadKg = 0;
int currentPWM = 0;

unsigned long accelerationStartMs = 0;

unsigned long measurementStartUs = 0;
unsigned long measurementStartMs = 0;

unsigned long decelStartMs = 0;
unsigned long lastPrintMs = 0;

unsigned long finalTimeUs = 0;
unsigned long finalWindowUs = 0;
unsigned long finalFastestWindowUs = 0;

long finalCount = 0;
long finalFastestCount = 0;
long finalFirstTargetCount = 0;

bool completedOneMetre = false;
bool finalTargetReached = false;

// ---------- SERIAL ----------
char commandBuffer[20];
byte commandLength = 0;

// ============================================
// ENCODER INTERRUPT
// ============================================

void updateEncoder() {

  byte A = digitalRead(HALL_A);
  byte B = digitalRead(HALL_B);

  byte currentState = (A << 1) | B;

  byte index =
    (previousState << 2) | currentState;

  int8_t step = transitionTable[index];

  previousState = currentState;

  if (step == 0) {
    return;
  }

  encoderCount += step;

  // Do not measure speed during acceleration
  // or deceleration.
  if (!measuring) {
    return;
  }

  unsigned long now = micros();

  lastEventUs = now;

  byte writeIndex = nextEventIndex;

  eventTimes[writeIndex] = now;
  eventCounts[writeIndex] = encoderCount;

  nextEventIndex =
    (writeIndex + 1) % HISTORY_SIZE;

  if (storedEvents < HISTORY_SIZE) {
    storedEvents++;
  }

  // Calculate speed over the latest
  // 16 valid encoder counts.
  if (storedEvents == HISTORY_SIZE) {

    byte oldestIndex = nextEventIndex;

    long countDifference =
      encoderCount -
      eventCounts[oldestIndex];

    if (countDifference ==
          SPEED_WINDOW_COUNTS ||
        countDifference ==
          -SPEED_WINDOW_COUNTS) {

      unsigned long elapsedUs =
        now - eventTimes[oldestIndex];

      if (elapsedUs > 0) {

        latestWindowUs = elapsedUs;

        if (elapsedUs < fastestWindowUs) {

          fastestWindowUs = elapsedUs;
          fastestAtCount = encoderCount;
        }

        if (!speedTargetReached &&
            elapsedUs <= PASS_WINDOW_US) {

          speedTargetReached = true;
          firstTargetCount = encoderCount;
        }
      }
    }
  }

  // End measurement at 1 metre.
  long absoluteCount =
    encoderCount < 0 ?
    -encoderCount : encoderCount;

  if (absoluteCount >= TARGET_COUNTS) {

    metreCount = encoderCount;
    metreTimeUs = now;

    metreReached = true;
    measuring = false;
  }
}

// ============================================
// MOTOR CONTROL
// ============================================

void driveMotors(int dir, int pwm) {

  pwm = constrain(pwm, 0, 255);

  if (dir == 1) {

    analogWrite(M1A, pwm);
    analogWrite(M1B, 0);

    analogWrite(M2A, pwm);
    analogWrite(M2B, 0);

  } else if (dir == -1) {

    analogWrite(M1A, 0);
    analogWrite(M1B, pwm);

    analogWrite(M2A, 0);
    analogWrite(M2B, pwm);

  } else {

    analogWrite(M1A, 0);
    analogWrite(M1B, 0);

    analogWrite(M2A, 0);
    analogWrite(M2B, 0);
  }
}

// ============================================
// CONVERSIONS
// ============================================

float distanceFromCount(long count) {

  return fabs((float)count) *
    DISTANCE_PER_COUNT;
}

float speedFromTime(unsigned long timeUs) {

  if (timeUs == 0 ||
      timeUs == 0xFFFFFFFFUL) {
    return 0;
  }

  return
    SPEED_WINDOW_COUNTS *
    DISTANCE_PER_COUNT *
    1000000.0 / timeUs;
}

long getEncoderCount() {

  noInterrupts();
  long count = encoderCount;
  interrupts();

  return count;
}

// ============================================
// START ACCELERATION
// ============================================

void startTest(int dir) {

  if (state != IDLE) {

    Serial.println("Test already running.");
    return;
  }

  driveMotors(0, 0);

  direction = dir;
  currentPWM = 0;

  noInterrupts();

  measuring = false;
  encoderCount = 0;

  previousState =
    (digitalRead(HALL_A) << 1) |
    digitalRead(HALL_B);

  interrupts();

  completedOneMetre = false;
  finalTargetReached = false;

  finalCount = 0;
  finalTimeUs = 0;
  finalWindowUs = 0;

  finalFastestWindowUs = 0xFFFFFFFFUL;

  accelerationStartMs = millis();

  state = ACCELERATING;

  Serial.println();
  Serial.println("============================");
  Serial.println("GANTRY CRANE SPEED TEST");
  Serial.println("============================");

  Serial.print("Added load: ");
  Serial.print(addedLoadKg);
  Serial.println(" kg");

  Serial.print("Direction: ");
  Serial.println(
    direction == 1 ? "FORWARD" : "REVERSE"
  );

  Serial.print("Acceleration time: ");
  Serial.print(rampUpMs);
  Serial.println(" ms");

  Serial.println();
  Serial.println("ACCELERATION STARTED");
  Serial.println();
}

// ============================================
// UPDATE ACCELERATION
// ============================================

void updateAcceleration() {

  if (state != ACCELERATING) {
    return;
  }

  unsigned long elapsed =
    millis() - accelerationStartMs;

  if (elapsed >= rampUpMs) {

    currentPWM = FULL_PWM;

    driveMotors(direction, FULL_PWM);

    // Begin the measurement only after
    // commanding 100% PWM.
    beginMeasurement();

    return;
  }

  currentPWM =
    (int)((elapsed * 255UL) / rampUpMs);

  driveMotors(direction, currentPWM);
}

// ============================================
// BEGIN 1 METRE MEASUREMENT
// ============================================

void beginMeasurement() {

  // Reset encoder and timing history.
  noInterrupts();

  measuring = false;

  encoderCount = 0;

  previousState =
    (digitalRead(HALL_A) << 1) |
    digitalRead(HALL_B);

  nextEventIndex = 1;
  storedEvents = 1;

  latestWindowUs = 0;

  fastestWindowUs = 0xFFFFFFFFUL;
  fastestAtCount = 0;

  speedTargetReached = false;
  firstTargetCount = 0;

  metreReached = false;

  measurementStartUs = micros();

  eventTimes[0] = measurementStartUs;
  eventCounts[0] = 0;

  lastEventUs = measurementStartUs;

  measuring = true;

  interrupts();

  measurementStartMs = millis();
  lastPrintMs = measurementStartMs;

  state = MEASURING;

  Serial.println("============================");
  Serial.println("100% PWM REACHED");
  Serial.println("ENCODER RESET TO ZERO");
  Serial.println("TIMER RESET TO ZERO");
  Serial.println("1 METRE TEST STARTED");
  Serial.println("============================");
  Serial.println();
}

// ============================================
// MEASURE FIRST METRE AT 100% PWM
// ============================================

void updateMeasurement() {

  if (state != MEASURING) {
    return;
  }

  bool reached;
  unsigned long latestUs;
  unsigned long fastestUs;
  unsigned long lastPulseUs;
  long count;

  noInterrupts();

  reached = metreReached;
  latestUs = latestWindowUs;
  fastestUs = fastestWindowUs;
  lastPulseUs = lastEventUs;
  count = encoderCount;

  interrupts();

  if (reached) {

    finishMeasurement();
    return;
  }

  // Safety timeout: wheel has stopped.
  if ((unsigned long)(micros() - lastPulseUs) >
      NO_PULSE_TIMEOUT_US) {

    abortTest("No encoder pulses for 1.5 s");
    return;
  }

  if (millis() - measurementStartMs >=
      MAX_MEASURE_MS) {

    abortTest("Measurement timeout");
    return;
  }

  if (millis() - lastPrintMs >=
      PRINT_INTERVAL_MS) {

    lastPrintMs = millis();

    Serial.print("Distance: ");
    Serial.print(distanceFromCount(count), 3);

    Serial.print(" m | Speed: ");
    Serial.print(speedFromTime(latestUs), 3);

    Serial.print(" m/s | Max: ");
    Serial.print(speedFromTime(fastestUs), 3);

    Serial.println(" m/s");
  }
}

// ============================================
// FINISH MEASUREMENT
// ============================================

void finishMeasurement() {

  if (state != MEASURING) {
    return;
  }

  noInterrupts();

  measuring = false;

  finalCount = metreCount;

  finalTimeUs =
    metreTimeUs - measurementStartUs;

  finalWindowUs = latestWindowUs;

  finalFastestWindowUs =
    fastestWindowUs;

  finalFastestCount =
    fastestAtCount;

  finalTargetReached =
    speedTargetReached;

  finalFirstTargetCount =
    firstTargetCount;

  interrupts();

  completedOneMetre = true;

  decelStartMs = millis();
  state = DECELERATING;

  Serial.println();
  Serial.println("============================");
  Serial.println("1 METRE REACHED");
  Serial.println("MEASUREMENT COMPLETE");
  Serial.println("GRADUAL DECELERATION STARTED");
  Serial.println("============================");
}

// ============================================
// GRADUAL DECELERATION
// ============================================

void updateDeceleration() {

  if (state != DECELERATING) {
    return;
  }

  unsigned long elapsed =
    millis() - decelStartMs;

  if (elapsed >= RAMP_DOWN_MS) {

    driveMotors(0, 0);

    currentPWM = 0;
    state = IDLE;

    printResults();
    return;
  }

  currentPWM =
    (int)((RAMP_DOWN_MS - elapsed) *
    255UL / RAMP_DOWN_MS);

  driveMotors(direction, currentPWM);
}

// ============================================
// FINAL RESULTS
// ============================================

void printResults() {

  float distance =
    distanceFromCount(finalCount);

  float timeSeconds =
    finalTimeUs / 1000000.0;

  float averageSpeed = 0;

  if (timeSeconds > 0) {
    averageSpeed = distance / timeSeconds;
  }

  float maximumSpeed =
    speedFromTime(finalFastestWindowUs);

  float speedAtOneMetre =
    speedFromTime(finalWindowUs);

  float maximumRPM =
    maximumSpeed * 60.0 /
    WHEEL_CIRCUMFERENCE_M;

  float maximumSpeedDistance =
    distanceFromCount(finalFastestCount);

  float firstTargetDistance =
    distanceFromCount(finalFirstTargetCount);

  long finalEncoderCount =
    getEncoderCount();

  float extraDistance =
    fabs((float)(finalEncoderCount -
                 finalCount)) *
    DISTANCE_PER_COUNT;

  Serial.println();
  Serial.println("============================");
  Serial.println("        FINAL RESULTS");
  Serial.println("============================");

  Serial.print("Added load: ");
  Serial.print(addedLoadKg);
  Serial.println(" kg");

  Serial.print("Acceleration time: ");
  Serial.print(rampUpMs);
  Serial.println(" ms");

  Serial.println("Measurement PWM: 100%");

  Serial.println();

  Serial.print("Distance: ");
  Serial.print(distance, 3);
  Serial.println(" m");

  Serial.print("Time: ");
  Serial.print(timeSeconds, 3);
  Serial.println(" s");

  Serial.println();

  Serial.print("MAXIMUM SPEED: ");
  Serial.print(maximumSpeed, 3);
  Serial.println(" m/s");

  Serial.print("MAX SPEED AT DISTANCE: ");
  Serial.print(maximumSpeedDistance, 3);
  Serial.println(" m");

  Serial.print("SPEED AT 1 METRE: ");
  Serial.print(speedAtOneMetre, 3);
  Serial.println(" m/s");

  Serial.print("AVERAGE SPEED: ");
  Serial.print(averageSpeed, 3);
  Serial.println(" m/s");

  Serial.print("MAXIMUM WHEEL RPM: ");
  Serial.println(maximumRPM, 2);

  Serial.println();

  if (finalTargetReached) {

    Serial.print("FIRST DETECTED 1 m/s AT: ");
    Serial.print(firstTargetDistance, 3);
    Serial.println(" m");

  } else {

    Serial.println("1 m/s not detected.");
  }

  Serial.print("Extra travel during ramp down: ");
  Serial.print(extraDistance, 3);
  Serial.println(" m");

  Serial.println();

  Serial.println("TEST:");
  Serial.println("1 metre AFTER acceleration");

  Serial.print("RESULT: ");

  if (!completedOneMetre) {

    Serial.println("INCOMPLETE");

  } else if (finalTargetReached) {

    Serial.println("PASS");

  } else {

    Serial.println("FAIL");
  }

  Serial.println("============================");
  Serial.println("READY FOR NEXT TEST");
  Serial.println();
}

// ============================================
// ABORT TEST
// ============================================

void abortTest(const char *reason) {

  driveMotors(0, 0);

  noInterrupts();
  measuring = false;
  interrupts();

  currentPWM = 0;
  state = IDLE;

  Serial.println();
  Serial.print("TEST ABORTED: ");
  Serial.println(reason);
  Serial.println("MOTOR DRIVE OFF");
  Serial.println();
}

// ============================================
// STOP COMMAND
// ============================================

void stopTest() {

  abortTest("Manual stop");
}

// ============================================
// SERIAL COMMANDS
// ============================================

void processCommand(char *cmd) {

  if (strcmp(cmd, "S") == 0) {

    stopTest();
    return;
  }

  if (strcmp(cmd, "F") == 0) {

    startTest(1);
    return;
  }

  if (strcmp(cmd, "R") == 0) {

    startTest(-1);
    return;
  }

  // A2000 = 2-second acceleration
  // A1000 = 1-second acceleration
  // A3000 = 3-second acceleration
  if (cmd[0] == 'A') {

    if (state != IDLE) {

      Serial.println("Stop test first.");
      return;
    }

    char *endPointer;

    long value =
      strtol(cmd + 1, &endPointer, 10);

    if (endPointer == cmd + 1 ||
        *endPointer != '\0' ||
        value < 500 ||
        value > 5000) {

      Serial.println(
        "Use A500 to A5000 (milliseconds)"
      );

      return;
    }

    rampUpMs = (unsigned long)value;

    Serial.print("Acceleration set to ");
    Serial.print(rampUpMs);
    Serial.println(" ms");

    return;
  }

  // Added load is for logging only.
  if (cmd[0] == 'L') {

    if (state != IDLE) {

      Serial.println("Stop test first.");
      return;
    }

    char *endPointer;

    long load =
      strtol(cmd + 1, &endPointer, 10);

    if (endPointer == cmd + 1 ||
        *endPointer != '\0' ||
        load < 0 ||
        load > 35 ||
        load % 5 != 0) {

      Serial.println(
        "Use L0, L5, L10 ... L35"
      );

      return;
    }

    addedLoadKg = (int)load;

    Serial.print("Added load: ");
    Serial.print(addedLoadKg);
    Serial.println(" kg");

    return;
  }

  Serial.println("Unknown command.");
}

// ============================================
// SERIAL INPUT
// ============================================

void checkSerial() {

  while (Serial.available() > 0) {

    char c = Serial.read();

    if (c == '\n' || c == '\r') {

      if (commandLength > 0) {

        commandBuffer[commandLength] = '\0';

        for (byte i = 0;
             i < commandLength; i++) {

          commandBuffer[i] =
            toupper(commandBuffer[i]);
        }

        processCommand(commandBuffer);

        commandLength = 0;
      }

    } else if (
      commandLength <
      sizeof(commandBuffer) - 1
    ) {

      commandBuffer[commandLength++] = c;
    }
  }
}

// ============================================
// SETUP
// ============================================

void setup() {

  pinMode(HALL_A, INPUT_PULLUP);
  pinMode(HALL_B, INPUT_PULLUP);

  pinMode(M1A, OUTPUT);
  pinMode(M1B, OUTPUT);
  pinMode(M2A, OUTPUT);
  pinMode(M2B, OUTPUT);

  driveMotors(0, 0);

  Serial.begin(115200);

  previousState =
    (digitalRead(HALL_A) << 1) |
    digitalRead(HALL_B);

  attachInterrupt(
    digitalPinToInterrupt(HALL_A),
    updateEncoder,
    CHANGE
  );

  attachInterrupt(
    digitalPinToInterrupt(HALL_B),
    updateEncoder,
    CHANGE
  );

  Serial.println();
  Serial.println("============================");
  Serial.println("GANTRY CRANE TEST READY");
  Serial.println("============================");

  Serial.println("F = Forward");
  Serial.println("R = Reverse");
  Serial.println("S = Stop");

  Serial.println("A500  = 0.5 s acceleration");
  Serial.println("A1000 = 1.0 s acceleration");
  Serial.println("A2000 = 2.0 s acceleration");
  Serial.println("A3000 = 3.0 s acceleration");

  Serial.println("L0 = No added load");
  Serial.println("L5 = 5 kg added");
  Serial.println("L10 = 10 kg added");
  Serial.println("...");
  Serial.println("L35 = 35 kg added");

  Serial.println();
  Serial.println("Acceleration first");
  Serial.println("Then measure 1 m at 100% PWM");
  Serial.println("Speed window: 16 counts");
  Serial.println("Deceleration: 1.5 s");

  Serial.println("============================");
}

// ============================================
// MAIN LOOP
// ============================================

void loop() {

  checkSerial();

  updateAcceleration();

  updateMeasurement();

  updateDeceleration();
}
