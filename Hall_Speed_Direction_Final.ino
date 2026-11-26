#include <Arduino.h>

// ======================================
// GANTRY CRANE - HALL SENSOR SPEED TEST
// Arduino Nano
// ======================================

// Hall sensor pins
const byte HALL_A = 2;
const byte HALL_B = 3;

// Wheel specifications
const int MAGNETS = 16;
const int COUNTS_PER_REV = 64;

// Wheel diameter: 70 mm = 0.070 m
const float WHEEL_DIAMETER = 0.070;
const float WHEEL_CIRCUMFERENCE = PI * WHEEL_DIAMETER;

// Display update interval (milliseconds)
const unsigned long UPDATE_INTERVAL = 500;

// Encoder variables
volatile long encoderCount = 0;
volatile byte previousState = 0;

unsigned long previousTime = 0;
long previousCount = 0;

// Quadrature transition table
const int8_t transitionTable[16] = {
   0,  1, -1,  0,
  -1,  0,  0,  1,
   1,  0,  0, -1,
   0, -1,  1,  0
};

// ======================================
// ENCODER INTERRUPT
// ======================================

void updateEncoder() {

  byte A = digitalRead(HALL_A);
  byte B = digitalRead(HALL_B);

  byte currentState = (A << 1) | B;

  byte transition = (previousState << 2) | currentState;

  encoderCount += transitionTable[transition];

  previousState = currentState;
}

// ======================================
// SETUP
// ======================================

void setup() {

  Serial.begin(115200);

  pinMode(HALL_A, INPUT_PULLUP);
  pinMode(HALL_B, INPUT_PULLUP);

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

  previousTime = millis();

  Serial.println();
  Serial.println("==================================");
  Serial.println("GANTRY CRANE - WHEEL SPEED TEST");
  Serial.println("==================================");
  Serial.println("Hall Sensor A: D2");
  Serial.println("Hall Sensor B: D3");
  Serial.println("Magnets: 16");
  Serial.println("Counts per revolution: 64");
  Serial.println("Wheel diameter: 70 mm");
  Serial.println("==================================");
  Serial.println("Rotate the wheel by hand...");
  Serial.println();
}

// ======================================
// MAIN LOOP
// ======================================

void loop() {

  unsigned long currentTime = millis();

  if (currentTime - previousTime >= UPDATE_INTERVAL) {

    unsigned long elapsedTime = currentTime - previousTime;

    // Read encoder count safely
    noInterrupts();
    long currentCount = encoderCount;
    interrupts();

    // Count difference since last update
    long countDifference = currentCount - previousCount;

    // Calculate signed wheel RPM
    float signedRPM =
      (countDifference * 60000.0) /
      (COUNTS_PER_REV * elapsedTime);

    // Absolute RPM
    float wheelRPM = abs(signedRPM);

    // Calculate linear speed
    float speedMS =
      (wheelRPM * WHEEL_CIRCUMFERENCE) / 60.0;

    // Convert m/s to km/h
    float speedKMH = speedMS * 3.6;

    // Calculate revolutions
    float revolutions =
      (float)currentCount / COUNTS_PER_REV;

    // Determine direction
    const char* direction;

    if (countDifference > 0) {
      direction = "FORWARD";
    }
    else if (countDifference < 0) {
      direction = "REVERSE";
    }
    else {
      direction = "STOPPED";
    }

    // Display results
    Serial.println("----------------------------------");

    Serial.print("Hall A: ");
    Serial.print(digitalRead(HALL_A));

    Serial.print(" | Hall B: ");
    Serial.println(digitalRead(HALL_B));

    Serial.print("Encoder Count: ");
    Serial.println(currentCount);

    Serial.print("Revolutions: ");
    Serial.println(revolutions, 2);

    Serial.print("Wheel RPM: ");
    Serial.println(wheelRPM, 2);

    Serial.print("Speed (m/s): ");
    Serial.println(speedMS, 3);

    Serial.print("Speed (km/h): ");
    Serial.println(speedKMH, 3);

    Serial.print("Direction: ");
    Serial.println(direction);

    Serial.println();

    // Save readings for next calculation
    previousCount = currentCount;
    previousTime = currentTime;
  }
}