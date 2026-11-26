
const int HALL_A = 2;
const int HALL_B = 3;

// Wheel specifications
const int MAGNETS = 16;
const int COUNTS_PER_REV = MAGNETS * 4;

// Encoder variables
volatile long encoderCount = 0;
volatile byte previousState = 0;

// Timing
unsigned long previousTime = 0;
long previousCount = 0;

// Quadrature lookup table
const int8_t transitionTable[16] = {
   0,  1, -1,  0,
  -1,  0,  0,  1,
   1,  0,  0, -1,
   0, -1,  1,  0
};

// Called when either sensor changes
void updateEncoder() {

  byte A = digitalRead(HALL_A);
  byte B = digitalRead(HALL_B);

  byte currentState = (A << 1) | B;

  byte transition =
    (previousState << 2) | currentState;

  encoderCount += transitionTable[transition];

  previousState = currentState;
}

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

  Serial.println("HALL ENCODER TEST");
  Serial.println("Rotate wheel by hand");
  Serial.println("-----------------------");
}

void loop() {

  unsigned long now = millis();

  if (now - previousTime >= 500) {

    unsigned long elapsed = now - previousTime;

    noInterrupts();
    long count = encoderCount;
    interrupts();

    long difference = count - previousCount;

    float rpm =
      (abs(difference) * 60000.0) /
      (COUNTS_PER_REV * elapsed);

    float revolutions =
      (float)count / COUNTS_PER_REV;

    Serial.print("A: ");
    Serial.print(digitalRead(HALL_A));

    Serial.print(" | B: ");
    Serial.print(digitalRead(HALL_B));

    Serial.print(" | Count: ");
    Serial.print(count);

    Serial.print(" | Revolutions: ");
    Serial.print(revolutions, 2);

    Serial.print(" | RPM: ");
    Serial.print(rpm, 2);

    Serial.print(" | Direction: ");

    if (difference > 0) {
      Serial.println("FORWARD");
    }
    else if (difference < 0) {
      Serial.println("REVERSE");
    }
    else {
      Serial.println("STOPPED");
    }

    previousCount = count;
    previousTime = now;
  }
}
