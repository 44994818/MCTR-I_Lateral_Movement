
const int hallPin = 2;
int previousState = HIGH;

void setup() {
  Serial.begin(115200);
  pinMode(hallPin, INPUT_PULLUP);

  Serial.println("Hall sensor test started");
}

void loop() {
  int currentState = digitalRead(hallPin);

  if (currentState != previousState) {
    if (currentState == LOW) {
      Serial.println("MAGNET DETECTED");
    } else {
      Serial.println("MAGNET REMOVED");
    }

    previousState = currentState;
  }

  delay(10);
}
