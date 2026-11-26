// GANTRY CRANE - HALL SENSOR TEST
// Arduino Nano

const int hall1 = 2;
const int hall2 = 3;

void setup() {

  Serial.begin(115200);

  pinMode(hall1, INPUT_PULLUP);
  pinMode(hall2, INPUT_PULLUP);

  Serial.println("HALL SENSOR TEST STARTED");
}

void loop() {

  Serial.print("Sensor 1: ");
  Serial.print(digitalRead(hall1));

  Serial.print(" | Sensor 2: ");
  Serial.println(digitalRead(hall2));

  delay(500);
}