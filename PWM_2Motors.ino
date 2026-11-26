
const int M1A = 5;
const int M1B = 6;
const int M2A = 9;
const int M2B = 10;

const unsigned long RUN_TIME = 20000; // 20 seconds
const float RAMP_RATE = 50.0;         // PWM percentage per second

enum MotorState {
  IDLE,
  RUNNING,
  STOPPING
};

MotorState state = IDLE;

char direction = 'F';
int targetPWM = 0;

float currentPWM = 0;
float stopStartPWM = 0;

unsigned long startTime = 0;
unsigned long stopStartTime = 0;

char commandBuffer[24];
int commandLength = 0;

// Apply PWM to all four motors through two drivers
void applyPWM(float percentage) {
  int pwm = (int)(percentage * 255.0 / 100.0 + 0.5);
  pwm = constrain(pwm, 0, 255);

  if (direction == 'F') {
    digitalWrite(M1B, LOW);
    digitalWrite(M2B, LOW);

    analogWrite(M1A, pwm);
    analogWrite(M2A, pwm);
  }
  else {
    digitalWrite(M1A, LOW);
    digitalWrite(M2A, LOW);

    analogWrite(M1B, pwm);
    analogWrite(M2B, pwm);
  }
}

// Stop all motor outputs
void stopMotors() {
  analogWrite(M1A, 0);
  analogWrite(M1B, 0);
  analogWrite(M2A, 0);
  analogWrite(M2B, 0);

  currentPWM = 0;
  state = IDLE;
}

// Start controlled deceleration
void requestStop() {
  if (state == RUNNING) {
    stopStartPWM = currentPWM;
    stopStartTime = millis();
    state = STOPPING;

    Serial.println("Decelerating to 0%...");
  }
}

// Start movement
void startMotors(char dir, int percentage) {
  if (state != IDLE) {
    Serial.println("Motors busy. Stop first.");
    return;
  }

  direction = dir;
  targetPWM = percentage;
  startTime = millis();
  currentPWM = 0;

  if (percentage == 0) {
    stopMotors();
    Serial.println("PWM 0% - Motors stopped");
    return;
  }

  state = RUNNING;

  Serial.print("Direction: ");
  Serial.print(direction);
  Serial.print(" | Target PWM: ");
  Serial.print(targetPWM);
  Serial.println("% | Maximum duration: 20 seconds");
}

// Validate command
void processCommand(String command) {
  command.trim();
  command.toUpperCase();

  if (command == "S") {
    requestStop();
    return;
  }

  if (command.length() < 2) {
    Serial.println("Invalid command");
    return;
  }

  char dir = command.charAt(0);
  String speedText = command.substring(1);
  speedText.trim();

  if (dir != 'F' && dir != 'R') {
    Serial.println("Invalid direction. Use F or R.");
    return;
  }

  if (speedText.length() == 0) {
    Serial.println("Missing PWM percentage");
    return;
  }

  for (unsigned int i = 0; i < speedText.length(); i++) {
    if (!isDigit(speedText[i])) {
      Serial.println("Invalid PWM percentage");
      return;
    }
  }

  int percentage = speedText.toInt();

  // NEW: Only allow multiples of 10
  if (percentage < 0 || percentage > 100 ||
      percentage % 10 != 0) {
    Serial.println("PWM must be 0, 10, 20, ... 100%");
    return;
  }

  startMotors(dir, percentage);
}

// Read serial commands
void readSerial() {
  while (Serial.available() > 0) {
    char c = Serial.read();

    // Space requests deceleration when no command is being typed
    if (c == ' ' && commandLength == 0) {
      requestStop();
      continue;
    }

    if (c == '\r') {
      continue;
    }

    if (c == '\n') {
      if (commandLength > 0) {
        commandBuffer[commandLength] = '\0';
        processCommand(String(commandBuffer));
        commandLength = 0;
      }
    }
    else if (commandLength < 23) {
      commandBuffer[commandLength++] = c;
    }
    else {
      commandLength = 0;
      Serial.println("Command too long");
    }
  }
}

// Update acceleration and deceleration
void updateMotors() {
  unsigned long now = millis();

  if (state == RUNNING) {
    unsigned long elapsed = now - startTime;

    if (elapsed >= RUN_TIME) {
      stopMotors();
      Serial.println("Automatic stop after 20 seconds");
      return;
    }

    unsigned long remaining = RUN_TIME - elapsed;

    float accelerationLimit =
      elapsed * RAMP_RATE / 1000.0;

    float decelerationLimit =
      remaining * RAMP_RATE / 1000.0;

    currentPWM = targetPWM;

    if (accelerationLimit < currentPWM) {
      currentPWM = accelerationLimit;
    }

    if (decelerationLimit < currentPWM) {
      currentPWM = decelerationLimit;
    }

    applyPWM(currentPWM);
  }

  else if (state == STOPPING) {
    unsigned long elapsed = now - stopStartTime;

    currentPWM = stopStartPWM -
                 elapsed * RAMP_RATE / 1000.0;

    if (currentPWM <= 0) {
      stopMotors();
      Serial.println("Motors stopped");
    }
    else {
      applyPWM(currentPWM);
    }
  }
}

void setup() {
  digitalWrite(M1A, LOW);
  digitalWrite(M1B, LOW);
  digitalWrite(M2A, LOW);
  digitalWrite(M2B, LOW);

  pinMode(M1A, OUTPUT);
  pinMode(M1B, OUTPUT);
  pinMode(M2A, OUTPUT);
  pinMode(M2B, OUTPUT);

  stopMotors();

  Serial.begin(115200);

  Serial.println("GANTRY CRANE MOTOR CONTROLLER");
  Serial.println("Commands: F10, F20, ... F100");
  Serial.println("Commands: R10, R20, ... R100");
  Serial.println("S or SPACE = Controlled stop");
  Serial.println("PWM increments: 10%");
  Serial.println("PWM ramp rate: 50% per second");
  Serial.println("Maximum movement: 20 seconds");
}

void loop() {
  updateMotors();
  readSerial();
}
