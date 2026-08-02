// EDU CAR V5 - steering geometry diagnostic
// Motors are always disabled. Use Serial Monitor commands to move the servo.

const int PIN_SERVO = 16;
const int PIN_LEFT_FORWARD = 4;
const int PIN_LEFT_REVERSE = 2;
const int PIN_RIGHT_FORWARD = 27;
const int PIN_RIGHT_REVERSE = 13;

const int SERVO_DUTY_MIN = 1638;
const int SERVO_DUTY_MAX = 8192;

const int CENTER_ANGLE = 95;
const int SAFE_LEFT_ANGLE = 70;
const int SAFE_RIGHT_ANGLE = 115;
const int DIAGNOSTIC_MIN_ANGLE = 55;
const int DIAGNOSTIC_MAX_ANGLE = 125;

int currentAngle = CENTER_ANGLE;

void stopMotors() {
  digitalWrite(PIN_LEFT_FORWARD, LOW);
  digitalWrite(PIN_LEFT_REVERSE, LOW);
  digitalWrite(PIN_RIGHT_FORWARD, LOW);
  digitalWrite(PIN_RIGHT_REVERSE, LOW);
}

void setSteering(int angle) {
  currentAngle = constrain(
      angle, DIAGNOSTIC_MIN_ANGLE, DIAGNOSTIC_MAX_ANGLE);
  int duty = map(
      currentAngle, 0, 180, SERVO_DUTY_MIN, SERVO_DUTY_MAX);
  ledcWrite(PIN_SERVO, duty);

  Serial.print("Steering angle: ");
  Serial.println(currentAngle);
}

void printHelp() {
  Serial.println();
  Serial.println("Steering diagnostic commands:");
  Serial.println("  c : center 95 degrees");
  Serial.println("  l : safe left 70 degrees");
  Serial.println("  r : safe right 115 degrees");
  Serial.println("  + : increase angle by 1 degree");
  Serial.println("  - : decrease angle by 1 degree");
  Serial.println("  If grinding starts, immediately send c or turn power off.");
  Serial.println("  h : print this help");
  Serial.println("Motors stay OFF in this sketch.");
}

void setup() {
  Serial.begin(115200);

  pinMode(PIN_LEFT_FORWARD, OUTPUT);
  pinMode(PIN_LEFT_REVERSE, OUTPUT);
  pinMode(PIN_RIGHT_FORWARD, OUTPUT);
  pinMode(PIN_RIGHT_REVERSE, OUTPUT);
  stopMotors();

  ledcAttach(PIN_SERVO, 50, 16);
  setSteering(CENTER_ANGLE);
  printHelp();
}

void loop() {
  stopMotors();

  if (Serial.available() == 0) return;

  char command = Serial.read();
  switch (command) {
    case 'c':
    case 'C':
      setSteering(CENTER_ANGLE);
      break;
    case 'l':
    case 'L':
      setSteering(SAFE_LEFT_ANGLE);
      break;
    case 'r':
    case 'R':
      setSteering(SAFE_RIGHT_ANGLE);
      break;
    case '+':
      setSteering(currentAngle + 1);
      break;
    case '-':
      setSteering(currentAngle - 1);
      break;
    case 'h':
    case 'H':
      printHelp();
      break;
  }
}
