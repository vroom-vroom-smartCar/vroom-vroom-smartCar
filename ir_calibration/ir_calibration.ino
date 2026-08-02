// EDU CAR V5 - IR sensor calibration
// Motors remain off. Move the car by hand so every sensor sees both the
// dark road and a white boundary.

// Array order: IR4 far left, IR3 inner left, IR2 inner right, IR1 far right.
const int IR_PINS[4] = {35, 34, 39, 36};

const int PIN_SERVO = 16;
const int PIN_LEFT_FORWARD = 4;
const int PIN_LEFT_REVERSE = 2;
const int PIN_RIGHT_FORWARD = 27;
const int PIN_RIGHT_REVERSE = 13;

const int SERVO_CENTER = 95;
const int SERVO_DUTY_MIN = 1638;
const int SERVO_DUTY_MAX = 8192;

int rawValue[4] = {0, 0, 0, 0};
int minimumValue[4] = {4095, 4095, 4095, 4095};
int maximumValue[4] = {0, 0, 0, 0};
unsigned long lastPrintAt = 0;

int readAverage(int pin) {
  long sum = 0;
  const int samples = 16;
  for (int i = 0; i < samples; i++) {
    sum += analogRead(pin);
  }
  return sum / samples;
}

void resetCalibration() {
  for (int i = 0; i < 4; i++) {
    minimumValue[i] = 4095;
    maximumValue[i] = 0;
  }
  Serial.println("Calibration reset");
}

void printFourValues(const char *label, int values[4]) {
  Serial.print(label);
  Serial.print('=');
  for (int i = 0; i < 4; i++) {
    Serial.print(values[i]);
    if (i < 3) Serial.print(',');
  }
  Serial.print(' ');
}

void setup() {
  Serial.begin(115200);

  // Keep every motor input low during calibration.
  pinMode(PIN_LEFT_FORWARD, OUTPUT);
  pinMode(PIN_LEFT_REVERSE, OUTPUT);
  pinMode(PIN_RIGHT_FORWARD, OUTPUT);
  pinMode(PIN_RIGHT_REVERSE, OUTPUT);
  digitalWrite(PIN_LEFT_FORWARD, LOW);
  digitalWrite(PIN_LEFT_REVERSE, LOW);
  digitalWrite(PIN_RIGHT_FORWARD, LOW);
  digitalWrite(PIN_RIGHT_REVERSE, LOW);

  ledcAttach(PIN_SERVO, 50, 16);
  int centerDuty = map(
      SERVO_CENTER, 0, 180, SERVO_DUTY_MIN, SERVO_DUTY_MAX);
  ledcWrite(PIN_SERVO, centerDuty);

  Serial.println();
  Serial.println("IR calibration: IR4,IR3,IR2,IR1 (left to right)");
  Serial.println("Move every sensor over both dark road and white boundary.");
  Serial.println("Send r in Serial Monitor to reset min/max values.");
}

void loop() {
  if (Serial.available() > 0) {
    char command = Serial.read();
    if (command == 'r' || command == 'R') {
      resetCalibration();
    }
  }

  for (int i = 0; i < 4; i++) {
    rawValue[i] = readAverage(IR_PINS[i]);
    minimumValue[i] = min(minimumValue[i], rawValue[i]);
    maximumValue[i] = max(maximumValue[i], rawValue[i]);
  }

  if (millis() - lastPrintAt >= 250) {
    lastPrintAt = millis();

    int midpoint[4];
    int difference[4];
    for (int i = 0; i < 4; i++) {
      midpoint[i] = (minimumValue[i] + maximumValue[i]) / 2;
      difference[i] = maximumValue[i] - minimumValue[i];
    }

    printFourValues("raw", rawValue);
    printFourValues("min", minimumValue);
    printFourValues("max", maximumValue);
    printFourValues("threshold", midpoint);
    printFourValues("range", difference);
    Serial.println();
  }
}
