// 2026 SKKU WE-UP SMART CAR baseline
// Target: EDU CAR V5 / ESP32 Arduino core 3.x

// ---------- Pin map ----------
const int PIN_IR_RIGHT_OUTER = 36;
const int PIN_IR_RIGHT_INNER = 39;
const int PIN_IR_LEFT_INNER = 34;
const int PIN_IR_LEFT_OUTER = 35;

const int PIN_ULTRASONIC_ECHO = 23;
const int PIN_ULTRASONIC_TRIG = 32;

const int PIN_SERVO = 16;

const int PIN_MOTOR_LEFT_FORWARD = 4;
const int PIN_MOTOR_LEFT_REVERSE = 2;
const int PIN_MOTOR_RIGHT_FORWARD = 27;
const int PIN_MOTOR_RIGHT_REVERSE = 13;

// ---------- Values to tune on the real track ----------
// Replace each threshold after measuring white and dark surfaces.
const int IR_THRESHOLD[4] = {500, 500, 500, 500};
const bool LINE_IS_LOW = true;

const int STEERING_CENTER = 90;
const int STEERING_LEFT_LIMIT = 60;
const int STEERING_RIGHT_LIMIT = 125;
const float STEERING_GAIN = 7.0f;

const int BASE_SPEED = 140;
const int MOTOR_TRIM = 15;

const float START_OBJECT_DISTANCE_CM = 15.0f;
const float START_CLEAR_DISTANCE_CM = 25.0f;
const unsigned long INTERSECTION_CONFIRM_MS = 120;
const unsigned long INTERSECTION_STOP_MS = 1000;
const unsigned long CROSSING_IGNORE_MS = 350;

// Set false while testing line following without the start obstacle.
const bool ENABLE_ULTRASONIC_START = true;

const int MOTOR_PWM_FREQUENCY = 1000;
const int MOTOR_PWM_RESOLUTION = 8;
const int SERVO_PWM_FREQUENCY = 50;
const int SERVO_PWM_RESOLUTION = 16;
const int SERVO_DUTY_MIN = 1638;  // 0.5 ms at 50 Hz / 16 bit
const int SERVO_DUTY_MAX = 8192;  // 2.5 ms at 50 Hz / 16 bit

enum CarState {
  WAIT_FOR_OBJECT,
  WAIT_FOR_CLEAR,
  LINE_FOLLOW,
  INTERSECTION_STOP,
  CROSSING
};

CarState state = ENABLE_ULTRASONIC_START ? WAIT_FOR_OBJECT : LINE_FOLLOW;
unsigned long stateStartedAt = 0;
unsigned long allSensorsStartedAt = 0;
unsigned long lastUltrasonicReadAt = 0;
unsigned long lastDebugAt = 0;
float latestDistanceCm = -1.0f;
float lastLineError = 0.0f;
int sensorRaw[4] = {0, 0, 0, 0};
int sensorActive[4] = {0, 0, 0, 0};

void setSteering(int angle) {
  angle = constrain(angle, STEERING_LEFT_LIMIT, STEERING_RIGHT_LIMIT);
  int duty = map(angle, 0, 180, SERVO_DUTY_MIN, SERVO_DUTY_MAX);
  ledcWrite(PIN_SERVO, duty);
}

void setMotorPair(int leftSpeed, int rightSpeed) {
  leftSpeed = constrain(leftSpeed, -255, 255);
  rightSpeed = constrain(rightSpeed, -255, 255);

  ledcWrite(PIN_MOTOR_LEFT_FORWARD, leftSpeed > 0 ? leftSpeed : 0);
  ledcWrite(PIN_MOTOR_LEFT_REVERSE, leftSpeed < 0 ? -leftSpeed : 0);
  ledcWrite(PIN_MOTOR_RIGHT_FORWARD, rightSpeed > 0 ? rightSpeed : 0);
  ledcWrite(PIN_MOTOR_RIGHT_REVERSE, rightSpeed < 0 ? -rightSpeed : 0);
}

void stopMotors() {
  setMotorPair(0, 0);
}

void driveForward() {
  int leftSpeed = constrain(BASE_SPEED + MOTOR_TRIM, 0, 255);
  int rightSpeed = constrain(BASE_SPEED - MOTOR_TRIM, 0, 255);
  setMotorPair(leftSpeed, rightSpeed);
}

float readDistanceCm() {
  digitalWrite(PIN_ULTRASONIC_TRIG, LOW);
  delayMicroseconds(2);
  digitalWrite(PIN_ULTRASONIC_TRIG, HIGH);
  delayMicroseconds(10);
  digitalWrite(PIN_ULTRASONIC_TRIG, LOW);

  unsigned long duration = pulseIn(PIN_ULTRASONIC_ECHO, HIGH, 30000);
  if (duration == 0) {
    return -1.0f;
  }
  return duration * 0.0343f / 2.0f;
}

void updateLineSensors() {
  // Array order: far left, inner left, inner right, far right.
  const int pins[4] = {
    PIN_IR_LEFT_OUTER,
    PIN_IR_LEFT_INNER,
    PIN_IR_RIGHT_INNER,
    PIN_IR_RIGHT_OUTER
  };

  for (int i = 0; i < 4; i++) {
    sensorRaw[i] = analogRead(pins[i]);
    sensorActive[i] = LINE_IS_LOW
        ? sensorRaw[i] < IR_THRESHOLD[i]
        : sensorRaw[i] > IR_THRESHOLD[i];
  }
}

int activeSensorCount() {
  return sensorActive[0] + sensorActive[1] +
         sensorActive[2] + sensorActive[3];
}

float calculateLineError() {
  const float weights[4] = {-3.0f, -1.0f, 1.0f, 3.0f};
  float weightedSum = 0.0f;
  int count = 0;

  for (int i = 0; i < 4; i++) {
    if (sensorActive[i]) {
      weightedSum += weights[i];
      count++;
    }
  }

  // Continue searching in the last known direction if the line is lost.
  if (count == 0) {
    return lastLineError;
  }

  lastLineError = weightedSum / count;
  return lastLineError;
}

void followLine() {
  float error = calculateLineError();
  int steeringAngle = STEERING_CENTER + (int)(error * STEERING_GAIN);
  setSteering(steeringAngle);
  driveForward();
}

void changeState(CarState nextState) {
  state = nextState;
  stateStartedAt = millis();
}

void printDebug() {
  if (millis() - lastDebugAt < 250) {
    return;
  }
  lastDebugAt = millis();

  Serial.print("state=");
  Serial.print((int)state);
  Serial.print(" pattern=");
  for (int i = 0; i < 4; i++) {
    Serial.print(sensorActive[i]);
  }
  Serial.print(" raw=");
  for (int i = 0; i < 4; i++) {
    Serial.print(sensorRaw[i]);
    if (i < 3) Serial.print(',');
  }
  Serial.print(" distance_cm=");
  Serial.println(latestDistanceCm, 1);
}

void setup() {
  Serial.begin(115200);

  pinMode(PIN_ULTRASONIC_TRIG, OUTPUT);
  pinMode(PIN_ULTRASONIC_ECHO, INPUT);
  digitalWrite(PIN_ULTRASONIC_TRIG, LOW);

  ledcAttach(PIN_SERVO, SERVO_PWM_FREQUENCY, SERVO_PWM_RESOLUTION);
  ledcAttach(PIN_MOTOR_LEFT_FORWARD, MOTOR_PWM_FREQUENCY, MOTOR_PWM_RESOLUTION);
  ledcAttach(PIN_MOTOR_LEFT_REVERSE, MOTOR_PWM_FREQUENCY, MOTOR_PWM_RESOLUTION);
  ledcAttach(PIN_MOTOR_RIGHT_FORWARD, MOTOR_PWM_FREQUENCY, MOTOR_PWM_RESOLUTION);
  ledcAttach(PIN_MOTOR_RIGHT_REVERSE, MOTOR_PWM_FREQUENCY, MOTOR_PWM_RESOLUTION);

  setSteering(STEERING_CENTER);
  stopMotors();
  stateStartedAt = millis();

  Serial.println("SMART CAR baseline ready");
}

void loop() {
  updateLineSensors();

  if (millis() - lastUltrasonicReadAt >= 80) {
    lastUltrasonicReadAt = millis();
    latestDistanceCm = readDistanceCm();
  }

  switch (state) {
    case WAIT_FOR_OBJECT:
      stopMotors();
      if (latestDistanceCm > 0 &&
          latestDistanceCm <= START_OBJECT_DISTANCE_CM) {
        changeState(WAIT_FOR_CLEAR);
      }
      break;

    case WAIT_FOR_CLEAR:
      stopMotors();
      if (latestDistanceCm < 0 ||
          latestDistanceCm >= START_CLEAR_DISTANCE_CM) {
        changeState(LINE_FOLLOW);
      }
      break;

    case LINE_FOLLOW:
      followLine();

      if (activeSensorCount() == 4) {
        if (allSensorsStartedAt == 0) {
          allSensorsStartedAt = millis();
        } else if (millis() - allSensorsStartedAt >=
                   INTERSECTION_CONFIRM_MS) {
          stopMotors();
          changeState(INTERSECTION_STOP);
          allSensorsStartedAt = 0;
        }
      } else {
        allSensorsStartedAt = 0;
      }
      break;

    case INTERSECTION_STOP:
      stopMotors();
      setSteering(STEERING_CENTER);
      if (millis() - stateStartedAt >= INTERSECTION_STOP_MS) {
        changeState(CROSSING);
      }
      break;

    case CROSSING:
      setSteering(STEERING_CENTER);
      driveForward();
      if (millis() - stateStartedAt >= CROSSING_IGNORE_MS &&
          activeSensorCount() < 4) {
        changeState(LINE_FOLLOW);
      }
      break;
  }

  printDebug();
}
