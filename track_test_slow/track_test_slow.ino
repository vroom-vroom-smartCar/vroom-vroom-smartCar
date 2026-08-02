// EDU CAR V5 - robust low-speed boundary controller
// Target: ESP32 Arduino core 3.x
//
// The car drives inside the dark road. The four IR sensors measure the white
// road boundaries. This controller uses continuous boundary strength instead
// of a large steering command for each binary pattern.

// ---------- EDU CAR V5 pin map ----------
// Array order: far left, inner left, inner right, far right.
const int IR_PINS[4] = {35, 34, 39, 36};

const int PIN_SERVO = 16;

const int PIN_LEFT_FORWARD = 4;
const int PIN_LEFT_REVERSE = 2;
const int PIN_RIGHT_FORWARD = 27;
const int PIN_RIGHT_REVERSE = 13;

// ---------- IR calibration ----------
// Replace these values after measuring the actual black and white surfaces.
const int IR_THRESHOLD[4] = {1100, 1100, 1100, 1100};
const bool WHITE_IS_LOW = true;

// A wider band reacts earlier and more smoothly near a white boundary.
const int IR_TRANSITION_BAND = 300;
const int IR_SAMPLES_PER_LOOP = 4;
const float IR_FILTER_ALPHA = 0.35f;

// ---------- Steering calibration ----------
// On this car: smaller angle = left, larger angle = right.
const int STEERING_CENTER = 95;
const int STEERING_MIN = 65;
const int STEERING_MAX = 125;
const int STEERING_DIRECTION = 1;

// Maximum correction around center.
const float MAX_STEERING_OFFSET = 30.0f;
const float TURN_DEADBAND = 0.10f;

// ---------- Motor calibration ----------
// Start slowly. Increase these only after repeatable full laps.
const int SPEED_STRAIGHT = 62;
const int SPEED_TIGHT_TURN = 45;
const int SPEED_TRANSVERSE_LINE = 35;

// The left motor is weaker, so only the left PWM receives this addition.
const int MOTOR_TRIM = 20;

// Reduce only the inside rear wheel as steering demand grows. At full demand
// the inside wheel receives 25% of its normal command, reducing turning radius
// without forcing the servo beyond its safe mechanical limits.
const float MAX_INNER_WHEEL_REDUCTION = 0.75f;

// ---------- General curve-memory settings ----------
// Two sensors on one side are stronger evidence of a continuing tight curve.
// Memory is bounded so a bad reading cannot steer forever.
const float STRONG_PAIR_CONFIDENCE = 0.45f;
const float OPPOSITE_RELEASE_CONFIDENCE = 0.30f;
const unsigned long CURVE_MEMORY_MAX_MS = 550;
const unsigned long RECENT_TURN_MEMORY_MS = 800;

const int MOTOR_PWM_FREQUENCY = 1000;
const int MOTOR_PWM_RESOLUTION = 8;
const int SERVO_PWM_FREQUENCY = 50;
const int SERVO_PWM_RESOLUTION = 16;
const int SERVO_DUTY_MIN = 1638;
const int SERVO_DUTY_MAX = 8192;

int irRaw[4] = {0, 0, 0, 0};
float irFiltered[4] = {0, 0, 0, 0};
float whiteConfidence[4] = {0, 0, 0, 0};
bool irFilterInitialized = false;

float curveMemory = 0.0f;       // -1 = left turn, +1 = right turn
unsigned long lastStrongCurveAt = 0;
float lastDirectionalDemand = 0.0f;
unsigned long lastDirectionalAt = 0;
float currentDemand = 0.0f;
float currentSteering = STEERING_CENTER;
int currentBaseSpeed = 0;
int currentLeftMotor = 0;
int currentRightMotor = 0;
unsigned long lastDebugAt = 0;

float clampFloat(float value, float minimum, float maximum) {
  if (value < minimum) return minimum;
  if (value > maximum) return maximum;
  return value;
}

int servoAngleToDuty(float angle) {
  angle = clampFloat(angle, 0.0f, 180.0f);
  return (int)(SERVO_DUTY_MIN +
      (SERVO_DUTY_MAX - SERVO_DUTY_MIN) * angle / 180.0f);
}

void writeSteering(float angle) {
  angle = clampFloat(angle, STEERING_MIN, STEERING_MAX);
  ledcWrite(PIN_SERVO, servoAngleToDuty(angle));
}

void setMotors(int leftSpeed, int rightSpeed) {
  leftSpeed = constrain(leftSpeed, -255, 255);
  rightSpeed = constrain(rightSpeed, -255, 255);
  currentLeftMotor = leftSpeed;
  currentRightMotor = rightSpeed;

  ledcWrite(PIN_LEFT_FORWARD, leftSpeed > 0 ? leftSpeed : 0);
  ledcWrite(PIN_LEFT_REVERSE, leftSpeed < 0 ? -leftSpeed : 0);
  ledcWrite(PIN_RIGHT_FORWARD, rightSpeed > 0 ? rightSpeed : 0);
  ledcWrite(PIN_RIGHT_REVERSE, rightSpeed < 0 ? -rightSpeed : 0);
}

void stopMotors() {
  setMotors(0, 0);
}

void driveForward(int baseSpeed, float steeringDemand) {
  int leftSpeed = constrain(baseSpeed + MOTOR_TRIM, 0, 255);
  int rightSpeed = constrain(baseSpeed, 0, 255);

  float turnAmount = clampFloat(fabs(steeringDemand), 0.0f, 1.0f);
  float insideWheelScale = 1.0f -
      MAX_INNER_WHEEL_REDUCTION * turnAmount;

  // Positive demand is a right turn; negative demand is a left turn.
  if (steeringDemand > 0.0f) {
    rightSpeed = (int)(rightSpeed * insideWheelScale);
  } else if (steeringDemand < 0.0f) {
    leftSpeed = (int)(leftSpeed * insideWheelScale);
  }

  setMotors(leftSpeed, rightSpeed);
}

float rawToWhiteConfidence(float rawValue, int threshold) {
  float lowEdge = threshold - IR_TRANSITION_BAND;
  float highEdge = threshold + IR_TRANSITION_BAND;

  float confidence;
  if (WHITE_IS_LOW) {
    confidence = (highEdge - rawValue) / (highEdge - lowEdge);
  } else {
    confidence = (rawValue - lowEdge) / (highEdge - lowEdge);
  }
  return clampFloat(confidence, 0.0f, 1.0f);
}

void updateIrSensors() {
  for (int i = 0; i < 4; i++) {
    long sum = 0;
    for (int sample = 0; sample < IR_SAMPLES_PER_LOOP; sample++) {
      sum += analogRead(IR_PINS[i]);
    }
    irRaw[i] = sum / IR_SAMPLES_PER_LOOP;

    if (!irFilterInitialized) {
      irFiltered[i] = irRaw[i];
    } else {
      irFiltered[i] += IR_FILTER_ALPHA * (irRaw[i] - irFiltered[i]);
    }

    whiteConfidence[i] = rawToWhiteConfidence(
        irFiltered[i], IR_THRESHOLD[i]);
  }
  irFilterInitialized = true;
}

bool isTransverseWhiteLine() {
  float minimumConfidence = whiteConfidence[0];
  for (int i = 1; i < 4; i++) {
    minimumConfidence = min(minimumConfidence, whiteConfidence[i]);
  }
  return minimumConfidence > 0.70f;
}

float calculateBoundaryDemand() {
  // A left boundary requires a right correction (+). A right boundary
  // requires a left correction (-). Outer sensors have more authority.
  float liveDemand =
      1.00f * whiteConfidence[0] +
      0.55f * whiteConfidence[1] -
      0.55f * whiteConfidence[2] -
      1.00f * whiteConfidence[3];
  liveDemand = clampFloat(liveDemand / 1.55f, -1.0f, 1.0f);

  float leftPair = min(whiteConfidence[0], whiteConfidence[1]);
  float rightPair = min(whiteConfidence[2], whiteConfidence[3]);

  if (fabs(liveDemand) >= 0.15f) {
    lastDirectionalDemand = liveDemand;
    lastDirectionalAt = millis();
  }

  // All-white is ambiguous: it can be a transverse seam, or the car can be
  // driving head-on across an outer boundary. If a turn was seen recently,
  // preserve that direction and recover slowly instead of steering straight.
  if (isTransverseWhiteLine()) {
    if (lastDirectionalAt != 0 &&
        millis() - lastDirectionalAt <= RECENT_TURN_MEMORY_MS) {
      float recoveryDirection = lastDirectionalDemand > 0.0f ? 1.0f : -1.0f;
      curveMemory = recoveryDirection;
      lastStrongCurveAt = millis();
      lastDirectionalAt = millis();
      return recoveryDirection;
    }

    return 0.0f;
  }

  // A verified pair refreshes curvature memory. This rule is symmetric and
  // applies to every tight curve rather than to a particular track location.
  if (leftPair >= STRONG_PAIR_CONFIDENCE && leftPair > rightPair) {
    curveMemory = max(liveDemand, 0.80f);
    lastStrongCurveAt = millis();
  } else if (rightPair >= STRONG_PAIR_CONFIDENCE && rightPair > leftPair) {
    curveMemory = min(liveDemand, -0.80f);
    lastStrongCurveAt = millis();
  }

  // Opposite evidence releases old curvature immediately for an S transition.
  if (curveMemory > 0.0f && liveDemand < -OPPOSITE_RELEASE_CONFIDENCE) {
    curveMemory = 0.0f;
    lastStrongCurveAt = 0;
  } else if (curveMemory < 0.0f &&
             liveDemand > OPPOSITE_RELEASE_CONFIDENCE) {
    curveMemory = 0.0f;
    lastStrongCurveAt = 0;
  }

  // When the boundary briefly disappears in a hairpin, decay the verified
  // curvature smoothly instead of snapping to center or holding forever.
  if (lastStrongCurveAt != 0) {
    unsigned long elapsed = millis() - lastStrongCurveAt;
    if (elapsed < CURVE_MEMORY_MAX_MS && fabs(liveDemand) < fabs(curveMemory)) {
      float remaining = 1.0f -
          (float)elapsed / (float)CURVE_MEMORY_MAX_MS;
      float rememberedDemand = curveMemory * remaining;
      if (fabs(rememberedDemand) > fabs(liveDemand)) {
        return rememberedDemand;
      }
    } else if (elapsed >= CURVE_MEMORY_MAX_MS) {
      curveMemory = 0.0f;
      lastStrongCurveAt = 0;
    }
  }

  return liveDemand;
}

int speedForDemand(float demand) {
  float turnAmount = clampFloat(fabs(demand), 0.0f, 1.0f);
  return (int)(SPEED_STRAIGHT -
      (SPEED_STRAIGHT - SPEED_TIGHT_TURN) * turnAmount);
}

void runController() {
  float analogDemand = calculateBoundaryDemand();

  // Full-lock steering: once a boundary direction is reliable, use the full
  // measured steering range instead of gradually increasing the angle.
  float demand = 0.0f;
  if (analogDemand > TURN_DEADBAND) {
    demand = 1.0f;
  } else if (analogDemand < -TURN_DEADBAND) {
    demand = -1.0f;
  }
  currentDemand = demand;
  float targetSteering = STEERING_CENTER +
      STEERING_DIRECTION * demand * MAX_STEERING_OFFSET;
  targetSteering = clampFloat(
      targetSteering, STEERING_MIN, STEERING_MAX);

  currentSteering = targetSteering;
  writeSteering(currentSteering);

  if (isTransverseWhiteLine()) {
    currentBaseSpeed = SPEED_TRANSVERSE_LINE;
  } else {
    currentBaseSpeed = speedForDemand(demand);
  }
  driveForward(currentBaseSpeed, demand);
}

void printDebug() {
  if (millis() - lastDebugAt < 200) return;
  lastDebugAt = millis();

  Serial.print("raw=");
  for (int i = 0; i < 4; i++) {
    Serial.print(irRaw[i]);
    if (i < 3) Serial.print(',');
  }

  Serial.print(" white=");
  for (int i = 0; i < 4; i++) {
    Serial.print(whiteConfidence[i], 2);
    if (i < 3) Serial.print(',');
  }

  Serial.print(" memory=");
  Serial.print(curveMemory, 2);
  Serial.print(" demand=");
  Serial.print(currentDemand, 2);
  Serial.print(" steer=");
  Serial.print(currentSteering, 1);
  Serial.print(" speed=");
  Serial.print(currentBaseSpeed);
  Serial.print(" motors=");
  Serial.print(currentLeftMotor);
  Serial.print(',');
  Serial.println(currentRightMotor);
}

void setup() {
  Serial.begin(115200);

  ledcAttach(PIN_SERVO, SERVO_PWM_FREQUENCY, SERVO_PWM_RESOLUTION);
  ledcAttach(PIN_LEFT_FORWARD, MOTOR_PWM_FREQUENCY, MOTOR_PWM_RESOLUTION);
  ledcAttach(PIN_LEFT_REVERSE, MOTOR_PWM_FREQUENCY, MOTOR_PWM_RESOLUTION);
  ledcAttach(PIN_RIGHT_FORWARD, MOTOR_PWM_FREQUENCY, MOTOR_PWM_RESOLUTION);
  ledcAttach(PIN_RIGHT_REVERSE, MOTOR_PWM_FREQUENCY, MOTOR_PWM_RESOLUTION);

  currentSteering = STEERING_CENTER;
  writeSteering(STEERING_CENTER);
  stopMotors();

  Serial.println("Robust boundary controller starts in 3 seconds");
  delay(3000);
}

void loop() {
  updateIrSensors();
  runController();
  printDebug();
}
