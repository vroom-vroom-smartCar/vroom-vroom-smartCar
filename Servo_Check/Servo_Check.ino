/* ============================================================================
   Edu Car (ESP32) - 조향 서보 측정 스케치  v1.0
   ----------------------------------------------------------------------------
   목적
     1) 조향 서보가 GPIO16(서보1) / GPIO18(서보2) 중 어디에 연결됐는지 확인
     2) 앞바퀴가 정확히 직진하는 중립 펄스폭 측정
     3) 좌/우 최대 조향 펄스폭 측정 (기계적 한계 직전까지)
     4) 본 주행 코드에 붙여넣을 상수 생성

   !! 안전 !!
     - 서보가 "웅—" 하고 떨거나 소리를 내면 기계적 한계에 걸린 것입니다.
       즉시 반대 방향으로 되돌리세요. 그 상태로 두면 서보가 탑니다.
     - 시작값 1500us(대부분 서보의 중립)에서 20us 씩만 움직입니다.
     - 펄스폭은 900~2100us 로 하드 클램프되어 있습니다.
     - 구동 모터 4핀은 부팅 시 LOW 로 고정합니다 (차가 굴러가지 않게).

   시리얼 명령 (115200)
     1 / 2    서보 선택 (GPIO16 / GPIO18). 시작은 선택 안 됨(둘 다 무신호)
     a / d    -20us / +20us      (a=왼쪽 방향인지 오른쪽인지는 보고 판단)
     A / D    -5us  / +5us       (미세)
     n        1500us 로 복귀
     c        지금 위치를 [중립]으로 기록
     l        지금 위치를 [좌 최대]로 기록
     r        지금 위치를 [우 최대]로 기록
     w        기록된 좌<->우 를 천천히 왕복 (동작 확인)
     o        서보 신호 끊기 (힘 빼기)
     ?        기록값 + 붙여넣기용 상수 출력
   ========================================================================== */

#define PIN_SERVO1  16
#define PIN_SERVO2  18
#define PIN_LED1    33
#define PIN_LED2    17
#define PIN_BTN      0

// 구동 모터 (이 스케치에서는 쓰지 않지만 확실히 정지시켜 둔다)
#define PIN_L_IN1  2
#define PIN_L_IN2  4
#define PIN_R_IN1 13
#define PIN_R_IN2 27

/* --------------------------- 서보 PWM 설정 ------------------------------ */
#define SERVO_FREQ   50      // 표준 아날로그 서보 50Hz (20ms 주기)
#define SERVO_RES    16      // 16비트 -> 20000us / 65536 = 0.305us 분해능
#define US_MIN      900      // 하드 클램프 (기계 한계 보호)
#define US_MAX     2100
#define CH_SERVO     4       // 코어 2.x 용 LEDC 채널 (모터가 0~3 사용)

int  curPin = 0;             // 0 = 미선택
int  curUs  = 1500;

int  usCenter = -1, usLeft = -1, usRight = -1;

bool sweeping = false;
int  sweepDir = 1;
uint32_t tSweep = 0;

bool btnPrev = HIGH;

/* ------------------- LEDC 래퍼 (코어 2.x / 3.x 호환) -------------------- */
inline void servoAttach(uint8_t pin) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttach(pin, SERVO_FREQ, SERVO_RES);
#else
  ledcSetup(CH_SERVO, SERVO_FREQ, SERVO_RES);
  ledcAttachPin(pin, CH_SERVO);
#endif
}
inline void servoWriteRaw(uint8_t pin, uint32_t duty) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(pin, duty);
#else
  (void)pin; ledcWrite(CH_SERVO, duty);
#endif
}

// 펄스폭(us) -> 듀티 변환. 20000us 주기를 65536 단계로 나눈다.
inline uint32_t usToDuty(int us) {
  return (uint32_t)((float)us * 65536.0f / 20000.0f + 0.5f);
}

void applyServo() {
  if (curPin == 0) return;
  curUs = constrain(curUs, US_MIN, US_MAX);
  servoWriteRaw(curPin, usToDuty(curUs));
}

void selectServo(int which) {
  int pin = (which == 1) ? PIN_SERVO1 : PIN_SERVO2;
  curPin = pin;
  curUs  = 1500;
  servoAttach(pin);
  applyServo();
  Serial.printf("\n>> 서보%d (GPIO%d) 선택, 1500us 출력\n", which, pin);
  Serial.println(F("   앞바퀴가 움직였나요? 안 움직이면 다른 쪽을 선택하세요."));
}

void servoOff() {
  if (curPin) servoWriteRaw(curPin, 0);   // 펄스 없음 = 서보 힘 빠짐
  sweeping = false;
  Serial.println(F(">> 서보 신호 끊음 (힘 빠짐)"));
}

/* ==================================================================== */
void setup() {
  Serial.begin(115200);
  delay(300);

  // 구동 모터 확실히 정지
  pinMode(PIN_L_IN1, OUTPUT); digitalWrite(PIN_L_IN1, LOW);
  pinMode(PIN_L_IN2, OUTPUT); digitalWrite(PIN_L_IN2, LOW);
  pinMode(PIN_R_IN1, OUTPUT); digitalWrite(PIN_R_IN1, LOW);
  pinMode(PIN_R_IN2, OUTPUT); digitalWrite(PIN_R_IN2, LOW);

  pinMode(PIN_LED1, OUTPUT);
  pinMode(PIN_LED2, OUTPUT);
  pinMode(PIN_BTN, INPUT_PULLUP);

  Serial.println(F("\n=============================================="));
  Serial.println(F(" Edu Car 조향 서보 측정  v1.0"));
  Serial.println(F(" 서보가 떨거나 소리내면 즉시 반대로 되돌릴 것!"));
  Serial.println(F("=============================================="));
  help();
}

/* ==================================================================== */
void loop() {
  handleSerial();
  handleButton();
  runSweep();

  digitalWrite(PIN_LED1, curPin == PIN_SERVO1);
  digitalWrite(PIN_LED2, curPin == PIN_SERVO2);
}

/* ---------------------------- 왕복 확인 --------------------------------- */
void runSweep() {
  if (!sweeping) return;
  if (millis() - tSweep < 15) return;
  tSweep = millis();

  curUs += sweepDir * 2;
  int lo = min(usLeft, usRight), hi = max(usLeft, usRight);
  if (curUs >= hi) { curUs = hi; sweepDir = -1; }
  if (curUs <= lo) { curUs = lo; sweepDir = +1; }
  applyServo();
}

/* ------------------------------ 결과 ------------------------------------ */
void report() {
  Serial.println(F("\n########  조향 서보 측정 결과  ########"));
  Serial.printf("연결 핀   : GPIO%d\n", curPin);
  Serial.printf("현재 위치 : %d us\n", curUs);
  Serial.printf("중립      : %s\n", usCenter < 0 ? "미기록" : String(usCenter).c_str());
  Serial.printf("좌 최대   : %s\n", usLeft   < 0 ? "미기록" : String(usLeft).c_str());
  Serial.printf("우 최대   : %s\n", usRight  < 0 ? "미기록" : String(usRight).c_str());

  if (usCenter > 0 && usLeft > 0 && usRight > 0) {
    Serial.println(F("\n// ===== 본 주행 코드에 붙여넣기 ====="));
    Serial.printf("#define PIN_STEER    %d\n", curPin);
    Serial.printf("#define STEER_CENTER %d   // us, 직진\n", usCenter);
    Serial.printf("#define STEER_LEFT   %d   // us, 좌 최대\n", usLeft);
    Serial.printf("#define STEER_RIGHT  %d   // us, 우 최대\n", usRight);
    Serial.printf("// 좌우 가동폭: 좌 %d us / 우 %d us\n",
                  abs(usCenter - usLeft), abs(usCenter - usRight));
    Serial.println(F("//////////////////////////////////"));
    if (abs(abs(usCenter - usLeft) - abs(usCenter - usRight)) > 60)
      Serial.println(F("!! 좌우 가동폭 차이가 큽니다. 중립이 한쪽으로 치우쳤을 수 있습니다."));
  } else {
    Serial.println(F("\n(c / l / r 로 세 값을 모두 기록해야 상수가 나옵니다)"));
  }
  Serial.println();
}

/* ---------------------------- 입력 처리 --------------------------------- */
void handleSerial() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r' || c == ' ') continue;

    if (c == '1') { selectServo(1); continue; }
    if (c == '2') { selectServo(2); continue; }
    if (c == '?') { report(); continue; }
    if (c == 'o') { servoOff(); continue; }

    if (curPin == 0 && c != 'h') {
      Serial.println(F("(먼저 1 또는 2 로 서보를 선택하세요)"));
      continue;
    }

    switch (c) {
      case 'a': sweeping = false; curUs -= 20; applyServo(); showUs(); break;
      case 'd': sweeping = false; curUs += 20; applyServo(); showUs(); break;
      case 'A': sweeping = false; curUs -=  5; applyServo(); showUs(); break;
      case 'D': sweeping = false; curUs +=  5; applyServo(); showUs(); break;
      case 'n': sweeping = false; curUs = 1500; applyServo(); showUs(); break;

      case 'c': usCenter = curUs; Serial.printf(">> 중립  = %d us\n", curUs); break;
      case 'l': usLeft   = curUs; Serial.printf(">> 좌최대 = %d us\n", curUs); break;
      case 'r': usRight  = curUs; Serial.printf(">> 우최대 = %d us\n", curUs); break;

      case 'w':
        if (usLeft < 0 || usRight < 0) { Serial.println(F("(l 과 r 을 먼저 기록하세요)")); break; }
        sweeping = !sweeping;
        Serial.println(sweeping ? F(">> 왕복 시작") : F(">> 왕복 정지"));
        break;

      case 'h': help(); break;
      default: break;
    }
  }
}

void showUs() {
  Serial.printf("   %d us\n", curUs);
}

void handleButton() {
  bool now = digitalRead(PIN_BTN);
  if (btnPrev == HIGH && now == LOW) {
    sweeping = false;
    curUs = 1500;
    applyServo();
    Serial.println(F(">> [BOOT] 1500us 복귀"));
  }
  btnPrev = now;
}

void help() {
  Serial.println(F("\n명령: 1/2=서보선택  a/d=-20/+20us  A/D=-5/+5us  n=1500us"));
  Serial.println(F("      c=중립기록  l=좌최대  r=우최대  w=왕복  o=신호끊기  ?=결과"));
  Serial.println(F("      BOOT버튼 = 1500us 복귀\n"));
}
