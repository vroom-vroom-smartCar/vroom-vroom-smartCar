/* ============================================================================
   Edu Car (ESP32) - 모터 검증 스케치  v1.0
   ----------------------------------------------------------------------------
   !! 업로드 전에 바퀴를 바닥에서 띄워 두세요 (책 위에 올리거나 손으로 들기) !!

   목적
     1) 어느 핀 조합이 "전진"인지 확인  (좌우 모터가 서로 반대로 달려 있는 경우가 많음)
     2) 좌우 모터의 최소 구동 듀티(데드존) 측정
     3) PWM 주파수가 이 모터 드라이버에 맞는지 확인
     4) 본 주행 코드에 붙여넣을 상수 생성

   안전장치
     - 부팅 직후에는 모터가 절대 돌지 않습니다 (명령 입력 필요)
     - 모든 수동 명령은 2.5초 후 자동 정지
     - 아무 때나 x 또는 BOOT 버튼으로 즉시 정지

   시리얼 명령 (115200)
     t        자동 순차 테스트  ← 이것부터 실행하세요
     q / a    좌모터 A방향 / B방향
     w / s    우모터 A방향 / B방향
     f / v    양쪽 A방향 / 양쪽 B방향
     z / c    좌선회(좌B+우A) / 우선회(좌A+우B)
     x        즉시 정지
     + / -    듀티 ±10
     d / e    좌 / 우 모터 데드존 탐색   (움직이기 시작하면 k)
     1 / 2 / 3   PWM 주파수 1kHz / 10kHz / 20kHz 로 변경
     ?        도움말
   ========================================================================== */

/* ------------------------- 핀 설정 (핀맵 기준) ------------------------- */
#define PIN_L_IN1  2     // L 모터 방향제어1
#define PIN_L_IN2  4     // L 모터 방향제어2
#define PIN_R_IN1  13    // R 모터 방향제어1
#define PIN_R_IN2  27    // R 모터 방향제어2
#define PIN_LED1   33
#define PIN_LED2   17
#define PIN_BTN    0     // BOOT 버튼 (누르면 LOW) = 비상정지

/* --------------------------- PWM 설정 ---------------------------------- */
#define PWM_RES     8            // 8비트: 듀티 0~255
#define PWM_MAX     255
int pwmFreq = 10000;             // 10kHz (가청 대역 밖). 모터가 안 돌면 1kHz로 낮춰볼 것

// LEDC 채널 (코어 2.x 에서만 사용)
#define CH_L1 0
#define CH_L2 1
#define CH_R1 2
#define CH_R2 3

/* ------------------------------- 상태 ---------------------------------- */
int duty = 150;                  // 현재 테스트 듀티


uint32_t cmdEnd = 0;             // 수동 명령 자동 정지 시각 (0 = 비활성)
#define CMD_MS 2500

// 자동 순차 테스트
int      seqStep = -1;           // -1 = 미실행
uint32_t seqNext = 0;

// 데드존 탐색
int      dzMotor = 0;            // 0 = 미실행, 1 = 좌, 2 = 우
int      dzDuty  = 0;
uint32_t dzNext  = 0;
#define DZ_STEP_MS 120           // 듀티 1씩 올리는 간격
int dzResult[2] = { -1, -1 };    // [0]=좌, [1]=우

bool btnPrev = HIGH;

/* ====================== PWM 래퍼 (코어 2.x / 3.x 호환) ================== */
inline void pwmAttach(uint8_t pin, uint8_t ch) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  (void)ch;
  ledcAttach(pin, pwmFreq, PWM_RES);
#else
  ledcSetup(ch, pwmFreq, PWM_RES);
  ledcAttachPin(pin, ch);
#endif
}

inline void pwmWrite(uint8_t pin, uint8_t ch, uint32_t d) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  (void)ch;
  ledcWrite(pin, d);
#else
  (void)pin;
  ledcWrite(ch, d);
#endif
}

void pwmSetupAll() {
  pwmAttach(PIN_L_IN1, CH_L1);
  pwmAttach(PIN_L_IN2, CH_L2);
  pwmAttach(PIN_R_IN1, CH_R1);
  pwmAttach(PIN_R_IN2, CH_R2);
}

/* --------------------------- 모터 구동 --------------------------------- */
// dir: +1 = A방향, -1 = B방향, 0 = 정지(코스팅)
void motorL(int dir, int d) {
  d = constrain(d, 0, PWM_MAX);
  pwmWrite(PIN_L_IN1, CH_L1, dir > 0 ? d : 0);
  pwmWrite(PIN_L_IN2, CH_L2, dir < 0 ? d : 0);
  digitalWrite(PIN_LED1, dir != 0);
}

void motorR(int dir, int d) {
  d = constrain(d, 0, PWM_MAX);
  pwmWrite(PIN_R_IN1, CH_R1, dir > 0 ? d : 0);
  pwmWrite(PIN_R_IN2, CH_R2, dir < 0 ? d : 0);
  digitalWrite(PIN_LED2, dir != 0);
}

void stopAll() {
  motorL(0, 0);
  motorR(0, 0);
  cmdEnd  = 0;
  seqStep = -1;
  dzMotor = 0;
}

/* ====================================================================== */
void setup() {
  Serial.begin(115200);
  delay(400);

  pinMode(PIN_LED1, OUTPUT);
  pinMode(PIN_LED2, OUTPUT);
  pinMode(PIN_BTN, INPUT_PULLUP);

  pwmSetupAll();
  stopAll();                     // 부팅 직후 확실히 정지

  Serial.println();
  Serial.println(F("=============================================="));
  Serial.println(F(" Edu Car 모터 검증  v1.0"));
  Serial.println(F(" !! 바퀴를 바닥에서 띄워 두세요 !!"));
  Serial.println(F("=============================================="));
  help();
}

/* ====================================================================== */
void loop() {
  handleSerial();
  handleButton();

  uint32_t now = millis();

  // 수동 명령 자동 정지
  if (cmdEnd && now >= cmdEnd) {
    Serial.println(F("   (2.5초 경과 - 자동 정지)"));
    stopAll();
  }

  runSequence(now);
  runDeadzone(now);
}

/* ----------------------- 자동 순차 테스트 ------------------------------ */
// 좌A -> 정지 -> 좌B -> 정지 -> 우A -> 정지 -> 우B -> 종료
void runSequence(uint32_t now) {
  if (seqStep < 0 || now < seqNext) return;

  switch (seqStep) {
    case 0: Serial.println(F("\n[1/4] 좌모터 A방향 (IN1=PWM, IN2=0)  <- 바퀴가 어느 쪽으로 도는지 보세요"));
            motorL(+1, duty); seqNext = now + 1500; break;
    case 1: motorL(0, 0);     seqNext = now + 600;  break;
    case 2: Serial.println(F("[2/4] 좌모터 B방향 (IN1=0, IN2=PWM)"));
            motorL(-1, duty); seqNext = now + 1500; break;
    case 3: motorL(0, 0);     seqNext = now + 600;  break;
    case 4: Serial.println(F("[3/4] 우모터 A방향 (IN1=PWM, IN2=0)"));
            motorR(+1, duty); seqNext = now + 1500; break;
    case 5: motorR(0, 0);     seqNext = now + 600;  break;
    case 6: Serial.println(F("[4/4] 우모터 B방향 (IN1=0, IN2=PWM)"));
            motorR(-1, duty); seqNext = now + 1500; break;
    default:
      stopAll();
      Serial.println(F("\n순차 테스트 완료."));
      Serial.println(F("차를 앞에서 봤을 때 '전진'이었던 방향을 각각 알려주세요."));
      Serial.println(F("다음: d (좌 데드존) -> e (우 데드존)\n"));
      return;
  }
  seqStep++;
}

/* --------------------------- 데드존 탐색 -------------------------------- */
void runDeadzone(uint32_t now) {
  if (dzMotor == 0 || now < dzNext) return;

  if (dzDuty > PWM_MAX) {
    Serial.println(F("!! 최대 듀티까지 안 돌았습니다. 전원/배선/PWM주파수(1 로 변경) 확인"));
    stopAll();
    return;
  }

  if (dzMotor == 1) motorL(+1, dzDuty);
  else              motorR(+1, dzDuty);

  Serial.printf("  듀티 %3d ... 돌기 시작하면 k\n", dzDuty);
  dzDuty++;
  dzNext = now + DZ_STEP_MS;
}

void markDeadzone() {
  if (dzMotor == 0) { Serial.println(F("(데드존 탐색 중이 아닙니다. d 또는 e 로 시작)")); return; }
  int found = max(0, dzDuty - 1);
  dzResult[dzMotor - 1] = found;
  Serial.printf("\n>> %s모터 데드존 = %d\n\n", dzMotor == 1 ? "좌" : "우", found);
  stopAll();
  if (dzResult[0] >= 0 && dzResult[1] >= 0) report();
}

/* ----------------------------- 결과 출력 -------------------------------- */
void report() {
  Serial.println(F("\n########  모터 검증 결과  ########"));
  Serial.printf("PWM 주파수      : %d Hz\n", pwmFreq);
  Serial.printf("좌모터 데드존   : %d\n", dzResult[0]);
  Serial.printf("우모터 데드존   : %d\n", dzResult[1]);
  Serial.println(F("\n// ===== 본 주행 코드에 붙여넣기 ====="));
  Serial.printf("#define PWM_FREQ      %d\n", pwmFreq);
  Serial.printf("#define PWM_DEADZONE_L %d\n", dzResult[0]);
  Serial.printf("#define PWM_DEADZONE_R %d\n", dzResult[1]);
  Serial.println(F("// 전진 방향은 순차 테스트 관찰 결과로 채울 것:"));
  Serial.println(F("// #define L_FWD_ON_IN1  1   (A방향이 전진이면 1, B방향이면 0)"));
  Serial.println(F("// #define R_FWD_ON_IN1  1"));
  Serial.println(F("//////////////////////////////////\n"));
}

/* ----------------------------- 입력 처리 -------------------------------- */
void handleSerial() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r' || c == ' ') continue;

    // 데드존 탐색 중에는 k / x 만 받음
    if (dzMotor != 0 && c != 'k' && c != 'x') continue;

    switch (c) {
      case 't': Serial.println(F("\n>> 자동 순차 테스트 시작 (약 8초)"));
                stopAll(); seqStep = 0; seqNext = millis(); break;

      case 'q': runCmd("좌모터 A방향", +1, 0); break;
      case 'a': runCmd("좌모터 B방향", -1, 0); break;
      case 'w': runCmd("우모터 A방향", 0, +1); break;
      case 's': runCmd("우모터 B방향", 0, -1); break;
      case 'f': runCmd("양쪽 A방향",  +1, +1); break;
      case 'v': runCmd("양쪽 B방향",  -1, -1); break;
      case 'z': runCmd("좌선회",      -1, +1); break;
      case 'c': runCmd("우선회",      +1, -1); break;

      case 'x': stopAll(); Serial.println(F(">> 정지")); break;

      case '+': duty = min(PWM_MAX, duty + 10); Serial.printf(">> 듀티 %d\n", duty); break;
      case '-': duty = max(0, duty - 10);       Serial.printf(">> 듀티 %d\n", duty); break;

      case 'd': startDeadzone(1); break;
      case 'e': startDeadzone(2); break;
      case 'k': markDeadzone();   break;

      case '1': changeFreq(1000);  break;
      case '2': changeFreq(10000); break;
      case '3': changeFreq(20000); break;

      case '?': help(); break;
      default: break;
    }
  }
}

void runCmd(const char *name, int dl, int dr) {
  stopAll();
  Serial.printf(">> %s  (듀티 %d, 2.5초)\n", name, duty);
  motorL(dl, duty);
  motorR(dr, duty);
  cmdEnd = millis() + CMD_MS;
}

void startDeadzone(int m) {
  stopAll();
  dzMotor = m;
  dzDuty  = 0;
  dzNext  = millis();
  Serial.printf("\n>> %s모터 데드존 탐색. 바퀴가 돌기 시작하는 순간 k 를 누르세요. (x = 취소)\n",
                m == 1 ? "좌" : "우");
}

void changeFreq(int f) {
  stopAll();
  pwmFreq = f;
  pwmSetupAll();
  Serial.printf(">> PWM 주파수 %d Hz 로 변경\n", pwmFreq);
}

void handleButton() {
  bool now = digitalRead(PIN_BTN);
  if (btnPrev == HIGH && now == LOW) {
    stopAll();
    Serial.println(F(">> [BOOT 버튼] 비상 정지"));
  }
  btnPrev = now;
}

void help() {
  Serial.println(F("\n명령: t=자동순차  q/a=좌A/B  w/s=우A/B  f/v=양쪽A/B  z/c=좌/우선회"));
  Serial.println(F("      x=정지  +/-=듀티  d/e=좌/우데드존(k로 표시)  1/2/3=PWM 1k/10k/20k  ?=도움말"));
  Serial.printf("현재 듀티 %d, PWM %d Hz\n\n", duty, pwmFreq);
}
