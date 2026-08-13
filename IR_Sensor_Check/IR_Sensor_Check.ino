/* ============================================================================
   Edu Car (ESP32) - IR 센서 진단 스케치  v1.0
   ----------------------------------------------------------------------------
   목적
     1) IR1~IR4 출력이 "아날로그"인지 "디지털(0/4095 이진)"인지 판별
     2) 검은 도로 / 회색 바닥 / 흰색 선  3가지 표면의 실제 ADC 값 측정
     3) 본 주행 코드에 그대로 붙여넣을 임계값 상수 자동 생성
     4) 제어 루프 최대 속도(Hz) 측정

   사용법 (시리얼 모니터 115200, "새 줄 없음" 또는 아무거나)
     m : 모니터 모드   (사람이 읽는 막대그래프, 기본값)
     c : CSV 모드      (millis,ir1,ir2,ir3,ir4  - 로그 저장용)
     p : 플로터 모드   (Arduino IDE 시리얼 플로터용, 탭 구분)
     b : 지금 표면을 [검은 도로]로 캡처
     g : 지금 표면을 [회색 바닥]으로 캡처
     w : 지금 표면을 [흰색 선]으로 캡처
     s : 요약 + 임계값 상수 출력
     r : 통계/캡처 전부 초기화
     BOOT 버튼(GPIO0)을 누를 때마다  b -> g -> w -> s  순서로 자동 진행

   캡처 순서 권장
     차를 검은 도로 한가운데 올려놓고 b
     차를 트랙 밖 회색 바닥에 올려놓고 g
     센서 4개가 모두 흰색 선 위에 오도록 올려놓고 w
     s 를 눌러 결과 확인
   ========================================================================== */

/* ------------------------- 핀 설정 (핀맵 기준) ------------------------- */
const int IR_PIN[4] = { 36, 39, 34, 35 };   // 좌 -> 우 (IR1, IR2, IR3, IR4)
const int PIN_LED1  = 33;                   // L1
const int PIN_LED2  = 17;                   // L2
const int PIN_BTN   = 0;                    // ESP32 DevKit BOOT 버튼 (누르면 LOW)

/* --------------------------- 동작 파라미터 ---------------------------- */
#define BAUD          115200
#define AVG_N         8      // 채널당 평균낼 샘플 수 (노이즈 억제)
#define WIN           200    // 롤링 통계 창 크기 (샘플)
#define PRINT_MS_MON  250    // 모니터 모드 출력 주기
#define PRINT_MS_FAST 50     // CSV / 플로터 모드 출력 주기
#define BAR_W         30     // 막대그래프 길이

/* ------------------------------- 상태 -------------------------------- */
enum Mode { MODE_MON, MODE_CSV, MODE_PLOT };
Mode mode = MODE_MON;

uint16_t ring[4][WIN];          // 롤링 버퍼
int      ringIdx = 0;
int      ringCnt = 0;

uint16_t sMin[4], sMax[4];      // 세션 전체 min/max (r 로 초기화)
uint16_t cur[4];                // 최근 평균값

int  capBlack[4] = { -1, -1, -1, -1 };   // 캡처값 (-1 = 미캡처)
int  capFloor[4] = { -1, -1, -1, -1 };
int  capWhite[4] = { -1, -1, -1, -1 };

uint32_t loopCount = 0, loopHz = 0, tHzMark = 0;
uint32_t tPrint = 0;
int  btnStep = 0;               // BOOT 버튼 진행 단계
bool btnPrev = HIGH;
uint32_t tBtn = 0;

/* ====================================================================== */
void setup() {
  Serial.begin(BAUD);
  delay(400);

  pinMode(PIN_LED1, OUTPUT);
  pinMode(PIN_LED2, OUTPUT);
  pinMode(PIN_BTN, INPUT_PULLUP);

  // ESP32 ADC: 12비트(0~4095), 11dB 감쇠 = 입력 0~3.3V 전체 범위
  analogReadResolution(12);
  analogSetAttenuation(ADC_11db);   // 코어 버전에 따라 컴파일 오류 시 이 줄 삭제 (11dB가 기본값)
  // IR1~IR4(GPIO36/39/34/35)는 ADC1 채널이자 입력 전용 핀이라 pinMode 불필요

  resetStats();

  Serial.println();
  Serial.println(F("=============================================="));
  Serial.println(F(" Edu Car IR 센서 진단  v1.0"));
  Serial.println(F(" 명령: m/c/p  b/g/w  s  r   (BOOT버튼=순서진행)"));
  Serial.println(F("=============================================="));

  // 코어 버전 표시 (본 주행 코드의 PWM API 분기에 필요)
#ifdef ESP_ARDUINO_VERSION_MAJOR
  Serial.printf(" Arduino ESP32 core : %d.%d.%d\n",
                ESP_ARDUINO_VERSION_MAJOR, ESP_ARDUINO_VERSION_MINOR,
                ESP_ARDUINO_VERSION_PATCH);
#else
  Serial.println(F(" Arduino ESP32 core : 2.0.0 미만 (구버전)"));
#endif
  Serial.printf(" ESP-IDF            : %s\n\n", ESP.getSdkVersion());

  tHzMark = millis();
}

/* ====================================================================== */
void loop() {
  readAll();          // 센서 읽기 (여기가 제어 루프의 실제 부하)
  handleSerial();
  handleButton();

  loopCount++;
  uint32_t now = millis();
  if (now - tHzMark >= 1000) {
    loopHz = loopCount;
    loopCount = 0;
    tHzMark = now;
  }

  uint32_t period = (mode == MODE_MON) ? PRINT_MS_MON : PRINT_MS_FAST;
  if (now - tPrint >= period) {
    tPrint = now;
    switch (mode) {
      case MODE_MON:  printMonitor(); break;
      case MODE_CSV:  printCsv();     break;
      case MODE_PLOT: printPlot();    break;
    }
  }
}

/* ------------------------------ 센서 읽기 ------------------------------ */
void readAll() {
  for (int i = 0; i < 4; i++) {
    uint32_t sum = 0;
    for (int k = 0; k < AVG_N; k++) sum += analogRead(IR_PIN[i]);
    uint16_t v = sum / AVG_N;

    cur[i] = v;
    ring[i][ringIdx] = v;
    if (v < sMin[i]) sMin[i] = v;
    if (v > sMax[i]) sMax[i] = v;
  }
  ringIdx = (ringIdx + 1) % WIN;
  if (ringCnt < WIN) ringCnt++;
}

/* ------------------------- 롤링 통계 계산 ------------------------------ */
void winStats(int ch, uint16_t &mn, uint16_t &mx, uint16_t &avg) {
  uint32_t sum = 0;
  mn = 4095; mx = 0;
  for (int k = 0; k < ringCnt; k++) {
    uint16_t v = ring[ch][k];
    sum += v;
    if (v < mn) mn = v;
    if (v > mx) mx = v;
  }
  avg = ringCnt ? (sum / ringCnt) : 0;
}

/* --------- 아날로그/디지털 판별: 중간값 구간에 값이 얼마나 있는가 ------- */
// 세션 min~max 를 0~100% 로 봤을 때 15~85% 사이에 들어온 샘플의 비율.
// 디지털(비교기) 출력이면 값이 양 끝단에만 몰려서 이 비율이 거의 0이 된다.
int midBandPercent(int ch) {
  int lo = sMin[ch], hi = sMax[ch];
  int span = hi - lo;
  if (span < 100) return -1;                 // 아직 두 표면을 다 안 봄 → 판정 불가
  int a = lo + span * 15 / 100;
  int b = lo + span * 85 / 100;
  int n = 0;
  for (int k = 0; k < ringCnt; k++) {
    uint16_t v = ring[ch][k];
    if (v > a && v < b) n++;
  }
  return ringCnt ? (n * 100 / ringCnt) : 0;
}

/* --------------------------- 모니터 모드 출력 -------------------------- */
void printMonitor() {
  Serial.println(F("\n---------------------------------------------------------------"));
  for (int i = 0; i < 4; i++) {
    uint16_t wmn, wmx, wav;
    winStats(i, wmn, wmx, wav);

    // 세션 min~max 기준 막대그래프
    int span = sMax[i] - sMin[i];
    int len  = (span > 0) ? (int)((long)(cur[i] - sMin[i]) * BAR_W / span) : 0;
    len = constrain(len, 0, BAR_W);

    Serial.printf("IR%d %4u |", i + 1, cur[i]);
    for (int k = 0; k < BAR_W; k++) Serial.print(k < len ? '#' : '.');
    Serial.printf("| 세션 %4u~%-4u  최근%d평균 %4u\n",
                  sMin[i], sMax[i], ringCnt, wav);
  }

  Serial.printf("루프 %lu Hz   ", (unsigned long)loopHz);
  Serial.print(F("중간값비율 "));
  bool judged = true;
  for (int i = 0; i < 4; i++) {
    int p = midBandPercent(i);
    if (p < 0) { Serial.print(F("--% ")); judged = false; }
    else       Serial.printf("%d%% ", p);
  }
  if (!judged) {
    Serial.println(F("  → 검정/흰색 양쪽을 다 지나가야 판정 가능"));
  } else {
    int worst = 100;
    for (int i = 0; i < 4; i++) worst = min(worst, midBandPercent(i));
    Serial.println(worst < 3 ? F("  → 디지털(이진) 출력으로 보임")
                             : F("  → 아날로그 출력 (양호)"));
  }
  printCapState();
}

void printCapState() {
  Serial.print(F("캡처: 검정["));  Serial.print(capBlack[0] < 0 ? '-' : 'O');
  Serial.print(F("] 회색바닥["));  Serial.print(capFloor[0] < 0 ? '-' : 'O');
  Serial.print(F("] 흰선["));      Serial.print(capWhite[0] < 0 ? '-' : 'O');
  Serial.println(F("]   b/g/w 로 캡처, s 로 요약"));
}

/* ------------------------- CSV / 플로터 출력 --------------------------- */
void printCsv() {
  Serial.printf("%lu,%u,%u,%u,%u\n",
                (unsigned long)millis(), cur[0], cur[1], cur[2], cur[3]);
}

void printPlot() {
  // Arduino IDE 시리얼 플로터: 공백/탭 구분 숫자만
  Serial.printf("%u\t%u\t%u\t%u\n", cur[0], cur[1], cur[2], cur[3]);
}

/* ------------------------------ 캡처 ---------------------------------- */
void capture(int dst[4], const char *name) {
  for (int i = 0; i < 4; i++) {
    uint16_t mn, mx, av;
    winStats(i, mn, mx, av);
    dst[i] = av;
  }
  Serial.printf("\n[캡처] %s : %d, %d, %d, %d   (최근 %d샘플 평균)\n",
                name, dst[0], dst[1], dst[2], dst[3], ringCnt);
  blink(2);
}

/* ---------------------- 요약 + 임계값 상수 생성 ------------------------ */
void summary() {
  Serial.println(F("\n\n################  진단 요약  ################"));

  bool haveB = capBlack[0] >= 0, haveF = capFloor[0] >= 0, haveW = capWhite[0] >= 0;
  if (!haveB || !haveW) {
    Serial.println(F("!! 검은 도로(b) 와 흰선(w) 은 반드시 캡처해야 합니다."));
    Serial.println(F("############################################\n"));
    return;
  }

  Serial.println(F("\n[1] 표면별 ADC 값"));
  Serial.println(F("          IR1   IR2   IR3   IR4"));
  Serial.printf("검은도로  %4d  %4d  %4d  %4d\n", capBlack[0], capBlack[1], capBlack[2], capBlack[3]);
  if (haveF)
    Serial.printf("회색바닥  %4d  %4d  %4d  %4d\n", capFloor[0], capFloor[1], capFloor[2], capFloor[3]);
  else
    Serial.println(F("회색바닥   (미캡처)  ← 코스이탈 판정에 필요합니다"));
  Serial.printf("흰색선    %4d  %4d  %4d  %4d\n", capWhite[0], capWhite[1], capWhite[2], capWhite[3]);

  // --- 극성 판별 ---
  int sumB = 0, sumW = 0;
  for (int i = 0; i < 4; i++) { sumB += capBlack[i]; sumW += capWhite[i]; }
  bool whiteHigher = (sumW > sumB);
  Serial.printf("\n[2] 극성 : 흰색일 때 ADC 값이 %s\n",
                whiteHigher ? "높아짐 (white > black)" : "낮아짐 (white < black)");

  // --- 대비(contrast) 점검 ---
  Serial.println(F("\n[3] 검정↔흰색 대비 (클수록 좋음, 500 미만이면 센서높이/조명 조정)"));
  int minGap = 4095;
  for (int i = 0; i < 4; i++) {
    int gap = abs(capWhite[i] - capBlack[i]);
    minGap = min(minGap, gap);
    Serial.printf("  IR%d : %4d %s\n", i + 1, gap, gap < 500 ? "  <-- 부족!" : "");
  }

  // --- 회색 바닥이 흰선과 구분되는지 ---
  if (haveF) {
    Serial.println(F("\n[4] 회색바닥 vs 흰선 구분 여부 (코스이탈 오검출 방지)"));
    for (int i = 0; i < 4; i++) {
      int gap = abs(capWhite[i] - capFloor[i]);
      Serial.printf("  IR%d : 차이 %4d %s\n", i + 1, gap,
                    gap < 300 ? "  <-- 구분 어려움, 시간조건으로 보완 필요" : "");
    }
  }

  // --- 붙여넣기용 상수 ---
  Serial.println(F("\n[5] 본 주행 코드에 붙여넣을 상수 ------------------------"));
  Serial.println(F("// ===== IR_Sensor_Check 자동 생성 ====="));
  Serial.printf("#define IR_WHITE_IS_HIGHER %d\n", whiteHigher ? 1 : 0);
  emitArray("IR_BLACK", capBlack);
  if (haveF) emitArray("IR_FLOOR", capFloor);
  emitArray("IR_WHITE", capWhite);

  // 임계값: 검정↔밝음 경계, 밝음↔흰선 경계
  int thMid[4], thWhite[4];
  for (int i = 0; i < 4; i++) {
    int f = haveF ? capFloor[i] : (capBlack[i] + capWhite[i]) / 2;
    thMid[i]   = (capBlack[i] + f) / 2;            // 검은 도로 벗어남 판정
    thWhite[i] = (f + capWhite[i]) / 2;            // 진짜 흰선 판정
  }
  Serial.println(F("// 검정 <-> 밝음 경계 (라인 이탈 시작 판정)"));
  emitArray("TH_MID", thMid);
  Serial.println(F("// 밝음 <-> 흰선 경계 (정지선 판정)"));
  emitArray("TH_WHITE", thWhite);
  Serial.println(F("// ====================================="));

  Serial.printf("\n[6] 측정된 루프 속도 : %lu Hz  (제어주기 설계 참고)\n",
                (unsigned long)loopHz);
  Serial.println(F("############################################\n"));
  blink(4);
}

void emitArray(const char *name, const int v[4]) {
  Serial.printf("const int %s[4] = {%d, %d, %d, %d};\n", name, v[0], v[1], v[2], v[3]);
}

/* ----------------------------- 초기화 --------------------------------- */
void resetStats() {
  for (int i = 0; i < 4; i++) { sMin[i] = 4095; sMax[i] = 0; }
  ringIdx = 0; ringCnt = 0;
  memset(ring, 0, sizeof(ring));
}

/* --------------------------- 입력 처리 -------------------------------- */
void handleSerial() {
  while (Serial.available()) {
    char c = Serial.read();
    switch (c) {
      case 'm': mode = MODE_MON;  Serial.println(F("\n>> 모니터 모드")); break;
      case 'c': mode = MODE_CSV;  Serial.println(F("\n>> CSV 모드: millis,ir1,ir2,ir3,ir4")); break;
      case 'p': mode = MODE_PLOT; Serial.println(F("\n>> 플로터 모드 (시리얼 플로터로 여세요)")); break;
      case 'b': capture(capBlack, "검은 도로"); break;
      case 'g': capture(capFloor, "회색 바닥"); break;
      case 'w': capture(capWhite, "흰색 선");   break;
      case 's': summary(); break;
      case 'r':
        resetStats();
        capBlack[0] = capFloor[0] = capWhite[0] = -1;
        btnStep = 0;
        Serial.println(F("\n>> 초기화 완료"));
        break;
      default: break;
    }
  }
}

void handleButton() {
  bool now = digitalRead(PIN_BTN);
  if (btnPrev == HIGH && now == LOW && millis() - tBtn > 300) {   // 눌림 엣지 + 디바운스
    tBtn = millis();
    switch (btnStep) {
      case 0: capture(capBlack, "검은 도로"); break;
      case 1: capture(capFloor, "회색 바닥"); break;
      case 2: capture(capWhite, "흰색 선");   break;
      default: summary(); btnStep = -1;       break;
    }
    btnStep++;
  }
  btnPrev = now;
}

void blink(int n) {
  for (int i = 0; i < n; i++) {
    digitalWrite(PIN_LED1, HIGH); digitalWrite(PIN_LED2, HIGH); delay(60);
    digitalWrite(PIN_LED1, LOW);  digitalWrite(PIN_LED2, LOW);  delay(60);
  }
}
