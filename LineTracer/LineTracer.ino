/* ============================================================================
   Edu Car (ESP32) - 자율주행 라인트레이싱  v2.0  (앞바퀴 조향)
   ----------------------------------------------------------------------------
   차량 : 앞바퀴 조향(서보) + 뒷바퀴 2WD 구동
   트랙 : 검은 도로(폭 129mm) + 양쪽 흰색 경계선, 중간중간 흰색 정지선(세로 24mm)
   센서 : 전면 IR 4개, 좌우 총 폭 119mm (간격 약 39.7mm)

   ▣ v1.0 -> v2.0 변경
     조향을 뒷바퀴 속도차(차동)에서 앞바퀴 서보로 옮겼다.
     조향과 추진이 분리되어 고속 안정성과 코너 속도가 올라간다.
     센서 정규화 / PID / 정지선 3중 판별 로직은 v1.0 에서 검증된 것을 그대로 쓴다.

   ★ 핵심 설계 (센서폭 119 / 도로폭 129 에서 유도, 실측으로 확인)
     - 정중앙일 때 IR1/IR4 는 경계선에서 단 5mm  -> 조금만 밀려도 비례 신호 발생
     - IR2/IR3 는 경계선에서 45mm             -> 정상 주행 중엔 절대 안 밝아짐
     => (1) 안쪽 센서에 더 큰 가중치 (일반 라인트레이서와 반대)
        (2) IR2/IR3 가 동시에 밝으면 = 도로를 가로지르는 흰색 = 정지선
        (3) 20mm 만 벗어나도 바깥 센서가 포화(n=0.99)되어 error 가 평탄해진다.
            이 구간을 빠져나오려면 적분항이 필요하다.

   ★ 정지선 vs 코스이탈 구분
     회색 바닥과 흰선의 ADC 값이 동일(차이 0~3)해서 값으로는 구분 불가. 3중 판별:
       1) 동시성(skew) : 정지선은 안쪽 두 센서가 거의 동시에 밝아짐
       2) 직전 오차    : 정지선 직전엔 |error|가 작음. 이탈 직전엔 큼.
       3) 재출발 검증  : 정지 후 출발했는데 검정을 못 보면 이탈로 재판정

   시리얼 명령 (115200)
     g 출발   x 정지   c 재캘리브레이션(3초 좌우로 흔들기)   ? 설정출력
     +/- 최고속도   k/K Kp   d/D Kd   i/I Ki   s/S 감속게인
     ,/. 조향 중립 트림 -5/+5us      t 텔레메트리 on/off
   BOOT 버튼 : 출발 / 정지 토글
   ========================================================================== */

#include <Preferences.h>

/* ============================ 핀 (핀맵 기준) ============================= */
/* ★ IR 배열은 물리적 좌->우 순서. 핀맵의 IR1~IR4 번호와 반대다.
   실측(차를 좌/우 20mm 이동시키며 텔레메트리 확인)으로 확정:
     왼쪽 이동  -> GPIO35 반응  =>  GPIO35 가 맨 왼쪽
     오른쪽 이동 -> GPIO36 반응  =>  GPIO36 가 맨 오른쪽
   이 배열을 뒤집지 않으면 조향이 정반대로 걸려 즉시 코스를 이탈한다.        */
const int IR_PIN[4] = { 35, 34, 39, 36 };   // 좌 -> 우

#define PIN_L_IN1  2      // 좌 뒷모터 : PWM 걸면 후진
#define PIN_L_IN2  4      // 좌 뒷모터 : PWM 걸면 전진  <- Motor_Check 확인
#define PIN_R_IN1  13     // 우 뒷모터 : PWM 걸면 후진
#define PIN_R_IN2  27     // 우 뒷모터 : PWM 걸면 전진
#define PIN_STEER  16     // 조향 서보 (서보1)  <- Servo_Check 확인
#define PIN_TRIG   32     // 초음파 TRIG
#define PIN_ECHO   23     // 초음파 ECHO
#define PIN_LED1   33
#define PIN_LED2   17
#define PIN_BTN    0

/* ==================== 측정값 (IR_Sensor_Check 결과) ====================== */
// 흰색일수록 ADC 값이 낮아짐 (white < black)
// ※ IR_PIN 과 같은 순서(물리적 좌->우 = GPIO35,34,39,36)로 재배열해 둔 값이다.
int IR_BLACK[4] = { 2095, 2133, 2034, 1920 };   // 검은 도로 위
int IR_WHITE[4] = {   54,   51,   47,   46 };   // 흰선/밝은 표면 위

/* ==================== 조향 서보 (Servo_Check 결과) ======================= */
// 부호 규약 : +us = 우회전, -us = 좌회전
// ★ 조향 중립. 이 값이 실제 직진 방향을 정한다. 앞바퀴 조향차라서 여기가
//   1도만 틀어져도 뒷바퀴 좌우 출력을 45% 벌려도 못 이긴다(실측 확인).
#define STEER_CENTER_DEF 1600   // 직진 (실측)

// ★ 설정 버전. 이 값을 올리면 NVS 에 저장된 조향중립/모터보정을 무시하고
//   아래 코드 기본값으로 다시 시작한다.
//   지금까지 코드에서 값을 바꿔도 부팅 때마다 옛 저장값으로 되돌아가서,
//   바뀐 줄 알고 주행했지만 실제로는 아무것도 안 바뀐 상태였다.
//   기본값을 손댈 때는 반드시 이 숫자를 같이 올릴 것.
#define CFG_VER 4
#define STEER_MECH_L     1120   // 좌 기계 한계 (-420)
// ★ 실측 재확인 (중립 1610 기준). 예전 1960 은 중립이 1540/1520 이던 시절 값이다.
//   중립을 오른쪽으로 옮긴 만큼 우측 여유가 줄어, 지금 중립에서 우측 가동량은
//   1950-1610 = 340us 뿐이다. 좌측은 1610-1120 = 490us 로 넉넉하다.
//   따라서 STEER_MAX 395 는 우조향에서만 340 으로 잘린다 (좌 36도 / 우 31도).
//   좌측을 340 으로 같이 줄이면 대칭은 되지만 잘 돌던 코너가 약해지므로,
//   일단 좌측 최대치를 살리고 우조향만 잘리게 둔다.
#define STEER_MECH_R     1950   // 우 기계 한계 (실측)
// Servo_Check 재측정 결과 ±420us(약 38도)까지 간다. 이전에 ±240(22도)로 알았던 것은
// 측정을 보수적으로 멈춘 값이었다. 가동범위가 75% 늘었고, 최소 회전반경은
// 휠베이스/tan(36도) = 휠베이스 x 1.38 로 이전(x2.54) 대비 약 45% 줄어든다.
// 기계 한계에 계속 힘을 주면 서보가 타므로 25us 마진을 남긴다.
#define STEER_MAX         395   // 중립에서 좌우로 쓸 최대 us (약 36도)

/* ========================================================================
   ▼▼▼ 튜닝 상수 — 대회장에서는 여기만 만지면 됩니다 ▼▼▼
   ======================================================================== */

/* --- 자동 출발 ------------------------------------------------------------
   전원 ON(= ESP32 부팅) 후 이 시간이 지나면 자동 출발. LED 2개 동시 점멸이
   카운트다운이고, 그 사이 BOOT 버튼을 누르면 취소된다.
   0 = 자동 출발 안 함 (정지 상태로 센서값을 측정할 때 0 으로 둘 것).        */
// 부팅하면 항상 이 시간 뒤에 자동 출발한다. 0 이면 자동 출발 안 함.
// ※ USB 케이블을 꽂으면 DTR/RTS 자동리셋으로 보드가 재부팅되므로 그때도 출발한다.
//    책상 위에서 USB 를 꽂을 때는 바퀴를 띄우거나 카운트다운 중 BOOT 를 누를 것.
#define AUTOSTART_MS 2000

/* --- 손 감지 출발/정지 (초음파) --------------------------------------------
   초음파 센서 앞을 손으로 가리고 있다가 떼면 출발하고, 다시 손을 대면 멈춘다.
   손이 있다/없다가 HAND_MS 동안 유지돼야 상태 변화로 인정한다 (오검출 방지).

   초음파 측정은 echo 펄스를 기다리는 동안 잠시 멈추므로(최대 2ms) 제어 주기에
   부담을 주지 않도록 20Hz 로만 읽는다. 제어 루프에는 밀림 재동기화가 있어
   이 정도 지연은 흡수된다.

   손 제어를 쓰면 자동 출발은 건너뛴다 (차가 혼자 나가면 안 되므로).          */
bool  HAND_MODE = true;      // m 키로 on/off
int   HAND_CM   = 15;        // 이 거리(cm) 안이면 '손이 있다'  (u/U 키)
/* 실측: 손을 대면 5~12cm, 떼면 34~38cm 로 뚜렷하게 갈린다. 15cm 면 손은 확실히
   잡고 배경은 확실히 거른다.
   ※ 센서에 손을 2cm 이내로 바짝 붙이면 감지되지 않는다. HC-SR04 는 최소 측정거리가
     약 2cm 여서, 그보다 가까우면 손을 무시하고 그 너머 배경을 측정한다.
     손은 5~15cm 정도 띄워서 대야 한다.                                        */
#define HAND_MS         0    // 상태 변화 인정에 필요한 지속 시간.
                             // 0 = 측정 한 번으로 즉시 반영 (지연 = 측정주기뿐)
#define US_PERIOD_MS   60    // 초음파 측정 주기 (HC-SR04 권장 하한)
/* pulseIn 의 타임아웃은 '에코가 올라오기를 기다리는 시간'까지 포함한다.
   HC-SR04 는 트리거 후 에코가 뜨기까지 지연이 있어서, 그 지연이 타임아웃을
   넘으면 가까운 물체도 측정에 실패한다(실측: 2000us 로는 전부 -1).
   그렇다고 타임아웃만 키우면 물체가 없을 때마다 그 시간만큼 제어 루프가 멈춘다.
   그래서 '에코 대기'와 '펄스 길이'를 분리해 각각 따로 제한한다.              */
#define US_WAIT_US   5000    // 에코 상승 대기 상한 (없으면 응답 없음으로 판정)
#define US_ECHO_US   1750    // 펄스 길이 상한 = 약 30cm.
                             // 감지거리 20cm 를 여유 있게 담아야 경계에서
                             // 타임아웃(-1 = 손 없음)으로 새는 일이 없다

/* --- 속도 (= 실제 PWM 0~255) ----------------------------------------------
   데드존 매핑을 제거했으므로 이 값이 곧 모터에 나가는 PWM 이다. 환산이 없다.

   ※ V_MIN 을 높게 잡는 이유
     앞바퀴를 36도까지 꺾으면 타이어가 심하게 끌려서 직선보다 부하가 훨씬 크다.
     직선에서 도는 출력이라도 코너에서는 못 이기고 멈춘다(실주행으로 확인).
     그래서 코너 최저 출력을 넉넉히 잡는다. 코너에서 멈추면 더 올릴 것.       */
int V_MAX  = 255;   // 직선 최고속. 코너 상한(V_CORNER/V_CHICANE)은 별도로 걸린다
int V_MIN  = 165;

/* --- 정지선 번호 기반 저속 구간 -------------------------------------------
   정지선은 이 트랙에서 유일하게 안정적으로 인식되는 지형지물이라, 세어 두면
   엔코더 없이도 코스상 위치를 알 수 있다. 시간 기반 코스 메모리와 달리
   배터리 전압으로 드리프트하지 않는다.

   아래 번호의 정지선에서 재출발하면 저속 구간에 진입한다 (1번부터, 0 = 목록 끝).
   번호는 '전원 ON 이후 통과한 순서'다. 출발 위치를 바꾸면 번호도 바뀐다.
   텔레메트리의 #n 으로 실제 번호를 확인할 수 있다.                            */
// ※ 지금은 비워 둔다. {2,3} 은 추측값이었고, 실제 어려운 구간이 다른 번호라면
//    엉뚱한 곳에서 느려지고 정작 필요한 곳은 빠르게 진입한다. 전 구간을 같은
//    조건으로 통과시킨 뒤, 랩타임을 줄이는 단계에서 실제 번호를 확인해 넣을 것.
const int SLOW_AFTER_STOP[] = { 0 };
int V_SLOW = 190;             // 저속 구간 최고속도

// 복귀 조건: 최소 시간이 지났고 + 저역통과 오차가 충분히 낮아졌을 때(= 굽이 통과).
// 굽이 사이 짧은 직선에서 성급히 복귀하지 않도록 최소 시간을 둔다.
#define SLOW_MIN_MS    1500   // 최소 유지 시간
#define SLOW_MAX_MS    9000   // 안전장치: 이 시간이 지나면 무조건 복귀
#define SLOW_EXIT_ERR  0.08f  // errLP 가 이 아래면 굽이를 빠져나온 것으로 판단

/* --- PID (출력 단위 = 조향 us) --------------------------------------------
   error 는 -1.0 ~ +1.0 로 정규화되어 있다.
   I 항이 필요한 이유: 바깥 센서는 중앙에서 20mm만 벗어나도 n=0.99 로 포화되어
   15~45mm 구간에서 error 가 0.40 에 고정된다(평탄구간, 실측 확인). 비례항만으로는
   이 구간의 복귀력이 부족해 슬금슬금 밀려 이탈한다. 편차가 지속되면 I 가
   조향을 키워 빠져나온다. 긴 코너 와인드업은 누설(I_LEAK)로 억제한다.        */
float KP     = 150.0f;   // 중앙 근처 기본 감도. 직선에서 떨면 낮출 것
float KD     = 120.0f;   // 진동 억제. 떨면 올릴 것.
                         // V_MAX 를 205 -> 255 로 올리면서 루프 이득이 그만큼
                         // 커졌다(같은 조향각의 횡방향 효과가 속도에 비례).
                         // 게인은 저속 시절 값 그대로라 직진·코너진입에서 발진했다.
                         // 감쇠를 키워서 잡는다. KP 를 낮추면 코너 응답까지 죽는다.
/* ※ 한때 70 -> 35 로 낮췄다가 되돌렸다. 미분 필터를 넣으면서 같이 낮췄더니
   감쇠가 이중으로 줄어, 큰 오차에서 복귀할 때 반대편까지 튕겨나가 이탈했다
   (실측: 오른쪽끝 -> 중앙 -> 왼쪽끝 -> 이탈이 0.5초). 필터가 노이즈를 이미
   걸러주므로 KD 를 올려도 직선은 안전하다. */
/* 미분 저역통과 계수. 센서 아날로그값이 ±0.2~0.3 흔들리는데 1주기 생값을 그대로
   쓰면 KD*0.23*10 = 161us(14도) 짜리 조향 스파이크가 직선에서도 튄다(실측 확인).
   그 요동이 코너 진입 자세를 망치고, 커진 오차가 속도까지 최저속에 고정시켰다. */
#define DERR_LP  0.20f
float KI     = 220.0f;   // 평탄구간 탈출력. 복귀가 굼뜨면 올릴 것

/* 누진 비례 계수 --------------------------------------------------------------
   바깥 센서는 중앙에서 20mm만 벗어나도 n=0.99 로 포화되어 error 가 0.40 에
   고정된다(실측). 선형 비례로는 그 구간에서 350*0.4=140us(13도) 밖에 안 나와
   최대 조향 21.5도의 60% 만 쓰게 되고, 코너에서 그대로 밀려난다.
   조향 = KP * error * (1 + K_PROG * |error|) 로 누진시킨다.
   K_PROG 3.0 / KP 150 (STEER_MAX 395 기준):
       error 0.2 ->  48us ( 4.3도)   직선 스침 - 부드럽게
       error 0.4 -> 132us (12.0도)   바깥 센서 포화
       error 0.6 -> 252us (22.8도)   코너
       error 0.8 -> 408us -> 최대     급코너
     KP 를 올리면 직선까지 같이 민감해지므로, 큰 오차 구간만 키우는 K_PROG 로
     조정한다. 코너에서 밀리면 K_PROG 를 올리고(P 키), 직선에서 떨면 내린다(p 키).
   ※ 한때 4.5 까지 올렸다가 되돌렸다. 조향범위를 21.5도에서 36도로 넓힌 뒤
     4.5 로 두었더니 error 0.4(중앙에서 20mm)에서 이미 최대 조향이 나가서,
     직선에서도 조향이 튀고 코너에서는 36도<->0도를 왕복하며 끊겼다.
     비례 제어가 중간값에 머물 수 있어야 부드럽게 간다.                        */
float K_PROG = 3.0f;
#define I_MAX    0.30f   // 적분 상한 (조향 기여 최대 KI*I_MAX = 90us)
#define I_BAND   0.03f   // 이만큼 벗어나야 적분 시작.
                         // ★ 0.10 이면 직진 구간(|e|<0.10)에서 적분이 아예 안 돈다.
                         //   그 구간은 비례항만 남는데 e=0.05 에서 조향이 8us(0.7도)
                         //   뿐이라, 모터 편차 같은 일정한 외란을 못 이기고 한쪽으로
                         //   치우친 채 평형을 잡는다(정상상태 오차). 적분을 열어주면
                         //   그 외란을 스스로 상쇄한다. 코너(|e|>0.10)는 동작 동일.
#define I_RATE     4.0f  // 적분 누적 속도 배수. 1.0 이면 상한까지 0.75초가 걸려
                         // 코너에서 너무 늦다. 4.0 이면 약 0.19초.
#define I_LEAK   0.997f  // 매 주기 누설 (τ약 1.7초)

/* --- 속도 스케줄링 ---------------------------------------------------------
   순간 error 가 아니라 저역통과한 |error| 를 쓴다. 순간적인 흔들림에는
   감속하지 않고 코너처럼 편차가 지속될 때만 속도를 낮춘다.
   필요 조향각(약 25도)이 서보 가동범위(22도)에 육박해서 여유가 거의 없다.
   즉 속도로 반경을 벌 수 없으므로 코너에서는 확실히 줄여야 한다.
   코너에서 밖으로 밀리면(언더스티어) 더 올릴 것.                             */
float K_SLOW = 30.0f;
/* 저역통과 계수를 비대칭으로 둔다.
   감속(오차 증가)은 빠르게, 가속(오차 감소)은 느리게.
   대칭이면 연속 코너 사이의 짧은 직선에서도 속도가 다시 올라가(계산상 60->82)
   다음 코너에 과속으로 진입한다. 가속만 느리게 하면 굽이가 이어지는 동안
   속도가 낮게 유지되고, 진짜 긴 직선에서만 서서히 붙는다.                      */
#define ERR_LP_UP  0.060f   // 감속 방향 (τ약 83ms)
#define ERR_LP_DN  0.012f   // 가속 방향 (τ약 417ms)
// 연속 코너 대비로 625ms 까지 늦췄었으나, 지금은 연속코너 감지가 별도로 있어
// 중복이다. 느리면 코너를 빠져나와도 짧은 직선에서 가속할 틈이 없다.

/* --- 코너 직후 감속 유지 (A) ------------------------------------------------
   센서가 앞범퍼에 있어 전방 주시거리가 0 이므로, '이 굽이가 연속의 시작인지'는
   원리적으로 알 수 없다. 그래서 예측 대신 '코너를 한 번 겪으면 잠시 경계 태세를
   유지'한다. 첫 굽이는 어쩔 수 없지만 2번째 이후 굽이는 반드시 느린 상태로
   진입하게 되어, 연속 구간에서 속도가 누적되는 것을 막는다.

   연속코너 감지(Z)는 두 번째 전환 이후에야 켜져서 사후 대응이지만, 이쪽은
   첫 코너 직후부터 걸리므로 훨씬 빠르다. 둘은 같이 쓴다.
   단독 코너 뒤에도 이 시간만큼 느려지므로 랩타임을 조금 잃는 것이 대가다.     */
#define CORNER_ERR      0.35f   // 이 오차를 넘으면 '코너를 겪었다'로 판정
int CORNER_HOLD_MS = 600;       // 그 이후 속도 상한을 낮게 유지할 시간 (o/O 키)
                                // 1800 이면 주행의 92%가 이 모드에 물려 평균속도가
                                // 136 에 묶였다. 코너를 빠져나오면 빨리 풀어준다.
// 코너 구간 속도 상한을 쓸지 여부 ('7' 키로 토글).
// false 면 코너에서도 V_MAX 로 달린다. V_CORNER 값 자체는 남겨둔다 -
// 직진 완화 시작 속도(STR_SOFT_V = V_CORNER+5)가 이 값을 기준으로 잡히기 때문에
// 여기를 255 로 올려버리면 직진 완화가 통째로 꺼져버린다.
bool CORNER_SLOW = true;
int V_CORNER = 200;             // 코너 직후 구간 속도 상한

/* --- 연속 코너(지그재그) 감지 ------------------------------------------------
   단일 코너는 통과 후 직선에서 자세를 회복할 여유가 있지만, 90도 코너가 연달아
   있으면 첫 굽이를 벗어난 상태 그대로 다음 굽이에 진입해 오차가 누적된다.
   그렇다고 V_MIN 을 전역으로 낮추면 일반 코너에서 토크가 모자라 멈춘다.

   그래서 '짧은 시간 안에 오차 부호가 여러 번 뒤집히는 것'으로 연속 코너를
   판정하고, 그 구간에서만 속도 상한을 V_CHICANE 로 더 낮춘다.
   정지선 번호로 구간을 지정하는 방식과 달리 코스 지식이 필요 없고,
   출발 위치가 바뀌어도 그대로 작동한다.                                        */
#define CHIC_ERR     0.30f   // 이 크기를 넘는 오차만 부호 전환으로 센다 (노이즈 배제)
#define CHIC_WIN_MS   1600   // 관찰 창
#define CHIC_FLIPS       2   // 창 안에 이만큼 전환되면 연속 코너로 판정
int V_CHICANE = 180;         // 연속 코너 구간 속도 상한
// 바깥 센서 하나만 밝을 때(1000 / 0001) 의 속도 상한 (8/9 키).
// 코너 상한(V_CORNER/V_CHICANE)은 이 패턴에서 건너뛰지만, V_MAX 로 그냥 두면
// 선을 문 채로 최고속을 내게 된다. 그 중간을 잡는 값.
int V_OUTER = 230;
/* 판정은 '두 번째 전환' 이후에야 켜지므로 그대로 두면 굽이마다 껐다 켜졌다 한다.
   한 번 발동하면 이만큼 유지해서 구간 전체를 낮은 속도로 통과시킨다. */
int CHIC_HOLD_MS = 1000;     // 연속 코너 유지 시간 (b/B 키)

/* --- 조향 래치 ------------------------------------------------------------
   이 차의 센서는 사실상 이진이다 — 중앙에서 20mm만 벗어나도 바깥 센서가 포화되고,
   그 안쪽은 데드밴드(±5mm)라 정보가 없다. 그래서 순수 비례 제어는 코너에서
   이런 진동에 빠진다:
       오차 상승 -> 조향 증가 -> 차가 돌기 시작 -> 센서가 검정 복귀
       -> 오차 감소 -> 조향 감소 -> 다시 밀림 -> 반복
   결과적으로 '평균' 조향각이 최대치에 한참 못 미쳐, 조향각이 부족한 것처럼 보인다.

   래치는 오차가 LATCH_IN 을 LATCH_IN_MS 동안 넘으면 그 방향 최대 조향으로 고정하고,
   오차가 LATCH_OUT 아래로 LATCH_OUT_MS 동안 유지돼야 푼다.
   반대 방향으로 임계를 넘으면 즉시 전환하므로 연속 코너에도 대응한다.

   ★ 진입 임계를 0.55 로 잡는 이유 (직선/코너 구별)
     직선에서 선을 스치는 것과 코너 진입은 센서 신호가 똑같다 — 둘 다 바깥 센서
     하나가 포화될 뿐이다. 그래서 임계를 낮게(0.30) 잡으면 직선에서도 래치가 걸려
     최대 조향을 때리고, 반대편으로 튕기며 발산한다(실측으로 확인).

     구별은 '안쪽 센서가 반응했는가'로 한다. 안쪽(IR2/IR3)은 경계선에서 45mm
     떨어져 있어 직선 주행 중에는 절대 밝아지지 않는다.
         바깥 하나만 포화        -> error 최대 0.40   (직선 스침 - 래치 안 걸림)
         안쪽까지 반응 (45mm 이상) -> error 0.5 ~ 1.0  (진짜 밀려남 - 래치 발동)
     즉 0.4 를 넘는 오차는 안쪽 센서가 걸렸다는 뜻이고, 이는 직선에서는 나오지
     않는다. 0.55 는 거기에 여유를 둔 값이다.

     결과적으로 래치는 '평소에는 안 걸리고, 정말 밀려날 때만 최대 조향으로
     개입하는 안전망'으로 동작한다. 가벼운 편차는 누진 비례 제어가 처리한다.    */
// ※ 기본 OFF. 조향범위를 36도로 넓히고 누진 비례를 쓰는 지금은 필요 없고,
//    실측 텔레메트리에서 오히려 해로웠다(아래 부호 전환 버그 참고). n 키로 켤 수 있다.
bool  LATCH_ON   = false;
float LATCH_IN   = 0.55f;   // 래치 진입 오차 (안쪽 센서가 걸려야 넘는 값)
float LATCH_OUT  = 0.15f;   // 래치 해제 오차
#define LATCH_IN_MS    30   // 진입 지속 조건
#define LATCH_OUT_MS  120   // 해제 지속 조건

/* --- 뒷바퀴 차동 보조 -------------------------------------------------------
   조향량에 비례해 바깥 바퀴는 올리고 안쪽 바퀴는 내려 회두 모멘트를 만든다.
       바깥 = v + v*DIFF_GAIN*|조향비율|/2
       안쪽 = v - v*DIFF_GAIN*|조향비율|/2   (단, INNER_MIN_FWD 이상 유지)

   ※ 이 트랙에서는 뒷바퀴 둘 다 전진해야 차가 움직인다(노면 저항이 큼).
     한쪽을 제동하거나 역회전시키면 차가 아예 못 나간다 — 실측으로 확인됨.
     그래서 안쪽만 깎는 대신 바깥을 같이 올려서, 총 추진력을 유지하면서
     좌우 속도차만 만든다. 양쪽 다 전진하므로 트랙에서 정상 주행한다.

   코너에서 밖으로 밀리면 올리고, 안쪽으로 파고들면 내릴 것. (F / f 키)        */
float DIFF_GAIN = 1.0f;
#define DIFF_MAX      1.0f
/* 안쪽 바퀴 최소 PWM. 0 이면 최대 조향에서 완전히 멈춘다.
   한쪽 바퀴가 서면 회전 중심이 그 바퀴로 옮겨가 회전 반경이 절반 이하로 줄어든다
   (조향 기구가 정하는 117mm -> 안쪽 바퀴 기준 약 50mm). 같은 각도를 도는 데
   전진하는 거리가 크게 줄어, 방향을 다 바꾸기 전에 코너를 빠져나가는 문제가
   완화된다. 코너에서 차가 멈칫하면 20~30 으로 올릴 것 (h / H 키).            */
int INNER_MIN_FWD = 0;

/* 바깥 바퀴 최대 출력 --------------------------------------------------------
   최대 조향(36도)에서 차의 회전반경은 약 117mm, 뒷바퀴 트레드는 약 100mm 이므로
   바깥 바퀴가 도는 반경 167mm / 안쪽 67mm -> 기구학적으로 필요한 속도비는 2.5:1.
   기존 차동(안쪽 90 / 바깥 112 = 1.24:1)은 그 절반도 안 돼서, 모자란 만큼
   타이어가 옆으로 끌리며 회전을 방해했다. 조향을 최대로 줘도 안 도는 원인.
   그래서 바깥 바퀴를 조향량에 비례해 이 값까지 끌어올린다.
       바깥 = 속도 + (OUTER_MAX - 속도) x 조향비율
   스핀하거나 코너에서 전압 강하로 이상 동작하면 낮출 것 (a / A 키).          */
int OUTER_MAX = 255;

/* --- 센서 가중치 -----------------------------------------------------------
   바깥(IR1/IR4)은 경계선에서 5mm, 안쪽(IR2/IR3)은 45mm 떨어져 있다.
   안쪽이 반응했다면 훨씬 심각하므로 가중치가 크다.                          */
// ★ 바깥 센서 가중치가 안쪽보다 커야 한다. 실측(40초 주행)에서 차가 왼쪽 흰 선을
//   1.4초간 계속 밟고 있는데(1000, L외=1.00) 조향이 +170us 밖에 안 나갔다.
//   원인: 바깥 센서 하나만 켜졌을 때 error = W_OUT/(W_OUT+W_IN) = 1.0/2.5 = 0.40
//   에서 포화한다. 최대 조향의 절반만 쓰고 선 위에 눌러앉는다.
//   1.5/1.0 으로 바꾸면 0.40 -> 0.60 이 되어 조향이 198us -> 318us 로 오른다.
//   나누는 값(2.5)은 그대로라 1100/0011 은 정확히 1.0 로 유지된다 = 코너 동작 불변.
#define W_OUT  1.5f      // IR1, IR4 (바깥) - 이탈 신호이므로 크게
#define W_IN   1.0f      // IR2, IR3 (안쪽)

/* --- 좌우 모터 출력 보정 ----------------------------------------------------
   좌우 모터의 힘이 달라 직진 시 한쪽으로 밀리는 것을 보정한다.
       좌 출력 = 명령 x (1 + TRIM)
       우 출력 = 명령 x (1 - TRIM)
   엔코더가 없어 속도를 직접 잴 수 없으므로, '직선에서 제어기가 내는 평균 조향값'
   을 0 에 맞추는 방식으로 조정한다. 차가 왼쪽으로 밀리면 제어기가 오른쪽 조향
   (st 양수)으로 버티게 되므로, 그때 TRIM 을 올려 왼쪽 모터를 키우면 된다.
   즉 '직선 평균 st 의 부호'와 'TRIM 을 움직일 방향'이 같다.
   z / Z 키로 0.01씩 조정하며 NVS 에 저장된다.                                 */
float TRIM = 0.08f;   // 좌우 모터 보정. 좌 x(1+TRIM) / 우 x(1-TRIM) 대칭 적용.
                      // +0.20 이면 직진 255 에서 좌 255 / 우 204 가 된다.
                      // z/Z 키로 0.01 씩 조정하고 NVS 에 저장된다.
// 상한을 넉넉히 둔다. 0.30 에서 막히면 '모터가 원인인가'를 끝까지 확인할 수가 없다.
// 0.45 면 직진 255 에서 좌 255 / 우 140 까지 간다. 이래도 안 잡히면 모터가 아니다.
#define TRIM_MAX 0.45f

/* --- 모터 데드존 -----------------------------------------------------------
   Motor_Check 계단식 실측 결과, 양쪽 동시 구동에서는 아주 낮은 PWM 에서도
   차가 움직였다. (한쪽 모터만으로는 PWM 150 에서도 못 움직였는데, 그건
   정지한 반대쪽 바퀴까지 끌어야 하는 전혀 다른 부하 조건이었다.)

   그래서 데드존 보정을 0 으로 두어 명령값이 그대로 PWM 으로 나가게 한다.
   보정을 60 으로 두면 명령 0~255 가 PWM 60~255 로 압축되어, 속도를 낮춰도
   실제로는 거의 안 줄어든다. 세션 내내 '감속이 체감되지 않던' 원인이었다.   */
#define PWM_DEADZONE_L  0
#define PWM_DEADZONE_R  0

/* --- 표면 판정 임계 (정규화 0.0=검정 ~ 1.0=흰색) ------------------------- */
#define TH_BRIGHT   0.70f
#define TH_DARK     0.30f

/* --- 정지선 --------------------------------------------------------------
   SKEW_MS : 안쪽 두 센서(39.7mm 간격)가 밝아진 시각차 허용치.
             차체가 15도 틀어져도 앞뒤 편차는 10.3mm 뿐이라 정지선 24mm 안에
             충분히 들어온다. (바깥 두 센서는 119mm 간격이라 15도에서 편차가
             30.8mm > 24mm 가 되어 4채널 동시 감지가 아예 불가능해진다.)      */
#define SKEW_MS       70
#define CONFIRM_MS    12     // 안쪽 쌍 밝음이 이만큼 지속돼야 확정
/* 대회 규정 정지 동작
     1) 정지선 감지  2) 정지  3) LED ON 0.5s -> OFF 0.5s -> ON 0.5s -> OFF  4) 출발
   ※ 정지 시 중립(속도 0)으로 두지 않고 전진과 후진을 같은 크기로 동시에 준다.
   ※ 정지가 '완료된 뒤에' LED 가 켜져야 한다. 감속 중에 켜지면 인정되지 않으므로
     LED 를 켜기 전에 BRAKE_MS 만큼 제동 구간을 먼저 둔다.
   ※ 제동은 LED 시퀀스 내내 유지한다. 예전처럼 중간에 풀면(프리휠) 1.5초 동안
     남은 관성이나 바닥 기울기로 차가 조금씩 밀린다.                          */
#define BRAKE_DUTY   100     // 규정: 전진·후진 동시에 이 값으로 제동
#define BRAKE_MS     300     // LED 점등 전 정지 완료 보장 구간
#define STOP_LED_MS  500     // LED ON/OFF 각 단계 길이
/* 재출발 후 '방금 멈춘 그 선'을 다시 감지하지 않기 위한 차단.
   시간이 아니라 상태로 판단한다 — 안쪽 센서가 한 번 어두워지면(= 그 선을 벗어나면)
   즉시 감지를 재개한다. 시간으로 걸면(예전 500ms) 다음 정지선이 40cm 안에 있을 때
   통째로 무시되는데, 정지 후 가속 구간이라 500ms 에 그 정도를 지나가기 때문이다.
   아래 값은 채터링 방지용 최소 시간일 뿐이다.                                  */
#define LOCKOUT_MS   150
#define RESUME_CHK   700     // 재출발 후 이 시간 안에 검정을 못 보면 이탈 확정

/* --- 코스 이탈 / 복구 ---------------------------------------------------- */
#define OFFTRACK_MS  350     // 전 채널 밝음이 이만큼 지속되면 이탈
#define REV_MS       400     // 복구: 직진 후진 시간 (왔던 길을 되짚음)
#define SEEK_MS     1200     // 복구: 조향 걸고 전진하며 찾는 최대 시간
#define REV_DUTY     100
#define SEEK_DUTY    100

/* --- 제어 주기 ----------------------------------------------------------- */
#define LOOP_HZ      200
#define DT_US        (1000000 / LOOP_HZ)
#define ADC_AVG        8   // 노이즈 억제

/* --- PWM ---------------------------------------------------------------- */
#define PWM_FREQ   10000     // 구동 모터 (Motor_Check 에서 10kHz 정상 확인)
#define PWM_RES        8
#define PWM_MAX      255
#define SERVO_FREQ    50     // 조향 서보 (표준 20ms 주기)
#define SERVO_RES     16
#define CH_L1 0
#define CH_L2 1
#define CH_R1 2
#define CH_R2 3
#define CH_SV 4

/* ========================================================================
   ▲▲▲ 튜닝 상수 끝 ▲▲▲
   ======================================================================== */

/* ------------------------------- 상태 ----------------------------------- */
enum State { ST_IDLE, ST_RUN, ST_STOPLINE, ST_RECOVER, ST_CIRCLE };
State state = ST_IDLE;

/* --- 원 주행 테스트 : 최소 회전 반경 실측용 --------------------------------
   최대 조향으로 저속 전진시키면 차가 원을 그린다. 그 원의 지름을 자로 재서
   트랙 코너 지름과 비교하면, 코너를 못 도는 것이 제어 문제인지 조향각 부족
   (물리적 한계)인지 확정할 수 있다.                                          */
int      circleDir = 0;          // -1 좌, +1 우
uint32_t circleEnd = 0;
#define CIRCLE_MS   6000
#define CIRCLE_DUTY   70
#define STRAIGHT_MS 1200     // 직진 테스트 길이 ('3' 키)

/* --- 블랙박스 로거 ---------------------------------------------------------
   USB 없이 실주행한 뒤, 연결해서 L 명령으로 덤프한다.
   50Hz x 400 = 8초. 링버퍼라 항상 '마지막 8초'가 남는다.

   ★ 이탈 순간 플래시(NVS)에 저장한다. USB 케이블을 다시 꽂으면 DTR/RTS 자동리셋
     회로가 ESP32 를 리셋시켜 RAM 이 날아가기 때문이다. 플래시에 있어야 살아남는다.
     부팅 시 저장분을 되읽고 동결 상태로 둬서, 재연결 후 곧바로 덤프할 수 있다.  */
#define LOG_N 400
struct LogRec { int16_t err; int16_t steer; uint8_t base; uint8_t bits; };
LogRec   logBuf[LOG_N];
int      logIdx    = 0;
bool     logFull   = false;
bool     logFrozen = false;      // 이탈 순간 동결. 복구 동작이 원인 구간을 덮어쓰는 것을 막는다.
uint32_t tLog      = 0;

int      steerCenter = STEER_CENTER_DEF;   // 트림으로 조정 가능

/* --- 조향 한계 탐색 -------------------------------------------------------
   중립을 옮기면 그 방향의 남은 가동량이 줄어든다. 중립 1610 기준으로 우측은
   1960-1610 = 350us 밖에 안 남아서, STEER_MAX 395 가 우조향에서만 잘린다.
   실제로 더 갈 수 있는지 확인하려면 기계 한계 클램프를 우회해야 한다.
   4/5 키로 5us 씩 움직이고, 6 키로 종료한다. 0 이면 비활성.              */
int      probeUs = 0;

/* --- 손 감지 정지 시 제동 -------------------------------------------------
   stop() 은 motorsOff() 라 전원만 끊는다(프리휠). 속도 255 에서 손을 대도
   차가 관성으로 계속 굴러가 앞을 들이받았다. 정지선에서 쓰는 강제 제동
   (전진+후진 동시)을 여기에도 걸어서 즉시 세운다.                          */
uint32_t brakeUntil   = 0;
#define  HAND_BRAKE_MS 500
float    nrm[4];
bool     bright[4];
float    error = 0, prevError = 0;
float    integ = 0;
float    errLP = 0;

/* --- 직진 구간 조향 완화 -------------------------------------------------
   코너는 항상 느리고(V_CORNER 이하) 직진은 항상 빠르다. 그래서 '실제 속도'를
   보면 코너를 건드리지 않고 직진에서만 조향을 줄일 수 있다.

   ※ 명령 속도(base)를 그대로 쓰면 안 된다. 직진에서 바깥 센서가 선을 스치는
     순간 코너 판정이 걸려 base 가 즉시 175 로 떨어지지만, 차는 관성으로 아직
     230 으로 달리고 있다. 그래서 저역통과(τ약 0.25초)로 실제 속도를 따라간다.

   직진 고속에서 스치듯 물린 선에 조향을 꽉 주면 반대편으로 넘어가 이탈한다.
   속도가 붙어 있을수록 같은 조향각이 만드는 횡방향 이동이 크기 때문이다.
   느려지면 완화가 저절로 풀려 조향 권한이 되돌아온다.                       */
float    vLP = 0;             // 속도 저역통과 (실제 속도 추정)
// 완화 시작 속도는 반드시 코너 속도보다 위여야 한다. 고정값으로 두면 V_CORNER 를
// 그 위로 올렸을 때 코너에도 완화가 걸려 조향이 약해진다. V_CORNER 에 붙여둔다.
#define  STR_SOFT_V  (V_CORNER + 5)
float    STR_SOFT_G = 0.22f;  // V_MAX 에서의 조향 배율 (e/E 키)
#define  STR_SOFT_FLOOR 0.6f  // 속도가 순간 떨어져도 유지할 최소 완화 비율
float    STR_DEEP = 0.85f;    // 바깥 센서가 이보다 깊게 물리면 완화 해제 (j/J 키)

/* --- 정지선 재출발 직후 --------------------------------------------------
   정지선은 흰색이라 재출발 순간 센서 4개가 전부 밝다. 가중합이 서로 상쇄되어
   error 가 0 이 되고, 제어기는 '중앙에 잘 있다'고 판단해 조향을 안 넣는다.
   즉 눈을 감은 채로 0 -> 250 까지 가속한다. 이 구간에서 약한 왼쪽 모터가
   그대로 드러나 차가 왼쪽으로 밀린다.

   그래서 이 구간에서는 속도를 낮춰 눈감고 가는 거리를 줄인다.
   좌우 보정(TRIM)은 항상 걸려 있으므로 여기서 따로 손댈 것은 없다.        */
uint32_t launchUntil = 0;
int      LAUNCH_MS   = 0;     // 재출발 후 이 시간 동안 적용 (T/G 키)
                              // 0 = 감속 없음. 정지선에서 바로 V_MAX 로 출발한다.
int      V_LAUNCH    = 185;   // 그동안의 속도 상한 (N/M 키)

/* --- 직진 구간 우측 모터 감쇠 -------------------------------------------
   왼쪽 모터가 약해서 TRIM 으로 왼쪽만 키워 왔는데, V_MAX 가 250 이 되면서
   왼쪽 명령이 250*1.25 = 312 -> 255 로 잘린다. 실효 보정이 255/250 = 1.02,
   즉 사실상 사라졌다. 왼쪽이 이미 상한이라 더 키울 방법이 없다.
   남은 수단은 오른쪽을 깎는 것뿐이다.

   단, 코너에서 깎으면 좌회전 때 바깥(우측) 바퀴 출력이 줄어 회두력을 잃는다.
   그래서 조향 완화와 똑같은 램프(t)를 써서 직진에서만 적용한다.          */

float    dErrF = 0;              // 저역통과한 미분 (노이즈 스파이크 제거)
int      lastESign = 0;          // 마지막으로 0 이 아니었던 오차 부호 (적분 리셋 판정용)
int      lastSteer = 0;          // 마지막 조향 us (중립 기준 상대값)
int      lastBase  = 0;
int      lastDir   = 1;          // +1 = 왼쪽으로 밀림, -1 = 오른쪽으로 밀림

uint32_t brightSince[4] = {0,0,0,0};
#define CHIC_N 4
uint32_t flipTimes[CHIC_N] = {0,0,0,0};   // 최근 부호 전환 시각
int      flipIdx  = 0;
int      prevSign = 0;
bool     chicane  = false;
uint32_t chicUntil = 0;
uint32_t cornerUntil = 0;   // 코너 직후 감속 유지 종료 시각
int      latchDir      = 0;    // 조향 래치 : 0 없음, +1 우, -1 좌
uint32_t latchHighSince = 0;   // 진입 조건 지속 시작 시각
uint32_t latchLowSince  = 0;   // 해제 조건 지속 시작 시각
bool     stoplineArmed    = true;   // 재출발 후 그 선을 벗어나야 다시 무장된다
uint32_t innerBrightSince = 0;
uint32_t allBrightSince   = 0;
uint32_t lockoutUntil     = 0;
uint32_t resumeDeadline   = 0;
float    errBeforeBright  = 0;

uint32_t stopPhaseEnd = 0;
int      stopPhase    = 0;
int      stopCount    = 0;       // 전원 ON 이후 통과한 정지선 번호
bool     stopLedOn    = false;   // 정지선 LED 시퀀스 상태
bool     slowZone     = false;   // 저속 구간 주행 중
uint32_t slowMinEnd   = 0;
uint32_t slowMaxEnd   = 0;
uint32_t recPhaseEnd  = 0;
int      recPhase     = 0;

bool     telem = true;
uint32_t tLoop = 0, tTelem = 0;
bool     btnPrev = HIGH;
uint32_t tBtn = 0;
uint32_t autostartAt = 0;
bool     handPresent = false;    // 디바운스된 '손 있음' 상태
bool     handRaw     = false;    // 직전 원시 측정
uint32_t handSince   = 0;        // 원시 상태가 바뀐 시각
bool     handArmed   = false;    // 손을 한 번 봤음 -> 떼면 출발
uint32_t tUS         = 0;

Preferences prefs;

/* ==================== PWM 래퍼 (코어 2.x / 3.x 호환) ==================== */
inline void pwmAttach(uint8_t pin, uint8_t ch, uint32_t freq, uint8_t res) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  (void)ch;  ledcAttach(pin, freq, res);
#else
  ledcSetup(ch, freq, res);  ledcAttachPin(pin, ch);
#endif
}
inline void pwmW(uint8_t pin, uint8_t ch, uint32_t d) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  (void)ch;  ledcWrite(pin, d);
#else
  (void)pin; ledcWrite(ch, d);
#endif
}

/* ------------------------------ 조향 ------------------------------------ */
// rel : 중립 기준 상대 us. + 우회전 / - 좌회전
// 기계 한계 클램프를 우회한 직접 출력. 탐색 전용.
void steerRawUs(int us) {
  us = constrain(us, 1000, 2150);          // 서보 자체 한계 보호
  pwmW(PIN_STEER, CH_SV, (uint32_t)((float)us * 65536.0f / 20000.0f + 0.5f));
}

void steerRel(int rel) {
  rel = constrain(rel, -STEER_MAX, STEER_MAX);
  int us = constrain(steerCenter + rel, STEER_MECH_L, STEER_MECH_R);
  pwmW(PIN_STEER, CH_SV, (uint32_t)((float)us * 65536.0f / 20000.0f + 0.5f));
  lastSteer = rel;
}

/* ------------------------------ 구동 ------------------------------------ */
// v > 0 전진, v < 0 후진, 0 정지
void driveL(int v) {
  // ★ 왼쪽은 건드리지 않는다. 오른쪽만 깎아서 '우 / 좌' 비율을 일정하게 만든다.
  //
  //   대칭(좌 x1.2 / 우 x0.8)으로 하면 속도에 따라 비율이 흔들린다.
  //     v=255 : 좌 306->255(클리핑) , 우 204  ->  비율 0.80
  //     v=200 : 좌 240             , 우 160  ->  비율 0.67   ← 달라진다
  //   왼쪽이 255 에서 잘릴 때만 0.80 이 되고, 그 아래에서는 과보정이 된다.
  //   코너·재출발처럼 속도가 낮은 구간마다 좌우 균형이 바뀌니 맞을 리가 없다.
  //
  //   왼쪽을 그대로 두면 모든 속도에서 비율이 정확히 (1-TRIM) 로 고정된다.
  int d = abs(v);
  if (d > 0) d = map(d, 1, PWM_MAX, PWM_DEADZONE_L, PWM_MAX);   // 데드존 보정
  d = constrain(d, 0, PWM_MAX);
  pwmW(PIN_L_IN1, CH_L1, v < 0 ? d : 0);
  pwmW(PIN_L_IN2, CH_L2, v > 0 ? d : 0);
}
void driveR(int v) {
  int d = (int)(abs(v) * (1.0f - TRIM));   // 우 = 좌 x (1-TRIM), 속도와 무관하게 일정
  if (d > 0) d = map(d, 1, PWM_MAX, PWM_DEADZONE_R, PWM_MAX);
  d = constrain(d, 0, PWM_MAX);
  pwmW(PIN_R_IN1, CH_R1, v < 0 ? d : 0);
  pwmW(PIN_R_IN2, CH_R2, v > 0 ? d : 0);
}

// 좌우 뒷바퀴 구동. 바깥은 올리고 안쪽은 내려 회두 모멘트를 만든다.
// 안쪽도 반드시 전진을 유지한다 (이 트랙은 양쪽 다 밀어야 차가 움직임).
void driveRear(int v, int steerRelUs) {
  float f    = (float)steerRelUs / (float)STEER_MAX;      // -1 ~ +1
  float gain = min(DIFF_GAIN, DIFF_MAX);
  // 안쪽 바퀴는 조향량에 비례해 감속한다. DIFF_GAIN 1.0 이면 최대 조향에서 정지.
  // 하한은 '명령 속도'를 넘을 수 없다 - 넘게 두면 저속 주행 시 감속이 무시되고
  // 안쪽이 바깥보다 빨라져 차동이 거꾸로 걸린다.
  int   inner = (int)(v * (1.0f - gain * fabs(f)));
  inner = max(inner, min(INNER_MIN_FWD, v));
  // 바깥 바퀴는 조향량에 비례해 OUTER_MAX 까지 끌어올린다 (위 주석의 기구학 참고)
  int   outer = v + (int)((OUTER_MAX - v) * fabs(f));
  outer = constrain(outer, v, PWM_MAX);

  if (steerRelUs > 0) { driveL(outer); driveR(inner); }   // 우회전 -> 우측이 안쪽
  else                { driveL(inner); driveR(outer); }   // 좌회전 -> 좌측이 안쪽
}

void motorsOff() { driveL(0); driveR(0); }

// 대회 규정 제동 : 전진과 후진을 같은 크기(BRAKE_DUTY)로 동시에 준다.
// 두 입력이 같은 전위가 되어 모터가 단락되고, 회전이 강하게 제동된다.
// 정지 후에는 역기전력이 없어 전류가 거의 흐르지 않으므로 계속 유지해도 된다.
void motorsBrakeHold() {
  pwmW(PIN_L_IN1, CH_L1, BRAKE_DUTY); pwmW(PIN_L_IN2, CH_L2, BRAKE_DUTY);
  pwmW(PIN_R_IN1, CH_R1, BRAKE_DUTY); pwmW(PIN_R_IN2, CH_R2, BRAKE_DUTY);
}

// H브리지 양쪽 HIGH = 단락 브레이크. 관성 제거용.
void motorsBrake() {
  pwmW(PIN_L_IN1, CH_L1, PWM_MAX); pwmW(PIN_L_IN2, CH_L2, PWM_MAX);
  pwmW(PIN_R_IN1, CH_R1, PWM_MAX); pwmW(PIN_R_IN2, CH_R2, PWM_MAX);
}

/* ------------------------ 손 감지 (초음파) ------------------------------- */
// 거리(cm). 측정 실패(범위 밖)면 -1.
long readUltrasonicCm() {
  digitalWrite(PIN_TRIG, LOW);  delayMicroseconds(3);
  digitalWrite(PIN_TRIG, HIGH); delayMicroseconds(10);
  digitalWrite(PIN_TRIG, LOW);

  uint32_t t0 = micros();
  while (digitalRead(PIN_ECHO) == LOW) {            // 에코 상승 대기
    if (micros() - t0 > US_WAIT_US) return -1;      // 응답 자체가 없음
  }
  uint32_t tRise = micros();
  while (digitalRead(PIN_ECHO) == HIGH) {           // 펄스 길이 측정
    if (micros() - tRise > US_ECHO_US) return -1;   // 감지 범위 밖
  }
  return (long)((micros() - tRise) / 58);           // 왕복 시간 -> 편도 cm
}

/* 초음파 진단 : 핀맵의 TRIG/ECHO 배정이 맞는지 확인한다.
   IR 센서가 핀맵과 좌우 반대였던 전례가 있어 초음파도 뒤바뀌었을 수 있다.
   A안(TRIG32/ECHO23)과 B안(TRIG23/ECHO32)을 번갈아 시도하며 원시 펄스폭을 찍는다.
   타임아웃을 30ms 로 크게 잡아, 멀리 있는 물체의 반사라도 잡히면 배선은 정상.   */
void usDiag() {
  stop();
  Serial.println(F("\n=== 초음파 진단 5초 ===  손을 5~20cm 에서 넣었다 뺐다 하세요"));
  Serial.println(F("A안 TRIG32/ECHO23   B안 TRIG23/ECHO32   (0 = 응답 없음)"));
  uint32_t end = millis() + 5000;
  while (millis() < end) {
    pinMode(32, OUTPUT); pinMode(23, INPUT);
    digitalWrite(32, LOW);  delayMicroseconds(3);
    digitalWrite(32, HIGH); delayMicroseconds(10); digitalWrite(32, LOW);
    unsigned long a = pulseIn(23, HIGH, 30000);
    delay(40);

    pinMode(23, OUTPUT); pinMode(32, INPUT);
    digitalWrite(23, LOW);  delayMicroseconds(3);
    digitalWrite(23, HIGH); delayMicroseconds(10); digitalWrite(23, LOW);
    unsigned long b = pulseIn(32, HIGH, 30000);
    delay(40);

    Serial.printf("A %6lu us (%4ld cm)   |   B %6lu us (%4ld cm)\n",
                  a, a ? (long)(a / 58) : -1L, b, b ? (long)(b / 58) : -1L);
    delay(120);
  }
  pinMode(PIN_TRIG, OUTPUT); digitalWrite(PIN_TRIG, LOW);
  pinMode(PIN_ECHO, INPUT);
  Serial.println(F("=== 진단 끝 ===\n"));
}

void handleHand() {
  if (!HAND_MODE) return;
  uint32_t now = millis();
  if (now - tUS < US_PERIOD_MS) return;
  tUS = now;

  long cm = readUltrasonicCm();
  bool r  = (cm > 0 && cm <= HAND_CM);

  if (r != handRaw) { handRaw = r; handSince = now; }          // 원시 상태 변화 시작
  if (handSince == 0 || handPresent == handRaw) return;
  if (now - handSince < HAND_MS) return;                       // 아직 지속 부족

  handPresent = handRaw;
  handSince   = 0;

  if (handPresent) {                       // 손이 들어옴
    if (state != ST_IDLE) {
      stop();
      brakeUntil = now + HAND_BRAKE_MS;    // 프리휠로 밀리지 않게 강제 제동
      Serial.println(F(">> 손 감지 - 정지 (제동)"));
    } else {
      Serial.println(F(">> 손 감지 - 출발 준비 (떼면 출발)"));
    }
    handArmed = true;                      // 손을 한 번 봤다 -> 떼면 출발
  } else if (handArmed) {                  // 손을 뗌 -> 출발
    handArmed = false;
    if (state == ST_IDLE) { start(); Serial.println(F(">> 손 뗌 - 출발")); }
  }
}

// 제어 이력 초기화 (출발 / 정지선 재출발 / 복구 완료 시)
void resetControl() {
  prevError = 0; integ = 0; errLP = 0;
  latchDir = 0; latchHighSince = 0; latchLowSince = 0;
  for (int i = 0; i < CHIC_N; i++) flipTimes[i] = 0;
  flipIdx = 0; prevSign = 0; chicane = false; chicUntil = 0; cornerUntil = 0;
  dErrF = 0; lastESign = 0; vLP = 0; launchUntil = 0;
}

/* ------------------------------ 센서 ------------------------------------ */
void readSensors() {
  uint32_t now = millis();
  for (int i = 0; i < 4; i++) {
    uint32_t sum = 0;
    for (int k = 0; k < ADC_AVG; k++) sum += analogRead(IR_PIN[i]);
    int raw = sum / ADC_AVG;

    int span = IR_BLACK[i] - IR_WHITE[i];
    if (span < 100) span = 100;
    float n = (float)(IR_BLACK[i] - raw) / (float)span;
    nrm[i] = constrain(n, 0.0f, 1.0f);

    // 히스테리시스: 밝음 진입 0.70, 해제 0.30
    if (!bright[i] && nrm[i] > TH_BRIGHT)      { bright[i] = true;  brightSince[i] = now; }
    else if (bright[i] && nrm[i] < TH_DARK)    { bright[i] = false; brightSince[i] = 0;   }
  }
}

bool allBright()   { return bright[0] && bright[1] && bright[2] && bright[3]; }
bool anyDark()     { return !bright[0] || !bright[1] || !bright[2] || !bright[3]; }
bool innerBright() { return bright[1] && bright[2]; }

// 안쪽 쌍(IR2/IR3)이 밝아진 시각차 (ms). 정지선이면 작고, 이탈이면 매우 크다.
uint32_t innerSkew() {
  if (!innerBright()) return 0xFFFFFFFF;
  return (brightSince[1] > brightSince[2]) ? brightSince[1] - brightSince[2]
                                           : brightSince[2] - brightSince[1];
}

/* ==================================================================== */
void setup() {
  Serial.begin(115200);
  delay(300);

  pinMode(PIN_LED1, OUTPUT);
  pinMode(PIN_LED2, OUTPUT);
  pinMode(PIN_BTN, INPUT_PULLUP);
  pinMode(PIN_TRIG, OUTPUT); digitalWrite(PIN_TRIG, LOW);
  pinMode(PIN_ECHO, INPUT);

  analogReadResolution(12);
  analogSetAttenuation(ADC_11db);

  pwmAttach(PIN_L_IN1, CH_L1, PWM_FREQ, PWM_RES);
  pwmAttach(PIN_L_IN2, CH_L2, PWM_FREQ, PWM_RES);
  pwmAttach(PIN_R_IN1, CH_R1, PWM_FREQ, PWM_RES);
  pwmAttach(PIN_R_IN2, CH_R2, PWM_FREQ, PWM_RES);
  pwmAttach(PIN_STEER, CH_SV, SERVO_FREQ, SERVO_RES);

  motorsOff();
  steerRel(0);                 // 앞바퀴 직진으로

  loadCalib();
  loadLog();

  Serial.println(F("\n=============================================="));
  Serial.println(F(" Edu Car 라인트레이싱  v2.0 (앞바퀴 조향)"));
  Serial.println(F(" g=출발  x=정지  c=재캘리브  ,/.=조향트림  ?=설정"));
  Serial.println(F("=============================================="));
  printCfg();

  if (HAND_MODE) {
    Serial.println(F(">> 정지 상태로 대기 중."));
    Serial.println(F("   초음파 앞(3~20cm)에 손을 댔다가 떼면 출발합니다."));
    Serial.println(F("   주행 중 다시 손을 대면 정지합니다."));
  } else if (AUTOSTART_MS > 0) {
    autostartAt = millis() + AUTOSTART_MS;
    Serial.printf(">> %d ms 후 자동 출발 (취소하려면 BOOT 버튼)\n", AUTOSTART_MS);
  } else {
    Serial.println(F(">> 자동 출발 꺼짐. g 또는 BOOT 버튼으로 출발."));
  }

  tLoop = micros();
}

/* ==================================================================== */
void loop() {
  handleSerial();
  handleButton();
  handleHand();

  if (autostartAt && millis() >= autostartAt) { autostartAt = 0; start(); }

  // 고정 주기 제어 루프 (논블로킹)
  uint32_t lag = (uint32_t)(micros() - tLoop);
  if (lag < DT_US) return;
  tLoop = (lag > DT_US * 3) ? micros() : tLoop + DT_US;   // 크게 밀리면 재동기화

  readSensors();
  computeError();

  switch (state) {
    case ST_IDLE:
      if (millis() < brakeUntil) motorsBrakeHold();   // 손 감지 직후 강제 제동
      else                       motorsOff();
      if (!probeUs) steerRel(0);
      break;
    case ST_RUN:      runDrive();               break;
    case ST_STOPLINE: runStopline();            break;
    case ST_RECOVER:  runRecover();             break;
    case ST_CIRCLE:   runCircle();              break;
  }

  logSample();

  if (autostartAt) {                          // 카운트다운 중: 양쪽 LED 점멸
    bool b = (millis() / 150) % 2;
    digitalWrite(PIN_LED1, b);
    digitalWrite(PIN_LED2, b);
  } else if (state == ST_STOPLINE) {          // 정지선 규정 시퀀스가 LED 를 직접 제어
    digitalWrite(PIN_LED1, stopLedOn);
    digitalWrite(PIN_LED2, stopLedOn);
  } else {
    digitalWrite(PIN_LED1, state == ST_RUN);
    digitalWrite(PIN_LED2, state == ST_STOPLINE || state == ST_RECOVER);
  }

  telemetry();
}

/* --------------------------- 오차 계산 ----------------------------------- */
// 왼쪽이 밝으면(= 왼쪽으로 밀림) error > 0  ->  오른쪽으로 조향(+us)
void computeError() {
  float e = (W_OUT * nrm[0] + W_IN * nrm[1])
          - (W_IN  * nrm[2] + W_OUT * nrm[3]);
  error = e / (W_OUT + W_IN);          // 약 -1.0 ~ +1.0

  if (fabs(error) > 0.02f) lastDir = (error > 0) ? 1 : -1;
}

/* ---------------------------- 주행 --------------------------------------- */
void runDrive() {
  uint32_t now = millis();

  // ---- 재출발 검증 : 정지선인 줄 알았는데 사실 코스 밖이었던 경우 ----
  if (resumeDeadline) {
    if (anyDark())                 resumeDeadline = 0;
    else if (now > resumeDeadline) { enterRecover(); return; }
  }

  // ---- 이탈 감지 : 4채널 전부 밝음이 오래 지속 ----
  if (allBright()) {
    if (allBrightSince == 0) allBrightSince = now;
    if (now - allBrightSince >= OFFTRACK_MS) { enterRecover(); return; }
  } else {
    allBrightSince = 0;
  }

  // ---- 정지선 감지 : 안쪽 쌍(IR2/IR3) 동시 밝음이 게이트 ----
  if (innerBright()) {
    if (innerBrightSince == 0) {
      innerBrightSince = now;
      errBeforeBright  = prevError;
    }
    // ★ 밝은 센서 '개수'에 따라 직전 오차 게이트를 단계적으로 준다.
    //
    //   4 개 : 정지선을 정면으로 가로지른 것. 다른 해석이 없으니 무조건 인정.
    //   3 개 : 비스듬히 가로질렀거나, 코너에서 곡선 흰 선에 세 개가 걸린 것.
    //          둘 다 가능하므로 직전 오차로 가른다. 코너는 직전 오차가 크다
    //          (실측 0.88 / 0.94). 정지선 접근은 그보다 작다.
    //   2 개 : 안쪽 쌍만. 가장 애매하므로 원래대로 엄격하게.
    //
    //   3 개를 무조건 인정했더니 코너 진입·탈출에서 곡선 흰 선을 정지선으로
    //   오인해 멈춰버렸다. 그래서 0.75 게이트를 다시 넣는다.
    int   nB      = bright[0] + bright[1] + bright[2] + bright[3];
    float errGate = (nB >= 4) ? 9.9f : (nB == 3 ? 0.75f : 0.45f);
    if (stoplineArmed && now - innerBrightSince >= CONFIRM_MS &&
        innerSkew() <= SKEW_MS && fabs(errBeforeBright) < errGate &&
        now >= lockoutUntil) {
      enterStopline();
      return;
    }
    // 판정 보류 중에는 직전 조향을 유지하며 감속 전진
    steerRel(lastSteer);
    driveRear(V_MIN, lastSteer);
    return;
  }
  innerBrightSince = 0;
  stoplineArmed    = true;      // 안쪽이 어두워짐 = 직전 정지선을 벗어남 -> 재무장

  // ---- PID -> 조향 us ----
  float dErr = error - prevError;
  dErrF = dErrF * (1.0f - DERR_LP) + dErr * DERR_LP;   // 노이즈 스파이크 제거

  // 오차 부호가 뒤집혔다 = 코너 탈출 또는 연속 코너의 방향 전환. 이전 굽이에서
  // 상한까지 쌓인 적분이 새 방향 조향을 방해하므로 즉시 해제한다.
  //
  // ★ 부호 '곱'으로 판정하면 안 된다. 데드밴드(중앙 ±5mm)에서는 오차가 정확히
  //   0.000 이라 곱이 0 이 되고, < 0 조건에 걸리지 않는다. 실제 주행은
  //   1100(e=+1.0) -> 0000(e=0.00) -> 0001(e=-0.4) 처럼 반드시 0 을 거치므로
  //   리셋이 한 번도 발동하지 않았다. 그 결과 코너에서 쌓인 적분(최대 0.30,
  //   조향 기여 66us)이 탈출 후에도 남아 조향이 절반만 풀리고, 차가 계속 돌아
  //   반대편(0011)까지 넘어갔다.
  //
  //   그래서 '마지막으로 0 이 아니었던 부호'를 따로 기억해 비교한다.
  int esign = (error > 0.02f) ? 1 : (error < -0.02f ? -1 : 0);
  if (esign != 0) {
    if (lastESign != 0 && esign != lastESign) integ = 0.0f;
    lastESign = esign;
  }

  integ *= I_LEAK;
  if (fabs(error) > I_BAND) integ += error * I_RATE / LOOP_HZ;
  integ = constrain(integ, -I_MAX, I_MAX);

  // 비례항을 누진적으로 (위 K_PROG 주석 참고)
  float steerP = KP * error * (1.0f + K_PROG * fabs(error));

  int steer = (int)(steerP + KD * dErrF * 10.0f + KI * integ);

  // 급코너나 분기점에서는 좌우 바깥 센서가 동시에 밝아질 수 있다. 그러면
  // 가중합이 서로 상쇄되어 error 가 0 이 되고 조향이 풀려 코너를 벗어난다.
  // 안쪽 센서가 둘 다 어두운(=정지선이 아닌) 이 상황에서는 직전 조향을 유지한다.
  if (bright[0] && bright[3] && !bright[1] && !bright[2]) steer = lastSteer;

  // ---- 조향 래치 (위 LATCH_IN 주석 참고) ----
  if (LATCH_ON) {
    int dir = (error > 0) ? 1 : -1;
    // ★ 오차 부호가 래치 방향과 반대가 되면 즉시 해제한다.
    //   이 처리가 없으면 |error| 가 LATCH_OUT(0.15)~LATCH_IN(0.55) 사이일 때
    //   전환도 해제도 안 되어, 이미 반대편으로 넘어갔는데도 이전 방향 최대 조향을
    //   계속 유지한다. 실측에서 e=-0.48 인데 st=+395 가 나온 원인이었다.
    if (latchDir != 0 && dir != latchDir && fabs(error) > LATCH_OUT) {
      latchDir = 0; latchHighSince = 0; latchLowSince = 0;
    }
    if (fabs(error) > LATCH_IN) {
      latchLowSince = 0;
      if (latchDir == dir) {
        // 이미 같은 방향으로 걸려 있음 - 유지
      } else if (latchDir != 0) {
        latchDir = dir;                       // 반대 방향 임계 -> 즉시 전환 (연속 코너)
        latchHighSince = 0;
      } else {
        if (latchHighSince == 0) latchHighSince = now;
        else if (now - latchHighSince >= LATCH_IN_MS) latchDir = dir;
      }
    } else {
      latchHighSince = 0;
      if (latchDir != 0 && fabs(error) < LATCH_OUT) {
        if (latchLowSince == 0) latchLowSince = now;
        else if (now - latchLowSince >= LATCH_OUT_MS) { latchDir = 0; latchLowSince = 0; }
      } else {
        latchLowSince = 0;
      }
    }
    if (latchDir != 0) steer = latchDir * STEER_MAX;   // 최대 조향으로 고정
  }

  steer = constrain(steer, -STEER_MAX, STEER_MAX);
  prevError = error;

  // ---- 속도 스케줄링 : 편차가 '지속'될 때만 감속 ----
  float a = (fabs(error) > errLP) ? ERR_LP_UP : ERR_LP_DN;   // 감속 빠르게, 가속 느리게
  errLP = errLP * (1.0f - a) + fabs(error) * a;

  // 감속 신호는 저역통과값과 '순간 오차' 중 큰 쪽을 쓴다.
  // 저역통과만 쓰면 90도 코너처럼 곡률이 계단식으로 나타날 때 감속이 코너를
  // 다 지난 뒤에야 걸린다(τ=83ms). 순간 오차를 같이 보면 바깥 센서가 선에 닿는
  // 즉시 속도가 떨어지고, 코너를 빠져나온 뒤에는 저역통과값이 천천히 가속을 허용한다.
  float slowSig = max(errLP, fabs(error));

  // ---- 코너 직후 감속 유지 : 코너를 겪으면 잠시 경계 태세 (위 CORNER_ERR 주석) ----
  if (fabs(error) > CORNER_ERR) cornerUntil = now + CORNER_HOLD_MS;

  // ---- 연속 코너 감지 : 큰 오차의 부호 전환 횟수를 창 안에서 센다 ----
  if (fabs(error) > CHIC_ERR) {
    int sgn = (error > 0) ? 1 : -1;
    if (prevSign != 0 && sgn != prevSign) {
      flipTimes[flipIdx] = now;
      flipIdx = (flipIdx + 1) % CHIC_N;
    }
    prevSign = sgn;
  }
  int recent = 0;
  for (int i = 0; i < CHIC_N; i++)
    if (flipTimes[i] && now - flipTimes[i] <= CHIC_WIN_MS) recent++;
  if (recent >= CHIC_FLIPS) chicUntil = now + CHIC_HOLD_MS;
  chicane = (now < chicUntil);

  // 저속 구간 해제 판정 : 최소 시간이 지났고 오차가 충분히 가라앉았으면(= 굽이 통과)
  // 복귀한다. 굽이 사이 짧은 직선에서 성급히 풀리지 않도록 errLP 를 쓴다.
  if (slowZone) {
    if (now >= slowMaxEnd) {
      slowZone = false;
      Serial.println(F(">> 저속 구간 해제 (시간 초과)"));
    } else if (now >= slowMinEnd && errLP < SLOW_EXIT_ERR) {
      slowZone = false;
      Serial.println(F(">> 저속 구간 해제 (굽이 통과)"));
    }
  }

  int vTop = slowZone ? V_SLOW : V_MAX;
  // 바깥 센서 하나만 켜진 상태(1000 / 0001)에서는 코너 감속을 걸지 않는다.
  // 코너는 안쪽까지 밝아져 1100 / 0011 로 가므로 거기서는 그대로 감속한다.
  bool outerOnly = ( bright[0] && !bright[1] && !bright[2] && !bright[3])    // 1000
                || (!bright[0] && !bright[1] && !bright[2] &&  bright[3]);   // 0001

  if (CORNER_SLOW && !outerOnly && now < cornerUntil) vTop = min(vTop, V_CORNER);
  if (CORNER_SLOW && !outerOnly && chicane)           vTop = min(vTop, V_CHICANE);
  if (outerOnly)                                     vTop = min(vTop, V_OUTER);
  if (now < launchUntil) vTop = min(vTop, V_LAUNCH); // 정지선 재출발 직후
  int vFloor = min(V_MIN, vTop);                     // 상한이 V_MIN 보다 낮을 수 있다
  int base = constrain(vTop - (int)(K_SLOW * slowSig), vFloor, vTop);
  lastBase = base;

  // ---- 직진 구간 조향 완화 (위 STR_SOFT_V 주석 참고) ----
  // ★ 속도만으로 직진을 판정하면 안 된다. 직진에서 바깥 센서가 선을 스치는
  //   순간 코너 판정(오차 0.60 > CORNER_ERR 0.35)이 걸려 명령 속도가 190 으로
  //   떨어지고, vLP 가 따라 내려가면서 완화가 0.25초 만에 거의 풀린다.
  //   조향이 가장 크게 들어가는 바로 그 순간에 완화가 사라지는 구조였다.
  //
  //   그래서 '안쪽 센서'로 판정한다. 코너는 반드시 1100/0011 까지 가서 안쪽이
  //   밝아지지만, 직진에서 선을 스칠 때는 1000/0001 로 안쪽이 어둡다.
  //   판정이 즉각적이고 속도 변화에 흔들리지 않는다.
  vLP += ((float)base - vLP) * 0.02f;                 // τ 약 0.25초

  // ★ 완화를 걸어도 되는 곳은 '확실한 직진' 뿐이다. 조건 네 개를 모두 만족할
  //   때만 건다. 하나라도 아니면 예전과 똑같이 최대 조향이 나간다.
  //
  //   1) 안쪽 센서가 둘 다 어둡다
  //   2) 바깥 센서가 깊게 물리지 않았다 (실측: 직진 스침 0.12~0.55,
  //      코너 진입 0.98~1.00. 깊이만으로 첫 주기에 바로 갈린다)
  //   3) 코너 직후 모드가 아니다      (cornerUntil)
  //   4) 연속 코너 모드가 아니다      (chicane)
  //
  //   3·4 는 이미 코너를 잘 돌던 검증된 판정이다. 여기 들어가면 완화를 아예
  //   빼서 그때의 동작을 그대로 되돌린다. 시간 기준(150ms)으로 걸렀더니
  //   코너 진입 첫 150ms 가 깎여 연속 코너 진입에서 이탈했다.
  bool soften = !bright[1] && !bright[2]
             && nrm[0] < STR_DEEP && nrm[3] < STR_DEEP
             && now >= cornerUntil && !chicane;

  if (soften && V_MAX > STR_SOFT_V) {
    float t = (vLP - STR_SOFT_V) / (float)(V_MAX - STR_SOFT_V);
    t = constrain(t, 0.0f, 1.0f);
    if (t < STR_SOFT_FLOOR) t = STR_SOFT_FLOOR;       // 속도가 꺼져도 완화 유지
    steer = (int)(steer * (1.0f - (1.0f - STR_SOFT_G) * t));
  }

  /* ---- 옛 방식 (조향 비례 감쇠) - 비율 고정으로 대체됨 ----
  // ★ 이전에는 직진 완화가 걸린 구간에서만 보정했다. 그래서 분기점처럼 양쪽
  //   흰 선이 다 센서 밖에 있는 넓은 검정 구간이나, 코너 직후 모드(cornerUntil)
  //   에서는 보정이 0 이었다. 하필 그 구간이 오차 0 = 눈감은 구간이라, 약한
  //   왼쪽 모터가 그대로 드러나 차가 왼쪽으로 밀렸다.
  //
  //   조향 크기로 거는 게 물리적으로 맞다.
  //     조향 0   = 똑바로 가려는 중 -> 좌우 균형이 전부다. 보정 최대.
  //     조향 최대 = 코너            -> 차동 구동이 지배적. 보정 0 으로 빼서
  //                                   바깥 바퀴 출력을 온전히 남긴다.
  */

  steerRel(steer);
  driveRear(base, steer);
}

/* --------------------------- 정지선 처리 --------------------------------- */
bool isSlowStop(int n) {
  for (int i = 0; SLOW_AFTER_STOP[i] != 0; i++)
    if (SLOW_AFTER_STOP[i] == n) return true;
  return false;
}

void enterStopline() {
  state        = ST_STOPLINE;
  stopPhase    = 0;
  stopPhaseEnd = millis() + BRAKE_MS;
  stopCount++;
  steerRel(0);                 // 정지선은 도로에 수직 -> 직진으로 서는 게 맞다
  motorsBrakeHold();
  stopLedOn = false;           // 정지가 완료되기 전에는 LED 를 켜지 않는다
  Serial.printf(">> 정지선 %d번 감지 - 제동\n", stopCount);
}

void runStopline() {
  uint32_t now = millis();
  motorsBrakeHold();          // 시퀀스 내내 제동 유지 (프리휠로 밀리는 것 방지)
  if (now < stopPhaseEnd) return;

  switch (stopPhase) {
    case 0:                                  // 제동 완료 -> LED 시퀀스 시작
      stopLedOn    = true;                   // ON
      stopPhase    = 1;
      stopPhaseEnd = now + STOP_LED_MS;
      Serial.println(F(">> 정지 완료 - LED ON"));
      break;

    case 1:
      stopLedOn    = false;                  // OFF
      stopPhase    = 2;
      stopPhaseEnd = now + STOP_LED_MS;
      break;

    case 2:
      stopLedOn    = true;                   // ON
      stopPhase    = 3;
      stopPhaseEnd = now + STOP_LED_MS;
      break;

    case 3:                                  // 마지막 OFF -> 출발
      stopLedOn        = false;
      lockoutUntil     = now + LOCKOUT_MS;   // 채터링 방지용 최소 시간
      stoplineArmed    = false;              // 이 선을 벗어나야 다시 무장된다
      resumeDeadline   = now + RESUME_CHK;
      innerBrightSince = 0;
      allBrightSince   = 0;
      resetControl();
      launchUntil = now + LAUNCH_MS;   // 흰 선 위 = 오차 0 구간을 안전하게 통과
      state = ST_RUN;

      if (isSlowStop(stopCount)) {       // 이 정지선 뒤는 까다로운 구간 -> 저속 진입
        slowZone   = true;
        slowMinEnd = now + SLOW_MIN_MS;
        slowMaxEnd = now + SLOW_MAX_MS;
        Serial.printf(">> 재출발 (정지선 %d번) - 저속 구간 진입 V_MAX %d\n",
                      stopCount, V_SLOW);
      } else {
        slowZone = false;
        Serial.printf(">> 재출발 (정지선 %d번)\n", stopCount);
      }
      break;
  }
}

/* ------------------------------ 복구 ------------------------------------- */
// 앞바퀴 조향 차량은 "왔던 길을 그대로 후진"하는 것이 가장 확실한 복귀 방법이다.
// 그래도 못 찾으면 조향을 걸고 전진하며 검정을 탐색한다.
void enterRecover() {
  if (!logFrozen) {                // 이탈 직전 8초를 보존 후 플래시에 저장
    logFrozen = true;
    saveLog();                     // 수십 ms 걸리지만 이미 복구 상태라 허용
    Serial.println(F(">> 블랙박스 저장됨"));
  }
  state       = ST_RECOVER;
  recPhase    = 0;
  recPhaseEnd = millis() + REV_MS;
  Serial.printf(">> 코스 이탈 - 복구 (마지막 %s)\n",
                lastDir > 0 ? "좌측밀림" : "우측밀림");
}

void runRecover() {
  uint32_t now = millis();

  if (recPhase == 0) {                    // 1단계 : 조향 중립으로 후진
    steerRel(0);
    driveL(-REV_DUTY);
    driveR(-REV_DUTY);
    if (anyDark() || now >= recPhaseEnd) {
      recPhase    = 1;
      recPhaseEnd = now + SEEK_MS;
    }
    return;
  }

  // 2단계 : 밀렸던 반대쪽으로 조향을 걸고 전진하며 검정 탐색
  int s = (lastDir > 0) ? STEER_MAX : -STEER_MAX;   // 좌측밀림이면 우조향
  steerRel(s);
  driveRear(SEEK_DUTY, s);

  if (anyDark()) {                        // 검정을 다시 봄 -> 복귀
    motorsOff();
    state            = ST_RUN;
    innerBrightSince = 0;
    allBrightSince   = 0;
    resumeDeadline   = 0;
    resetControl();
    lockoutUntil     = now + LOCKOUT_MS;
    Serial.println(F(">> 복구 완료"));
    return;
  }
  if (now >= recPhaseEnd) {               // 시간 초과 -> 반대로 재시도
    lastDir     = -lastDir;
    recPhase    = 0;
    recPhaseEnd = now + REV_MS;
  }
}

/* ------------------------ 원 주행 테스트 (반경 실측) ---------------------- */
void startCircle(int dir) {
  circleDir = dir;
  circleEnd = millis() + (dir == 0 ? STRAIGHT_MS : CIRCLE_MS);
  state     = ST_CIRCLE;
  if (dir == 0) {
    Serial.printf("\n>> 직진 테스트 (조향 중립, 속도 %d, %.1f초)\n",
                  V_MAX, STRAIGHT_MS / 1000.0f);
    Serial.println(F("   평평한 바닥에서, 앞이 트인 곳에서 실행하세요."));
    Serial.println(F("   왼쪽으로 휘면 R 키(우측 감쇠 up), 오른쪽으로 휘면 r 키."));
    Serial.println(F("   감쇠를 20% 넘게 줘도 계속 휘면 조향 중립(,/. 키)을 봐야 합니다."));
    return;
  }
  Serial.printf("\n>> 원 주행 테스트 (%s 최대조향, %d초)\n",
                dir > 0 ? "우" : "좌", CIRCLE_MS / 1000);
  Serial.println(F("   차가 그린 원의 '지름'을 자로 재세요."));
  Serial.println(F("   그 지름이 트랙 코너 안쪽 지름보다 크면 조향각이 물리적으로 부족한 것입니다."));
}

void runCircle() {
  int s    = circleDir * STEER_MAX;
  int duty = (circleDir == 0) ? V_MAX : CIRCLE_DUTY;
  steerRel(s);
  if (millis() >= circleEnd) { stop(); return; }
  driveRear(duty, s);
  lastBase = duty;
}

/* ---------------------------- 블랙박스 로거 ------------------------------- */
void logSample() {
  if (logFrozen) return;                        // 이탈 순간에 동결됨. C 로 재무장.
  if (state == ST_IDLE) return;                 // 정지 중에는 기록 안 함
  uint32_t now = millis();
  if (now - tLog < 20) return;                  // 50Hz
  tLog = now;

  LogRec &r = logBuf[logIdx];
  r.err   = (int16_t)(error * 1000.0f);
  r.steer = (int16_t)lastSteer;
  r.base  = (uint8_t)constrain(lastBase, 0, 255);
  r.bits  = (bright[0] ? 1 : 0) | (bright[1] ? 2 : 0)
          | (bright[2] ? 4 : 0) | (bright[3] ? 8 : 0)
          | ((uint8_t)state << 4);

  logIdx++;
  if (logIdx >= LOG_N) { logIdx = 0; logFull = true; }
}

// 이탈 순간의 링버퍼를 플래시에 통째로 저장 (USB 재연결 리셋에도 살아남게)
void saveLog() {
  prefs.begin("blackbox", false);
  prefs.putBytes("buf", logBuf, sizeof(logBuf));
  prefs.putInt("idx", logIdx);
  prefs.putBool("full", logFull);
  prefs.end();
}

// 부팅 시 저장분 복원. 있으면 동결 상태로 둬서 새 주행이 덮어쓰지 않게 한다.
void loadLog() {
  prefs.begin("blackbox", true);
  bool has = prefs.isKey("buf");
  if (has) {
    prefs.getBytes("buf", logBuf, sizeof(logBuf));
    logIdx  = prefs.getInt("idx", 0);
    logFull = prefs.getBool("full", false);
  }
  prefs.end();
  if (has) {
    logFrozen = true;
    Serial.println(F("(저장된 블랙박스 로그 있음 - L 로 덤프, C 로 지우고 재무장)"));
  }
}

void clearLog() {
  logIdx = 0; logFull = false; logFrozen = false;
  prefs.begin("blackbox", false);
  prefs.remove("buf"); prefs.remove("idx"); prefs.remove("full");
  prefs.end();
}

void dumpLog() {
  int n     = logFull ? LOG_N : logIdx;
  int start = logFull ? logIdx : 0;
  Serial.printf("\n### 로그 %d개 (50Hz, 오래된 것부터) ###\n", n);
  Serial.println(F("idx,ms_ago,state,err,steer,base,b1,b2,b3,b4"));
  const char *s[] = { "IDLE", "RUN", "STOP", "REC", "CIRC" };
  for (int k = 0; k < n; k++) {
    LogRec &r = logBuf[(start + k) % LOG_N];
    int st = (r.bits >> 4) & 0x0F;
    Serial.printf("%d,%d,%s,%d,%d,%d,%d,%d,%d,%d\n",
                  k, (n - k) * 20, st < 5 ? s[st] : "?",
                  r.err, r.steer, r.base,
                  (r.bits & 1) ? 1 : 0, (r.bits & 2) ? 1 : 0,
                  (r.bits & 4) ? 1 : 0, (r.bits & 8) ? 1 : 0);
  }
  Serial.println(F("### 끝 ###\n"));
}

/* ---------------------------- 캘리브레이션 -------------------------------- */
void calibrate() {
  Serial.println(F("\n>> 3초간 차를 검정<->흰선 위로 좌우로 흔드세요..."));
  int mn[4], mx[4];
  for (int i = 0; i < 4; i++) { mn[i] = 4095; mx[i] = 0; }

  uint32_t end = millis() + 3000;
  while (millis() < end) {
    for (int i = 0; i < 4; i++) {
      int v = analogRead(IR_PIN[i]);
      mn[i] = min(mn[i], v);
      mx[i] = max(mx[i], v);
    }
    digitalWrite(PIN_LED1, (millis() / 150) % 2);
    digitalWrite(PIN_LED2, (millis() / 150) % 2);
  }
  digitalWrite(PIN_LED1, LOW); digitalWrite(PIN_LED2, LOW);

  for (int i = 0; i < 4; i++) {
    if (mx[i] - mn[i] < 500) {
      Serial.printf("!! IR%d 대비 부족(%d) - 캘리브레이션 취소\n", i + 1, mx[i] - mn[i]);
      return;
    }
    IR_BLACK[i] = mx[i];      // 검정이 큰 값
    IR_WHITE[i] = mn[i];      // 흰색이 작은 값
  }
  saveCalib();
  Serial.println(F(">> 캘리브레이션 저장 완료"));
  printCfg();
}

// 키 이름의 숫자는 스키마 버전. 센서 좌우 순서를 뒤집었으므로 구버전 키(blk/wht)에
// 남아 있을 수 있는 구순서 값이 로드되지 않도록 v2 로 올렸다.
void saveCalib() {
  prefs.begin("linetracer", false);
  prefs.putBytes("blk2", IR_BLACK, sizeof(IR_BLACK));
  prefs.putBytes("wht2", IR_WHITE, sizeof(IR_WHITE));
  prefs.putInt("trim2", steerCenter);
  prefs.putFloat("mtrim4", TRIM);
  prefs.putInt("cfgver", CFG_VER);       // 이 버전에서 저장된 값임을 표시
  prefs.end();
}

void loadCalib() {
  prefs.begin("linetracer", true);
  if (prefs.isKey("blk2")) {
    prefs.getBytes("blk2", IR_BLACK, sizeof(IR_BLACK));
    prefs.getBytes("wht2", IR_WHITE, sizeof(IR_WHITE));
    Serial.println(F("(저장된 캘리브레이션 값 로드)"));
  }
  // 조향중립·모터보정은 CFG_VER 이 일치할 때만 불러온다. 코드에서 기본값을
  // 바꾸고 CFG_VER 을 올리면 옛 저장값은 버려진다.
  if (prefs.getInt("cfgver", 0) == CFG_VER) {
    if (prefs.isKey("trim2"))  steerCenter = prefs.getInt("trim2", STEER_CENTER_DEF);
    if (prefs.isKey("mtrim4")) TRIM        = prefs.getFloat("mtrim4", 0.0f);
    Serial.println(F("(저장된 조향중립/모터보정 로드)"));
  } else {
    Serial.printf("(설정 버전 변경 - 코드 기본값 사용: 중립 %d us, TRIM %+.2f)\n",
                  steerCenter, TRIM);
  }
  prefs.end();
}

/* ---------------------------- 텔레메트리 --------------------------------- */
void telemetry() {
  if (!telem) return;
  uint32_t now = millis();
  if (now - tTelem < 50) return;              // 20Hz
  tTelem = now;

  // ST_CIRCLE 까지 5개. 배열 크기가 상태 개수보다 작으면 범위를 넘는다.
  const char *s[] = { "IDLE", "RUN ", "STOP", "REC ", "CIRC" };
  Serial.printf("%s #%d%s n %.2f %.2f %.2f %.2f  e %+.3f  I %+.3f  st %+4d  v %d\n",
                s[state], stopCount,
                chicane ? "Z" : (millis() < cornerUntil ? "c" : (slowZone ? "L" : " ")),
                nrm[0], nrm[1], nrm[2], nrm[3],
                error, integ, lastSteer, lastBase);
}

/* ------------------------------ 입력 ------------------------------------- */
void start() {
  resetControl();
  stopCount = 0; slowZone = false;        // 매 주행마다 정지선 번호를 새로 센다
  stoplineArmed = true;
  innerBrightSince = 0; allBrightSince = 0; resumeDeadline = 0;
  lockoutUntil = millis() + LOCKOUT_MS;
  state = ST_RUN;
  Serial.println(F(">> 출발"));
}
void stop() {
  state = ST_IDLE;
  motorsOff();
  steerRel(0);
  Serial.println(F(">> 정지"));
}

void handleSerial() {
  while (Serial.available()) {
    char c = Serial.read();
    switch (c) {
      case 'g': start(); break;
      case 'x': stop();  break;
      case 'c': stop(); calibrate(); break;
      case '+': V_MAX = min(255, V_MAX + 5);   printCfg(); break;
      case '-': V_MAX = max(V_MIN, V_MAX - 5); printCfg(); break;
      case 'K': KP += 10; printCfg(); break;
      case 'k': KP = max(0.0f, KP - 10); printCfg(); break;
      case 'D': KD += 5;  printCfg(); break;
      case 'd': KD = max(0.0f, KD - 5); printCfg(); break;
      case 'I': KI += 50; printCfg(); break;
      case 'i': KI = max(0.0f, KI - 50); printCfg(); break;
      case 'S': K_SLOW += 10; printCfg(); break;
      case 's': K_SLOW = max(0.0f, K_SLOW - 10); printCfg(); break;
      case 'P': K_PROG += 0.5f; printCfg(); break;
      case 'p': K_PROG = max(0.0f, K_PROG - 0.5f); printCfg(); break;
      case 'V': V_SLOW = min(V_MAX, V_SLOW + 5); printCfg(); break;
      case 'v': V_SLOW = max(V_MIN, V_SLOW - 5); printCfg(); break;
      case ']': LATCH_IN = min(0.90f, LATCH_IN + 0.05f); printCfg(); break;
      case '[': LATCH_IN = max(0.05f, LATCH_IN - 0.05f); printCfg(); break;
      case 'n': LATCH_ON = !LATCH_ON; printCfg(); break;
      case 'm': HAND_MODE = !HAND_MODE; printCfg(); break;
      case 'q': usDiag(); break;
      case 'U': HAND_CM = min(30, HAND_CM + 2); printCfg(); break;
      case 'u': HAND_CM = max(3,  HAND_CM - 2); printCfg(); break;
      case 'A': OUTER_MAX = min(255, OUTER_MAX + 10); printCfg(); break;
      case 'a': OUTER_MAX = max(100, OUTER_MAX - 10); printCfg(); break;
      case 'H': INNER_MIN_FWD = min(120, INNER_MIN_FWD + 10); printCfg(); break;
      case 'h': INNER_MIN_FWD = max(0, INNER_MIN_FWD - 10); printCfg(); break;
      case 'Z': TRIM = min( TRIM_MAX, TRIM + 0.01f); saveCalib(); printCfg(); break;
      case 'z': TRIM = max(-TRIM_MAX, TRIM - 0.01f); saveCalib(); printCfg(); break;
      case 'Y': V_CHICANE = min(V_MAX, V_CHICANE + 5); printCfg(); break;
      case 'y': V_CHICANE = max(40, V_CHICANE - 5); printCfg(); break;
      case 'W': V_CORNER = min(V_MAX, V_CORNER + 5); printCfg(); break;
      case 'w': V_CORNER = max(50, V_CORNER - 5); printCfg(); break;
      case '9': V_OUTER = min(255, V_OUTER + 5); printCfg(); break;
      case '8': V_OUTER = max( 60, V_OUTER - 5); printCfg(); break;
      case 'E': STR_SOFT_G = min(1.00f, STR_SOFT_G + 0.05f); printCfg(); break;
      case 'e': STR_SOFT_G = max(0.20f, STR_SOFT_G - 0.05f); printCfg(); break;
      case 'J': STR_DEEP = min(1.00f, STR_DEEP + 0.05f); printCfg(); break;
      case 'j': STR_DEEP = max(0.10f, STR_DEEP - 0.05f); printCfg(); break;
      case 'N': V_LAUNCH = min(V_MAX, V_LAUNCH + 5); printCfg(); break;
      case 'M': V_LAUNCH = max(   60, V_LAUNCH - 5); printCfg(); break;
      case 'T': LAUNCH_MS = min(3000, LAUNCH_MS + 100); printCfg(); break;
      case 'G': LAUNCH_MS = max(   0, LAUNCH_MS - 100); printCfg(); break;
      case 'O': CORNER_HOLD_MS = min(3000, CORNER_HOLD_MS + 100); printCfg(); break;
      case 'o': CORNER_HOLD_MS = max(   0, CORNER_HOLD_MS - 100); printCfg(); break;
      case 'B': CHIC_HOLD_MS   = min(4000, CHIC_HOLD_MS   + 100); printCfg(); break;
      case 'b': CHIC_HOLD_MS   = max(   0, CHIC_HOLD_MS   - 100); printCfg(); break;
      case 'F': DIFF_GAIN = min(DIFF_MAX, DIFF_GAIN + 0.1f); printCfg(); break;
      case 'f': DIFF_GAIN = max(0.0f, DIFF_GAIN - 0.1f); printCfg(); break;
      case '.': steerCenter += 5; steerRel(lastSteer); saveCalib(); printCfg(); break;
      case ',': steerCenter -= 5; steerRel(lastSteer); saveCalib(); printCfg(); break;
      case '1': startCircle(-1); break;   // 좌 최대조향 원 주행
      case '2': startCircle(+1); break;   // 우 최대조향 원 주행
      case '3': startCircle( 0); break;   // 직진 테스트 (좌우 균형 확인)
      case '4': case '5': {                 // 조향 한계 탐색 (4 우 / 5 좌)
        if (probeUs == 0) probeUs = steerCenter;
        probeUs += (c == '4') ? 5 : -5;
        probeUs  = constrain(probeUs, 1000, 2150);
        steerRawUs(probeUs);
        Serial.printf(">> 조향 %d us  (중립 %d 기준 %+d)\n",
                      probeUs, steerCenter, probeUs - steerCenter);
        break;
      }
      case '7':
        CORNER_SLOW = !CORNER_SLOW;
        Serial.printf(">> 코너 감속 %s\n", CORNER_SLOW ? "ON" : "OFF");
        printCfg(); break;
      case '6':                             // 탐색 종료 - 중립 복귀
        probeUs = 0; steerRel(0);
        Serial.println(F(">> 조향 탐색 종료 - 중립 복귀"));
        break;
      case 'L': telem = false; dumpLog(); break;
      case 'C': clearLog(); Serial.println(F(">> 로그 초기화 (재무장)")); break;
      case 't': telem = !telem; break;
      case '?': printCfg(); break;
      default: break;
    }
  }
}

void handleButton() {
  bool now = digitalRead(PIN_BTN);
  if (btnPrev == HIGH && now == LOW && millis() - tBtn > 300) {
    tBtn = millis();
    if (autostartAt) {
      autostartAt = 0;
      stop();
      Serial.println(F(">> 자동 출발 취소"));
    }
    else if (state == ST_IDLE) start();
    else stop();
  }
  btnPrev = now;
}

void printCfg() {
  Serial.printf("\n[설정] V_MAX %d  V_MIN %d  KP %.0f  KD %.0f  KI %.0f  K_SLOW %.0f  K_PROG %.1f\n",
                V_MAX, V_MIN, KP, KD, KI, K_SLOW, K_PROG);
  Serial.printf("[조향] 중립 %d us  가동 +-%d us  뒷바퀴차동 %.2f\n",
                steerCenter, STEER_MAX, DIFF_GAIN);
  Serial.printf("[모터보정] TRIM %+.2f  ->  우 = 좌 x %.2f  (모든 속도에서 일정)\n",
                TRIM, 1.0f-TRIM);
  Serial.printf("[뒷바퀴차동] %.2f  안쪽하한 %d  바깥최대 %d\n",
                DIFF_GAIN, INNER_MIN_FWD, OUTER_MAX);
  Serial.printf("[조향래치] %s  진입 %.2f / 해제 %.2f  (현재 %s)\n",
                LATCH_ON ? "ON" : "OFF", LATCH_IN, LATCH_OUT,
                latchDir == 0 ? "-" : (latchDir > 0 ? "우 고정" : "좌 고정"));
  Serial.printf("[코너직후] V_CORNER %d  유지 %dms  (오차 %.2f 초과 시 발동) - 코너감속 %s\n",
                V_CORNER, CORNER_HOLD_MS, CORNER_ERR, CORNER_SLOW ? "ON" : "OFF");
  Serial.printf("[바깥단독] 1000 / 0001 일 때 속도 상한 %d  (8/9 키)\n", V_OUTER);
  Serial.printf("[직진완화] 속도 %d 부터 시작, V_MAX 에서 조향 x%.2f  (속도추정 %.0f)\n",
                STR_SOFT_V, STR_SOFT_G, vLP);
  Serial.printf("[직진완화] 바깥센서 %.2f 이상 물리거나 코너/연속코너 모드면 완화 해제\n", STR_DEEP);
  Serial.printf("[재출발]  정지선 후 %dms 동안 속도 %d 제한 + 우측감쇠 즉시 적용\n",
                LAUNCH_MS, V_LAUNCH);
  Serial.printf("[손 제어] %s  감지거리 %dcm  (현재 %s)\n",
                HAND_MODE ? "ON" : "OFF", HAND_CM, handPresent ? "손 있음" : "없음");
  Serial.printf("[연속코너] V_CHICANE %d  유지 %dms  (%d회 전환/%dms 이면 발동, 현재 %s)\n",
                V_CHICANE, CHIC_HOLD_MS, CHIC_FLIPS, CHIC_WIN_MS, chicane ? "발동중" : "-");
  Serial.printf("[저속구간] V_SLOW %d, 적용 정지선 ", V_SLOW);
  for (int i = 0; SLOW_AFTER_STOP[i] != 0; i++) Serial.printf("%d ", SLOW_AFTER_STOP[i]);
  Serial.printf(" (현재 #%d %s)\n", stopCount, slowZone ? "저속중" : "-");
  Serial.printf("[캘리브] BLACK %d %d %d %d / WHITE %d %d %d %d\n\n",
                IR_BLACK[0], IR_BLACK[1], IR_BLACK[2], IR_BLACK[3],
                IR_WHITE[0], IR_WHITE[1], IR_WHITE[2], IR_WHITE[3]);
}
