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
     f/F 뒷바퀴차동게인   b/B 바깥보상비율(회두력 vs 평균속도 튐 트레이드오프)
     m 회전유지 on/off   u/U 회전유지 타임아웃 -100/+100ms   j/J 유지 중 속도
     o 회전유지 편집방향(좌/우) 전환   e/E 안쪽바퀴 -5/+5   r/R 바깥바퀴 -5/+5
     h/H 급조향 유지 각도 -10/+10us  (조향각을 바꾸려면 파일 상단 '조향 서보' 참고)
     ,/. 조향 중립 트림 -5/+5us      z/Z 왼쪽 모터 배율   a/A 오른쪽 모터 배율
     q/Q 정지 감속시간 -10/+10ms
     t 텔레메트리 on/off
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
#define PIN_LED1   33
#define PIN_LED2   17
#define PIN_BTN    0

/* ==================== 측정값 (IR_Sensor_Check 결과) ====================== */
// 흰색일수록 ADC 값이 낮아짐 (white < black)
// ※ IR_PIN 과 같은 순서(물리적 좌->우 = GPIO35,34,39,36)로 재배열해 둔 값이다.
int IR_BLACK[4] = { 2095, 2133, 2034, 1920 };   // 검은 도로 위
int IR_WHITE[4] = {   54,   51,   47,   46 };   // 흰선/밝은 표면 위

/* ==================== 조향 서보 (Servo_Check 결과) =======================
   부호 규약 : +us = 우회전,  -us = 좌회전
   단위는 전부 마이크로초(us). 서보 펄스폭이며 대략 11us = 1도 다.

   ┌────────────────────────────────────────────────────────────────────┐
   │ ★ 조향 각도를 바꾸고 싶을 때 - 무엇을 바꾸느냐에 따라 고칠 곳이 다르다 │
   └────────────────────────────────────────────────────────────────────┘

   (1) 직진인데 차가 한쪽으로 쏠린다  ->  먼저 원인을 가른다. 둘 다 증상이 같다.
       (1-a) 앞바퀴가 안 똑바르다  ->  중립 트림 (steerCenter)
             x 로 세우면 서보가 중립으로 간다. 그때 앞바퀴가 차체와 나란한지
             눈으로 본다. 틀어져 있으면 주행 중 , / . 키로 5us 씩 맞춘다.
             NVS 에 자동 저장된다. 기본값을 바꾸려면 아래 STEER_CENTER_DEF.
       (1-b) 좌우 모터 속도가 다르다  ->  MOTOR_GAIN_L / MOTOR_GAIN_R ('모터 밸런스' 항목, Z/z & A/a 키)
             앞바퀴는 똑바른데 휜다면 이쪽이다. 조향 트림으로 덮으면 안 된다.
             이유는 MOTOR_GAIN_L 선언부 주석 참고.

   (2) 최대로 꺾이는 각도 자체를 바꾸고 싶다  ->  STEER_MAX
       '최대 조향'을 쓰는 모든 곳이 이 값을 본다 (복구 탐색, 원 주행 테스트,
       조향 래치). 올리면 회전 반경이 줄지만, STEER_MECH_L/R 를 넘기면 서보가
       기계 한계를 계속 밀어서 탄다.

   (3) 급조향(1100/0011) 유지 중의 각도만 바꾸고 싶다  ->  STEER_TURN
       주행 중 h / H 키로도 조절된다. 기본값은 STEER_MAX 와 같다(= 최대로 꺾음).
       코너에서 과회전하면 이것만 낮추면 되고, 다른 동작은 영향받지 않는다.

   (4) 평소 주행 중 조향이 너무 세다 / 약하다  ->  KP 와 K_PROG (아래 PID 항목)
       여기는 각도를 직접 정하는 곳이 아니다. 오차에서 계산된다.
           조향us = KP x error x (1 + K_PROG x |error|)
       직선에서 떨면 KP 를 내리고(k), 코너에서 덜 꺾이면 K_PROG 를 올린다(P).

   (5) 실제로 몇 도까지 꺾이는지 다시 재고 싶다  ->  Servo_Check 스케치
       기계 한계를 재측정한 뒤 STEER_MAX 를 그보다 25us 안쪽으로 잡는다.

   ※ 어느 경로로 정해진 값이든 마지막엔 전부 steerRel() 한 곳을 지나간다.
     거기서 ±STEER_MAX 로 한 번, 기계 한계로 또 한 번 잘린다. 그래서 위 값들을
     아무리 키워도 STEER_MECH_L/R 밖으로는 절대 나가지 않는다.
   ======================================================================= */
#define STEER_CENTER_DEF 1540   // 직진 (실측). 주행 중엔 steerCenter 로 트림됨
#define STEER_MECH_L     1120   // 좌 기계 한계 (-420) - 넘기면 서보가 탄다
#define STEER_MECH_R     1960   // 우 기계 한계 (+420) - 넘기면 서보가 탄다
// Servo_Check 재측정 결과 ±420us(약 38도)까지 간다. 이전에 ±240(22도)로 알았던 것은
// 측정을 보수적으로 멈춘 값이었다. 가동범위가 75% 늘었고, 최소 회전반경은
// 휠베이스/tan(36도) = 휠베이스 x 1.38 로 이전(x2.54) 대비 약 45% 줄어든다.
// 기계 한계에 계속 힘을 주면 서보가 타므로 25us 마진을 남긴다.
#define STEER_MAX         360   // 중립에서 좌우로 쓸 최대 us (약 32.6도)  <- 위 (2)

// 급조향 유지 중에만 쓰는 각도. STEER_MAX 와 분리해 둔 이유는, 코너에서 과회전할 때
// 복구/원주행 같은 다른 동작까지 같이 약해지면 곤란하기 때문이다.
// 기본값이 STEER_MAX 라 지금은 동작이 완전히 동일하다. h / H 키로 조절.  <- 위 (3)
int STEER_TURN = STEER_MAX;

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

/* --- 속도 (= 실제 PWM 0~255) ----------------------------------------------
   데드존 매핑을 제거했으므로 이 값이 곧 모터에 나가는 PWM 이다. 환산이 없다.

   ※ V_MIN 을 높게 잡는 이유
     앞바퀴를 36도까지 꺾으면 타이어가 심하게 끌려서 직선보다 부하가 훨씬 크다.
     직선에서 도는 출력이라도 코너에서는 못 이기고 멈춘다(실주행으로 확인).
     그래서 코너 최저 출력을 넉넉히 잡는다. 코너에서 멈추면 더 올릴 것.       */
int V_MAX  = 100;
int V_MIN  = 80;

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
int V_SLOW = 115;             // 저속 구간 최고속도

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
float KD     =  80.0f;   // 진동 억제. 떨면 올릴 것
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
#define I_BAND   0.10f   // 이만큼 벗어나야 적분 시작
#define I_RATE     4.0f  // 적분 누적 속도 배수. 1.0 이면 상한까지 0.75초가 걸려
                         // 코너에서 너무 늦다. 4.0 이면 약 0.19초.
#define I_LEAK   0.997f  // 매 주기 누설 (τ약 1.7초)

/* --- 속도 스케줄링 ---------------------------------------------------------
   순간 error 가 아니라 저역통과한 |error| 를 쓴다. 순간적인 흔들림에는
   감속하지 않고 코너처럼 편차가 지속될 때만 속도를 낮춘다.
   필요 조향각(약 25도)이 서보 가동범위(22도)에 육박해서 여유가 거의 없다.
   즉 속도로 반경을 벌 수 없으므로 코너에서는 확실히 줄여야 한다.
   코너에서 밖으로 밀리면(언더스티어) 더 올릴 것.                             */
float K_SLOW = 60.0f;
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
#define CORNER_HOLD_MS   1800   // 그 이후 속도 상한을 낮게 유지할 시간
int V_CORNER = 85;              // 코너 직후 구간 속도 상한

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
int V_CHICANE = 75;          // 연속 코너 구간 속도 상한 (V_MIN 보다 낮게)
/* 판정은 '두 번째 전환' 이후에야 켜지므로 그대로 두면 굽이마다 껐다 켜졌다 한다.
   한 번 발동하면 이만큼 유지해서 구간 전체를 낮은 속도로 통과시킨다. */
#define CHIC_HOLD_MS  2500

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

/* --- 큰 조향 유지 (회전 2단계) ----------------------------------------------
   요구 알고리즘 (좌우 대칭)
       우회전 : 1100 -> 큰 조향 우, 정확히 0001 이 될 때까지 유지 (1110 은 무시)
       좌회전 : 0011 -> 큰 조향 좌, 정확히 1000 이 될 때까지 유지 (0111 은 무시)

   ★ 진입 패턴이 1100 이라 직선에서 오검출되지 않는다
     안쪽 센서(IR2/IR3)는 경계선에서 45mm 떨어져 있어 정상 주행 중엔 절대 밝아지지
     않는다([:15] 참고). 즉 bright[1] 이 걸렸다는 것 자체가 이미 45mm 이상 밀렸다는
     뜻이고, 이건 직선에서 나올 수 없는 신호다. 바깥 센서 하나(1000)로 진입을
     판정하면 직선 스침과 구별이 안 되지만, 1100 은 그 문제가 없다.

   ★ 해제를 0000 이 아니라 반대쪽 바깥(0001)으로 잡는 이유
     우회전 중 센서는 1100 -> 0000 -> 0001 순서로 지나간다. 0000 에서 풀면
     코너 중간에 조향이 중립으로 돌아가 다시 밀리고, 그러면 또 1100 이 되는
     진동에 빠진다([:202] 래치 주석의 그 현상). 0000 을 통과해서 반대쪽 경계선에
     닿을 때까지 최대 조향을 유지해야 90도 코너를 돌아 나온다.
     즉 이 유지는 '의도적인 오버슈트'다.

   ★ 그래서 타임아웃이 선택이 아니라 필수다
     완만한 코너에서는 0001 에 도달하기 전에 이미 코스를 벗어나 있을 수 있다.
     THOLD_MAX_MS 는 90도를 도는 데 걸리는 실제 시간(2 키 원 주행 테스트로 측정)의
     1.5~2배로 잡는다. 아래 값은 아직 추측이다.
     ※ 해제 사유를 시리얼에 찍는다. '타임아웃' 해제가 잦으면 값이 아니라
       로직이 잘못된 것이므로, 값을 늘리지 말고 원인을 볼 것.                    */
bool THOLD_ON      = true;   // m 키로 토글 (A/B 비교용)
#define THOLD_IN_MS   20     // 진입 패턴이 이만큼 지속돼야 발동 (노이즈 배제)
int  THOLD_MAX_MS  = 4000;   // 안전장치 : 이 시간을 넘으면 강제 해제 (u/U 키)
                             //  후진 셔플을 몇 번 하려면 넉넉해야 한다

/* --- 후진 셔플 (3점 회전) ----------------------------------------------------
   조향각이 물리적으로 부족해서 한 번에 못 도는 코너를 '전진 - 후진 - 전진' 으로
   나눠서 돈다. 안쪽 뒷바퀴를 역회전시켜 억지로 비트는 방식(스키드)보다 타이어와
   모터에 부담이 적고, 저속에서 확실하다.

   ★ 후진할 때는 조향을 반대로 꺾는다
       회전율 = (속도 / 휠베이스) x tan(조향각)
       전진 + 좌조향  ->  좌회전
       후진 + 좌조향  ->  우회전   (돌린 것을 되돌린다)
       후진 + 우조향  ->  좌회전   <- 이것을 쓴다
     후진 중에도 같은 방향으로 회전이 계속 쌓인다. 기존 복구 로직은 후진할 때
     조향을 중립에 뒀는데, 그러면 회전이 전혀 쌓이지 않는다.

   ★ 후진 전환 신호
     앞 센서 4개가 모두 흰색 = 센서 바가 도로를 벗어남. 규정상 바퀴 하나가
     나가는 것은 허용이므로 이것을 '이탈'이 아니라 '더 못 파고든다'는 신호로 쓴다.
     그래서 유지 중에는 이탈 판정(enterRecover)을 걸지 않는다.               */
#define SHUF_TRIG_MS  150    // 앞이 도로를 벗어난 상태가 이만큼 지속되면 후진
int  SHUF_REV_MS   = 350;    // 한 번 후진하는 시간
int  SHUF_REV_DUTY =  90;    // 후진 출력 (좌우 배율은 그대로 적용된다)
int  V_TURN        = 90;     // 유지 중 속도 상한 (j/J 키)

/* 유지 중 좌우 바퀴 출력 (요구사항 2-5 : "안쪽은 아주 작은 속도 또는 멈춤,
   바깥은 큰 힘으로")
   유지 중에는 driveRear() 의 비례 차동 계산을 건너뛰고 이 두 값을 그대로 쓴다.

   ★ 왜 DIFF_GAIN / INNER_MIN_FWD 를 안 건드리는가
     그 둘은 전역이라 일반 코너링까지 같이 바뀐다. 일반 코너링은 이미 검증된
     동작이라 그대로 두고, 급조향 구간만 분리해서 실험할 수 있게 값을 따로 뒀다.

   ★ 참고 - 기존 계산으로는 안쪽이 90 밑으로 못 내려갔다
       d      = v x DIFF_GAIN x |f| x 0.5 = 90 x 0.5 x 1.0 x 0.5 = 22
       inner  = max(90 - 22, INNER_MIN_FWD 90)                    = 90
     바닥값(INNER_MIN_FWD)이 아니라 차동폭(d=22)이 한계였다. 그래서 바닥값만
     낮춰서는 68까지밖에 안 내려간다. 직접 지정으로 그 제약을 없앤다.

   ★ 주의 - 좌우 모터 배율이 뒤에 곱해진다
     안쪽 60 이면 실제 PWM 은 우회전 시 60 x 0.80 = 48, 좌회전 시 60 x 1.20 = 72.
     실효 속도는 둘 다 60 이라 의도대로지만, 오른쪽 모터에 48 이 들어간다.
     [:242] 의 "한쪽을 제동하면 노면 저항으로 차가 못 나간다" 가 여기서 나올 수
     있다. 우회전에서 먼저 멈칫하면 TURN_INNER_R 을 올릴 것.

   ※ V_TURN 은 유지 중 base 를 누르지만, 실제 바퀴 출력은 아래 두 값이 정한다.  */
/* ★ 이 네 값은 '최종 PWM' 이다 - 좌우 배율(MOTOR_GAIN_L/R)이 곱해지지 않는다
     유지 중에는 바퀴별 목표를 직접 지정하는데, 거기에 배율을 또 곱하면 값이
     뒤틀린다. 실제로 배율 1.75/0.70 일 때 이런 일이 벌어졌다 :
         명령  안쪽 30 / 바깥 100
         우회전 -> 바깥(좌) 175 / 안쪽(우)  21   (차동 정상)
         좌회전 -> 안쪽(좌)  52 / 바깥(우)  70   (차동이 거의 사라짐)
     배율을 더 올리면 좌회전은 안쪽이 바깥보다 빨라져 회전을 방해하기까지 한다.
     직진용 배율과 회전용 목표가 서로를 망치지 않도록 여기서는 배율을 건너뛴다.

   ★ 방향별로 나누는 이유
     배율을 건너뛰면 좌우 모터 성능 차이는 값 자체에 녹여 넣어야 한다.
     왼쪽이 약하므로 같은 PWM 이라도 실제 속도가 다르다. 그래서 우회전용과
     좌회전용을 따로 둔다.

   조절 : o 키로 편집할 방향을 고르고, e/E(안쪽) r/R(바깥) 로 5씩 움직인다.  */
int  TURN_INNER_R  =  15;    // 우회전 안쪽 = 우측 바퀴
int  TURN_OUTER_R  = 140;    // 우회전 바깥 = 좌측 바퀴 (약한 모터라 값이 크다)
int  TURN_INNER_L  =  20;    // 좌회전 안쪽 = 좌측 바퀴
int  TURN_OUTER_L  = 110;    // 좌회전 바깥 = 우측 바퀴
bool turnEditL     = false;  // o 키 : false = 우회전 편집, true = 좌회전 편집
/* V_TURN 을 따로 두는 이유 : 유지 중 0000 구간에서는 error 가 0 이라 errLP 가
   τ약 417ms 로 떨어진다. 그러면 최대 조향으로 꺾은 채 속도가 다시 올라간다.
   지금 상수 조합에서는 cornerUntil(진입 시 +1800ms)이 살아 있어 vTop 이 95 로
   눌리므로 우연히 문제가 안 되지만, CORNER_HOLD_MS 를 줄이거나 유지가 길어지면
   곧바로 드러난다. 상수 조합에 기대지 말고 유지 중에는 명시적으로 누른다.      */

/* --- 뒷바퀴 차동 보조 -------------------------------------------------------
   조향량에 비례해 바깥 바퀴는 올리고 안쪽 바퀴는 내려 회두 모멘트를 만든다.
       바깥 = v + v*DIFF_GAIN*|조향비율|/2
       안쪽 = v - v*DIFF_GAIN*|조향비율|/2   (단, INNER_MIN_FWD 이상 유지)

   ※ 이 트랙에서는 뒷바퀴 둘 다 전진해야 차가 움직인다(노면 저항이 큼).
     한쪽을 제동하거나 역회전시키면 차가 아예 못 나간다 — 실측으로 확인됨.
     그래서 안쪽만 깎는 대신 바깥을 같이 올려서, 총 추진력을 유지하면서
     좌우 속도차만 만든다. 양쪽 다 전진하므로 트랙에서 정상 주행한다.

   코너에서 밖으로 밀리면 올리고, 안쪽으로 파고들면 내릴 것. (F / f 키)        */
float DIFF_GAIN = 0.5f;
#define DIFF_MAX      1.0f
#define INNER_MIN_FWD  90   // 안쪽 바퀴 최소 PWM (명령 속도가 더 낮으면 그쪽을 따름)

/* 바깥 보상 비율 -------------------------------------------------------------
   안쪽이 INNER_MIN_FWD 바닥에 눌려서 'v-d'만큼 못 내려가면, 그 부족분을 바깥이
   얼마나 보상할지 정하는 비율. 0.0 = 전혀 보상 안 함(평균속도가 항상 v로 고정,
   회두력은 최소) / 1.0 = 부족분을 바깥이 전부 보상(회두력은 최대지만, 급코너에서
   평균속도가 v를 넘어 튀어서 밖으로 밀려나갈 수 있음 - 실측 V_MIN 100 /
   INNER_MIN_FWD 90 기준 최대 +20 까지 튐).
   전체 속도(v)를 더 낮추는 방식으로는 이 트레이드오프를 못 피한다 — v를 낮추면
   floorV와의 여유폭(v-floorV)이 같이 줄어 회두력이 먼저 사라지고, v가
   INNER_MIN_FWD 밑으로 내려가면 안쪽도 못 버티고 코너 중간에 멈춘다(V_MIN을
   100으로 올린 이유). 그래서 v는 그대로 두고 이 비율로만 조절한다.
   유턴급 코너를 못 돌면 올리고, 코너에서 자꾸 밖으로 튕기면 내릴 것. (B / b 키) */
float OUTER_BOOST = 0.5f;
#define OUTER_BOOST_MAX 1.0f

/* --- 센서 가중치 -----------------------------------------------------------
   바깥(IR1/IR4)은 경계선에서 5mm, 안쪽(IR2/IR3)은 45mm 떨어져 있다.
   안쪽이 반응했다면 훨씬 심각하므로 가중치가 크다.                          */
#define W_OUT  1.0f      // IR1, IR4
#define W_IN   1.5f      // IR2, IR3

/* --- 모터 데드존 -----------------------------------------------------------
   Motor_Check 계단식 실측 결과, 양쪽 동시 구동에서는 아주 낮은 PWM 에서도
   차가 움직였다. (한쪽 모터만으로는 PWM 150 에서도 못 움직였는데, 그건
   정지한 반대쪽 바퀴까지 끌어야 하는 전혀 다른 부하 조건이었다.)

   그래서 데드존 보정을 0 으로 두어 명령값이 그대로 PWM 으로 나가게 한다.
   보정을 60 으로 두면 명령 0~255 가 PWM 60~255 로 압축되어, 속도를 낮춰도
   실제로는 거의 안 줄어든다. 세션 내내 '감속이 체감되지 않던' 원인이었다.   */
#define PWM_DEADZONE_L  0
#define PWM_DEADZONE_R  0

/* --- 좌우 모터 밸런스 -------------------------------------------------------
   같은 PWM 을 줘도 좌우 모터의 실제 속도가 다르면 차가 한쪽으로 휜다.
   (실측 : 왼쪽 모터가 느려서 직진 시 왼쪽으로 붙었다.)

   ★ 왜 조향 트림(steerCenter)으로 덮지 않는가
     (1) 모터 불균형이 만드는 요 모멘트는 출력에 비례하는데 조향 트림은 고정값이다.
         V_MIN 90 에서 맞추면 V_MAX 120 에서 모자라고, 정지선 근처 저속에서는
         과보정된다. 한 속도에서만 맞는 보정이다.
     (2) driveRear() 의 차동 계산은 좌우 대칭을 가정하고 inner/outer 를 만든다.
         조향 트림은 직선만 가려줄 뿐, 좌회전과 우회전의 회두력이 서로 달라지는
         문제는 그대로 남는다. 급조향 유지도 좌우 비대칭으로 동작하게 된다.
     그래서 가장 낮은 층(driveL/driveR)에서 잡는다. 그러면 그 위의 모든 로직이
     '좌우 대칭인 차'를 다루게 되어 설계한 대로 동작한다.

   ★ 덧셈(오프셋)이 아니라 곱셈(비율)으로 보정하는 이유
         왼쪽 = v x (1 + k)
         오른쪽 = v x (1 - k)
     모터의 성능 차이는 보통 '몇 PWM 차이'가 아니라 '몇 % 차이'다. 고정값으로
     +20 / -20 을 주면 v=100 에서는 맞아도 v=200 에서는 보정이 절반으로 묽어진다.
     비율로 주면 어느 속도에서든 같은 비로 유지된다.
       v 100 -> 왼 120 / 오  80      v 200 -> 왼 240 / 오 160   (k = 0.20)
     ※ 이 차의 실제 운전 범위는 85~135 로 좁아서 두 방식의 체감 차이는 크지 않다.
       그래도 비율 쪽이 견고하고, 나중에 V_MAX 를 올리거나 내려도 보정을 다시
       잡을 필요가 없다.

   ★ 좌우를 독립된 배율로 둔다 (대칭으로 묶지 않는다)
     한때 (1+k) / (1-k) 로 묶어서 평균을 보존했지만, 왼쪽을 더 키우려면 오른쪽이
     반드시 같은 만큼 내려가는 게 문제였다. k=0.45 면 오른쪽이 0.55x 인데,
     V_MIN 90 에서 실제 PWM 이 49 라 모터가 부하를 이기고 돌기 어렵다.
     왼쪽 보정을 키울수록 오른쪽이 먼저 죽어버린다.

     그래서 두 배율을 따로 둔다. 예를 들어 왼 1.7 / 오 0.9 처럼, 오른쪽을 살려둔 채
     왼쪽만 크게 올릴 수 있다.

   ★ 평균이 1.0 이 아니어도 된다 - 다만 알고 쓸 것
     왼 1.7 / 오 0.7 이면 평균이 x1.2 라 차가 20% 빨라진다. V_MAX 120 이 실제로는
     평균 144 가 되는 셈이라 표시값과 체감이 어긋난다. 나쁜 건 아니고, ? 출력에
     실제 평균 배율을 같이 찍어두었으니 확인하면서 쓰면 된다.
     평균을 그대로 두고 싶으면 두 배율의 합이 2.0 이 되게 잡는다 (예: 1.3 / 0.7).

   ★ PWM 천장 주의
     배율을 곱한 뒤 255 를 넘으면 잘린다. 잘리는 순간 의도한 좌우 비율이 조용히
     무너진다. V_MAX x 배율이 255 를 넘으면 ? 출력에 경고가 뜬다.

   ★ 조절
     Z / z  왼쪽 배율 +- 0.02      A / a  오른쪽 배율 +- 0.02
     둘 다 NVS 에 자동 저장된다.

   ※ 소프트웨어로 덮기 전에 확인할 것 - 좌우 모터를 서로 바꿔 꽂았을 때 증상이
     반대로 뒤집히면 모터/기어박스 문제가 맞다. 그대로 왼쪽이 느리면 드라이버
     채널이나 배선 쪽이므로 하드웨어를 고치는 편이 낫다. 접촉 불량이면 주행 중에
     보정량 자체가 변한다.                                                     */
float MOTOR_GAIN_L = 1.75f;     // 왼쪽 배율 (Z/z 키). 실측 : 왼쪽 모터가 약함
float MOTOR_GAIN_R = 0.70f;     // 오른쪽 배율 (A/a 키)
#define MOTOR_GAIN_MAX 2.0f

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
/* --- 정지 시퀀스 (규정) ------------------------------------------------------
   1. 정지선 감지   2. 정지   3. LED 1.5초 (ON0.5 -> OFF0.5 -> ON0.5 -> OFF)   4. 출발

   ★ LED 는 '정차가 끝난 뒤'에 켜져야 한다
     속도가 줄면서 켜지는 것은 규정상 인정되지 않는다. 그래서 감속 구간(phase 0)이
     끝나야 LED 시퀀스가 시작되도록 단계를 나눴다. 상태(ST_STOPLINE)로 LED 를 켜면
     브레이크가 걸리는 그 순간 같이 켜지므로, stopLed 플래그로 따로 제어한다.

   ★ 중립으로 서지 않는다
     예전에는 BRAKE_MS 뒤 motorsOff() 로 풀어서 1초 내내 중립 코스팅이었다.
     지금은 정지 유지 구간 내내 motorsBrake() 를 계속 건다.

   ★ BRAKE_MS 는 실측으로 맞출 것
     이 시간 안에 완전히 서지 못하면 '움직이는 중에 LED 가 켜지는' 상황이 된다.
     정지선 진입 속도가 95~120 이라 80ms 로 부족할 수 있다. q / Q 키로 조절한다. */
int  BRAKE_MS   =   80;     // 감속 구간 (q/Q 키). 이 시간이 지나면 정차로 간주
#define LED_STEP   500      // LED 점멸 단위. ON500 -> OFF500 -> ON500 = 1.5초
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
float    nrm[4];
bool     bright[4];
float    error = 0, prevError = 0;
float    integ = 0;
float    errLP = 0;
float    dErrF = 0;              // 저역통과한 미분 (노이즈 스파이크 제거)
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
int      tholdDir       = 0;   // 큰 조향 유지 : 0 없음, +1 우, -1 좌
uint32_t tholdSince     = 0;   // 진입 패턴(1100/0011) 지속 시작 시각
uint32_t tholdStart     = 0;   // 유지 시작 시각 (경과 표시 / 타임아웃)
bool     tholdRev       = false; // 셔플 : true 면 후진 단계
uint32_t tholdRevEnd    = 0;     // 후진 종료 시각
uint32_t tholdOffSince  = 0;     // 앞이 도로를 벗어난 시각
bool     stoplineArmed    = true;   // 재출발 후 그 선을 벗어나야 다시 무장된다
uint32_t innerBrightSince = 0;
uint32_t allBrightSince   = 0;
uint32_t lockoutUntil     = 0;
uint32_t resumeDeadline   = 0;
float    errBeforeBright  = 0;

uint32_t stopPhaseEnd = 0;
int      stopPhase    = 0;
bool     rawPwm       = false;   // true 면 driveL/R 이 좌우 배율을 건너뛴다 (유지 구간 전용)
bool     stopLed      = false;   // 정지 중 LED 점멸 상태 (상태값이 아니라 시퀀스가 정한다)
int      stopCount    = 0;       // 전원 ON 이후 통과한 정지선 번호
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

/* ------------------------------ 조향 ------------------------------------
   조향 명령이 최종적으로 통과하는 유일한 출구다. PID, 급조향 유지, 조향 래치,
   복구 탐색, 원 주행 - 어디서 정해진 값이든 전부 여기로 들어온다.
   그래서 안전 클램프도 여기 한 곳에만 두면 된다 (아래 2단계).
   각도를 어디서 고쳐야 하는지는 파일 상단 '조향 서보' 항목의 (1)~(5) 참고.

   rel : 중립 기준 상대 us.  + 우회전 / - 좌회전  (0 이면 직진)               */
void steerRel(int rel) {
  // 1단계 : 우리가 쓰기로 한 범위로 자른다
  rel = constrain(rel, -STEER_MAX, STEER_MAX);
  // 2단계 : 중립 트림을 더한 뒤 서보의 기계 한계로 자른다.
  // 트림(steerCenter)이 치우쳐 있으면 한쪽은 STEER_MAX 만큼 못 꺾일 수 있다.
  int us = constrain(steerCenter + rel, STEER_MECH_L, STEER_MECH_R);
  // us(펄스폭) -> 16bit 듀티. 서보 주기가 20000us 이므로 us/20000 을 65536 에 비례시킨다.
  pwmW(PIN_STEER, CH_SV, (uint32_t)((float)us * 65536.0f / 20000.0f + 0.5f));
  lastSteer = rel;   // 다음 주기에 '직전 조향 유지'가 필요한 곳들이 이 값을 쓴다
}

/* ------------------------------ 구동 ------------------------------------
   ★ 좌우 모터 배율 (MOTOR_GAIN_L / MOTOR_GAIN_R) - 파일 상단 선언부 주석 참고
     같은 PWM 을 줘도 실제 속도가 다른 것을 여기서 보정한다. 차동(driveRear)이
     다 계산된 뒤 실제 PWM 을 쓰기 직전에 걸리므로, 상위 로직은 전부
     '좌우 대칭인 차'를 다루게 된다.
   v > 0 전진, v < 0 후진, 0 정지                                            */
void driveL(int v) {
  int d = abs(v);
  if (d > 0) {
    d = map(d, 1, PWM_MAX, PWM_DEADZONE_L, PWM_MAX);   // 데드존 보정
    if (!rawPwm) d = (int)(d * MOTOR_GAIN_L + 0.5f);    // 밸런스 : 왼쪽 배율
  }
  d = constrain(d, 0, PWM_MAX);
  pwmW(PIN_L_IN1, CH_L1, v < 0 ? d : 0);
  pwmW(PIN_L_IN2, CH_L2, v > 0 ? d : 0);
}
void driveR(int v) {
  int d = abs(v);
  if (d > 0) {
    d = map(d, 1, PWM_MAX, PWM_DEADZONE_R, PWM_MAX);
    if (!rawPwm) d = (int)(d * MOTOR_GAIN_R + 0.5f);    // 밸런스 : 오른쪽 배율
  }
  d = constrain(d, 0, PWM_MAX);
  pwmW(PIN_R_IN1, CH_R1, v < 0 ? d : 0);
  pwmW(PIN_R_IN2, CH_R2, v > 0 ? d : 0);
}

// 좌우 뒷바퀴 구동. 바깥은 올리고 안쪽은 내려 회두 모멘트를 만든다.
// 안쪽도 반드시 전진을 유지한다 (이 트랙은 양쪽 다 밀어야 차가 움직임).
void driveRear(int v, int steerRelUs) {
  int inner, outer;

  // ---- 급조향 유지 중 : 비례 차동을 건너뛰고 방향별로 직접 지정 ----
  // 일반 코너링(DIFF_GAIN / INNER_MIN_FWD)은 검증된 그대로 두기 위해 분리했다.
  // tholdDir 은 ST_RUN 밖으로 나갈 때 반드시 0 으로 지워진다 (복구/원주행 오적용 방지).
  if (tholdDir != 0) {
    if (tholdRev) {                    // 셔플 후진 : 양 바퀴 뒤로 (배율은 적용)
      driveL(-SHUF_REV_DUTY); driveR(-SHUF_REV_DUTY);
      return;
    }
    // 방향별 최종 PWM 을 그대로 내보낸다. rawPwm 으로 좌우 배율을 건너뛴다.
    rawPwm = true;
    if (tholdDir > 0) { driveL(TURN_OUTER_R); driveR(TURN_INNER_R); }  // 우회전
    else              { driveL(TURN_INNER_L); driveR(TURN_OUTER_L); }  // 좌회전
    rawPwm = false;
    return;
  }
  {
    float f    = (float)steerRelUs / (float)STEER_MAX;      // -1 ~ +1
    float gain = min(DIFF_GAIN, DIFF_MAX);
    int   d    = (int)(v * gain * fabs(f) * 0.5f);          // 절반씩 나눠 적용 (전체 차동폭)

    // 안쪽 : 회두력 확보가 목적이라 바닥값(INNER_MIN_FWD)까지는 확실히 낮춘다.
    int   floorV = min(INNER_MIN_FWD, v);
    inner = max(v - d, floorV);

    // 바깥 : 안쪽이 바닥에 눌려 못 내려간 부족분(shortfall)을 OUTER_BOOST 비율만큼만
    // 보상한다. 전부 보상하면(비율 1.0) 평균속도가 v를 넘어 급코너에서 오히려
    // 가속되고, 전혀 보상 안 하면(0.0) 회두력이 v-floorV로 제한된다. (위 OUTER_BOOST
    // 주석 참고 — v를 낮추는 방식으로는 이 트레이드오프를 못 피한다.)
    int   shortfall = max(0, floorV - (v - d));
    outer = min(PWM_MAX, v + d - shortfall + (int)(shortfall * OUTER_BOOST));
  }

  if (steerRelUs > 0) { driveL(outer); driveR(inner); }   // 우회전 -> 우측이 안쪽
  else                { driveL(inner); driveR(outer); }   // 좌회전 -> 좌측이 안쪽
}

void motorsOff() { driveL(0); driveR(0); }

// H브리지 양쪽 HIGH = 단락 브레이크. 관성 제거용.
void motorsBrake() {
  pwmW(PIN_L_IN1, CH_L1, PWM_MAX); pwmW(PIN_L_IN2, CH_L2, PWM_MAX);
  pwmW(PIN_R_IN1, CH_R1, PWM_MAX); pwmW(PIN_R_IN2, CH_R2, PWM_MAX);
}

// 제어 이력 초기화 (출발 / 정지선 재출발 / 복구 완료 시)
void resetControl() {
  prevError = 0; integ = 0; errLP = 0;
  latchDir = 0; latchHighSince = 0; latchLowSince = 0;
  tholdDir = 0; tholdSince = 0; tholdStart = 0;
  tholdRev = false; tholdOffSince = 0;
  for (int i = 0; i < CHIC_N; i++) flipTimes[i] = 0;
  flipIdx = 0; prevSign = 0; chicane = false; chicUntil = 0; cornerUntil = 0; dErrF = 0;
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

/* ---- 회전 2단계 패턴 판정 (좌우 대칭, 전부 '정확히 그 패턴') ----
   dir : +1 우회전, -1 좌회전                                                  */

// 진입 : 같은 쪽 바깥+안쪽만 밝음.  1 1 0 0 = 우 / 0 0 1 1 = 좌
int turnEntryDir() {
  if ( bright[0] &&  bright[1] && !bright[2] && !bright[3]) return +1;
  if (!bright[0] && !bright[1] &&  bright[2] &&  bright[3]) return -1;
  return 0;
}
// 해제 : 반대쪽 바깥 하나만 밝음.  우 -> 0 0 0 1 / 좌 -> 1 0 0 0
// 요구사항대로 '정확히' 이 패턴일 때만 해제한다. 0011 이나 0111 로 건너뛰면
// 해제되지 않고 THOLD_MAX_MS 타임아웃으로 빠진다 - 그래서 해제 사유를 로그로 남긴다.
bool turnExitPattern(int dir) {
  if (dir > 0) return !bright[0] && !bright[1] && !bright[2] &&  bright[3];   // 0 0 0 1
  if (dir < 0) return  bright[0] && !bright[1] && !bright[2] && !bright[3];   // 1 0 0 0
  return false;
}
// 무시 : 진입 쪽 3개가 밝음.  우 -> 1 1 1 0 / 좌 -> 0 1 1 1
// 이 패턴은 innerBright() 를 만족해서 정지선 분기로 새어 들어간다. 유지 중에는
// 그 분기를 건너뛰어 '무시하고 계속 회전'이 되게 한다.
bool turnIgnorePattern(int dir) {
  if (dir > 0) return  bright[0] && bright[1] && bright[2] && !bright[3];     // 1 1 1 0
  if (dir < 0) return !bright[0] && bright[1] && bright[2] &&  bright[3];     // 0 1 1 1
  return false;
}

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

  if (AUTOSTART_MS > 0) {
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

  if (autostartAt && millis() >= autostartAt) { autostartAt = 0; start(); }

  // 고정 주기 제어 루프 (논블로킹)
  uint32_t lag = (uint32_t)(micros() - tLoop);
  if (lag < DT_US) return;
  tLoop = (lag > DT_US * 3) ? micros() : tLoop + DT_US;   // 크게 밀리면 재동기화

  readSensors();
  computeError();

  switch (state) {
    case ST_IDLE:     motorsOff(); steerRel(0); break;
    case ST_RUN:      runDrive();               break;
    case ST_STOPLINE: runStopline();            break;
    case ST_RECOVER:  runRecover();             break;
    case ST_CIRCLE:   runCircle();              break;
  }

  logSample();

  /* ---- LED : 정지 시퀀스 전용 ----------------------------------------------
     주행 중에는 항상 꺼둔다. 예전에는 ST_RUN 이면 LED1, ST_RECOVER 면 LED2 를
     켜서 상태 표시로 썼는데, 심사에서 '정지 신호 LED' 와 헷갈릴 수 있다.
     지금은 정지 시퀀스(stopLed)만 LED 를 쓴다.
     ※ 출발 카운트다운 점멸은 남겨 두었다. 차가 곧 움직인다는 경고라 안전상
       필요하고, 아직 주행 전이라 정지 신호와 혼동될 여지도 없다.            */
  if (autostartAt) {                          // 카운트다운 중: 양쪽 LED 점멸
    bool b = (millis() / 150) % 2;
    digitalWrite(PIN_LED1, b);
    digitalWrite(PIN_LED2, b);
  } else if (state == ST_STOPLINE) {
    // 상태가 아니라 시퀀스가 LED 를 정한다. 상태로 켜면 브레이크가 걸리는 순간
    // = 아직 감속 중에 켜져서 규정 위반이 된다.
    digitalWrite(PIN_LED1, stopLed);
    digitalWrite(PIN_LED2, stopLed);
  } else {                                    // 주행 / 복구 / 대기 - 전부 소등
    digitalWrite(PIN_LED1, LOW);
    digitalWrite(PIN_LED2, LOW);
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
    // 유지 중에는 이탈로 보지 않는다. 앞 센서가 도로를 벗어난 것은 '더 못
    // 파고든다'는 신호이고, 아래 셔플이 후진으로 처리한다. (바퀴 하나가
    // 나가는 것은 규정상 허용이라 여기서 복구를 걸면 오히려 손해다)
    if (tholdDir == 0 && now - allBrightSince >= OFFTRACK_MS) { enterRecover(); return; }
  } else {
    allBrightSince = 0;
  }

  // ---- 정지선 감지 : 안쪽 쌍(IR2/IR3) 동시 밝음이 게이트 ----
  // 단, 큰 조향 유지 중의 1110 / 0111 은 규정상 '무시'다. 코너를 도는 중에 안쪽
  // 센서가 스치는 것이지 정지선이 아니다. 이 두 패턴만 예외로 두고, 0110 이나
  // 1111 같은 진짜 정지선 신호는 유지 중에도 그대로 검사한다 (정지선을 놓치면 안 됨).
  bool turnIgnore = (tholdDir != 0) && turnIgnorePattern(tholdDir);
  if (innerBright() && !turnIgnore) {
    if (innerBrightSince == 0) {
      innerBrightSince = now;
      errBeforeBright  = prevError;
    }
    if (stoplineArmed && now - innerBrightSince >= CONFIRM_MS &&
        innerSkew() <= SKEW_MS && fabs(errBeforeBright) < 0.45f &&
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

  // ---- 큰 조향 유지 상태 갱신 (회전 2단계, 위 THOLD_ON 주석 참고) ----
  // 여기서는 상태만 갱신한다. 실제 조향/속도 덮어쓰기는 아래에서 한다.
  if (THOLD_ON) {
    if (tholdDir == 0) {
      int det = turnEntryDir();                       // 1100 / 0011
      if (det != 0) {
        if (tholdSince == 0) tholdSince = now;
        else if (now - tholdSince >= THOLD_IN_MS) {
          tholdDir   = det;
          tholdStart = now;
          tholdSince = 0;
          tholdRev   = false; tholdOffSince = 0;   // 셔플은 전진부터
          integ      = 0.0f;    // 진입 전 적분이 반대로 밀지 않게 비우고 시작
          Serial.printf(">> 회전 유지 진입 (%s)\n", det > 0 ? "우" : "좌");
        }
      } else {
        tholdSince = 0;
      }
    } else {
      /* ---- 후진 셔플 : 전진 <-> 후진 전환 (위 SHUF_TRIG_MS 주석 참고) ---- */
      if (tholdRev) {
        if (now >= tholdRevEnd) {                     // 후진 끝 -> 다시 파고든다
          tholdRev = false; tholdOffSince = 0;
          Serial.println(F("   셔플 : 후진 끝, 다시 전진"));
        }
      } else if (allBright()) {                       // 앞이 도로를 벗어남
        if (tholdOffSince == 0) tholdOffSince = now;
        else if (now - tholdOffSince >= SHUF_TRIG_MS) {
          tholdRev    = true;
          tholdRevEnd = now + SHUF_REV_MS;
          Serial.println(F("   셔플 : 더 못 파고듦 -> 반대 조향으로 후진"));
        }
      } else {
        tholdOffSince = 0;
      }

      int opp = turnEntryDir();
      // 해제 판정은 전진 중에만 한다 (후진 중 스치는 패턴은 완료가 아니다)
      if (!tholdRev && turnExitPattern(tholdDir)) {    // (1) 정확히 0001 / 1000
        Serial.printf(">> 회전 유지 해제 (%s 완료, %lums)\n",
                      tholdDir > 0 ? "우" : "좌", (unsigned long)(now - tholdStart));
        tholdDir = 0; integ = 0.0f;
      } else if (opp != 0 && opp != tholdDir) {       // (2) 반대 진입 패턴 - 연속 코너
        Serial.printf(">> 회전 유지 전환 (%s -> %s)\n",
                      tholdDir > 0 ? "우" : "좌", opp > 0 ? "우" : "좌");
        tholdDir = opp; tholdStart = now; integ = 0.0f;
        tholdRev = false; tholdOffSince = 0;
      } else if (now - tholdStart >= (uint32_t)THOLD_MAX_MS) {   // (3) 타임아웃
        Serial.printf("!! 회전 유지 해제 (타임아웃 %dms) - 0001 을 못 봄\n",
                      THOLD_MAX_MS);
        tholdDir = 0; integ = 0.0f;
      }
    }
  } else {
    tholdDir = 0; tholdSince = 0;
  }

  // ---- PID -> 조향 us ----
  float dErr = error - prevError;
  dErrF = dErrF * (1.0f - DERR_LP) + dErr * DERR_LP;   // 노이즈 스파이크 제거

  // 오차 부호가 뒤집혔다 = 연속 코너의 방향 전환. 이전 굽이에서 상한까지 쌓인
  // 적분이 새 방향 조향을 방해한다(계산상 0.375초 동안 반대로 밀어냄).
  // 전환 순간 즉시 해제해서 반대 조향이 곧바로 최대로 걸리게 한다.
  if (error * prevError < 0.0f) integ = 0.0f;

  integ *= I_LEAK;
  // 유지 중에는 조향이 고정값으로 덮어써지므로 적분을 멈춘다. 계속 쌓으면
  // 해제 순간 KI*I_MAX = 66us 가 한꺼번에 튀어나온다. 누설은 그대로 둔다.
  if (tholdDir == 0 && fabs(error) > I_BAND) integ += error * I_RATE / LOOP_HZ;
  integ = constrain(integ, -I_MAX, I_MAX);

  // 비례항을 누진적으로 (위 K_PROG 주석 참고)
  float steerP = KP * error * (1.0f + K_PROG * fabs(error));

  int steer = (int)(steerP + KD * dErrF * 10.0f + KI * integ);

  // 급코너나 분기점에서는 좌우 바깥 센서가 동시에 밝아질 수 있다. 그러면
  // 가중합이 서로 상쇄되어 error 가 0 이 되고 조향이 풀려 코너를 벗어난다.
  // 안쪽 센서가 둘 다 어두운(=정지선이 아닌) 이 상황에서는 직전 조향을 유지한다.
  if (bright[0] && bright[3] && !bright[1] && !bright[2]) steer = lastSteer;

  // ---- 큰 조향 유지 출력 : 해제 패턴까지 조향을 고정 ----
  // 각도는 STEER_TURN(기본 = STEER_MAX, h/H 키). 과회전하면 이 값만 낮추면 된다.
  // 후진 단계에서는 조향을 반대로 건다. 후진 + 반대 조향이라야 회전이 같은
  // 방향으로 계속 쌓인다 (위 SHUF_TRIG_MS 주석의 회전율 식 참고).
  if (tholdDir != 0) steer = (tholdRev ? -tholdDir : tholdDir) * STEER_TURN;

  // ---- 조향 래치 (위 LATCH_IN 주석 참고) ----
  // 유지 중에는 건너뛴다. 둘 다 켜져 있으면 래치가 나중에 덮어써서
  // 해제 시점이 규정(0001)이 아니라 래치 기준(|error|<0.15)이 되어버린다.
  if (LATCH_ON && tholdDir == 0) {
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
  if (now < cornerUntil) vTop = min(vTop, V_CORNER); // 코너 직후 - 경계 태세
  if (chicane)           vTop = min(vTop, V_CHICANE);// 연속 코너 - 더 낮게
  if (tholdDir != 0)     vTop = min(vTop, V_TURN);   // 유지 중 - 0000 구간 가속 방지
  int vFloor = min(V_MIN, vTop);                     // 상한이 V_MIN 보다 낮을 수 있다
  int base = constrain(vTop - (int)(K_SLOW * slowSig), vFloor, vTop);
  lastBase = base;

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
  stopLed      = false;        // 감속 중에는 반드시 꺼진 상태
  stopPhaseEnd = millis() + BRAKE_MS;
  stopCount++;
  steerRel(0);                 // 정지선은 도로에 수직 -> 직진으로 서는 게 맞다
  motorsBrake();
  Serial.printf(">> 정지선 %d번 감지 - 브레이크\n", stopCount);
}

void runStopline() {
  uint32_t now = millis();

  // 정지 유지 구간 내내 제동을 건다. 중립(motorsOff)으로 서면 규정 위반이다.
  motorsBrake();

  if (now < stopPhaseEnd) return;

  switch (stopPhase) {
    case 0:                        // 감속 완료 = 이 시점부터 정차 상태로 본다
      stopLed      = true;         // LED 는 반드시 여기서부터만 켜진다
      stopPhase    = 1;
      stopPhaseEnd = now + LED_STEP;
      Serial.println(F(">> 정차 완료 - LED 시퀀스 시작 (ON)"));
      break;

    case 1:
      stopLed      = false;
      stopPhase    = 2;
      stopPhaseEnd = now + LED_STEP;
      break;

    case 2:
      stopLed      = true;
      stopPhase    = 3;
      stopPhaseEnd = now + LED_STEP;
      break;

    case 3:                        // LED 1.5초 종료 -> 소등하고 출발
      stopLed          = false;
      stopPhase        = 4;
      lockoutUntil     = now + LOCKOUT_MS;   // 채터링 방지용 최소 시간
      stoplineArmed    = false;              // 이 선을 벗어나야 다시 무장된다
      resumeDeadline   = now + RESUME_CHK;
      innerBrightSince = 0;
      allBrightSince   = 0;
      resetControl();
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
  /* ★ 순서 주의 : 반드시 먼저 멈춘 뒤에 로그를 저장한다.
     saveLog() 는 링버퍼 2400바이트를 플래시(NVS)에 쓰느라 수십 ms 동안 loop 를
     통째로 막는다. 그런데 모터 PWM 은 LEDC 하드웨어가 따로 출력하고 있어서,
     CPU 가 멈춰 있어도 직전에 써둔 듀티를 계속 내보낸다.
     이탈 감지는 runDrive() 앞쪽에서 곧바로 return 하므로 '직전 듀티'는 정상
     전진값이다. 즉 예전 순서(저장 -> 상태변경)로는 이미 코스를 벗어난 상태에서
     수십 ms 를 더 전진했다. 0.3m/s 기준 15~30mm 로, 도로폭 129mm 에서는
     복구 거리를 눈에 띄게 늘린다.
     ※ 이 지연은 전원 ON 후 첫 이탈에만 생긴다 (logFrozen 이 막는다). */
  motorsBrake();                   // 관성까지 잡고 나서 저장한다
  state       = ST_RECOVER;

  if (!logFrozen) {                // 이탈 직전 8초를 보존 후 플래시에 저장
    logFrozen = true;
    saveLog();                     // 수십 ms 블로킹. 이미 정지시켜 뒀으므로 안전하다.
    Serial.println(F(">> 블랙박스 저장됨"));
  }

  recPhase    = 0;
  recPhaseEnd = millis() + REV_MS; // 저장이 끝난 시각 기준 (후진 400ms 가 깎이지 않게)
  // 복구 중에도 driveRear 를 쓰므로, 유지 상태가 남아 있으면 회전용 바퀴 출력이
  // 잘못 적용된다. 여기서 지운다. (원 주행 테스트도 같은 이유로 지운다)
  tholdDir = 0; tholdSince = 0; tholdRev = false;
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
  circleEnd = millis() + CIRCLE_MS;
  state     = ST_CIRCLE;
  tholdDir  = 0; tholdSince = 0; tholdRev = false;   // 유지 상태가 남아 원 주행 출력을 덮지 않게
  Serial.printf("\n>> 원 주행 테스트 (%s 최대조향, %d초)\n",
                dir > 0 ? "우" : "좌", CIRCLE_MS / 1000);
  Serial.println(F("   차가 그린 원의 '지름'을 자로 재세요."));
  Serial.println(F("   그 지름이 트랙 코너 안쪽 지름보다 크면 조향각이 물리적으로 부족한 것입니다."));
}

void runCircle() {
  int s = circleDir * STEER_MAX;
  steerRel(s);
  if (millis() >= circleEnd) { stop(); return; }
  driveRear(CIRCLE_DUTY, s);
  lastBase = CIRCLE_DUTY;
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
  prefs.putInt("trim", steerCenter);
  // 키 이름의 k = 비율 방식. 구버전 오프셋 값(정수 "mbal")이 남아 있어도 읽지 않는다.
  prefs.putFloat("mgl", MOTOR_GAIN_L);
  prefs.putFloat("mgr", MOTOR_GAIN_R);
  prefs.end();
}

void loadCalib() {
  prefs.begin("linetracer", true);
  if (prefs.isKey("blk2")) {
    prefs.getBytes("blk2", IR_BLACK, sizeof(IR_BLACK));
    prefs.getBytes("wht2", IR_WHITE, sizeof(IR_WHITE));
    Serial.println(F("(저장된 캘리브레이션 값 로드)"));
  }
  if (prefs.isKey("trim")) steerCenter = prefs.getInt("trim", STEER_CENTER_DEF);
  if (prefs.isKey("mgl")) MOTOR_GAIN_L = prefs.getFloat("mgl", 1.0f);
  if (prefs.isKey("mgr")) MOTOR_GAIN_R = prefs.getFloat("mgr", 1.0f);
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
  // 두 번째 칸 = 큰 조향 유지 방향(R/L). 진입/해제 시점을 파형으로 확인한다.
  Serial.printf("%s #%d%s%s n %.2f %.2f %.2f %.2f  e %+.3f  I %+.3f  st %+4d  v %d\n",
                s[state], stopCount,
                chicane ? "Z" : (millis() < cornerUntil ? "c" : (slowZone ? "L" : " ")),
                tholdDir == 0 ? " " : (tholdRev ? (tholdDir > 0 ? "r" : "l")
                                                  : (tholdDir > 0 ? "R" : "L")),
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
      case 'D': KD += 2;  printCfg(); break;
      case 'd': KD = max(0.0f, KD - 2); printCfg(); break;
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
      case 'm': THOLD_ON = !THOLD_ON; if (!THOLD_ON) tholdDir = 0; printCfg(); break;
      case 'U': THOLD_MAX_MS = min(3000, THOLD_MAX_MS + 100); printCfg(); break;
      case 'u': THOLD_MAX_MS = max(200,  THOLD_MAX_MS - 100); printCfg(); break;
      case 'J': V_TURN = min(V_MAX, V_TURN + 5); printCfg(); break;
      case 'j': V_TURN = max(50,    V_TURN - 5); printCfg(); break;
      // 급조향 유지 중 좌우 바퀴 출력. e/E 안쪽, r/R 바깥
      case 'o': turnEditL = !turnEditL; printCfg(); break;   // 편집 방향 전환
      case 'E': if (turnEditL) TURN_INNER_L = min(PWM_MAX, TURN_INNER_L + 5);
                else          TURN_INNER_R = min(PWM_MAX, TURN_INNER_R + 5); printCfg(); break;
      case 'e': if (turnEditL) TURN_INNER_L = max(0,       TURN_INNER_L - 5);
                else          TURN_INNER_R = max(0,       TURN_INNER_R - 5); printCfg(); break;
      case 'R': if (turnEditL) TURN_OUTER_L = min(PWM_MAX, TURN_OUTER_L + 5);
                else          TURN_OUTER_R = min(PWM_MAX, TURN_OUTER_R + 5); printCfg(); break;
      case 'r': if (turnEditL) TURN_OUTER_L = max(0,       TURN_OUTER_L - 5);
                else          TURN_OUTER_R = max(0,       TURN_OUTER_R - 5); printCfg(); break;
      case 'H': STEER_TURN = min(STEER_MAX, STEER_TURN + 10); printCfg(); break;
      case 'h': STEER_TURN = max(50,        STEER_TURN - 10); printCfg(); break;
      case 'Y': V_CHICANE = min(V_MAX, V_CHICANE + 5); printCfg(); break;
      case 'y': V_CHICANE = max(40, V_CHICANE - 5); printCfg(); break;
      case 'W': V_CORNER = min(V_MAX, V_CORNER + 5); printCfg(); break;
      case 'w': V_CORNER = max(50, V_CORNER - 5); printCfg(); break;
      case 'F': DIFF_GAIN = min(DIFF_MAX, DIFF_GAIN + 0.1f); printCfg(); break;
      case 'f': DIFF_GAIN = max(0.0f, DIFF_GAIN - 0.1f); printCfg(); break;
      case 'B': OUTER_BOOST = min(OUTER_BOOST_MAX, OUTER_BOOST + 0.1f); printCfg(); break;
      case 'b': OUTER_BOOST = max(0.0f, OUTER_BOOST - 0.1f); printCfg(); break;
      case '.': steerCenter += 5; steerRel(lastSteer); saveCalib(); printCfg(); break;
      case ',': steerCenter -= 5; steerRel(lastSteer); saveCalib(); printCfg(); break;
      // 좌우 모터 배율. Z/z = 왼쪽, A/a = 오른쪽. 서로 독립이다.
      case 'Z': MOTOR_GAIN_L = min(MOTOR_GAIN_MAX, MOTOR_GAIN_L + 0.02f); saveCalib(); printCfg(); break;
      case 'z': MOTOR_GAIN_L = max(0.0f,           MOTOR_GAIN_L - 0.02f); saveCalib(); printCfg(); break;
      case 'A': MOTOR_GAIN_R = min(MOTOR_GAIN_MAX, MOTOR_GAIN_R + 0.02f); saveCalib(); printCfg(); break;
      case 'a': MOTOR_GAIN_R = max(0.0f,           MOTOR_GAIN_R - 0.02f); saveCalib(); printCfg(); break;
      // 감속 구간 길이. 정차 전에 LED 가 켜지면 늘리고, 너무 오래 서 있으면 줄인다.
      case 'Q': BRAKE_MS = min(600, BRAKE_MS + 10); printCfg(); break;
      case 'q': BRAKE_MS = max( 20, BRAKE_MS - 10); printCfg(); break;
      case '1': startCircle(-1); break;   // 좌 최대조향 원 주행
      case '2': startCircle(+1); break;   // 우 최대조향 원 주행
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
  int pwmL = (int)(V_MAX * MOTOR_GAIN_L + 0.5f);
  int pwmR = (int)(V_MAX * MOTOR_GAIN_R + 0.5f);
  Serial.printf("[모터배율] 왼 x%.2f (Z/z) / 오 x%.2f (A/a)   평균 x%.2f   v%d 이면 %d / %d%s\n",
                MOTOR_GAIN_L, MOTOR_GAIN_R, (MOTOR_GAIN_L + MOTOR_GAIN_R) * 0.5f,
                V_MAX, pwmL, pwmR,
                (pwmL > PWM_MAX || pwmR > PWM_MAX) ? "   !! 255 초과 - 비율이 잘림" : "");
  Serial.printf("[뒷바퀴차동] %.2f  (안쪽 최소 전진 %d - 양쪽 다 전진 유지)  바깥보상 %.1f\n",
                DIFF_GAIN, INNER_MIN_FWD, OUTER_BOOST);
  Serial.printf("[조향래치] %s  진입 %.2f / 해제 %.2f  (현재 %s)\n",
                LATCH_ON ? "ON" : "OFF", LATCH_IN, LATCH_OUT,
                latchDir == 0 ? "-" : (latchDir > 0 ? "우 고정" : "좌 고정"));
  Serial.printf("[회전유지] %s  조향 %d us (약 %d도)  타임아웃 %dms  속도 %d\n",
                THOLD_ON ? "ON" : "OFF", STEER_TURN, STEER_TURN / 11,
                THOLD_MAX_MS, V_TURN);
  Serial.printf("           1100->0001 / 0011->1000  (현재 %s)\n",
                tholdDir == 0 ? "-" : (tholdDir > 0 ? "우 유지중" : "좌 유지중"));
  Serial.printf("           유지 중 바퀴(최종 PWM, 배율 미적용)\n"
                "             우회전  바깥(좌) %3d / 안쪽(우) %3d  %s\n"
                "             좌회전  안쪽(좌) %3d / 바깥(우) %3d  %s\n",
                TURN_OUTER_R, TURN_INNER_R, turnEditL ? "" : "<- o 로 선택됨",
                TURN_INNER_L, TURN_OUTER_L, turnEditL ? "<- o 로 선택됨" : "");
  Serial.printf("[코너직후] V_CORNER %d  유지 %dms  (오차 %.2f 초과 시 발동)\n",
                V_CORNER, CORNER_HOLD_MS, CORNER_ERR);
  Serial.printf("[연속코너] V_CHICANE %d  (%d회 전환/%dms 이면 발동, 현재 %s)\n",
                V_CHICANE, CHIC_FLIPS, CHIC_WIN_MS, chicane ? "발동중" : "-");
  Serial.printf("[저속구간] V_SLOW %d, 적용 정지선 ", V_SLOW);
  for (int i = 0; SLOW_AFTER_STOP[i] != 0; i++) Serial.printf("%d ", SLOW_AFTER_STOP[i]);
  Serial.printf(" (현재 #%d %s)\n", stopCount, slowZone ? "저속중" : "-");
  Serial.printf("[정지시퀀스] 감속 %dms (q/Q) -> LED ON%d / OFF%d / ON%d -> 출발  (총 정지 %dms)\n",
                BRAKE_MS, LED_STEP, LED_STEP, LED_STEP, BRAKE_MS + LED_STEP * 3);
  Serial.printf("[캘리브] BLACK %d %d %d %d / WHITE %d %d %d %d\n\n",
                IR_BLACK[0], IR_BLACK[1], IR_BLACK[2], IR_BLACK[3],
                IR_WHITE[0], IR_WHITE[1], IR_WHITE[2], IR_WHITE[3]);
}
