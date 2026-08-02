# vroom-vroom-smartCar

2026 성균관대학교 WE-UP SMART CAR 융합설계 경진대회용 EDU CAR V5 프로젝트입니다.

## 기초 스케치

[`smartcar_baseline/smartcar_baseline.ino`](smartcar_baseline/smartcar_baseline.ino)는 다음 기능을 포함합니다.

- EDU CAR V5 핀맵
- 좌우 DC 모터 출력 보정
- 네 개의 아날로그 IR 센서를 이용한 기본 라인 추종
- 초음파 센서 앞 장애물이 제거되면 출발
- 네 IR 센서 동시 감지를 이용한 교차로 일시정지
- 시리얼 모니터용 센서 원시값 및 상태 출력

실제 주행 전 스케치 상단의 IR 기준값, 서보 중심각, 조향 범위, 모터 보정값을 반드시 차량에 맞춰 조정해야 합니다. 최초 시험은 차량 바퀴를 바닥에서 들어 올리고 진행하세요.
