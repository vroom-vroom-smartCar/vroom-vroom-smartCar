#!/usr/bin/env python3
"""
LineTracer 실시간 텔레메트리(20Hz) 캡처.

블랙박스 덤프('L')는 코드의 '이탈 감지'(4채널 전부 밝음 350ms) 조건을 못 채우는
실패(예: 코너를 과회전해서 옆으로 새는 경우)는 얼려서 저장하지 않기 때문에,
그 사이 리셋되면 RAM에 있던 기록이 그냥 날아간다. 이 스크립트는 그 문제를
피하려고, telemetry() 가 매 50ms마다 실시간으로 뿌리는 줄을 그냥 받는 대로
타임스탬프 찍어서 파일에 저장한다 (사후 덤프가 아니라 실시간 스트림이라
이탈 감지 로직과 무관하게 항상 남는다).

사용법:
  python capture_telemetry.py --port COM15 --out capture.txt
  (Ctrl+C 로 종료. 그동안 실제로 차를 주행시키면 됨)
"""

import argparse
import sys
import time


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                  formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", required=True)
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--out", default="telemetry_capture.txt")
    args = ap.parse_args()

    try:
        import serial
    except ImportError:
        print("pyserial이 필요합니다: pip install pyserial", file=sys.stderr)
        sys.exit(1)

    for s in (sys.stdout, sys.stderr):
        try:
            s.reconfigure(encoding="utf-8")
        except (AttributeError, ValueError):
            pass

    print(f"{args.port} 여는 중... (연결 시 자동 리셋 -> 2초 대기)", file=sys.stderr)
    with serial.Serial(args.port, args.baud, timeout=1) as ser, \
         open(args.out, "w", encoding="utf-8") as f:
        time.sleep(2)
        ser.reset_input_buffer()
        print(f"캡처 시작 -> {args.out}  (Ctrl+C로 종료)", file=sys.stderr)
        t0 = time.time()
        try:
            while True:
                raw = ser.readline()
                if not raw:
                    continue
                line = raw.decode("utf-8", errors="replace").rstrip("\r\n")
                if not line:
                    continue
                t = time.time() - t0
                out_line = f"[{t:8.3f}] {line}"
                print(out_line)
                f.write(out_line + "\n")
                f.flush()
        except KeyboardInterrupt:
            print("\n캡처 종료", file=sys.stderr)


if __name__ == "__main__":
    main()
