#!/usr/bin/env python3
"""
LineTracer 블랙박스 로그(`L` 명령) 분석기.

목적: 거의 90도에 가까운 코너에서 밀려나갈 때, 원인이
  (a) 조향이 이미 최대치(STEER_MAX)에 붙어있는데도 못 돈 것 (속도/물리적 한계 문제)
  (b) 조향이 최대치까지 가지도 못한 것 (래치/K_PROG 튜닝 문제)
인지를 로그만 보고 구분한다.

사용법
------
1) Arduino 시리얼 모니터(또는 아무 터미널)에서 'L' 명령을 보내면
   dumpLog() 가 아래 형식으로 최근 8초(50Hz, 400개)를 출력한다:

     ### 로그 400개 (50Hz, 오래된 것부터) ###
     idx,ms_ago,state,err,steer,base,b1,b2,b3,b4
     0,8000,RUN,-120,45,60,0,0,0,0
     ...
     ### 끝 ###

   이 출력을 그대로 텍스트 파일로 저장한다 (헤더/푸터 줄 포함해도 무방).

2) 분석 실행:
     python analyze_log.py capture.txt

   또는 파일 없이 표준입력으로 붙여넣기:
     python analyze_log.py -

시리얼 포트에서 바로 캡처하려면 (pyserial 필요: pip install pyserial):
     python analyze_log.py --port COM5 --baud 115200

옵션:
  --err-thresh   코너로 간주할 |error| 임계값 (기본 0.30, 코너제동 임계 CBRAKE_ERRLP=0.32 참고)
  --steer-max    STEER_MAX 값 (기본 225, 펌웨어 상수와 일치시킬 것)
  --near-max     "최대 조향 근접"으로 볼 비율 (기본 0.90 즉 최대치의 90% 이상)
  --gap-samples  코너 세그먼트를 끊지 않고 이어붙일 허용 공백 샘플 수 (기본 3 = 60ms)
"""

import argparse
import csv
import io
import sys

# Windows 콘솔(cp949 등) 기본 인코딩에서도 한글 출력이 깨지지 않도록 강제.
for _stream in (sys.stdout, sys.stderr):
    try:
        _stream.reconfigure(encoding="utf-8")
    except (AttributeError, ValueError):
        pass


def parse_log(text):
    """dumpLog() 텍스트 출력에서 데이터 행만 뽑아 dict 리스트로 반환."""
    rows = []
    reader = csv.reader(io.StringIO(text))
    for parts in reader:
        if len(parts) != 10:
            continue  # 헤더/구분선/빈 줄 등은 건너뜀
        try:
            idx = int(parts[0])
        except ValueError:
            continue  # "idx,ms_ago,..." 헤더 행
        rows.append({
            "idx": idx,
            "ms_ago": int(parts[1]),
            "state": parts[2].strip(),
            "err": int(parts[3]) / 1000.0,
            "steer": int(parts[4]),
            "base": int(parts[5]),
            "bright": [int(parts[6]), int(parts[7]), int(parts[8]), int(parts[9])],
        })
    return rows


def find_corner_segments(rows, err_thresh, gap_samples):
    """|err| > err_thresh 인 구간을 (작은 공백은 이어붙여서) 세그먼트로 묶는다."""
    segments = []
    cur = []
    gap = 0
    for r in rows:
        if abs(r["err"]) > err_thresh:
            if cur and gap > gap_samples:
                segments.append(cur)
                cur = []
            cur.append(r)
            gap = 0
        elif cur:
            gap += 1
            if gap > gap_samples:
                segments.append(cur)
                cur = []
    if cur:
        segments.append(cur)
    return segments


def summarize(segment, steer_max, near_max_ratio):
    errs = [r["err"] for r in segment]
    steers = [r["steer"] for r in segment]
    bases = [r["base"] for r in segment]
    states = [r["state"] for r in segment]

    near_max_thresh = steer_max * near_max_ratio
    near_max_count = sum(1 for s in steers if abs(s) >= near_max_thresh)
    near_max_pct = 100.0 * near_max_count / len(segment)

    duration_ms = len(segment) * 20  # 50Hz 고정 로깅 주기
    left_bias = sum(1 for e in errs if e > 0)
    right_bias = sum(1 for e in errs if e < 0)
    dominant_dir = "좌" if left_bias >= right_bias else "우"

    left_steers = [abs(s) for s in steers if s > 0]
    right_steers = [abs(s) for s in steers if s < 0]

    verdict = judge(near_max_pct, sum(abs(e) for e in errs) / len(errs))

    return {
        "duration_ms": duration_ms,
        "n": len(segment),
        "err_avg": sum(errs) / len(errs),
        "err_max": max(errs, key=abs),
        "steer_avg": sum(steers) / len(steers),
        "steer_min": min(steers),
        "steer_max": max(steers),
        "near_max_pct": near_max_pct,
        "base_avg": sum(bases) / len(bases),
        "base_min": min(bases),
        "base_max": max(bases),
        "dominant_dir": dominant_dir,
        "ended_in": states[-1],
        "hit_recover": "REC" in states,
        "hit_stop": "STOP" in states,
        "verdict": verdict,
    }


def judge(near_max_pct, err_avg_abs):
    if near_max_pct >= 70.0:
        return (
            "조향이 대부분 최대치에 붙어있는데도 오차가 크다 → 조향 문제가 아니라 "
            "속도가 여전히 빠르거나(K_SLOW/CBRAKE 강화), 물리적 조향각이 부족한 것일 수 "
            "있음 (원 주행 테스트 '1'/'2'로 최소 회전반경을 실측해 확인할 것)"
        )
    if near_max_pct <= 30.0:
        return (
            "조향이 최대치까지 거의 안 갔다 → 제어가 코너를 세게 인식 못 한 것. "
            "LATCH_IN을 낮추거나(현재보다 -0.05~0.10) K_PROG를 올려서 코너 진입 시 "
            "조향이 더 빨리 최대치로 붙게 튜닝할 것"
        )
    return (
        "조향이 최대치 근처와 중간값을 오간다 → 진동/래치 재진입 반복 가능성. "
        "LATCH_OUT/LATCH_OUT_MS 또는 KD를 조정해 안정성을 볼 것"
    )


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                  formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("logfile", nargs="?", default="-",
                     help="dumpLog() 출력을 저장한 텍스트 파일 ('-'면 표준입력)")
    ap.add_argument("--port", help="시리얼 포트에서 직접 'L' 캡처 (pyserial 필요)")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--err-thresh", type=float, default=0.30,
                     help="코너로 간주할 |error| 임계값 (기본 0.30)")
    ap.add_argument("--steer-max", type=int, default=225,
                     help="펌웨어 STEER_MAX 값 (기본 225)")
    ap.add_argument("--near-max", type=float, default=0.90,
                     help="'최대 조향 근접' 비율 (기본 0.90)")
    ap.add_argument("--gap-samples", type=int, default=3,
                     help="세그먼트를 끊지 않고 이어붙일 허용 공백 샘플 수 (기본 3 = 60ms)")
    args = ap.parse_args()

    if args.port:
        text = capture_from_serial(args.port, args.baud)
    elif args.logfile == "-":
        text = sys.stdin.read()
    else:
        with open(args.logfile, "r", encoding="utf-8", errors="replace") as f:
            text = f.read()

    rows = parse_log(text)
    if not rows:
        print("로그 데이터를 찾지 못했습니다. dumpLog() 출력 전체(헤더/데이터 행 포함)를 "
              "붙여넣었는지 확인하세요.", file=sys.stderr)
        sys.exit(1)

    print(f"총 {len(rows)}개 샘플 로드 ({len(rows) * 20 / 1000.0:.1f}초 분량)\n")

    segments = find_corner_segments(rows, args.err_thresh, args.gap_samples)
    if not segments:
        print(f"|error| > {args.err_thresh} 구간이 없습니다. 임계값을 낮춰서(--err-thresh) "
              "다시 시도해보세요.")
        return

    print(f"코너/이탈 후보 구간 {len(segments)}개 (|error| > {args.err_thresh} 기준)\n")
    for i, seg in enumerate(segments, 1):
        s = summarize(seg, args.steer_max, args.near_max)
        print(f"--- 구간 {i} ({s['n']}샘플, {s['duration_ms']}ms, 주밀림방향 {s['dominant_dir']}) ---")
        print(f"  error   avg {s['err_avg']:+.3f}  peak {s['err_max']:+.3f}")
        print(f"  steer   avg {s['steer_avg']:+.1f}us  범위 [{s['steer_min']:+d}, {s['steer_max']:+d}]us "
              f"(최대 {args.steer_max}us)")
        print(f"  최대조향 근접비율(>={args.near_max*100:.0f}%): {s['near_max_pct']:.0f}%")
        print(f"  base(명령속도) avg {s['base_avg']:.0f}  범위 [{s['base_min']}, {s['base_max']}]")
        if s["hit_recover"]:
            print("  ⚠ 이 구간에서 ST_RECOVER(코스 이탈) 발생")
        if s["hit_stop"]:
            print("  ℹ 이 구간에서 ST_STOPLINE 발생 (정지선 - 코너 아닐 수 있음)")
        print(f"  판정: {s['verdict']}")
        print()


def capture_from_serial(port, baud):
    try:
        import serial  # noqa: F401 (선택적 의존성)
    except ImportError:
        print("pyserial이 필요합니다: pip install pyserial", file=sys.stderr)
        sys.exit(1)

    import time
    print(f"{port} 여는 중... (연결 시 자동 리셋 -> 2초 대기)", file=sys.stderr)
    with serial.Serial(port, baud, timeout=1) as ser:
        time.sleep(2)  # ESP32 auto-reset 후 부팅 대기
        ser.reset_input_buffer()
        print("'L' 전송, 응답 대기 중...", file=sys.stderr)
        ser.write(b"L")

        lines = []
        started = False
        deadline = time.time() + 15
        last_progress = time.time()
        while time.time() < deadline:
            line = ser.readline().decode("utf-8", errors="replace").rstrip("\r\n")
            if not line:
                if not started and time.time() - last_progress > 3:
                    print("  ...아직 응답 없음 (계속 대기)", file=sys.stderr)
                    last_progress = time.time()
                continue
            if not started:
                if "로그" in line and "###" in line:
                    started = True
                    print(f"  덤프 시작 감지: {line}", file=sys.stderr)
                else:
                    continue  # 시작 마커 전 잡음(부팅 배너 등)은 버린다
            lines.append(line)
            if "### 끝 ###" in line:
                print(f"  덤프 종료, {len(lines)}줄 수신", file=sys.stderr)
                break
        else:
            print("15초 안에 덤프를 못 받았습니다 (타임아웃). 포트/보드 상태를 확인하세요.",
                  file=sys.stderr)
        return "\n".join(lines)


if __name__ == "__main__":
    main()
