"""FMS 대시보드 조회 부하 재현 (실험용).

2026-12-09 cleanroom2 30 분 실행에서 브라우저 대시보드가 보낸 요청을 FMS 로그로 잰 주기 그대로 보낸다
(합계 초당 약 1.5회). 대시보드 조회가 배정 계산에 주는 영향을 같은 조건으로 비교할 때 쓴다.

    .venv/bin/python experiments/dashboard_load.py [--fms http://127.0.0.1:8000] [--minutes 35]

FMS 가 재시작돼도(c2_batch 회차 사이) 다시 붙는다. 끝나면 경로별 요청 수·평균 응답 시간을 출력한다.
"""
import argparse
import threading
import time
import urllib.error
import urllib.request
from collections import defaultdict

SITE = "learn_vendor"
MAP_ID = "1fc66b00-525b-4a3c-836b-b13d318cacbc"

# (경로, 주기 초) — 측정한 초당 횟수의 역수
REQUESTS = [
    (f"/api/v1/sites/{SITE}/maps/{MAP_ID}/traffic", 3.2),
    ("/health", 6.2),
    ("/api/v1/robots", 6.5),
    (f"/api/v1/sites/{SITE}/ops", 6.8),
    ("/api/v1/alerts", 8.5),
    (f"/api/v1/sites/{SITE}/pickup-stations", 13.0),
    (f"/api/v1/ai/sites/{SITE}/battery-remaining", 13.0),
    (f"/api/v1/sites/{SITE}/maps/{MAP_ID}/docking-stations", 13.0),
    (f"/api/v1/sites/{SITE}", 13.0),
    (f"/api/v1/ai/sites/{SITE}/maps/{MAP_ID}/congestion-heatmap", 13.0),
    (f"/api/v1/sites/{SITE}/presets", 14.0),
    (f"/api/v1/sites/{SITE}/locations", 14.5),
    (f"/api/v1/sites/{SITE}/jobs", 19.0),
]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--fms", default="http://127.0.0.1:8000")
    ap.add_argument("--minutes", type=float, default=35)
    a = ap.parse_args()
    end = time.time() + a.minutes * 60
    stats = defaultdict(lambda: [0, 0.0, 0])   # 경로 -> [성공 수, 응답 시간 합, 실패 수]
    lock = threading.Lock()

    def worker(path, period):
        nxt = time.time() + period * (hash(path) % 100) / 100   # 시작을 흩어 둔다
        while time.time() < end:
            time.sleep(max(0.0, nxt - time.time()))
            nxt += period
            t0 = time.monotonic()
            try:
                with urllib.request.urlopen(a.fms + path, timeout=30) as r:
                    r.read()
                ok = True
            except (urllib.error.URLError, OSError):
                ok = False
            dt = time.monotonic() - t0
            with lock:
                s = stats[path]
                if ok:
                    s[0] += 1
                    s[1] += dt
                else:
                    s[2] += 1

    threads = [threading.Thread(target=worker, args=rp, daemon=True) for rp in REQUESTS]
    for t in threads:
        t.start()
    for t in threads:
        t.join()
    total = sum(s[0] for s in stats.values())
    print(f"요청 {total}건 (초당 {total / (a.minutes * 60):.2f})")
    for path, period in REQUESTS:
        ok, spent, fail = stats[path]
        print(f"  {path:70s} {ok:5d}건 평균 {spent / ok if ok else 0:6.3f}s 실패 {fail}")


if __name__ == "__main__":
    main()
