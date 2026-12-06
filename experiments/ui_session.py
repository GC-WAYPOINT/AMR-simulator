#!/usr/bin/env python3
"""화면 확인용 격리 세션: 브로커 + FMS + 로봇 N대(synth3)를 빈 포트로 띄우고 관리자 계정을 만든 뒤 기다린다.

    .venv/bin/python experiments/ui_session.py [--robots 2] [--viewer]     # 리포 루트에서, Ctrl-C 로 종료
    .venv/bin/python experiments/ui_session.py --spec sites/synth3_ops.json --inventory synth3-a.csv   # 미션·재고 화면용

React 화면(`/react/`)은 FMS 리포에서 `npm run build` 로 frontend/dist 를 만들어 둬야 보인다.
로그인: admin / admin1234 (임시 데이터라 세션이 끝나면 사라진다). 운영 중인 1883 브로커는 건드리지 않는다.
"""
from __future__ import annotations

import argparse
import os
import shutil
import subprocess
import sys
import tempfile
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from provision import Fms, provision  # noqa: E402
from smoke_synth3 import free_port, wait_http  # noqa: E402

REPO = Path(__file__).resolve().parent.parent
FMS_DIR = Path(os.environ.get("AMR_FMS_DIR", REPO.parent / "AMR-fms"))
SPEC = REPO / "experiments" / "sites" / "synth3.json"
STARTS = [(1.2, 9.0), (1.2, 5.0), (5.0, 1.2), (9.0, 1.2)]


def _stop_on_term(signum, frame):
    raise KeyboardInterrupt   # SIGTERM 도 Ctrl-C 처럼 자식(브로커·FMS·로봇·뷰어)을 정리하고 끝낸다


def main():
    import signal
    signal.signal(signal.SIGTERM, _stop_on_term)
    ap = argparse.ArgumentParser()
    ap.add_argument("--robots", type=int, default=2)
    ap.add_argument("--viewer", action="store_true")
    ap.add_argument("--port", type=int, default=0, help="FMS HTTP 포트 (0 = 빈 포트)")
    ap.add_argument("--spec", default=str(SPEC), help="현장 사양 JSON (experiments/ 기준 상대 경로 가능)")
    ap.add_argument("--inventory", help="초기 재고 CSV (experiments/inventories/ 기준 가능) — 미션·재고 화면 확인용")
    a = ap.parse_args()
    tmp = Path(tempfile.mkdtemp(prefix="ui_session_"))
    mport, hport = free_port(), a.port or free_port()
    procs, logs = [], tmp / "logs"
    logs.mkdir()

    def spawn(name, cmd, cwd, env=None):
        p = subprocess.Popen(cmd, cwd=cwd, env=env, stdout=open(logs / f"{name}.log", "w"), stderr=subprocess.STDOUT)
        procs.append(p)

    try:
        conf = tmp / "mosquitto.conf"
        conf.write_text(f"listener {mport} 127.0.0.1\nallow_anonymous true\npersistence false\n")
        spawn("broker", [shutil.which("mosquitto") or "/opt/homebrew/sbin/mosquitto", "-c", str(conf)], REPO)
        key = os.environ["FMS_API_KEY"] = "ui-session-admin-key"      # 임시 데이터용 admin API 키
        env = dict(os.environ, FMS_AUTH="1", FMS_ADMIN_KEY=key, FMS_MQTT_HOST="127.0.0.1", FMS_MQTT_PORT=str(mport), FMS_DATA_ROOT=str(tmp / "fms"),
                   FMS_PUBLIC_URL=f"http://127.0.0.1:{hport}", FMS_ELEVATOR_SIM="0", FMS_DOOR_SIM="0")
        spawn("fms", [str(FMS_DIR / ".venv/bin/uvicorn"), "fms_server.main:app", "--host", "127.0.0.1",
                      "--port", str(hport)], FMS_DIR, env)
        base = f"http://127.0.0.1:{hport}"
        if not wait_http(base + "/health", 30):
            print("FMS 기동 실패:", (logs / "fms.log").read_text()[-2000:])
            return 1
        ids = [f"AMR-{i + 1:02d}" for i in range(a.robots)]
        spec = Path(a.spec) if Path(a.spec).is_file() else REPO / "experiments" / a.spec
        provision(base, spec, "exp", ids)
        if a.inventory:
            from runner import register_inventory
            warnings, _ = register_inventory(Fms(base), a.inventory, None)
            for w in warnings:
                print("경고:", w)
        Fms(base).post("/users", {"login_id": "admin", "name": "관리자", "password": "admin1234", "role": "ADMIN"})
        import json as _json
        spec_data = _json.loads(spec.read_text(encoding="utf-8"))
        starts = [tuple(p[:2]) for side in zip(*spec_data["robot_starts"].values()) for p in side] \
            if spec_data.get("robot_starts") else STARTS
        for rid, (x, y) in zip(ids, starts):
            spawn(rid, [str(REPO / "build/bin/robot_client"), "--id", rid, "--host", "127.0.0.1", "--port", str(mport),
                        "--x", str(x), "--y", str(y), "--theta", "0", "--map-cache", str(tmp / "cache"), "--seed", "1"],
                  REPO)
        if a.viewer:
            spawn("viewer", [str(REPO / ".venv/bin/python"), "tools/fleet_monitor_qt.py",
                             str(REPO / spec_data["map"]["dir"] / "fms_map.json"), "--host", "127.0.0.1", "--port", str(mport),
                             "--fms", base], REPO / "viewer")
        print(f"FMS {base}  React {base}/react/  (admin / admin1234)  브로커 {mport}  로그 {logs}", flush=True)
        while all(p.poll() is None for p in procs[:2]):
            time.sleep(1)
        print("브로커 또는 FMS 가 종료됨")
    except KeyboardInterrupt:
        pass
    finally:
        for p in reversed(procs):
            p.terminate()
        for p in procs:
            try:
                p.wait(5)
            except subprocess.TimeoutExpired:
                p.kill()
    return 0


if __name__ == "__main__":
    sys.exit(main())
