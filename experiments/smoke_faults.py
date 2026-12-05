#!/usr/bin/env python3
"""FR-A-22 e2e: FMS 장애 주입 API(API-067)로 주행 중 속도 저하 → 해제 → FATAL 을 넣고 로봇 반응을 본다.

    .venv/bin/python experiments/smoke_faults.py [--viewer] [--keep]     # 리포 루트에서

- 격리 브로커 + FMS(형제 폴더 ../AMR-fms, AMR_FMS_DIR 로 변경) + 로봇 1대, synth3 맵. 포트는 빈 포트, FMS 데이터는 임시 폴더.
- 검사:
  1) 주행 중 POST /robots/{id}/faults {SPEED_DEGRADE factor 0.3} → 202 fault_id, 진행 중 목록에 보임
  2) 주입 뒤 보고 속도 최댓값이 주입 전의 절반 미만 (로봇 상태는 BUSY 그대로 — 점진 이상은 State 에 안 나온다)
  3) {CLEAR} → 진행 중 목록이 비고, 속도가 다시 오름
  4) {FATAL} → 로봇이 ERROR 로 보고, 이벤트 fault.injected 2건(속도 저하·FATAL)·fault.cleared 1건
종료 코드 0 = 통과.
"""
from __future__ import annotations

import argparse
import math
import os
import shutil
import subprocess
import sys
import tempfile
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from provision import Fms, ProvisionError, provision  # noqa: E402
from smoke_synth3 import free_port, wait_http  # noqa: E402

REPO = Path(__file__).resolve().parent.parent
FMS_DIR = Path(os.environ.get("AMR_FMS_DIR", REPO.parent / "AMR-fms"))
SPEC = REPO / "experiments" / "sites" / "synth3.json"
RID = "AMR-01"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--viewer", action="store_true", help="플릿 뷰어 창을 띄운다")
    ap.add_argument("--keep", action="store_true", help="끝난 뒤 Enter 를 누를 때까지 그대로 둔다")
    ap.add_argument("--target", default="E-03", help="목적지 (synth3 location)")
    a = ap.parse_args()

    tmp = Path(tempfile.mkdtemp(prefix="smoke_faults_"))
    mport, hport = free_port(), free_port()
    procs, logs = [], tmp / "logs"
    logs.mkdir()
    checks: list[tuple[str, bool, str]] = []

    def check(name, cond, detail=""):
        checks.append((name, bool(cond), detail))
        print(f"  [{'OK' if cond else 'FAIL'}] {name} {detail}")
        return cond

    def spawn(name, cmd, cwd, env=None):
        f = open(logs / f"{name}.log", "w")
        p = subprocess.Popen(cmd, cwd=cwd, env=env, stdout=f, stderr=subprocess.STDOUT)
        procs.append(p)
        return p

    try:
        conf = tmp / "mosquitto.conf"
        conf.write_text(f"listener {mport} 127.0.0.1\nallow_anonymous true\npersistence false\n")
        spawn("broker", [shutil.which("mosquitto") or "/opt/homebrew/sbin/mosquitto", "-c", str(conf)], REPO)
        env = dict(os.environ, FMS_MQTT_HOST="127.0.0.1", FMS_MQTT_PORT=str(mport), FMS_DATA_ROOT=str(tmp / "fms"),
                   FMS_PUBLIC_URL=f"http://127.0.0.1:{hport}", FMS_ELEVATOR_SIM="0", FMS_DOOR_SIM="0")
        spawn("fms", [str(FMS_DIR / ".venv/bin/uvicorn"), "fms_server.main:app", "--host", "127.0.0.1",
                      "--port", str(hport)], FMS_DIR, env)
        base = f"http://127.0.0.1:{hport}"
        if not wait_http(base + "/health", 30):
            print("FMS 기동 실패:", (logs / "fms.log").read_text()[-2000:])
            return 1
        info = provision(base, SPEC, "exp", [RID])
        print(f"등록: 맵 버전 {info['version']}, 목적지 {len(info['locations'])}개, FMS {base}")
        spawn(RID, [str(REPO / "build/bin/robot_client"), "--id", RID, "--host", "127.0.0.1", "--port", str(mport),
                    "--x", "1.2", "--y", "9.0", "--theta", "0", "--map-cache", str(tmp / "cache"), "--seed", "1"], REPO)
        if a.viewer:
            spawn("viewer", [str(REPO / ".venv/bin/python"), "tools/fleet_monitor_qt.py",
                             str(REPO / "maps/synth3/fms_map.json"), "--host", "127.0.0.1", "--port", str(mport),
                             "--fms", base], REPO / "viewer")
        fms = Fms(base)

        def robot():
            try:
                return fms.get(f"/robots/{RID}")
            except ProvisionError:
                return None

        def wait(pred, timeout, step=0.1):
            end = time.time() + timeout
            while time.time() < end:
                r = robot()
                if r and r.get("state") and pred(r):
                    return r
                time.sleep(step)
            return None

        def max_speed(seconds):
            end, top = time.time() + seconds, 0.0
            while time.time() < end:
                r = robot()
                if r and r.get("state"):
                    top = max(top, abs(r["state"].get("velocity") or 0.0))
                time.sleep(0.1)
            return top

        def pose(r):
            p = r["state"]["pose"]
            return p["x"], p["y"]

        if not wait(lambda r: r.get("map_synced"), 60, 1):
            print("로봇이 맵 버전을 보고하지 않음")
            return 1
        job = fms.post("/sites/exp/jobs", {"commands": [{"type": "move", "target": a.target}], "robot_id": RID})
        fms.post(f"/sites/exp/jobs/{job['job_id']}/dispatch", {"robot_id": RID})
        print("주문:", job["job_id"], "->", a.target)
        start = pose(robot())
        if not check("주행 시작 (2 m 이동)", wait(lambda r: math.dist(pose(r), start) > 2.0, 60)):
            return 1
        before = max_speed(3.0)

        res = fms.post(f"/robots/{RID}/faults", {"fault": "SPEED_DEGRADE", "factor": 0.3, "ramp_sec": 0})
        check("SPEED_DEGRADE 수락 (fault_id)", str(res.get("fault_id", "")).startswith("F-"), res.get("fault_id", ""))
        active = fms.get("/robots/faults")["faults"]
        check("진행 중 목록에 보임", [f["fault"] for f in active] == ["SPEED_DEGRADE"])
        time.sleep(1.5)                                   # 감속 여유
        during = max_speed(3.0)
        check("주입 뒤 속도 절반 미만", during < before * 0.5, f"{before:.2f} → {during:.2f} m/s")
        check("로봇 상태는 그대로 (점진 이상은 State 에 안 나옴)", robot()["state"]["state"] != "ERROR",
              robot()["state"]["state"])

        res = fms.post(f"/robots/{RID}/faults", {"fault": "CLEAR"})
        check("CLEAR 수락", res.get("cleared") == ["F-0001"], str(res.get("cleared")))
        check("해제 뒤 진행 중 목록 비움", fms.get("/robots/faults")["faults"] == [])
        time.sleep(1.5)
        after = max_speed(3.0)
        check("해제 뒤 속도 회복", after > during * 1.5 or after > before * 0.8, f"{during:.2f} → {after:.2f} m/s")

        res = fms.post(f"/robots/{RID}/faults", {"fault": "FATAL", "error_type": "E2E_FATAL"})
        check("FATAL 수락", res.get("fault_id") == "F-0002", str(res.get("fault_id")))
        err = wait(lambda r: r["state"]["state"] == "ERROR", 3.0, 0.05)
        check("FATAL 뒤 ERROR 보고", err, err and str([e.get("error_type") for e in err["state"].get("errors", [])]))

        time.sleep(1.0)
        ev = fms.get("/events?site=exp&kind=fault.&limit=50")["events"]
        kinds = sorted(e["kind"] for e in ev)
        check("이벤트 fault.injected 2·cleared 1", kinds == ["fault.cleared", "fault.injected", "fault.injected"],
              str(kinds))
        if a.keep:
            input("Enter 를 누르면 종료합니다...")
    finally:
        for p in reversed(procs):
            p.terminate()
        for p in procs:
            try:
                p.wait(5)
            except subprocess.TimeoutExpired:
                p.kill()
    ok = bool(checks) and all(c[1] for c in checks)
    print("통과" if ok else "실패", f"({sum(c[1] for c in checks)}/{len(checks)}, 로그: {logs})")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
