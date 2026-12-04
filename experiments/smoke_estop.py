#!/usr/bin/env python3
"""FR-U-13 e2e: FMS 로봇 명령 API(API-065)로 주행 중 비상정지 → 해제 → 남은 경로를 이어서 작업 완료.

    .venv/bin/python experiments/smoke_estop.py [--viewer] [--keep]     # 리포 루트에서

- 격리 브로커 + FMS(형제 폴더 ../AMR-fms, AMR_FMS_DIR 로 변경) + 로봇 1대, synth3 맵. 포트는 빈 포트, FMS 데이터는 임시 폴더.
- 검사:
  1) 주행 중 POST /robots/{id}/actions {EMERGENCY_STOP} → 202, 2초 안에 EMERGENCY 보고
  2) 비상정지 동안 로봇이 멈춰 있고(3초 동안 0.2 m 미만) 작업은 실패·취소되지 않음, 오더 id 유지
  3) RELEASE_ESTOP → 202, EMERGENCY 가 풀리고 같은 오더로 이어서 주행해 작업 success
  4) 비상정지 무응답 알림(estop_timeout)이 열리지 않음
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
    ap.add_argument("--timeout", type=float, default=240)
    a = ap.parse_args()

    tmp = Path(tempfile.mkdtemp(prefix="smoke_estop_"))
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
        print(f"등록: 맵 버전 {info['version']}, 존 {info['zones']}, 목적지 {len(info['locations'])}개")
        spawn(RID, [str(REPO / "build/bin/robot_client"), "--id", RID, "--host", "127.0.0.1", "--port", str(mport),
                    "--x", "1.2", "--y", "9.0", "--theta", "0", "--map-cache", str(tmp / "cache"), "--seed", "1"], REPO)
        if a.viewer:
            spawn("viewer", [str(REPO / ".venv/bin/python"), "tools/fleet_monitor_qt.py",
                             str(REPO / "maps/synth3/fms_map.json"), "--host", "127.0.0.1", "--port", str(mport),
                             "--fms", base], REPO / "viewer")
        fms = Fms(base)

        def robot():
            return fms.get(f"/robots/{RID}")

        def wait(pred, timeout, step=0.1):
            end = time.time() + timeout
            while time.time() < end:
                try:
                    r = robot()
                except ProvisionError:       # 로봇이 아직 접속 전 (404)
                    r = None
                if r and r.get("state") and pred(r):
                    return r
                time.sleep(step)
            return None

        if not wait(lambda r: r.get("map_synced"), 60, 1):
            print("로봇이 맵 버전을 보고하지 않음")
            return 1
        job = fms.post("/sites/exp/jobs", {"commands": [{"type": "move", "target": a.target}], "robot_id": RID})
        fms.post(f"/sites/exp/jobs/{job['job_id']}/dispatch", {"robot_id": RID})
        jid = job["job_id"]
        print("주문:", jid, "->", a.target)

        def pose(r):
            p = r["state"]["pose"]
            return p["x"], p["y"]

        start = pose(robot())
        moving = wait(lambda r: r["state"]["state"] == "BUSY" and math.dist(pose(r), start) > 3.0, 60)
        if not check("주행 시작 (3 m 이동)", moving):
            return 1
        order_id = moving["state"]["order_id"]

        t0 = time.time()
        res = fms.post(f"/robots/{RID}/actions", {"action": "EMERGENCY_STOP", "reason": "e2e 시험"})
        check("EMERGENCY_STOP 수락 (202)", res.get("action_id", "").startswith("ESTOP-"), res.get("action_id", ""))
        stopped = wait(lambda r: r["state"]["state"] == "EMERGENCY", 2.0, 0.05)
        check("2초 안에 EMERGENCY 보고", stopped, f"{time.time() - t0:.2f}s")
        time.sleep(0.5)                                  # 감속 여유
        p1 = pose(robot())
        time.sleep(3.0)
        r = robot()
        check("비상정지 중 정지 유지 (3초 0.2 m 미만)", math.dist(p1, pose(r)) < 0.2, f"{math.dist(p1, pose(r)):.3f} m")
        check("비상정지 중 오더 유지", r["state"]["order_id"] == order_id, str(r["state"]["order_id"]))
        status = fms.get(f"/sites/exp/jobs/{jid}")["status"]
        check("비상정지 중 작업 유지", status in ("assigned", "working"), status)

        res = fms.post(f"/robots/{RID}/actions", {"action": "RELEASE_ESTOP"})
        check("RELEASE_ESTOP 수락 (202)", res.get("action_id", "").startswith("RELESTOP-"), res.get("action_id", ""))
        resumed = wait(lambda r: r["state"]["state"] != "EMERGENCY", 3.0, 0.05)
        check("해제 뒤 EMERGENCY 풀림", resumed, resumed and resumed["state"]["state"])
        p2 = pose(robot())
        moved = wait(lambda r: math.dist(p2, pose(r)) > 1.0, 15)
        check("해제 뒤 이어서 주행 (1 m)", moved)
        end = time.time() + a.timeout
        while time.time() < end:
            status = fms.get(f"/sites/exp/jobs/{jid}")["status"]
            if status in ("success", "failed", "canceled"):
                break
            time.sleep(1)
        check("작업 완료 (success)", status == "success", status)
        alerts = fms.get("/alerts?site=exp&open=false")
        items = alerts if isinstance(alerts, list) else alerts.get("alerts", [])
        check("무응답 알림 없음", not any(x.get("rule") == "estop_timeout" for x in items))
        ev = fms.get(f"/events?site=exp&kind=robot.command&limit=50")["events"]
        check("명령 이벤트 기록", {e["data"].get("command") for e in ev} >= {"EMERGENCY_STOP", "RELEASE_ESTOP"})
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
