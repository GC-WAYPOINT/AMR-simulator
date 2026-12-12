#!/usr/bin/env python3
"""실제 FMS(8000) angled 맵 연속 운전 시험: 로봇 9대(서·북·동 충전소 3대씩)를 충전소 진입 노드에 띄우고 오더를 낸다.

    .venv/bin/python experiments/angled_live_run.py [--minutes 30] [--interval 30] [--route-policy rule] [--viewer]

명령은 리포 루트(AMR-simulator)에서 실행한다. 브로커(1883)와 FMS(8000)는 미리 떠 있어야 하고, FMS 의 학습용벤더 현장에
angled 맵(활성 버전)과 목적지(서쪽 작업지점 1~6, 호실 101~109·181~186·191~197, 충전소 14곳)가 있어야 한다
(AMR-fms `tools/restore_site_maps.py`).

시나리오 (c2_live_run.py 를 angled 맵에 맞춰 바꾼 것)
- 오더: 서쪽 작업지점(상차) 무작위 -> 3 초 대기(pickup) -> 호실 무작위(하차 22곳) -> 3 초 대기(drop). --interval 초에 하나,
  pending 이 --max-pending 이상이면 게시하지 않는다.
- 로봇: 서쪽·북쪽·동쪽 충전소 A~C 의 진입 노드에서 시작 (각 3대). 오더가 끝날 때마다 충전소로 돌아간다:
  충전 정책 return_to_charger 로, 일을 마친 로봇은 FMS 가 가까운 빈 충전소로 보내 95% 까지 채우고(release) 충전소에 서 있을 때만
  다음 작업을 받는다 (AMR-fms v0.9.3 이후 정책. 이전 FMS 에서는 PUT /charging 이 거절된다).
- 로봇 설정은 런처 값(복도 중앙 주행 끔, PSO 경로 다듬기 켬)과 같고 감지 7 m, 충전 속도 0.1 %/s, 시작 배터리 30~100.
- 끝나면 로봇과 오더는 FMS 에 남긴다. 로봇 프로세스만 끈다.
"""
from __future__ import annotations

import argparse
import json
import os
import random
import signal
import subprocess
import sys
import tempfile
import time
from collections import Counter
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from provision import Fms  # noqa: E402

REPO = Path(__file__).resolve().parent.parent
SITE = "learn_vendor"
MAP_ID = "b701217f-65e6-490d-bd08-c063e86a44ad"      # angled
TERMINAL = ("success", "failed", "canceled")
PICK_S = DROP_S = 3
# 런처 설정 화면: 복도 중앙 주행 끔(--no-center-path), PSO 경로 다듬기(--path-refine), 나머지는 화면 값.
ROBOT_ARGS = ["--robot-width", "0.52", "--robot-length", "0.72", "--max-velocity", "1.2",
              "--max-acceleration", "0.65", "--battery", "100", "--battery-low", "10", "--battery-critical", "5",
              "--battery-accel-drain", "0",
              "--battery-load-factor", "0", "--battery-variation", "0",
              "--speed-noise", "0.05", "--friction", "0.95", "--mass", "100", "--time-scale", "1",
              "--loc-rate", "5", "--loc-noise-xy", "0.02", "--loc-noise-theta", "0.01", "--loc-gain", "0.15",
              "--loc-dropout", "0.05",
              "--no-center-path", "--path-refine"]
# 오더마다 충전소로 돌아가게: return_to_charger (작업을 마친 로봇은 충전소로 가고, 충전소에 서 있을 때만 일반 작업을 받는다).
# release 95: 충전소에서 이만큼 채운 뒤 다음 작업을 받는다. min_job_charge 는 낮게 둔다 (높이면 먼 로봇이 작업을 못 받는다).
CHARGING = {"enabled": True, "return_to_charger": True, "low": 20, "critical": 10, "release": 95, "min_job_charge": 20}
def home_docks(robots: int) -> list[str]:
    """로봇 시작 자리: 서·북·동 충전소에 같은 수씩 (9대 = 구역당 3대 A~C, 12대 = 구역당 4대 A~D)."""
    per = -(-robots // 3)
    return [f"{side} 충전소 {c}" for side in ("서쪽", "북쪽", "동쪽") for c in "ABCDE"[:per]]
DROP_NAMES = [str(n) for n in (*range(101, 110), *range(181, 187), *range(191, 198))]


def drain_jobs(fms, robots, extra_ids=(), timeout=60.0, log=print):
    """시험 로봇의 작업과 이 시험이 낸 작업 중 끝나지 않은 것을 취소하고 끝날 때까지 기다린다.
    로봇을 끄기 전에 해야 한다: 진행 중 작업이 로봇 끊김으로 실패하면 FMS 가 재시도 복제나 적재 후 하차(DROP_ONLY)
    작업을 만들어 다음 시험의 로봇에 먼저 배정한다 (측정이 오염된다)."""
    terminal = ("success", "failed", "canceled")
    extra = set(extra_ids)
    asked = set()
    end = time.time() + timeout
    while True:
        live = [j for j in fms.get(f"/sites/{SITE}/jobs")
                if j["status"] not in terminal and (j.get("robot_id") in robots or j["job_id"] in extra)]
        if not live:
            return 0
        if time.time() > end:
            log(f"  작업 정리 시간 초과: 남은 {len(live)}건 {[j['job_id'] for j in live]}")
            return len(live)
        for j in live:
            if j["job_id"] not in asked and j["status"] != "canceling":
                try:
                    fms.post(f"/sites/{SITE}/jobs/{j['job_id']}/cancel", {})
                except Exception as exc:
                    log(f"  취소 실패 {j['job_id']}: {exc}")
                asked.add(j["job_id"])
        time.sleep(1)


def fetch_events(fms, t0, t1, kind=None):
    """[t0, t1] 의 이 현장 이벤트 (오래된 것부터). API 는 최신순 limit 개라 until 을 당겨 가며 읽는다."""
    out, until = [], t1
    while True:
        q = f"/events?site={SITE}&since={t0}&until={until}&limit=1000" + (f"&kind={kind}" if kind else "")
        r = fms.get(q)["events"]
        if not r:
            break
        out += r
        until = min(e["ts"] for e in r) - 1e-6
        if len(r) < 1000:
            break
    return sorted(out, key=lambda e: e["id"])


def door_stats(fms, t0, t1):
    """존별 서서 기다린 시간 합과 자동문별 통과(진입 허가) 수. 문 분산 효과를 보려고 남긴다."""
    try:
        zones = {z["zone_id"]: z["name"] for z in fms.get(f"/sites/{SITE}/maps/{MAP_ID}/files/annotations.json")["zones"]}
    except Exception:
        zones = {}
    waits, passes = Counter(), Counter()
    for e in fetch_events(fms, t0, t1, "traffic.wait_end"):
        d = e.get("data") or {}
        waits[zones.get(d.get("zone_id"), d.get("zone_id") or "-")] += float(d.get("seconds") or 0)
    for e in fetch_events(fms, t0, t1, "traffic.reserve"):
        d = e.get("data") or {}
        if d.get("lease_kind") == "zone":
            passes[zones.get(d.get("zone_id"), d.get("zone_id") or "-")] += 1
    door = lambda c: {k: round(v, 1) for k, v in sorted(c.items()) if "자동문" in k}
    return {"zone_wait_s": {k: round(v, 1) for k, v in waits.most_common()}, "door_wait_s": door(waits),
            "door_passes": door(passes), "total_wait_s": round(sum(waits.values()), 1)}


def export_dataset(fms, logs, t0, t1, seed, policy, profile):
    """ai.dataset 입력: meta.json + events.jsonl (State 는 남기지 않는다: 혼잡 모델은 이벤트만 쓴다)."""
    with open(logs / "events.jsonl", "w") as f:
        for e in fetch_events(fms, t0, t1):
            f.write(json.dumps(e, ensure_ascii=False) + "\n")
    (logs / "state.jsonl").write_text("")
    (logs / "meta.json").write_text(json.dumps({
        "run_id": logs.name if logs.name.startswith("run") is False else f"{logs.parent.name}_{logs.name}",
        "seed": seed, "started_at": t0, "ended_at": t1, "warmup_s": 120, "map_id": MAP_ID,
        "route_policy": policy, "profile": profile, "valid": True}, ensure_ascii=False, indent=2))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--fms", default="http://127.0.0.1:8000")
    ap.add_argument("--broker-host", default="127.0.0.1")
    ap.add_argument("--broker-port", type=int, default=1883)
    ap.add_argument("--robots", type=int, default=9)
    ap.add_argument("--prefix", default="AMR-ANG")
    ap.add_argument("--minutes", type=float, default=30)
    ap.add_argument("--interval", type=float, default=30, help="오더 하나를 내는 간격 (초)")
    ap.add_argument("--max-pending", type=int, default=10, help="pending 이 이만큼이면 오더를 내지 않는다")
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--idle-drain", type=float, default=0.0037, help="로봇 --battery-idle-drain (%%/s)")
    ap.add_argument("--move-drain", type=float, default=0.0187, help="로봇 --battery-move-drain (%%/s, 최고 속도일 때)")
    ap.add_argument("--robot-args", default="", help="robot_client 에 더 넘길 인자 (쉼표로 구분, 예: --closing-horizon,0)")
    ap.add_argument("--sensor-range", type=float, default=7.0, help="로봇 감지 범위 (m)")
    ap.add_argument("--charge-rate", type=float, default=0.1, help="로봇 충전 속도 (%%/s)")
    ap.add_argument("--battery-start", default="30,100", help="로봇 시작 배터리 범위 MIN,MAX (로봇마다 seed 로 고정)")
    ap.add_argument("--charging", help="FMS 충전 정책 JSON (없으면 기본 CHARGING)")
    ap.add_argument("--route-policy", choices=["distance", "rule", "ai"], help="FMS 경로 정책 (없으면 바꾸지 않는다)")
    ap.add_argument("--profile", choices=["uniform", "surge", "wave"], default="uniform")
    ap.add_argument("--scenario", choices=["west", "shuttle"], default="west",
                    help="west: 서쪽 작업지점 상차 -> 호실 하차. shuttle: 호실 101~109 <-> 191~197 왕복 (남쪽 통로 1 이 최단이라 몰린다)")
    ap.add_argument("--drop-groups", default="",
                    help="하차 목적지 묶음: '이름=칸번호,...;이름=...'. 주면 오더 하차를 'group:<이름>' 으로 내고 FMS 가 칸을 고른다")
    ap.add_argument("--wave-every", type=float, default=300.0, help="wave: 묶음 오더를 내는 간격 (초)")
    ap.add_argument("--wave-size", type=int, default=6, help="wave: 한 번에 내는 묶음 오더 수 (pending 상한과 별개)")
    ap.add_argument("--wave-groups", default="1,2,3,4;9,10,11,12",
                    help="wave: 묶음마다 차례로 돌아가며 쓸 하차칸 무리 (세미콜론으로 무리 구분)")
    ap.add_argument("--surge-cycle", type=float, default=600.0)
    ap.add_argument("--surge-len", type=float, default=300.0)
    ap.add_argument("--surge-drops", default="9,10,11,12", help="몰릴 하차칸 번호")
    ap.add_argument("--surge-share", type=float, default=0.85)
    ap.add_argument("--dataset", action="store_true", help="끝나면 events.jsonl·meta.json 을 남긴다")
    ap.add_argument("--viewer", action="store_true")
    ap.add_argument("--logs", help="기록 폴더 (없으면 logs/c2live_<시각>)")
    a = ap.parse_args()

    fms = Fms(a.fms)
    rng = random.Random(a.seed)
    logs = Path(a.logs) if a.logs else REPO / "logs" / f"angledlive_{time.strftime('%m%d_%H%M%S')}"
    logs.mkdir(parents=True, exist_ok=True)
    tmp = Path(tempfile.mkdtemp(prefix="angledlive_"))
    procs: list[subprocess.Popen] = []

    def spawn(name, cmd, cwd):
        p = subprocess.Popen(cmd, cwd=cwd, stdout=open(logs / f"{name}.log", "w"), stderr=subprocess.STDOUT)
        procs.append(p)
        return p

    def stop_all(*_):
        for p in procs:
            if p.poll() is None:
                p.terminate()

    signal.signal(signal.SIGTERM, lambda *_: (_ for _ in ()).throw(KeyboardInterrupt))

    import urllib.request   # /health 는 /api/v1 밖이라 Fms 로 못 부른다
    h = json.load(urllib.request.urlopen(a.fms.rstrip("/") + "/health", timeout=5))
    if not h.get("mqtt_connected"):
        raise SystemExit(f"FMS 가 MQTT 브로커에 연결돼 있지 않다: {h}")

    locs = {l["name"]: l for l in fms.get(f"/sites/{SITE}/locations") if l.get("map_id") == MAP_ID}
    picks = sorted(n for n in locs if n.startswith("서쪽 작업지점"))
    drops = [n for n in DROP_NAMES if n in locs]
    all_docks = {d["name"]: d for d in fms.get(f"/sites/{SITE}/maps/{MAP_ID}/docking-stations")}
    docks = [all_docks[n] for n in home_docks(a.robots) if n in all_docks]
    if len(docks) < a.robots or len(drops) != len(DROP_NAMES) or not picks:
        raise SystemExit(f"목적지 부족: 충전소 {len(docks)}/{a.robots}, 호실 {len(drops)}/{len(DROP_NAMES)}, 상차 {len(picks)}")
    robots = [f"{a.prefix}{i:02d}" for i in range(1, a.robots + 1)]
    print(f"상차 {len(picks)}곳, 호실 {len(drops)}곳, 시작 충전소 {[d['name'] for d in docks]}, 로봇 {robots[0]}..{robots[-1]}", flush=True)

    registered = {r["robot_id"] for r in fms.get(f"/sites/{SITE}/robots")}
    stray = sorted(r["robot_id"] for r in fms.get(f"/sites/{SITE}/robots") if r["map_id"] == MAP_ID and r["robot_id"] not in robots)
    if stray:   # 이 맵에 등록됐는데 켜지 않은 로봇이 있으면 교통 제어가 모든 점유 존을 막는다 (위치를 모르는 로봇)
        raise SystemExit(f"이 맵에 등록됐지만 시험에 쓰지 않는 로봇이 있다: {stray}. 등록을 지우거나 --robots 를 맞춰라 (DELETE /sites/{SITE}/robots/<id>)")
    for rid in robots:
        if rid not in registered:
            fms.post(f"/sites/{SITE}/robots", {"robot_id": rid, "map_id": MAP_ID})
    charging = json.loads(a.charging) if a.charging else CHARGING
    fms._send("PUT", f"/sites/{SITE}/charging", json.dumps(charging).encode(), "application/json")
    print("충전 정책:", charging, flush=True)
    if a.route_policy:
        fms._send("PUT", f"/sites/{SITE}/maps/{MAP_ID}/traffic", json.dumps({"route_policy": a.route_policy}).encode(),
                  "application/json")
    route_policy = fms.get(f"/sites/{SITE}/maps/{MAP_ID}/traffic").get("route_policy")
    print("경로 정책:", route_policy, flush=True)
    robot_args = ROBOT_ARGS + ["--battery-idle-drain", str(a.idle_drain), "--battery-move-drain", str(a.move_drain),
                               "--sensor-range", str(a.sensor_range), "--battery-charge-rate", str(a.charge_rate)] + a.robot_args.replace(",", " ").split()
    print("로봇 인자:", " ".join(robot_args), flush=True)
    lo, hi = (float(v) for v in a.battery_start.split(","))
    start_rng = random.Random(a.seed * 7919)
    start_battery = {rid: round(start_rng.uniform(lo, hi), 1) for rid in robots}
    print("시작 배터리:", start_battery, flush=True)
    surge_drops = [f"하차칸 {n}" for n in a.surge_drops.split(",") if f"하차칸 {n}" in drops]
    drop_groups = {}
    for part in filter(None, (x.strip() for x in a.drop_groups.split(";"))):
        gname, cells = part.split("=", 1)
        drop_groups[gname.strip()] = [f"하차칸 {c.strip()}" for c in cells.split(",") if f"하차칸 {c.strip()}" in drops]
    if drop_groups:
        fms._send("PUT", f"/sites/{SITE}/target-groups", json.dumps({"groups": drop_groups}).encode(), "application/json")
        print("하차 묶음:", {k: len(v) for k, v in drop_groups.items()}, flush=True)
    group_targets = [f"group:{g}" for g in drop_groups]

    rooms_a = [n for n in DROP_NAMES if n.isdigit() and 101 <= int(n) <= 109]
    rooms_b = [n for n in DROP_NAMES if n.isdigit() and 191 <= int(n) <= 197]

    def next_pick_drop(elapsed):
        if a.scenario == "shuttle":   # 한쪽 호실 무리에서 상차해 반대쪽 무리에 하차 (방향은 절반씩)
            src, dst = (rooms_a, rooms_b) if rng.random() < 0.5 else (rooms_b, rooms_a)
            return rng.choice(src), rng.choice(dst)
        return rng.choice(picks), choose_drop(elapsed)

    def choose_drop(elapsed):
        if group_targets:
            return rng.choice(group_targets)
        if a.profile == "surge" and surge_drops and (elapsed % a.surge_cycle) < a.surge_len \
                and rng.random() < a.surge_share:
            return rng.choice(surge_drops)
        return rng.choice(drops)

    summary = {}
    try:
        for rid, d in zip(robots, docks):
            ap_ = d["approach"]
            spawn(rid, [str(REPO / "build/bin/robot_client"), "--id", rid, "--host", a.broker_host,
                        "--port", str(a.broker_port), "--x", str(ap_["x"]), "--y", str(ap_["y"]),
                        "--theta", str(ap_["theta"]), "--map-cache", str(tmp / f"cache-{rid}"),
                        "--seed", str(a.seed), *robot_args, "--battery", str(start_battery[rid])], REPO)
            time.sleep(0.3)
        if a.viewer:
            spawn("viewer", [str(REPO / ".venv/bin/python"), "tools/fleet_monitor_qt.py", "--host", a.broker_host,
                             "--port", str(a.broker_port), "--fms", a.fms,
                             "--map-cache", str(tmp / f"cache-{robots[0]}")], REPO / "viewer")
        end = time.time() + 180
        while time.time() < end:
            rs = {r["robot_id"]: r for r in fms.get("/robots")["robots"]}
            if all((rs.get(r) or {}).get("map_synced") for r in robots):
                break
            time.sleep(1)
        else:
            print("맵 동기화 안 된 로봇:", [r for r in robots if not (rs.get(r) or {}).get("map_synced")])
            return 1
        # 이전 시험에서 넘어온 작업(재시도 복제, 적재 후 하차 등)이 이 로봇들에 붙어 있으면 먼저 정리한다
        left = [j["job_id"] for j in fms.get(f"/sites/{SITE}/jobs")
                if j["status"] not in TERMINAL and (j.get("robot_id") in robots or j.get("retry_of"))]
        if left:
            print(f"  이전 시험의 남은 작업 {len(left)}건 취소: {left}", flush=True)
            drain_jobs(fms, robots, left)
        print("로봇 모두 맵 동기화 완료. 시험 시작", flush=True)

        mine: dict[str, dict] = {}                # 내가 낸 job_id -> 기록
        t0 = time.time()
        err_log, dead_log = [], []
        next_order = t0
        last_print = t0
        cap_hit = 0
        errors = Counter()
        err_seen: dict[str, float] = {}
        # 이전 시험의 이벤트가 FMS 에 남아 있으므로 지금까지의 마지막 번호부터 읽는다 (옛 교착이 섞이지 않게)
        last = fms.get(f"/events?site={SITE}&limit=1")["events"]
        events_after = max((e["id"] for e in last), default=0)
        ev_count = Counter()
        wave_groups = [[f"하차칸 {n.strip()}" for n in g.split(",") if f"하차칸 {n.strip()}" in drops]
                       for g in a.wave_groups.split(";")]
        wave_groups = [g for g in wave_groups if g]
        if group_targets:
            wave_groups = [[t] for t in group_targets]   # 묶음 오더: 한 번에 같은 묶음으로 몰아 낸다
        wave_index, next_wave = 0, t0 + 60.0      # 첫 묶음은 1 분 뒤 (로봇이 흩어진 다음)
        while time.time() - t0 < a.minutes * 60:
            now = time.time()
            jobs = {j["job_id"]: j for j in fms.get(f"/sites/{SITE}/jobs") if not j.get("system")}
            for jid, rec in mine.items():
                j = jobs.get(jid)
                if j:
                    rec["status"] = j["status"]
                    if j["status"] in TERMINAL and "end" not in rec:
                        rec["end"] = now
                    if j.get("robot_id"):
                        rec["robot"] = j["robot_id"]
            pending = sum(1 for r in mine.values() if r["status"] == "pending")
            if now >= next_order:
                if pending >= a.max_pending:
                    cap_hit += 1
                else:
                    p, d = next_pick_drop(now - t0)
                    job = fms.post(f"/sites/{SITE}/jobs", {"auto_assign": True, "commands": [
                        {"type": "pickup", "target": p, "duration": PICK_S},
                        {"type": "drop", "target": d, "duration": DROP_S}]})
                    mine[job["job_id"]] = {"pick": p, "drop": d, "start": now, "status": job["status"]}
                next_order += a.interval
            if a.profile == "wave" and wave_groups and now >= next_wave:
                group = wave_groups[wave_index % len(wave_groups)]
                for _ in range(a.wave_size):
                    p, d = rng.choice(picks), rng.choice(group)
                    job = fms.post(f"/sites/{SITE}/jobs", {"auto_assign": True, "commands": [
                        {"type": "pickup", "target": p, "duration": PICK_S},
                        {"type": "drop", "target": d, "duration": DROP_S}]})
                    mine[job["job_id"]] = {"pick": p, "drop": d, "start": now, "status": job["status"], "wave": wave_index}
                print(f"  [wave {wave_index}] {a.wave_size}건 -> {', '.join(sorted(set(group)))}", flush=True)
                wave_index += 1
                next_wave += a.wave_every
            rs = {r["robot_id"]: r for r in fms.get("/robots")["robots"] if r["robot_id"] in robots}
            for rid, r in rs.items():
                st = (r.get("state") or {}).get("state")
                if st == "ERROR" and rid not in err_seen:
                    err_seen[rid] = now
                    errors[rid] += 1
                    pose = (r.get("state") or {}).get("pose") or {}
                    err_log.append({"t_min": round((now - t0) / 60, 1), "robot": rid,
                                    "x": round(pose.get("x", 0), 2), "y": round(pose.get("y", 0), 2),
                                    "errors": (r.get("state") or {}).get("errors")})
                    print(f"  !! {rid} ERROR {(r.get('state') or {}).get('error') or ''}", flush=True)
                elif st != "ERROR":
                    err_seen.pop(rid, None)
            try:
                evs = fms.get(f"/events?site={SITE}&after_id={events_after}&limit=2000")["events"]
                for e in sorted(evs, key=lambda e: e["id"]):
                    events_after = max(events_after, e["id"])
                    ev_count[e["kind"]] += 1
                    if e["kind"].startswith("traffic.deadlock"):
                        dead_log.append({"t_min": round((e["ts"] - t0) / 60, 1), "kind": e["kind"], "data": e.get("data")})
                    if e["kind"] in ("traffic.deadlock", "traffic.collision_risk"):
                        print(f"  !! {e['kind']} {e.get('robot_id') or ''} {e.get('detail') or ''}"[:160], flush=True)
            except Exception:
                pass
            if now - last_print >= 60:
                last_print = now
                c = Counter(r["status"] for r in mine.values())
                states = Counter((r.get("state") or {}).get("state") for r in rs.values())
                print(f"[{int((now - t0) // 60):3d}분] 생성 {len(mine)} 완료 {c['success']} 진행 {c['active'] + c['assigned']}"
                      f" pending {c['pending']} 실패 {c['failed']} 취소 {c['canceled']} | 로봇 {dict(states)}", flush=True)
            time.sleep(2)
        # 끝날 때 로봇 위치·상태·작업 대기 사유 (정체가 어디서 났는지 보려고)
        final = []
        try:
            jobs_now = {j.get("robot_id"): j for j in fms.get(f"/sites/{SITE}/jobs")
                        if j["status"] not in TERMINAL and j.get("robot_id") in robots}
            for r in fms.get("/robots")["robots"]:
                if r["robot_id"] not in robots:
                    continue
                st = r.get("state") or {}
                pose = st.get("pose") or {}
                j = jobs_now.get(r["robot_id"]) or {}
                final.append({"robot": r["robot_id"], "x": round(pose.get("x", 0), 2), "y": round(pose.get("y", 0), 2),
                              "state": st.get("state"), "sub_state": st.get("sub_state"), "job": j.get("job_id"),
                              "waiting": j.get("traffic_waiting"), "targets": [c.get("target") for c in j.get("commands", [])]})
        except Exception as exc:
            print(f"끝 상태 기록 실패: {exc}", flush=True)
        c = Counter(r["status"] for r in mine.values())
        dur = sorted(r["end"] - r["start"] for r in mine.values() if r["status"] == "success" and "end" in r)
        per_robot = Counter(r.get("robot") for r in mine.values() if r["status"] == "success")
        summary = {"minutes": a.minutes, "created": len(mine), "status": dict(c), "cap_hit": cap_hit,
                   "completed_per_hour": round(c["success"] / (a.minutes / 60), 1),
                   "lead_time_s": {"median": round(dur[len(dur) // 2], 1) if dur else None,
                                   "p90": round(dur[int(len(dur) * 0.9)], 1) if dur else None},
                   "per_robot_done": dict(per_robot), "robot_errors": dict(errors),
                   "events": {k: v for k, v in ev_count.items() if k.startswith(("traffic", "charge"))},
                   "started_at": time.strftime("%Y-%m-%d %H:%M:%S", time.localtime(t0)),
                   "ended_at": time.strftime("%Y-%m-%d %H:%M:%S"),
                   "settings": {"robots": a.robots, "interval_s": a.interval, "max_pending": a.max_pending,
                                "seed": a.seed, "pick_s": PICK_S, "drop_s": DROP_S, "charging": charging,
                                "robot_args": robot_args, "route_policy": route_policy, "profile": a.profile,
                                "scenario": a.scenario, "surge": {"cycle_s": a.surge_cycle, "len_s": a.surge_len, "drops": surge_drops,
                                          "share": a.surge_share} if a.profile == "surge" else None,
                                "drop_groups": drop_groups or None,
                                "wave": {"every_s": a.wave_every, "size": a.wave_size, "groups": a.wave_groups}
                                if a.profile == "wave" else None,
                                "start_battery": start_battery},
                   "errors_detail": err_log, "deadlocks": dead_log, "final_robots": final,
                   "jobs": [{"job_id": k, **{kk: (round(vv, 1) if isinstance(vv, float) else vv) for kk, vv in v.items()}}
                            for k, v in mine.items()]}
        summary.update(door_stats(fms, t0, time.time()))
        (logs / "summary.json").write_text(json.dumps(summary, ensure_ascii=False, indent=2))
        if a.dataset:
            export_dataset(fms, logs, t0, time.time(), a.seed, route_policy, a.profile)
        print("\n== 결과 ==\n" + json.dumps(summary, ensure_ascii=False, indent=2), flush=True)
    except KeyboardInterrupt:
        print("중단", flush=True)
    finally:
        try:   # 로봇을 끄기 전에 작업을 끝내 둔다 (다음 시험으로 넘어가지 않게)
            n = drain_jobs(fms, robots, [k for k in locals().get("mine", {})], log=lambda m: print(m, flush=True))
            print(f"작업 정리 완료 (남은 {n}건)", flush=True)
        except Exception as exc:
            print(f"작업 정리 실패: {exc}", flush=True)
        stop_all()
        print(f"로그 {logs}", flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
