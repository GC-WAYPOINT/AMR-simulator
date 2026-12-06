#!/usr/bin/env python3
"""실험 러너 (SIM-12, 설계서 FL-05 · 그림 6.50 · 6.57). 시나리오 YAML 하나를 seed 마다 무인으로 돌리고 실행 폴더를 남긴다.

    .venv/bin/python experiments/runner.py run --scenario experiments/scenarios/ext08-r10.yaml --seed 901   # 리포 루트에서
    .venv/bin/python experiments/runner.py run --scenario cond4-r10 --fms https://… --all-seeds          # FMS 에 저장된 시나리오
    ... --viewer        플릿 뷰어 창을 띄운다
    ... --duration 120  시나리오의 duration_sec 대신 (짧게 확인할 때)
    ... --upload        끝난 뒤 실행 폴더를 gs://$WAYPOINT_BUCKET/raw/{run_id}/ 로 올린다 (FR-S-17 · AIS-03, upload_run.py)
    ... --strict        판정(checks) 중 하나라도 실패하면 종료 코드 1
    ... --drain 180     실행 시간이 끝난 뒤 새 미션 없이 남은 작업을 기다리는 최대 초 (처리량은 실행 시간으로 나눈다)

seed 하나 = 실행 하나. 실행마다 격리 브로커 + FMS(빈 포트, 임시 데이터) + 로봇 N대를 띄운다 (운영 중인 1883 브로커는 쓰지 않는다).
FMS 의 시나리오 검증 API(API-139)로 YAML 을 먼저 검사하므로 화면(SC-A12)과 같은 규칙이다.

현장: 시나리오의 site_id/map_id 는 `--spec`(기본 experiments/sites/synth3_ops.json = synth3 + 스테이션 대기 지점·보관·버퍼,
현장 exp · 맵 floor-1)으로 등록한 현장을 가리켜야 한다. 로봇 시작 위치는 스펙의 robot_starts 를 서·동 번갈아 쓴다 (10곳).

시나리오 키 → 러너 동작 (구현 범위, 나머지는 meta.json 에만 기록하고 경고):
  robots · seeds · duration_sec · warmup_sec   로봇 대수, 로봇 물리 난수 seed, 실행 시간, 데이터셋 워밍업(meta.warmup_s)
  traffic_control                              ZONE/RESERVATION = 맵 교통 설정 PUT, NONE = 점유 존 없이 등록
  missions                                     arrival(poisson·uniform·fixed) · rate_per_hour · mix · stations · priority_dist · due_sec
                                               → 게시판 작업(auto_assign) PICK→DROP. 미션 요청 API(FR-U-08, AMR-fms#12)가 생기기 전까지의
                                               대역이다. 유형별 출발·도착 용도: SUPPLY 보관(storage)→스테이션, RETRIEVE 스테이션→버퍼,
                                               RETURN 스테이션→보관, EXCHANGE = RETRIEVE + SUPPLY 두 작업 (선행관계 없음, FR-S-20 전).
                                               그 용도의 location 이 스펙에 없으면 스테이션끼리 옮긴다 (synth3 는 스테이션뿐).
  faults                                       at_sec 에 API-067 로 주입 (robot 생략 시 seed 로 고른 로봇)
  inventory                                    시나리오 파일 옆(또는 experiments/inventories/)의 CSV 를 자재·컨테이너 API 로 등록
  robot.speed_noise(_pct)                      로봇 --speed-noise (비율)
  allocator · ai                               기록만 (할당 전략 FR-S-04·23, AI 연결 FR-S-15 는 FMS 설정이 아직 없다)

실행 폴더 runs/{run_id}/ (AI 데이터셋 입력 계약, AMR-fms ai/dataset.py):
  meta.json         시나리오·seed·대수·조건·커밋 해시·CPU 최대(AIS-02), warmup_s, 시나리오 sha256, 경고
  mqtt.jsonl.gz     fms/v1/# 원시 메시지 (AIS-01)
  state.jsonl       로봇 State 행 (mqtt 기록에서 뽑음)
  events.jsonl      FMS 이벤트 (2초마다 after_id 로 받아 이어 쓴다)
  reservations.jsonl 5초마다 맵 교통 스냅샷 (점유 존 lease · 시공간 예약)
  faults.jsonl      장애 주입 구간 {robot, type, t_start, t_end, fault_id} (AI-3 라벨)
  jobs.json         끝난 뒤 작업 전체, missions.jsonl 러너가 낸 미션(작업) 목록
  summary.json      지표 (처리량·완료 시간·납기 지연률·교착·정체·오류·최소 간격)와 판정 checks
  logs/             브로커·FMS·로봇 로그
"""
from __future__ import annotations

import argparse
import csv
import datetime as dt
import gzip
import hashlib
import json
import math
import os
import random
import shutil
import subprocess
import sys
import tempfile
import time
from pathlib import Path

import yaml

sys.path.insert(0, str(Path(__file__).resolve().parent))
from mqtt_logger import MqttLogger, read_records  # noqa: E402
from provision import Fms, ProvisionError, provision  # noqa: E402
from run_meta import RunMeta  # noqa: E402
from run_monitor import RunMonitor  # noqa: E402
from smoke_synth3 import free_port, wait_http  # noqa: E402

REPO = Path(__file__).resolve().parent.parent
FMS_DIR = Path(os.environ.get("AMR_FMS_DIR", REPO.parent / "AMR-fms"))
DEFAULT_SPEC = REPO / "experiments" / "sites" / "synth3_ops.json"   # synth3 + 대기 지점·보관·버퍼 (현장 exp · 맵 floor-1 같음)
SITE = "exp"
ROBOT_WIDTH = 0.5                      # robot_client 기본 폭. 몸체 원판 반지름 = 폭/2 - 0.04 (physics_world.hpp kBodySkin)
BODY_RADIUS = ROBOT_WIDTH / 2 - 0.04
MIX_DEFAULT = {"SUPPLY": 1.0}
# 유형 → (출발 용도, 도착 용도). "station" 쪽은 미션의 대상 스테이션이다.
ROLES = {"SUPPLY": ("storage", "station"), "RETRIEVE": ("station", "buffer"), "RETURN": ("station", "storage")}
TERMINAL = ("success", "failed", "canceled")


# -- 시나리오 ------------------------------------------------------------------

def load_scenario(ref: str, fms_url: str | None = None, key: str | None = None) -> tuple[str, dict, Path | None]:
    """파일 경로 또는 FMS 에 저장된 시나리오 이름 → (YAML 원문, dict, 파일 폴더)."""
    path = Path(ref)
    if path.suffix in (".yaml", ".yml") or path.exists():
        text = path.read_text(encoding="utf-8")
        return text, yaml.safe_load(text), path.resolve().parent
    if not fms_url:
        raise SystemExit(f"시나리오 파일이 없다: {ref} (FMS 에 저장된 이름이면 --fms 를 준다)")
    items = Fms(fms_url, key=key).get(f"/experiments/scenarios?name={ref}")["items"]
    if not items:
        raise SystemExit(f"FMS 에 시나리오가 없다: {ref}")
    text = items[0]["yaml"]
    return text, yaml.safe_load(text), None


def speed_noise(data: dict) -> float:
    robot = data.get("robot") or {}
    if robot.get("speed_noise") is not None:
        return float(robot["speed_noise"])
    if robot.get("speed_noise_pct") is not None:
        return float(robot["speed_noise_pct"]) / 100
    return 0.0


def unsupported(data: dict) -> list[str]:
    out = []
    if data.get("allocator"):
        out.append(f"allocator={data['allocator']} 는 기록만 한다 (할당 전략 FR-S-04·23 미구현, FMS 기본 배정)")
    if data.get("ai"):
        out.append(f"ai={data['ai']} 는 기록만 한다 (FMS 에 실험별 AI 켜기 설정이 아직 없다)")
    robot = data.get("robot") or {}
    for k in ("dynamic_obstacles", "path_refine"):
        if robot.get(k):
            out.append(f"robot.{k} 는 아직 러너가 로봇에 넘기지 않는다")
    return out


# -- 미션 발생 -------------------------------------------------------------------

def arrival_times(missions: dict, duration: float, rng: random.Random) -> list[float]:
    """미션 발생 시각 (실행 시작 기준 초). poisson = 지수 간격, uniform = 평균의 0.5~1.5배, fixed = 평균 간격."""
    rate = float(missions.get("rate_per_hour") or 0)
    if rate <= 0:
        return []
    mean = 3600.0 / rate
    kind = missions.get("arrival", "poisson")
    out, t = [], 0.0
    while True:
        if kind == "poisson":
            t += rng.expovariate(1.0 / mean)
        elif kind == "uniform":
            t += rng.uniform(0.5 * mean, 1.5 * mean)
        else:
            t += mean
        if t >= duration:
            return out
        out.append(round(t, 3))


def pick_weighted(weights: dict, rng: random.Random):
    keys = [k for k, w in weights.items() if w and w > 0]
    total = sum(weights[k] for k in keys)
    r = rng.uniform(0, total)
    for k in keys:
        r -= weights[k]
        if r <= 0:
            return k
    return keys[-1]


def plan_mission(kind: str, locations: dict[str, list[str]], stations: list[str], rng: random.Random) -> list[tuple]:
    """미션 하나 → [(유형, 출발, 도착), …]. locations = 용도 → 이름 목록."""
    if kind == "EXCHANGE":
        station = rng.choice(stations)
        return plan_mission("RETRIEVE", locations, [station], rng) + plan_mission("SUPPLY", locations, [station], rng)
    src_role, dst_role = ROLES[kind]
    station = rng.choice(stations)

    def other(role):
        names = [n for n in locations.get(role, []) if n != station]
        if names:
            return rng.choice(names)
        return rng.choice([n for n in locations.get("station", []) if n != station] or [station])   # 대역: 스테이션끼리

    src = station if src_role == "station" else other(src_role)
    dst = station if dst_role == "station" else other(dst_role)
    return [(kind, src, dst)]


def mission_priority(missions: dict, rng: random.Random) -> int:
    dist = missions.get("priority_dist")
    if not dist:
        return 0
    return int(pick_weighted({i + 1: w for i, w in enumerate(dist)}, rng))


# -- 기록 가공 -------------------------------------------------------------------

def state_rows(mqtt_path: Path) -> list[dict]:
    """mqtt.jsonl.gz 의 State → AI 데이터셋 state.jsonl 행 (smoke_synth3.state_row 와 같은 열)."""
    from smoke_synth3 import state_row
    factsheets, rows = {}, []
    for rec in read_records(mqtt_path):
        topic, payload = rec.get("topic", ""), rec.get("payload")
        if not isinstance(payload, dict):
            continue
        parts = topic.split("/")
        if len(parts) != 4:
            continue
        if parts[3] == "factsheet":
            factsheets[parts[2]] = payload
        elif parts[3] == "state":
            row = state_row({"state": payload, "factsheet": factsheets.get(parts[2], {}), "robot_id": parts[2]},
                            rec["ts_recv"])
            if row:
                rows.append(row)
    return rows


def min_separation(mqtt_path: Path, bucket: float = 0.2) -> tuple[float, list | None]:
    """physics 토픽의 참 자세로 잰 로봇 쌍 최소 중심 거리와 그때의 (t, 로봇a, 로봇b). 같은 맵끼리, bucket 초 안의 표본끼리."""
    last: dict[str, tuple[float, float, float, str]] = {}
    best, where = math.inf, None
    for rec in read_records(mqtt_path):
        topic, p = rec.get("topic", ""), rec.get("payload")
        if not topic.endswith("/physics") or not isinstance(p, dict) or "x" not in p:
            continue
        rid, t = topic.split("/")[2], rec["ts_recv"]
        last[rid] = (t, p["x"], p["y"], p.get("map_id") or "")
        for other, (t2, x2, y2, m2) in last.items():
            if other == rid or t - t2 > bucket or (m2 and last[rid][3] and m2 != last[rid][3]):
                continue
            d = math.hypot(p["x"] - x2, p["y"] - y2)
            if d < best:
                best, where = d, [round(t, 2), *sorted((rid, other))]
    return best, where


def fault_intervals(events: list[dict], end_ts: float) -> list[dict]:
    """fault.injected / fault.cleared 이벤트 → 구간 (해제가 없으면 실행 끝까지). FATAL 은 0초 구간."""
    open_, out = {}, []
    for e in sorted(events, key=lambda x: x.get("ts", 0)):
        data = e.get("data") or {}
        if e.get("kind") == "fault.injected":
            item = {"fault_id": data.get("fault_id"), "robot": e.get("robot_id"), "type": data.get("fault"),
                    "params": data.get("params"), "t_start": e.get("ts"), "t_end": None}
            if data.get("fault") == "FATAL":
                item["t_end"] = e.get("ts")
                out.append(item)
            else:
                open_[data.get("fault_id")] = item
        elif e.get("kind") == "fault.cleared" and data.get("fault_id") in open_:
            item = open_.pop(data["fault_id"])
            item["t_end"], item["reason"] = e.get("ts"), data.get("reason")
            out.append(item)
    for item in open_.values():
        item["t_end"], item["reason"] = end_ts, "RUN_END"
        out.append(item)
    return sorted(out, key=lambda x: x["t_start"] or 0)


def _iso_ts(text: str | None) -> float | None:
    if not text:
        return None
    return dt.datetime.fromisoformat(text.replace("Z", "+00:00")).timestamp()


def _pct(values: list[float], q: float) -> float | None:
    if not values:
        return None
    s = sorted(values)
    return round(s[min(len(s) - 1, max(0, math.ceil(q * len(s)) - 1))], 2)


def progress_gap(events: list[dict], start_ts: float, end_ts: float, jobs: list[dict] | None = None) -> float:
    """작업 완료(job.success) 사이 가장 긴 공백(초). 시작~첫 완료, 마지막 완료~끝 포함. 교착 감지가 못 잡는 정체(gridlock) 지표.

    jobs 를 주면 '남은 작업이 있는' 공백만 센다 — 일감이 없어 쉰 시간(재고 부족 등)은 멈춤이 아니다.
    """
    marks = [start_ts] + sorted(e["ts"] for e in events if e.get("kind") == "job.success") + [end_ts]
    spans = []
    for a, b in zip(marks, marks[1:]):
        if jobs is not None:
            # 공백 시작 전에 생겨 공백 끝까지 안 끝난 작업이 있으면 그 작업을 기다린 시간이다
            busy = [max(a, _iso_ts(j["created_at"]) or a) for j in jobs
                    if (_iso_ts(j["created_at"]) or 0) < b
                    and (j["status"] not in TERMINAL or (_iso_ts(j["updated_at"]) or 0) >= b)]
            if not busy:
                continue
            a = min(busy)
        spans.append(b - a)
    return round(max(spans), 1) if spans else 0.0


def summarize(jobs: list[dict], missions: list[dict], events: list[dict], *, duration: float, robots: int,
              separation: float, separation_at, injected_fatal: int) -> dict:
    ours = {m["job_id"] for m in missions if m.get("job_id")}
    mine = [j for j in jobs if j["job_id"] in ours]
    by = {s: [j for j in mine if j["status"] == s] for s in TERMINAL}
    times = [(_iso_ts(j["updated_at"]) or 0) - (_iso_ts(j["created_at"]) or 0) for j in by["success"]]
    with_deadline = [j for j in mine if j.get("deadline")]
    kinds = {}
    for e in events:
        kinds[e.get("kind")] = kinds.get(e.get("kind"), 0) + 1
    errors = {}
    for e in events:
        if e.get("kind") == "robot.error":
            data = e.get("data") or {}
            name = data.get("error_type") or data.get("type") or "?"
            errors[name] = errors.get(name, 0) + 1
    fatal = sum(1 for e in events if e.get("kind") == "robot.error"
                and str((e.get("data") or {}).get("level", "")).upper() == "FATAL")
    return {
        "robots": robots, "duration_sec": round(duration, 1),
        "missions": len({m["mission_id"] for m in missions}), "jobs": len(mine),
        "success": len(by["success"]), "failed": len(by["failed"]), "canceled": len(by["canceled"]),
        "open": len(mine) - sum(len(v) for v in by.values()),
        "completion_rate": round(len(by["success"]) / len(mine), 3) if mine else None,
        "throughput_per_hour": round(len(by["success"]) / (duration / 3600), 2) if duration > 0 else None,
        "job_time_mean_s": round(sum(times) / len(times), 2) if times else None,
        "job_time_p95_s": _pct(times, 0.95),
        "deadline_missed": sum(1 for j in with_deadline if j.get("deadline_missed")),
        "deadline_miss_rate": (round(sum(1 for j in with_deadline if j.get("deadline_missed")) / len(with_deadline), 3)
                               if with_deadline else None),
        "deadlocks": kinds.get("traffic.deadlock", 0), "stalls": kinds.get("traffic.stall", 0),
        "alerts_opened": {r: n for r, n in _count(e.get("data", {}).get("rule") for e in events
                                                    if e.get("kind") == "alert.opened").items()},
        "robot_errors": errors, "fatal_errors": fatal, "injected_fatal": injected_fatal,
        "collisions": errors.get("COLLISION", 0),
        "min_separation_m": round(separation, 3) if math.isfinite(separation) else None,
        "min_separation_at": separation_at,
        "body_overlap_m": round(2 * BODY_RADIUS, 3),
    }


def _count(values) -> dict:
    out = {}
    for v in values:
        out[v] = out.get(v, 0) + 1
    return out


def judge(summary: dict, min_completion: float, max_gap: float = 180.0) -> list[dict]:
    """EXT-08 판정: 겹침 0, (주입 외) FATAL 0, 교착 0, 진행 멈춤 없음, 완료율."""
    sep = summary["min_separation_m"]
    checks = [
        ("겹침 0 (최소 간격 ≥ 몸체 지름)", sep is None or sep >= summary["body_overlap_m"], f"{sep} m"),
        ("충돌 0", summary["collisions"] == 0, str(summary["collisions"])),
        ("주입하지 않은 FATAL 0", summary["fatal_errors"] <= summary["injected_fatal"],
         f"{summary['fatal_errors']} (주입 {summary['injected_fatal']})"),
        ("교착 0", summary["deadlocks"] == 0, str(summary["deadlocks"])),
        (f"진행 멈춤 없음 (완료 공백 ≤ {max_gap:.0f}초)", summary.get("progress_gap_s") is None
         or summary["progress_gap_s"] <= max_gap, f"{summary.get('progress_gap_s')} 초"),
        (f"완료율 ≥ {min_completion:.0%}", (summary["completion_rate"] or 0) >= min_completion,
         str(summary["completion_rate"])),
    ]
    if summary.get("inventory_checked"):
        bad = (summary.get("alerts_opened") or {}).get("inventory_mismatch", 0)
        checks.append(("재고 불일치 경보 0", bad == 0, str(bad)))
    return [{"name": n, "ok": bool(ok), "detail": d} for n, ok, d in checks]


def write_jsonl(path: Path, rows) -> None:
    with open(path, "w", encoding="utf-8") as f:
        for row in rows:
            f.write(json.dumps(row, ensure_ascii=False, separators=(",", ":")) + "\n")


# -- 실행 -----------------------------------------------------------------------

def run_seed(a, text: str, data: dict, base_dir: Path | None, seed: int) -> int:
    name = data["name"]
    stamp = time.strftime("%Y%m%d-%H%M%S")
    run_id = f"{name}-s{seed}-{stamp}"
    out = Path(a.out) / run_id
    logs = out / "logs"
    logs.mkdir(parents=True)
    tmp = Path(tempfile.mkdtemp(prefix="runner_"))
    spec_path = Path(a.spec)
    spec = json.loads(spec_path.read_text(encoding="utf-8"))
    starts = [p for side in zip(*spec["robot_starts"].values()) for p in side]   # 서·동 번갈아
    n = int(data["robots"])
    if n > len(starts):
        print(f"로봇 {n}대인데 스펙 시작 위치는 {len(starts)}곳뿐이다 ({spec_path})")
        return 2
    duration = float(a.duration or data["duration_sec"])
    rng = random.Random(seed)
    warnings = unsupported(data)
    traffic = data.get("traffic_control")
    procs, checks_ok = [], True
    monitor = None   # FR-A-19 실행 모니터 (--monitor)

    def spawn(pname, cmd, cwd, env=None):
        p = subprocess.Popen(cmd, cwd=cwd, env=env, stdout=open(logs / f"{pname}.log", "w"),
                             stderr=subprocess.STDOUT)
        procs.append(p)
        return p

    print(f"[{run_id}] 로봇 {n}대, {duration:.0f}초, seed {seed}")
    logger = meta = None
    try:
        mport, hport = free_port(), free_port()
        conf = tmp / "mosquitto.conf"
        conf.write_text(f"listener {mport} 127.0.0.1\nallow_anonymous true\npersistence false\n")
        spawn("broker", [shutil.which("mosquitto") or "/opt/homebrew/sbin/mosquitto", "-c", str(conf)], REPO)
        env = dict(os.environ, FMS_MQTT_HOST="127.0.0.1", FMS_MQTT_PORT=str(mport), FMS_DATA_ROOT=str(tmp / "fms"),
                   FMS_PUBLIC_URL=f"http://127.0.0.1:{hport}", FMS_ELEVATOR_SIM="0", FMS_DOOR_SIM="0", FMS_AUTH="0")
        env.pop("FMS_API_KEY", None)
        spawn("fms", [str(FMS_DIR / ".venv/bin/uvicorn"), "fms_server.main:app", "--host", "127.0.0.1",
                      "--port", str(hport)], FMS_DIR, env)
        base = f"http://127.0.0.1:{hport}"
        if not wait_http(base + "/health", 30):
            print("FMS 기동 실패:", (logs / "fms.log").read_text()[-2000:])
            return 1
        fms = Fms(base, key="")
        robots = [f"AMR-{i + 1:02d}" for i in range(n)]
        info = provision(base, spec_path, SITE, robots, zones=traffic != "NONE")
        map_id = info["map_id"]
        check = fms.post("/experiments/scenarios/validate", {"yaml": text})   # API-139 (오류면 ProvisionError 422)
        warnings += check.get("warnings", [])
        if traffic == "RESERVATION":
            # 시공간 예약은 작업용 로드맵이 있어야 한다: 맵에서 자동 생성해 저장하고 작업 경로에 쓰게 켠다
            version = next(m["active_version"] for m in fms.get(f"/sites/{SITE}/maps") if m["map_id"] == map_id)
            rm = f"/sites/{SITE}/maps/{map_id}/roadmap"
            graph = fms.post(rm + "/generate", {"map_version": version, "robot_width": 0.6})
            put(base, rm, graph)
            put(base, rm + "/routing", {"map_version": version, "use_for_jobs": True})
            print(f"  로드맵 자동 생성: node {len(graph['nodes'])}, edge {len(graph['edges'])}")
        if traffic in ("ZONE", "RESERVATION"):
            put(base, f"/sites/{SITE}/maps/{map_id}/traffic", {"traffic_control": traffic})

        locations: dict[str, list[str]] = {}
        for loc in spec["locations"]:
            locations.setdefault(loc["type"], []).append(loc["name"])
        missions_cfg = data.get("missions") or {}
        stations = missions_cfg.get("stations") or locations.get("station", [])
        use_api = a.missions == "api" or (a.missions == "auto" and "storage" in locations and data.get("inventory"))
        if not use_api:
            warnings.append("미션을 게시판 작업(스테이션 사이 운반 대역)으로 넣는다" if not ({"storage", "buffer"} & set(locations))
                            else "미션을 게시판 작업 대역으로 넣는다 (--missions jobs)")
        item_codes: list[str] = []
        if data.get("inventory"):
            more, item_codes = register_inventory(fms, data["inventory"], base_dir)
            warnings += more
        if a.staging_idle > 0:
            put(base, f"/sites/{SITE}/charging", {"staging": {"enabled": True, "idle_after": a.staging_idle}})

        noise = speed_noise(data)
        for rid, (x, y) in zip(robots, starts):
            cmd = [str(REPO / "build/bin/robot_client"), "--id", rid, "--host", "127.0.0.1", "--port", str(mport),
                   "--x", str(x), "--y", str(y), "--theta", "0", "--map-cache", str(tmp / "cache"), "--seed", str(seed)]
            if noise:
                cmd += ["--speed-noise", str(noise)]
            spawn(rid, cmd, REPO)
        if a.viewer:
            spawn("viewer", [str(REPO / ".venv/bin/python"), "tools/fleet_monitor_qt.py",
                             str(REPO / spec["map"]["dir"] / "fms_map.json"), "--host", "127.0.0.1",
                             "--port", str(mport), "--fms", base], REPO / "viewer")
        end = time.time() + 90
        while time.time() < end:
            views = fms.get("/robots")["robots"]
            if sum(1 for v in views if v.get("map_synced")) >= n:
                break
            time.sleep(1)
        else:
            print("로봇이 맵을 다 받지 못했다:", [v["robot_id"] for v in fms.get("/robots")["robots"] if v.get("map_synced")])
            return 1

        logger = MqttLogger(out, port=mport).start()
        meta = RunMeta(out, scenario=name, seed=seed, robots=n, condition=str(data.get("cond") or ""), run_id=run_id,
                       extra={"warmup_s": float(data.get("warmup_sec", 0)), "duration_s": duration,
                              "scenario_sha256": hashlib.sha256(text.encode()).hexdigest(),
                              "traffic_control": traffic, "allocator": data.get("allocator"), "ai": data.get("ai"),
                              "speed_noise": noise, "site_id": SITE, "map_id": map_id, "spec": spec_path.name,
                              "fms_url": base, "warnings": warnings}).start()
        (out / "scenario.yaml").write_text(text, encoding="utf-8")
        # FR-A-19: 관리자 FMS(--monitor)에 실행 등록. 실패해도 실험은 계속한다
        monitor = RunMonitor.start(a.monitor, a.monitor_key or a.key, scenario=name, seed=seed, run_id=run_id,
                                   commits=meta.commits, log_prefix=str(out))
        for w in warnings:
            print("  경고:", w)

        arrivals = arrival_times(missions_cfg, duration, rng)
        mix = missions_cfg.get("mix") or MIX_DEFAULT
        faults = sorted((dict(f) for f in data.get("faults") or []), key=lambda f: f["at_sec"])
        missions, events, last_event = [], [], 0
        resv = open(out / "reservations.jsonl", "w", encoding="utf-8")
        t0 = time.time()
        next_poll = next_snap = next_report = 0.0
        mission_seq = injected_fatal = 0
        stopped = False
        print(f"  미션 {len(arrivals)}건 예정, 장애 주입 {len(faults)}건")
        while True:
            now = time.time() - t0
            if now >= duration:
                break
            while arrivals and arrivals[0] <= now:
                arrivals.pop(0)
                mission_seq += 1
                kind = pick_weighted(mix, rng)
                prio = mission_priority(missions_cfg, rng)
                due = missions_cfg.get("due_sec")
                deadline = None
                if due:
                    deadline = dt.datetime.fromtimestamp(time.time() + rng.uniform(*due), dt.timezone.utc).isoformat()
                if use_api:
                    missions.append(post_mission(fms, kind, rng.choice(stations), item_codes, prio, deadline, rng,
                                                 mission_seq, round(now, 2)))
                    continue
                for sub, src, dst in plan_mission(kind, locations, stations, rng):
                    body = {"commands": [{"type": "pickup", "target": src, "duration": 5},
                                         {"type": "drop", "target": dst, "duration": 5}],
                            "auto_assign": True, "priority": prio, "deadline": deadline,
                            "external_id": f"{run_id}-M{mission_seq:04d}-{sub}"}
                    try:
                        job = fms.post(f"/sites/{SITE}/jobs", body)
                        missions.append({"mission_id": mission_seq, "type": kind, "step": sub, "from": src, "to": dst,
                                         "t": round(now, 2), "priority": prio, "deadline": deadline,
                                         "job_id": job["job_id"]})
                    except ProvisionError as exc:
                        missions.append({"mission_id": mission_seq, "type": kind, "step": sub, "error": str(exc)})
            while faults and faults[0]["at_sec"] <= now:
                f = faults.pop(0)
                rid = f.get("robot") or rng.choice(robots)
                body = {"fault": f["fault"], **(f.get("params") or {})}
                if f.get("duration_sec") is not None and f["fault"] != "FATAL":
                    body["duration_sec"] = f["duration_sec"]
                try:
                    res = fms.post(f"/robots/{rid}/faults", body)
                    injected_fatal += f["fault"] == "FATAL"
                    print(f"  {now:6.1f}s 장애 주입 {rid} {f['fault']} → {res.get('fault_id')}")
                except ProvisionError as exc:
                    print(f"  {now:6.1f}s 장애 주입 실패 {rid} {f['fault']}: {exc}")
            if now >= next_poll:
                next_poll = now + 2
                batch = fms.get(f"/events?site={SITE}&after_id={last_event}&limit=5000")["events"]
                if batch:
                    batch.sort(key=lambda e: e["id"])
                    last_event = batch[-1]["id"]
                    events.extend(batch)
            if monitor is not None and now >= next_report:
                next_report = now + 5
                done = sum(1 for e in events if e.get("kind") == "job.success" and not (e.get("data") or {}).get("system"))
                failed = sum(1 for e in events if e.get("kind") == "job.failed" and not (e.get("data") or {}).get("system"))
                recent = meta.samples[-10:]
                live = {"completed": done, "failed": failed,
                        "throughput_per_h": round(done / (now / 3600.0), 2) if now > 0 else 0.0,
                        "deadlocks": sum(1 for e in events if e.get("kind") == "traffic.deadlock"),
                        "stalls": sum(1 for e in events if e.get("kind") == "traffic.stall")}
                if monitor.report(progress=now / duration, cpu=sum(recent) / len(recent) if recent else None,
                                  live=live):
                    print(f"  {now:6.1f}s 관리자 중지 요청 (STOP_REQUESTED) — 정리하고 끝낸다")
                    stopped = True
                    break
            if now >= next_snap:
                next_snap = now + 5
                snap = {"ts": time.time(), "zones": fms.get(f"/sites/{SITE}/maps/{map_id}/traffic")}
                if traffic == "RESERVATION":
                    snap["reservations"] = fms.get(f"/sites/{SITE}/maps/{map_id}/traffic/reservations")["items"]
                resv.write(json.dumps(snap, ensure_ascii=False, separators=(",", ":")) + "\n")
            time.sleep(0.2)
        # 마무리: 새 미션 없이 남은 작업이 끝나기를 --drain 초까지 기다린다 (완료율·완료 시간을 실행 끝 시점에 자르지 않게)
        ours = {m["job_id"] for m in missions if m.get("job_id")}
        if use_api:
            ours = {j["job_id"] for j in fms.get(f"/sites/{SITE}/jobs") if not j.get("system")}
        drain_end = time.time() + (0 if stopped else a.drain)
        while time.time() < drain_end:
            left = [j for j in fms.get(f"/sites/{SITE}/jobs") if j["job_id"] in ours and j["status"] not in TERMINAL]
            if not left:
                break
            time.sleep(2)
        print(f"  마무리 {time.time() - t0 - duration:.0f}초")
        resv.close()
        end_ts = time.time()
        batch = fms.get(f"/events?site={SITE}&after_id={last_event}&limit=5000")["events"]
        events.extend(sorted(batch, key=lambda e: e["id"]))
        jobs = fms.get(f"/sites/{SITE}/jobs")
        logger.stop()
        logger = None

        mqtt_path = out / "mqtt.jsonl.gz"
        write_jsonl(out / "events.jsonl", events)
        write_jsonl(out / "state.jsonl", state_rows(mqtt_path))
        write_jsonl(out / "faults.jsonl", fault_intervals(events, end_ts))
        write_jsonl(out / "missions.jsonl", missions)
        (out / "jobs.json").write_text(json.dumps(jobs, ensure_ascii=False, indent=1), encoding="utf-8")
        sep, sep_at = min_separation(mqtt_path)
        if use_api:   # 작업은 FMS 가 미션에서 만든다 — 시스템 작업(충전·대기 복귀)이 아닌 작업 전부가 미션 작업이다
            counted = [{"mission_id": f"job:{j['job_id']}", "job_id": j["job_id"]} for j in jobs if not j.get("system")]
        else:
            counted = missions
        summary = summarize(jobs, counted, events, duration=duration, robots=n, separation=sep,
                            separation_at=sep_at, injected_fatal=injected_fatal)
        summary["missions_mode"] = "api" if use_api else "jobs"
        summary["missions_requested"] = len(missions)
        summary["missions_rejected"] = sum(1 for m in missions if m.get("error"))
        if use_api:
            summary["missions"] = len(missions)
        summary["inventory_checked"] = bool(data.get("inventory"))
        mine = [j for j in jobs if not j.get("system")]
        summary["progress_gap_s"] = progress_gap(events, t0, min(end_ts, t0 + duration), mine)
        summary["checks"] = judge(summary, a.min_completion, a.max_gap)
        checks_ok = all(c["ok"] for c in summary["checks"])
        (out / "summary.json").write_text(json.dumps(summary, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
        meta.finish(status="FAILED" if stopped else "DONE", summary=summary)
        meta = None
        if monitor is not None:
            monitor.finish("FAILED" if stopped else "DONE", {**{k: v for k, v in summary.items()}, "stopped": int(stopped)})
        print_summary(run_id, summary, out)
        if a.upload:
            from upload_run import upload_run
            uri = upload_run(out, bucket=a.bucket)
            print("  업로드:", uri)
        if a.keep:
            input("Enter 를 누르면 종료합니다...")
    finally:
        if logger is not None:
            logger.stop()
        if meta is not None:
            meta.finish(status="FAILED")
        if monitor is not None and not monitor.finished:
            monitor.finish("FAILED")
        for p in reversed(procs):
            p.terminate()
        for p in procs:
            try:
                p.wait(5)
            except subprocess.TimeoutExpired:
                p.kill()
        for p in (tmp / "fms").glob("**/events.db"):     # 원본 이벤트 DB 도 남긴다 (events.jsonl 과 같은 내용)
            shutil.copy(p, logs / "events.db")
            break
    return 0 if (checks_ok or not a.strict) else 1


def put(base: str, path: str, body: dict) -> dict:
    import urllib.request
    req = urllib.request.Request(base + "/api/v1" + path, data=json.dumps(body).encode(), method="PUT",
                                 headers={"Content-Type": "application/json"})
    with urllib.request.urlopen(req, timeout=30) as r:
        return json.loads(r.read() or b"null")


def post_mission(fms: Fms, kind: str, station: str, item_codes: list[str], prio: int, deadline: str | None,
                 rng: random.Random, seq: int, t: float) -> dict:
    """미션 요청 API(FR-U-08)로 미션 하나. 분해·재고 잠금·작업 생성은 FMS 가 한다 (후보가 없으면 PENDING 으로 재시도)."""
    body = {"mission_type": kind, "station": station, "priority": prio if 1 <= prio <= 5 else 3}
    if kind in ("SUPPLY", "EXCHANGE"):
        body["item_code"] = rng.choice(item_codes) if item_codes else "ITEM"
    if deadline:
        body["due_at"] = deadline
    row = {"mission_id": seq, "type": kind, "station": station, "t": t, "priority": body["priority"],
           "item_code": body.get("item_code"), "deadline": deadline}
    try:
        res = fms.post(f"/sites/{SITE}/missions", body)
        m = res.get("mission", res)
        row.update(fms_mission_id=m.get("mission_id"), status=res.get("status") or m.get("status"),
                   reason=res.get("reason") or m.get("pending_reason"))
    except ProvisionError as exc:
        row["error"] = str(exc)     # 예: RETRIEVE 인데 스테이션에 컨테이너가 없다 (422)
    return row


def register_inventory(fms: Fms, ref: str, base_dir: Path | None) -> tuple[list[str], list[str]]:
    """초기 재고 CSV(container_id, item_code, qty, location) → 자재 등록 + 컨테이너 등록 (FR-A-24 API).
    (경고 목록, 자재 코드 목록)."""
    candidates = [Path(ref)] + ([base_dir / ref] if base_dir else []) + [REPO / "experiments" / "inventories" / ref]
    path = next((p for p in candidates if p.is_file()), None)
    if path is None:
        return [f"초기 재고 파일을 찾지 못했다: {ref}"], []
    with open(path, encoding="utf-8") as f:
        rows = [r for r in csv.DictReader(f)]
    try:
        for code in sorted({r["item_code"] for r in rows}):
            try:
                fms.post("/items", {"item_code": code, "name": code})
            except ProvisionError as exc:
                if "409" not in str(exc):
                    raise
        fms.post(f"/sites/{SITE}/containers", {"containers": [
            {"container_id": r["container_id"], "item_code": r["item_code"], "qty": int(r["qty"]),
             "location": r["location"] or None} for r in rows]})
    except ProvisionError as exc:
        return [f"초기 재고 등록 실패: {exc}"], []
    return [], sorted({r["item_code"] for r in rows})


def print_summary(run_id: str, s: dict, out: Path) -> None:
    print(f"[{run_id}] 작업 {s['jobs']} (성공 {s['success']} · 실패 {s['failed']} · 미완 {s['open']}), "
          f"처리량 {s['throughput_per_hour']}/h, 완료 시간 평균 {s['job_time_mean_s']}s P95 {s['job_time_p95_s']}s, "
          f"교착 {s['deadlocks']} · 정체 {s['stalls']}, 최소 간격 {s['min_separation_m']} m")
    for c in s["checks"]:
        print(f"  [{'OK' if c['ok'] else 'FAIL'}] {c['name']} {c['detail']}")
    print("  실행 폴더:", out)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description="실험 러너 (SIM-12)")
    sub = ap.add_subparsers(dest="cmd", required=True)
    r = sub.add_parser("run", help="시나리오를 seed 마다 실행")
    r.add_argument("--scenario", required=True, help="YAML 파일 경로 또는 FMS 에 저장된 시나리오 이름")
    r.add_argument("--fms", help="시나리오를 받을 FMS 주소 (이름으로 줄 때). 실행은 항상 격리 FMS 에서 한다")
    r.add_argument("--key", default=os.environ.get("FMS_API_KEY", ""), help="--fms 의 API 키 (인증을 켠 FMS)")
    r.add_argument("--seed", type=int, help="이 seed 만 (기본: 시나리오의 첫 seed)")
    r.add_argument("--all-seeds", action="store_true", help="시나리오의 seed 전부를 차례로")
    r.add_argument("--spec", default=str(DEFAULT_SPEC), help="현장 스펙 JSON (provision.py 형식)")
    r.add_argument("--out", default=str(REPO / "runs"), help="실행 폴더를 만들 곳")
    r.add_argument("--duration", type=float, help="실행 시간(초) 덮어쓰기")
    r.add_argument("--drain", type=float, default=180, help="실행 시간 뒤 남은 작업을 기다리는 최대 초 (새 미션 없음)")
    r.add_argument("--missions", choices=("auto", "api", "jobs"), default="auto",
                   help="미션 주입: api = 미션 요청 API(FR-U-08), jobs = 게시판 작업 대역, auto = 스펙에 보관 슬롯과 초기 재고가 있으면 api")
    r.add_argument("--staging-idle", type=float, default=0,
                   help="0 보다 크면 FMS 유휴 대기 위치 복귀(staging)를 켠다 (이 초 동안 유휴면 주차 지점으로)")
    r.add_argument("--max-gap", type=float, default=180, help="완료 사이 최대 공백(초) 판정 — 교착 감지가 못 잡는 정체")
    r.add_argument("--min-completion", type=float, default=0.8, help="완료율 판정 기준 (마무리 뒤 시점)")
    r.add_argument("--monitor", help="실행을 등록·보고할 관리자 FMS 주소 (FR-A-19 실험 실행 모니터). 시나리오가 그 FMS 에 저장돼 있어야 한다")
    r.add_argument("--monitor-key", default=os.environ.get("FMS_MONITOR_KEY", ""), help="--monitor 의 API 키 (없으면 --key)")
    r.add_argument("--viewer", action="store_true")
    r.add_argument("--keep", action="store_true", help="끝난 뒤 Enter 를 누를 때까지 그대로 둔다")
    r.add_argument("--strict", action="store_true", help="판정 실패면 종료 코드 1")
    r.add_argument("--upload", action="store_true", help="실행 폴더를 Cloud Storage 에 올린다 (upload_run.py)")
    r.add_argument("--bucket", default=os.environ.get("WAYPOINT_BUCKET", "waypoint-data"))
    a = ap.parse_args(argv)

    text, data, base_dir = load_scenario(a.scenario, a.fms, a.key)
    if not isinstance(data, dict) or "name" not in data:
        print("시나리오 YAML 에 name 이 없다")
        return 2
    seeds = data.get("seeds") or [1]
    seeds = [seeds] if isinstance(seeds, int) else seeds
    chosen = seeds if a.all_seeds else [a.seed if a.seed is not None else seeds[0]]
    codes = [run_seed(a, text, data, base_dir, s) for s in chosen]
    return max(codes) if codes else 0


if __name__ == "__main__":
    sys.exit(main())
