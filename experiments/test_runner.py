#!/usr/bin/env python3
"""runner.py(SIM-12)·upload_run.py(FR-S-17·AIS-03) 시험. 브로커·FMS 없이 도는 순수 함수 시험이다.
실제 실행(격리 FMS + 로봇)은 `runner.py run --scenario experiments/scenarios/smoke-r2.yaml` 로 본다.

    .venv/bin/python experiments/test_runner.py      # 리포 루트에서. 실패가 있으면 종료 코드 1
"""
from __future__ import annotations

import gzip
import json
import random
import sys
import tempfile
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import runner  # noqa: E402
from upload_run import target_uri, upload_run  # noqa: E402

results = []


def check(name, ok, detail=""):
    results.append(bool(ok))
    print(("PASS " if ok else "FAIL ") + name + (f"  [{detail}]" if detail else ""), flush=True)


def test_arrivals():
    rng = random.Random(1)
    fixed = runner.arrival_times({"arrival": "fixed", "rate_per_hour": 60}, 300, rng)
    check("fixed 간격 60초", fixed == [60.0, 120.0, 180.0, 240.0], str(fixed))
    a = runner.arrival_times({"arrival": "poisson", "rate_per_hour": 3600}, 3600, random.Random(7))
    b = runner.arrival_times({"arrival": "poisson", "rate_per_hour": 3600}, 3600, random.Random(7))
    check("poisson 같은 seed 같은 결과", a == b)
    check("poisson 건수가 기대값 근처 (3600 ± 5%)", 3420 <= len(a) <= 3780, str(len(a)))
    u = runner.arrival_times({"arrival": "uniform", "rate_per_hour": 120}, 600, random.Random(3))
    gaps = [y - x for x, y in zip([0.0] + u, u)]
    check("uniform 간격은 평균의 0.5~1.5배", all(15 <= g <= 45 for g in gaps), str([round(g) for g in gaps]))
    check("rate 없으면 미션 없음", runner.arrival_times({}, 600, rng) == [])


def test_plan_mission():
    rng = random.Random(2)
    only_stations = {"station": ["S1", "S2", "S3"]}
    steps = runner.plan_mission("SUPPLY", only_stations, ["S1"], rng)
    check("SUPPLY 대역: 다른 스테이션 → 대상 스테이션", steps[0][0] == "SUPPLY" and steps[0][2] == "S1"
          and steps[0][1] in ("S2", "S3"), str(steps))
    full = {"station": ["S1"], "storage": ["K1", "K2"], "buffer": ["B1"]}
    check("SUPPLY 보관 → 스테이션", runner.plan_mission("SUPPLY", full, ["S1"], rng)[0][1] in ("K1", "K2"))
    check("RETRIEVE 스테이션 → 버퍼", runner.plan_mission("RETRIEVE", full, ["S1"], rng)[0][1:] == ("S1", "B1"))
    check("RETURN 스테이션 → 보관", runner.plan_mission("RETURN", full, ["S1"], rng)[0][2] in ("K1", "K2"))
    ex = runner.plan_mission("EXCHANGE", full, ["S1"], rng)
    check("EXCHANGE = 회수 + 공급 (같은 스테이션)", [s[0] for s in ex] == ["RETRIEVE", "SUPPLY"]
          and ex[0][1] == ex[1][2] == "S1", str(ex))
    counts = {}
    rng = random.Random(4)
    for _ in range(4000):
        k = runner.pick_weighted({"SUPPLY": 0.5, "RETRIEVE": 0.25, "RETURN": 0.25, "EXCHANGE": 0}, rng)
        counts[k] = counts.get(k, 0) + 1
    check("mix 비율대로 고름 (0 은 안 고름)", "EXCHANGE" not in counts and 1850 <= counts["SUPPLY"] <= 2150, str(counts))
    check("우선순위 분포 1~5", {runner.mission_priority({"priority_dist": [0, 0, 1, 0, 0]}, rng) for _ in range(20)} == {3})


def test_fault_intervals():
    ev = [
        {"kind": "fault.injected", "ts": 10, "robot_id": "R1", "data": {"fault_id": "F-0001", "fault": "STALL"}},
        {"kind": "fault.injected", "ts": 12, "robot_id": "R2", "data": {"fault_id": "F-0002", "fault": "FATAL"}},
        {"kind": "fault.cleared", "ts": 40, "robot_id": "R1", "data": {"fault_id": "F-0001", "reason": "EXPIRED"}},
        {"kind": "fault.injected", "ts": 50, "robot_id": "R3", "data": {"fault_id": "F-0003", "fault": "POSE_NOISE"}},
    ]
    out = runner.fault_intervals(ev, end_ts=99)
    check("장애 구간 3개", [(f["robot"], f["type"], f["t_start"], f["t_end"]) for f in out]
          == [("R1", "STALL", 10, 40), ("R2", "FATAL", 12, 12), ("R3", "POSE_NOISE", 50, 99)], str(out))


def test_records_and_summary():
    tmp = Path(tempfile.mkdtemp(prefix="test_runner_"))
    recs = [
        {"ts_recv": 1.0, "topic": "fms/v1/A/factsheet", "payload": {"max_speed": 1.2}},
        {"ts_recv": 1.1, "topic": "fms/v1/A/state", "payload": {"robot_id": "A", "header_id": 1, "timestamp": 1.0,
                                                               "pose": {"x": 1, "y": 2, "theta": 0},
                                                               "battery": {"charge": 90}, "velocity": 0.5}},
        {"ts_recv": 2.00, "topic": "fms/v1/A/physics", "payload": {"x": 0.0, "y": 0.0, "map_id": "m"}},
        {"ts_recv": 2.05, "topic": "fms/v1/B/physics", "payload": {"x": 3.0, "y": 4.0, "map_id": "m"}},
        {"ts_recv": 2.10, "topic": "fms/v1/C/physics", "payload": {"x": 0.3, "y": 0.0, "map_id": "other"}},
        {"ts_recv": 9.00, "topic": "fms/v1/B/physics", "payload": {"x": 0.1, "y": 0.0, "map_id": "m"}},   # A 는 오래됨
    ]
    with gzip.open(tmp / "mqtt.jsonl.gz", "wt", encoding="utf-8") as f:
        for r in recs:
            f.write(json.dumps(r) + "\n")
    rows = runner.state_rows(tmp / "mqtt.jsonl.gz")
    check("state.jsonl 행", len(rows) == 1 and rows[0]["robot_id"] == "A" and rows[0]["speed_limit"] == 1.2
          and rows[0]["recv_ts"] == 1.1, str(rows))
    sep, at = runner.min_separation(tmp / "mqtt.jsonl.gz")
    check("최소 간격: 같은 맵·0.2초 안 표본끼리만", abs(sep - 5.0) < 1e-9 and at[1:] == ["A", "B"], f"{sep} {at}")

    jobs = [
        {"job_id": "J1", "status": "success", "created_at": "2026-12-05T00:00:00Z", "updated_at": "2026-12-05T00:01:00Z",
         "deadline": "x", "deadline_missed": True},
        {"job_id": "J2", "status": "success", "created_at": "2026-12-05T00:00:00Z", "updated_at": "2026-12-05T00:00:30Z",
         "deadline": "x", "deadline_missed": False},
        {"job_id": "J3", "status": "failed", "created_at": "2026-12-05T00:00:00Z", "updated_at": "2026-12-05T00:00:30Z"},
        {"job_id": "J9", "status": "success", "created_at": "2026-12-05T00:00:00Z", "updated_at": "2026-12-05T00:00:30Z"},
    ]
    missions = [{"mission_id": 1, "job_id": "J1"}, {"mission_id": 2, "job_id": "J2"}, {"mission_id": 2, "job_id": "J3"}]
    events = [{"kind": "traffic.deadlock"}, {"kind": "robot.error", "data": {"error_type": "COLLISION", "level": "FATAL"}}]
    s = runner.summarize(jobs, missions, events, duration=1800, robots=2, separation=0.3, separation_at=None,
                         injected_fatal=0)
    check("요약: 러너가 낸 작업만 센다", (s["missions"], s["jobs"], s["success"], s["failed"]) == (2, 3, 2, 1), str(s))
    check("요약: 처리량·완료 시간·납기", s["throughput_per_hour"] == 4.0 and s["job_time_mean_s"] == 45.0
          and s["deadline_miss_rate"] == 0.5, str(s))
    s["progress_gap_s"] = runner.progress_gap([{"kind": "job.success", "ts": 100}, {"kind": "job.success", "ts": 130}],
                                              0, 500)
    check("완료 공백 = 마지막 완료~끝 370초", s["progress_gap_s"] == 370.0, str(s["progress_gap_s"]))
    iso = lambda t: f"2026-12-05T00:{int(t) // 60:02d}:{int(t) % 60:02d}Z"
    base = runner._iso_ts(iso(0))
    ev = [{"kind": "job.success", "ts": base + 100}, {"kind": "job.success", "ts": base + 130}]
    idle = [{"created_at": iso(90), "updated_at": iso(130), "status": "success"}]
    check("일감 없는 공백은 멈춤이 아니다", runner.progress_gap(ev, base, base + 500, idle) == 30.0)
    stuck = idle + [{"created_at": iso(200), "updated_at": iso(210), "status": "working"}]
    check("남은 작업이 있으면 그때부터 끝까지", runner.progress_gap(ev, base, base + 500, stuck) == 300.0)
    names = {c["name"]: c["ok"] for c in runner.judge(s, 0.8)}
    check("판정: 겹침·충돌·FATAL·교착·멈춤·완료율 실패", len(names) == 6 and not any(names.values()), str(names))


def test_upload_targets():
    tmp = Path(tempfile.mkdtemp(prefix="test_upload_"))
    run = tmp / "folder"
    (run / "logs").mkdir(parents=True)
    (run / "meta.json").write_text(json.dumps({"run_id": "cond4-r10-s901-x"}))
    (run / "logs" / "events.db").write_text("db")
    (run / "events.jsonl").write_text("{}\n")
    check("업로드 경로 raw/{run_id}/", target_uri(run, "waypoint-data") == "gs://waypoint-data/raw/cond4-r10-s901-x/")
    check("dry-run 은 올리지 않음", upload_run(run, bucket="b", dry_run=True) == "gs://b/raw/cond4-r10-s901-x/")
    dest = upload_run(run, dest=tmp / "bucket")
    copied = sorted(p.name for p in Path(dest).rglob("*") if p.is_file())
    check("로컬 대상 복사 (events.db 제외)", copied == ["events.jsonl", "meta.json"], str(copied))
    try:
        upload_run(tmp, dry_run=True)
        check("meta.json 없는 폴더 거절", False)
    except RuntimeError:
        check("meta.json 없는 폴더 거절", True)


if __name__ == "__main__":
    test_arrivals()
    test_plan_mission()
    test_fault_intervals()
    test_records_and_summary()
    test_upload_targets()
    print(f"{sum(results)}/{len(results)} 통과")
    sys.exit(0 if all(results) else 1)
