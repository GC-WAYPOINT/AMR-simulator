#!/usr/bin/env python3
"""cleanroom2 연속 운전 시험을 여러 회 돌리고 회차마다 보고서(report.md)와 기록(summary.json, 로봇·FMS 로그)을 남긴다.

    .venv/bin/python experiments/c2_batch.py --runs 8 --minutes 60 [--viewer]

명령은 리포 루트(AMR-simulator)에서 실행한다. 실제 FMS(8000)·브로커(1883)를 쓴다 (c2_live_run.py 와 같다).
회차 사이에 FMS 를 정리한다: 남은 pending 작업 취소 -> FMS 정지 -> traffic.json 에서 시험 로봇(AMR-C2xx) 허가 삭제 -> FMS 재시작.
조건은 회차마다 같고(로봇 10대, 15 초마다 오더, pending 상한 10) seed 만 회차 번호로 바꾼다 (오더 순서만 다르다).
결과: logs/c2batch_<시각>/run<N>/{report.md, summary.json, 로봇 로그}, logs/c2batch_<시각>/batch_report.md (전체 비교).

정책 비교 (AI 효과 실험): --arms distance,ai --seeds 1,2,3,4 이면 seed 마다 두 경로 정책을 같은 오더 순서로 돌리고
batch_report.md 에 seed 짝 비교(시간당 완료, 문 대기, 짝 t 검정)를 쓴다. 나머지 시나리오 인자는 --live-args 로 넘긴다.
"""
from __future__ import annotations

import argparse
import json
import os
import statistics
import subprocess
import sys
import time
import urllib.error
import urllib.request
from pathlib import Path

REPO = Path(__file__).resolve().parent.parent
FMS_DIR = Path(os.environ.get("C2_FMS_DIR") or REPO.parent / "AMR-fms")   # 다른 작업 폴더(git worktree)의 FMS 로 시험할 때
FMS_URL = "http://127.0.0.1:8000"
SITE = "learn_vendor"
MAP_ID = "1fc66b00-525b-4a3c-836b-b13d318cacbc"
LIVE_SCRIPT = "c2_live_run.py"
PREFIX = "AMR-C2"       # 시험 로봇 이름 앞부분 (교통 허가 정리·보고서에 쓴다)
MAPS = {"cleanroom2": (MAP_ID, "c2_live_run.py", "AMR-C2"),
        "angled": ("b701217f-65e6-490d-bd08-c063e86a44ad", "angled_live_run.py", "AMR-ANG"),
        "corridors": ("118fa336-e266-41bf-8347-cbe3f359be22", "corridors_live_run.py", "AMR-COR")}
FMS_LOG = Path(os.environ.get("C2_FMS_LOG") or REPO / "logs" / "fms_8000.log")   # FMS 재시작 로그(추가 기록)
FMS_LOG.parent.mkdir(parents=True, exist_ok=True)


def http(method, path, body=None):
    req = urllib.request.Request(FMS_URL + path, data=None if body is None else json.dumps(body).encode(), method=method,
                                 headers={"Content-Type": "application/json"})
    with urllib.request.urlopen(req, timeout=30) as r:
        return json.load(r)


def cancel(job_id):
    """취소를 요청한다. 이미 끝났거나 취소 중이면(422) 넘어간다."""
    try:
        http("POST", f"/api/v1/sites/{SITE}/jobs/{job_id}/cancel", {})
        return True
    except urllib.error.HTTPError as exc:
        if exc.code in (404, 409, 422):
            return False
        raise


def wait_health(timeout=60):
    end = time.time() + timeout
    while time.time() < end:
        try:
            h = http("GET", "/health")
            if h.get("mqtt_connected"):
                return h
        except Exception:
            pass
        time.sleep(1)
    raise SystemExit("FMS 가 뜨지 않거나 MQTT 에 연결되지 않았다")


def reset_fms(log):
    """남은 작업 취소, 시험 로봇 교통 허가 삭제, FMS 재시작."""
    n = 0
    for j in http("GET", f"/api/v1/sites/{SITE}/jobs"):
        if j["status"] == "pending":
            n += cancel(j["job_id"])
    subprocess.run(["pkill", "-f", "uvicorn fms_server.main"], check=False)
    time.sleep(3)
    path = FMS_DIR / "fms_server" / "maps" / "traffic.json"
    data = json.loads(path.read_text())
    leases = data.get("leases", {})
    drop = [k for k, v in leases.items() if str(v.get("robot", "")).startswith(PREFIX)]
    for k in drop:
        del leases[k]
    path.write_text(json.dumps(data, ensure_ascii=False))
    # jobs.json 은 0.5 초마다 모아 쓴다 (작업 기록이 쌓이면 매번 통째로 쓰느라 FMS 가 밀린다)
    env = dict(os.environ, FMS_JOBS_PERSIST_DELAY="0.5")
    subprocess.Popen([str(FMS_DIR / ".venv/bin/uvicorn"), "fms_server.main:app", "--host", "127.0.0.1", "--port", "8000"],
                     cwd=FMS_DIR, stdout=open(FMS_LOG, "a"), stderr=subprocess.STDOUT, start_new_session=True, env=env)
    h = wait_health()
    # 재시작하면서 끊긴 작업이 실패 처리되며 만든 재시도 복제 등도 취소한다 (다음 회차로 넘어가지 않게)
    left = 0
    for _ in range(3):   # 재시작 직후 끊긴 작업의 실패 처리(재시도 복제)가 조금 늦게 생길 수 있다
        time.sleep(3)
        for j in http("GET", f"/api/v1/sites/{SITE}/jobs"):
            if j["status"] not in ("success", "failed", "canceled", "canceling") and (
                    str(j.get("robot_id") or "").startswith(PREFIX) or j.get("retry_of") or j["status"] == "pending"):
                left += cancel(j["job_id"])
    log(f"  FMS 정리: pending {n}건 취소, 교통 허가 {len(drop)}개 삭제, 재시작 후 남은 작업 {left}건 취소 ({h})")


def zone_names():
    maps = http("GET", f"/api/v1/sites/{SITE}/maps")
    ver = next(m["active_version"] for m in maps if m["map_id"] == MAP_ID)
    ann = json.loads((FMS_DIR / "fms_server/maps/sites" / SITE / "maps" / MAP_ID / ver / "annotations.json").read_text())
    return {z["zone_id"]: z["name"] for z in ann["zones"]}


def zone_of(resource, names):
    return next((n for zid, n in names.items() if zid in resource), resource.rsplit(":", 2)[-2] if ":" in resource else resource)


def incidents(deadlocks, names):
    """같은 로봇 묶음이 이어서 보고된 교착을 한 건으로 묶는다 (FMS 는 풀릴 때까지 약 30 초마다 다시 기록한다)."""
    out = []
    for d in sorted(deadlocks, key=lambda d: d["t_min"]):
        robots = tuple(sorted((d.get("data") or {}).get("robots") or []))
        res = (d.get("data") or {}).get("resources") or []
        last = out[-1] if out else None
        if last and last["robots"] == robots and d["t_min"] - last["end"] <= 1.5:
            last["end"] = d["t_min"]
            last["reports"] += 1
            if d["kind"].endswith("unresolved"):
                last["unresolved"] = True
                last["reason"] = (d.get("data") or {}).get("detail") or last["reason"]
            if res:
                last["zone"] = zone_of(res[0], names)
            continue
        out.append({"start": d["t_min"], "end": d["t_min"], "robots": robots, "reports": 1,
                    "unresolved": d["kind"].endswith("unresolved"),
                    "zone": zone_of(res[0], names) if res else "?",
                    "reason": (d.get("data") or {}).get("detail")})
    return out


def write_report(run_dir: Path, n: int, s: dict, names) -> dict:
    st = s["status"]
    inc = incidents(s.get("deadlocks", []), names)
    unresolved = [i for i in inc if i["unresolved"]]
    done = sorted(s.get("per_robot_done", {}).items())
    robots = [f"{PREFIX}{i:02d}" for i in range(1, s["settings"]["robots"] + 1)]
    lines = [
        f"# cleanroom2 연속 운전 시험 {n}회차",
        "",
        f"- 기간: {s['started_at']} ~ {s['ended_at']} ({s['minutes']:.0f}분)",
        f"- 조건: 로봇 {s['settings']['robots']}대, {s['settings']['interval_s']:.0f}초마다 오더, pending 상한 "
        f"{s['settings']['max_pending']}, seed {s['settings']['seed']}, 상·하차 대기 {s['settings']['pick_s']}초",
        f"- 충전 정책: {json.dumps(s['settings']['charging'], ensure_ascii=False)}",
        "",
        "## 결과",
        "",
        "| 항목 | 값 |",
        "|---|---|",
        f"| 생성한 오더 | {s['created']}건 (pending 상한으로 생성 보류 {s['cap_hit']}회) |",
        f"| 완료 | {st.get('success', 0)}건 (시간당 {s['completed_per_hour']}건) |",
        f"| 끝날 때 진행 중 / pending | {st.get('working', 0) + st.get('assigned', 0)}건 / {st.get('pending', 0)}건 |",
        f"| 실패 / 취소 | {st.get('failed', 0)}건 / {st.get('canceled', 0)}건 |",
        f"| 완료 오더 소요 시간 | " + (f"중앙값 {s['lead_time_s']['median']}초, 상위 10% {s['lead_time_s']['p90']}초 |"
                                   if s['lead_time_s']['median'] is not None else "완료 없음 |"),
        f"| 로봇 충돌·오류 | {len(s.get('errors_detail', []))}건 |",
        f"| 교착 | {len(inc)}건 (FMS 보고 {sum(i['reports'] for i in inc)}회), 그중 회피 실패 {len(unresolved)}건 |",
        "",
        "## 로봇별 완료",
        "",
        "| 로봇 | 완료 |",
        "|---|---|",
        *[f"| {r} | {dict(done).get(r, 0)} |" for r in robots],
        "",
    ]
    if s.get("errors_detail"):
        lines += ["## 로봇 오류", "", "| 시점(분) | 로봇 | 위치 | 내용 |", "|---|---|---|---|"]
        for e in s["errors_detail"]:
            desc = "; ".join(x.get("description", "") for x in (e.get("errors") or [])) or "-"
            lines.append(f"| {e['t_min']} | {e['robot']} | ({e['x']}, {e['y']}) | {desc} |")
        lines.append("")
    if inc:
        lines += ["## 교착", "", "| 시작(분) | 끝(분) | 장소 | 로봇 | 회피 실패 |", "|---|---|---|---|---|"]
        for i in inc:
            lines.append(f"| {i['start']} | {i['end']} | {i['zone']} | {', '.join(i['robots'])} | "
                         f"{'예 (' + (i['reason'] or '') + ')' if i['unresolved'] else '아니오'} |")
        lines.append("")
    if s.get("final_robots"):
        lines += ["## 끝날 때 로봇", "", "| 로봇 | 위치 | 상태 | 대기 사유 | 목적지 |", "|---|---|---|---|---|"]
        for f in s["final_robots"]:
            lines.append(f"| {f['robot']} | ({f['x']}, {f['y']}) | {f['state']}/{f['sub_state']} | {f['waiting'] or '-'} | "
                         f"{' -> '.join(x or '' for x in f['targets']) or '-'} |")
        lines.append("")
    if s.get("door_wait_s") is not None:
        lines += [f"## 자동문 (경로 정책 {s['settings'].get('route_policy')}, 오더 {s['settings'].get('profile')})", "",
                  "| 문 | 통과(진입 허가) | 서서 기다린 시간 합(초) |", "|---|---|---|"]
        for d in sorted(set(s.get("door_passes", {})) | set(s.get("door_wait_s", {}))):
            lines.append(f"| {d} | {s['door_passes'].get(d, 0)} | {s['door_wait_s'].get(d, 0)} |")
        lines += ["", f"- 전체 존 대기 합 {s.get('total_wait_s')}초", ""]
    ev = s.get("events", {})
    lines += ["## 교통 이벤트 수", "", ", ".join(f"`{k}` {v}" for k, v in sorted(ev.items())) or "-", "",
              "## 기록", "", "- `summary.json`: 결과·설정·오더별 기록", "- `AMR-C2xx.log`: 로봇 로그", ""]
    (run_dir / "report.md").write_text("\n".join(lines))
    return {"run": n, "seed": s["settings"]["seed"], "started": s["started_at"], "created": s["created"],
            "done": st.get("success", 0), "per_hour": s["completed_per_hour"], "median": s["lead_time_s"]["median"],
            "p90": s["lead_time_s"]["p90"], "errors": len(s.get("errors_detail", [])), "deadlocks": len(inc),
            "unresolved": len(unresolved), "zero_robots": [r for r in robots if dict(done).get(r, 0) == 0],
            "arm": s["settings"].get("route_policy"), "door_wait": s.get("door_wait_s", {}),
            "door_passes": s.get("door_passes", {}), "total_wait": s.get("total_wait_s"),
            "charges": s.get("events", {}).get("charge.started", 0)}


def write_batch_report(out: Path, rows, minutes, runs):
    lines = [f"# cleanroom2 연속 운전 시험 묶음 ({len(rows)}/{runs}회, 회당 {minutes:.0f}분)", "",
             "| 회차 | seed | 시작 | 생성 | 완료 | 시간당 | 소요 중앙값(초) | 소요 상위10%(초) | 충돌·오류 | 교착 | 회피 실패 | 완료 0건 로봇 |",
             "|---|---|---|---|---|---|---|---|---|---|---|---|"]
    for r in rows:
        lines.append(f"| {r['run']} | {r['seed']} | {r['started']} | {r['created']} | {r['done']} | {r['per_hour']} | "
                     f"{r['median']} | {r['p90']} | {r['errors']} | {r['deadlocks']} | {r['unresolved']} | "
                     f"{', '.join(r['zero_robots']) or '-'} |")
    if rows:
        ph = [r["per_hour"] for r in rows]
        lines += ["", f"- 시간당 완료: 평균 {statistics.mean(ph):.1f}건, 최소 {min(ph)}건, 최대 {max(ph)}건"
                  + (f", 표준편차 {statistics.stdev(ph):.1f}" if len(ph) > 1 else ""),
                  f"- 충돌·오류 합계 {sum(r['errors'] for r in rows)}건, 교착 합계 {sum(r['deadlocks'] for r in rows)}건 "
                  f"(회피 실패 {sum(r['unresolved'] for r in rows)}건)",
                  "- 회차별 상세는 run<N>/report.md"]
        lines += paired_section(rows)
    (out / "batch_report.md").write_text("\n".join(lines) + "\n")


def _betainc(a, b, x):
    """정칙화 불완전 베타 함수 I_x(a, b) (연분수, Numerical Recipes betacf). scipy 없이 t 분포 p 값을 내려고 쓴다."""
    import math
    if x <= 0 or x >= 1:
        return 0.0 if x <= 0 else 1.0
    lbeta = math.lgamma(a + b) - math.lgamma(a) - math.lgamma(b) + a * math.log(x) + b * math.log(1 - x)
    if x > (a + 1) / (a + b + 2):
        return 1 - _betainc(b, a, 1 - x)
    qab, qap, qam = a + b, a + 1, a - 1
    c, d = 1.0, 1 - qab * x / qap
    d = 1 / (d if abs(d) > 1e-300 else 1e-300)
    h = d
    for m in range(1, 300):
        m2 = 2 * m
        aa = m * (b - m) * x / ((qam + m2) * (a + m2))
        d = 1 + aa * d; d = 1 / (d if abs(d) > 1e-300 else 1e-300)
        c = 1 + aa / c if abs(1 + aa / c) > 1e-300 else 1e-300
        h *= d * c
        aa = -(a + m) * (qab + m) * x / ((a + m2) * (qap + m2))
        d = 1 + aa * d; d = 1 / (d if abs(d) > 1e-300 else 1e-300)
        c = 1 + aa / c if abs(1 + aa / c) > 1e-300 else 1e-300
        delta = d * c
        h *= delta
        if abs(delta - 1) < 1e-12:
            break
    return math.exp(lbeta) * h / a


def t_two_sided_p(t, df):
    """자유도 df 인 t 분포에서 |T| >= |t| 확률."""
    return _betainc(df / 2, 0.5, df / (df + t * t))


def paired_section(rows):
    """seed 짝 비교: 같은 seed 의 정책별 결과를 나란히 놓고 차이와 짝 t 검정을 쓴다."""
    arms = []
    for r in rows:
        if r.get("arm") and r["arm"] not in arms:
            arms.append(r["arm"])
    if len(arms) < 2:
        return []
    by = {(r["seed"], r["arm"]): r for r in rows}
    seeds = sorted({r["seed"] for r in rows})
    base = arms[0]
    lines = ["", "## 정책 비교 (seed 짝)", "",
             "| seed | " + " | ".join(f"{a} 시간당" for a in arms) + " | " + " | ".join(f"{a} 문 대기(초)" for a in arms) + " |",
             "|---|" + "---|" * (2 * len(arms))]
    for sd in seeds:
        cells = [str(by[(sd, a)]["per_hour"]) if (sd, a) in by else "-" for a in arms]
        cells += [str(round(sum(by[(sd, a)]["door_wait"].values()))) if (sd, a) in by else "-" for a in arms]
        lines.append(f"| {sd} | " + " | ".join(cells) + " |")

    def ttest(diffs):
        if len(diffs) < 2:
            return None
        m, sdv = statistics.mean(diffs), statistics.stdev(diffs)
        if sdv == 0:
            return 0.0
        t = m / (sdv / len(diffs) ** 0.5)
        return t_two_sided_p(t, len(diffs) - 1)

    lines.append("")
    for a in arms[1:]:
        pairs = [(by[(sd, base)], by[(sd, a)]) for sd in seeds if (sd, base) in by and (sd, a) in by]
        if not pairs:
            continue
        for label, f in (("시간당 완료", lambda r: r["per_hour"]),
                         ("문 대기 합(초)", lambda r: sum(r["door_wait"].values())),
                         ("전체 존 대기 합(초)", lambda r: r["total_wait"] or 0),
                         ("완료 오더 소요 중앙값(초)", lambda r: r["median"] or 0)):
            b = [f(x) for x, _ in pairs]
            c = [f(y) for _, y in pairs]
            d = [y - x for x, y in zip(b, c)]
            p = ttest(d)
            rel = (statistics.mean(c) - statistics.mean(b)) / statistics.mean(b) * 100 if statistics.mean(b) else 0
            lines.append(f"- {a} vs {base} {label}: {statistics.mean(b):.1f} -> {statistics.mean(c):.1f} "
                         f"({rel:+.1f}%, 짝 {len(pairs)}개" + (f", p = {p:.3f})" if p is not None else ")"))
    return lines


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--runs", type=int, default=8)
    ap.add_argument("--minutes", type=float, default=60)
    ap.add_argument("--interval", type=float, default=15)
    ap.add_argument("--idle-drain", type=float, default=0.01, help="로봇 배터리 대기 소모 (%%/s)")
    ap.add_argument("--move-drain", type=float, default=0.05, help="로봇 배터리 주행 소모 (%%/s, 최고 속도일 때)")
    ap.add_argument("--max-pending", type=int, default=10)
    ap.add_argument("--robots", type=int, default=10)
    ap.add_argument("--viewer", action="store_true")
    ap.add_argument("--arms", help="경로 정책 비교: 쉼표로 나열 (예: distance,ai). seed 마다 정책을 차례로 돌린다")
    ap.add_argument("--seeds", help="쉼표로 나열한 seed (없으면 1..runs)")
    ap.add_argument("--live-args", default="", help="c2_live_run.py 에 그대로 넘길 인자 (따옴표로 묶는다)")
    ap.add_argument("--map", choices=list(MAPS), default="cleanroom2", help="시험 맵 (cleanroom2: c2_live_run, angled: angled_live_run)")
    ap.add_argument("--rebuild", help="시험은 돌리지 않고 이 묶음 폴더의 run<N>/summary.json 으로 보고서만 다시 만든다")
    a = ap.parse_args()
    global MAP_ID, LIVE_SCRIPT, PREFIX
    MAP_ID, LIVE_SCRIPT, PREFIX = MAPS[a.map]
    if a.rebuild:
        out = Path(a.rebuild)
        names = zone_names()
        rows = [write_report(d, int(d.name[3:]), json.loads((d / "summary.json").read_text()), names)
                for d in sorted(out.glob("run*"), key=lambda d: int(d.name[3:])) if (d / "summary.json").exists()]
        write_batch_report(out, rows, a.minutes, a.runs)
        print(f"보고서 {len(rows)}개 다시 만듦: {out / 'batch_report.md'}")
        return 0
    out = REPO / "logs" / f"{'c2batch' if a.map == 'cleanroom2' else a.map + 'batch'}_{time.strftime('%m%d_%H%M%S')}"
    out.mkdir(parents=True)
    batch_log = open(out / "batch.log", "a")

    def log(msg):
        line = f"{time.strftime('%H:%M:%S')} {msg}"
        print(line, flush=True)
        batch_log.write(line + "\n")
        batch_log.flush()

    seeds = [int(x) for x in a.seeds.split(",")] if a.seeds else list(range(1, a.runs + 1))
    arms = a.arms.split(",") if a.arms else [None]
    plan = [(sd, arm) for sd in seeds for arm in arms]
    a.runs = len(plan)
    log(f"묶음 시작: {a.runs}회 x {a.minutes:.0f}분 (seed {seeds}, 정책 {arms}), 기록 {out}")
    if a.live_args:
        log(f"  시나리오 인자: {a.live_args}")
    rows = []
    for n, (seed, arm) in enumerate(plan, start=1):
        run_dir = out / f"run{n}"
        log(f"== {n}회차 준비")
        reset_fms(log)
        log(f"== {n}회차 시작 (seed {seed}" + (f", 경로 정책 {arm})" if arm else ")"))
        cmd = [str(REPO / ".venv/bin/python"), "-u", str(REPO / "experiments" / LIVE_SCRIPT), "--robots", str(a.robots),
               "--minutes", str(a.minutes), "--interval", str(a.interval), "--max-pending", str(a.max_pending),
               "--seed", str(seed), "--logs", str(run_dir),
               "--idle-drain", str(a.idle_drain), "--move-drain", str(a.move_drain)] + (["--viewer"] if a.viewer else []) \
            + (["--route-policy", arm] if arm else []) + a.live_args.split()
        with open(out / f"run{n}.console.log", "w") as console:
            proc = subprocess.Popen(cmd, cwd=REPO, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
            for line in proc.stdout:
                console.write(line)
                console.flush()
                if line.startswith("[") or "!!" in line or "시험 시작" in line or "Traceback" in line:
                    log(f"  [{n}회차] {line.rstrip()}")
            proc.wait()
        summary = run_dir / "summary.json"
        if not summary.exists():
            log(f"== {n}회차 결과 없음 (종료 코드 {proc.returncode}). run{n}.console.log 확인")
            continue
        row = write_report(run_dir, n, json.loads(summary.read_text()), zone_names())
        rows.append(row)
        write_batch_report(out, rows, a.minutes, a.runs)
        log(f"== {n}회차 끝: 완료 {row['done']}건 (시간당 {row['per_hour']}), 충돌·오류 {row['errors']}, "
            f"교착 {row['deadlocks']} (회피 실패 {row['unresolved']}). 보고서 {run_dir / 'report.md'}")
    log(f"묶음 끝: {out / 'batch_report.md'}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
