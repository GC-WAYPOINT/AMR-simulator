"""존 입구 대기 예측 가능성 검증 (설계서 4.2 AI-1, 표 4.5 채택 기준).

stress_learn_vendor.py 운행 폴더(logs/stress_*/events.json) 여러 개를 읽어
  표본 = 작업 배정 시점(job.assigned 스냅샷)의 지나갈 점유 존 하나
  라벨 = 그 작업이 그 존에서 실제로 기다린 시간 (traffic.reserve zone lease 의 queued_s)
을 만들고, 예약 수 규칙 (queue_len + reserved_ahead) × avg_pass_s 와
회귀 트리(HistGradientBoostingRegressor, loss=absolute_error)의 MAE 를 운행 단위 교차검증으로 비교한다.

scikit-learn 이 필요하다 (리포 .venv 에는 없다):
    python3 -m venv /tmp/aivenv && /tmp/aivenv/bin/pip install scikit-learn numpy
    /tmp/aivenv/bin/python experiments/analyze_congestion.py logs/stress_1201_*   # 리포 루트에서
"""
from __future__ import annotations

import argparse
import json
import sys
from collections import defaultdict
from pathlib import Path

import numpy as np

NUM = ["queue_len", "queue_len_dir", "before_wait", "reserved_ahead", "occupied", "occ_elapsed_s",
       "entries_1m", "entries_3m", "avg_pass_s", "passes_n"]
LABEL = "stand"  # main 에서 --label 로 바꾼다
GLOBAL = ["moving_robots", "jobs_posted_3m", "pending", "robots", "soc", "x", "y"]


def load_run(path: Path):
    ev = json.loads((path / "events.json").read_text())
    # (job, zone) -> 첫 zone lease 의 queued_s
    queued = {}
    for e in ev:
        d = e.get("data") or {}
        if e["kind"] == "traffic.reserve" and d.get("lease_kind") == "zone" and e.get("job_id"):
            queued.setdefault((e["job_id"], d.get("zone_id")), (e["ts"], d.get("queued_s") or 0.0))
    # (job, zone) -> traffic.wait_end 시간 합. phase approach = 허가 컷까지 달려가는 시간(주행 포함),
    # at_wait = 대기 node 에 서서 기다린 시간, before_wait = 대기 node 앞 줄에서 기다린 시간
    waited = defaultdict(float)
    stood = defaultdict(float)
    for e in ev:
        d = e.get("data") or {}
        if e["kind"] == "traffic.wait_end" and e.get("job_id") and d.get("zone_id"):
            waited[(e["job_id"], d["zone_id"])] += d.get("seconds") or 0.0
            if d.get("phase") in ("at_wait", "before_wait"):
                stood[(e["job_id"], d["zone_id"])] += d.get("seconds") or 0.0
    rows = []
    for e in ev:
        if e["kind"] != "job.assigned" or not e.get("job_id"):
            continue
        snap = (e.get("data") or {}).get("snapshot") or {}
        for z in snap.get("zones") or []:
            key = (e["job_id"], z.get("zone_id"))
            if key not in queued or queued[key][0] < e["ts"]:
                continue  # 이 배정 뒤 그 존을 실제로 지나지 않았다 (취소·경로 변경)
            r = {k: z.get(k) for k in NUM}
            r.update({k: snap.get(k) for k in GLOBAL})
            r["zone_id"] = z.get("zone_id")
            r["label"] = {"queued": queued[key][1], "total": waited.get(key, 0.0), "stand": stood.get(key, 0.0)}[LABEL]
            r["run"] = path.name
            r["t"] = e["ts"]
            rows.append(r)
    return rows


def matrix(rows, zones):
    X = []
    for r in rows:
        v = []
        for k in NUM + GLOBAL:
            x = r.get(k)
            v.append(np.nan if x is None else float(x))
        v.append(float(zones.index(r["zone_id"])))
        X.append(v)
    return np.array(X)


def rule_pred(rows, train):
    # avg_pass_s 가 없으면 (첫 통과 전) 학습 운행의 그 존 평균 통과 시간, 그것도 없으면 전체 평균
    by_zone = defaultdict(list)
    for r in train:
        if r.get("avg_pass_s"):
            by_zone[r["zone_id"]].append(r["avg_pass_s"])
    allv = [v for vs in by_zone.values() for v in vs] or [10.0]
    out = []
    for r in rows:
        p = r.get("avg_pass_s") or (np.mean(by_zone[r["zone_id"]]) if by_zone[r["zone_id"]] else np.mean(allv))
        out.append(((r.get("queue_len") or 0) + (r.get("reserved_ahead") or 0)) * p)
    return np.array(out)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("runs", nargs="+")
    ap.add_argument("--out", help="결과 JSON")
    ap.add_argument("--label", choices=["stand", "total", "queued"], default="stand",
                    help="stand = 대기 node·그 앞 줄에 서서 기다린 시간 합 (기본), total = approach(주행 포함)까지 더한 값, "
                         "queued = zone lease 의 queued_s (설계서 정의, 노드 없는 점유구역에서는 거의 0)")
    a = ap.parse_args()
    global LABEL
    LABEL = a.label
    from sklearn.ensemble import HistGradientBoostingRegressor

    runs = [Path(p) for p in a.runs if (Path(p) / "events.json").exists()]
    rows = [r for p in runs for r in load_run(p)]
    if len(runs) < 2 or len(rows) < 50:
        sys.exit(f"운행 {len(runs)}개, 표본 {len(rows)}개: 비교하기에 부족하다 (운행 2개 이상, 표본 50개 이상)")
    zones = sorted({r["zone_id"] for r in rows})
    y = np.array([r["label"] for r in rows])
    names = sorted({r["run"] for r in rows})
    print(f"운행 {len(names)}개, 표본 {len(rows)}개, 존 {len(zones)}개, 라벨 0 비율 {np.mean(y == 0):.0%}, "
          f"평균 대기 {y.mean():.1f}초, p95 {np.percentile(y, 95):.1f}초")

    pred_rule, pred_ai, pred_mean = np.zeros(len(rows)), np.zeros(len(rows)), np.zeros(len(rows))
    run_idx = np.array([names.index(r["run"]) for r in rows])
    for k in range(len(names)):  # 운행 하나씩 빼고 학습 (seed 분리)
        te, tr = run_idx == k, run_idx != k
        train_rows = [r for r, m in zip(rows, tr) if m]
        test_rows = [r for r, m in zip(rows, te) if m]
        model = HistGradientBoostingRegressor(loss="absolute_error", max_iter=300, learning_rate=0.05,
                                              max_leaf_nodes=31, min_samples_leaf=20, random_state=0,
                                              categorical_features=[len(NUM) + len(GLOBAL)])
        model.fit(matrix(train_rows, zones), y[tr])
        pred_ai[te] = np.maximum(model.predict(matrix(test_rows, zones)), 0)
        pred_rule[te] = rule_pred(test_rows, train_rows)
        pred_mean[te] = np.median(y[tr])

    def mae(p, m=None):
        m = np.ones(len(y), bool) if m is None else m
        return float(np.mean(np.abs(p[m] - y[m]))) if m.any() else float("nan")

    res = {"label": LABEL, "runs": names, "samples": len(rows), "zero_share": float(np.mean(y == 0)),
           "mean_wait_s": float(y.mean()),
           "mae": {"rule": mae(pred_rule), "ai": mae(pred_ai), "median_const": mae(pred_mean)}}
    res["improvement_vs_rule"] = 1 - res["mae"]["ai"] / res["mae"]["rule"] if res["mae"]["rule"] else None
    busy = y > 0
    res["mae_busy"] = {"rule": mae(pred_rule, busy), "ai": mae(pred_ai, busy)}
    res["mae_idle"] = {"rule": mae(pred_rule, ~busy), "ai": mae(pred_ai, ~busy)}
    per_zone = {}
    for zi, z in enumerate(zones):
        m = np.array([r["zone_id"] == z for r in rows])
        per_zone[z] = {"n": int(m.sum()), "mean_wait": float(y[m].mean()), "rule": mae(pred_rule, m), "ai": mae(pred_ai, m)}
    res["per_zone"] = per_zone
    print(f"MAE(초): 규칙 {res['mae']['rule']:.2f}, AI {res['mae']['ai']:.2f}, 상수(중앙값) {res['mae']['median_const']:.2f}"
          f" -> 규칙 대비 {res['improvement_vs_rule']:+.0%} (채택 기준 +20%), "
          f"상수 대비 {1 - res['mae']['ai'] / res['mae']['median_const']:+.0%}")
    print(f"  붐빔(대기>0) 규칙 {res['mae_busy']['rule']:.2f} / AI {res['mae_busy']['ai']:.2f}, "
          f"한산(대기 0) 규칙 {res['mae_idle']['rule']:.2f} / AI {res['mae_idle']['ai']:.2f}")
    for z, v in sorted(per_zone.items(), key=lambda kv: -kv[1]["n"] * kv[1]["mean_wait"]):
        print(f"  {z}: n={v['n']} 평균 대기 {v['mean_wait']:.1f}초  규칙 {v['rule']:.2f}  AI {v['ai']:.2f}")
    if a.out:
        Path(a.out).write_text(json.dumps(res, ensure_ascii=False, indent=2))
    return 0


if __name__ == "__main__":
    sys.exit(main())
