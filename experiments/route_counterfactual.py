"""AI-1 예측을 경로 선택(우회 여부)에 쓰면 대기가 얼마나 줄어드는지 실제 운행 기록으로 오프라인 계산한다 (반사실 평가).

analyze_congestion.py 와 같은 표본(배정 시점 스냅샷의 존 하나, 라벨 = 그 존에서 서서 기다린 실제 시간)에서
대상 존(기본 zone-door-2)을 지나는 작업마다
    예측 대기 > 우회 비용 D 이면 우회(비용 D), 아니면 그대로(비용 = 실제 대기)
로 고른다고 보고 작업당 평균 비용을 정책별로 비교한다.
    door2 고정(지금 FMS: 최단 경로) / 항상 우회 / 규칙 예측 (queue_len + reserved_ahead) x avg_pass_s / AI 예측 (HGB, 운행 단위 교차검증) / 오라클(실제 대기를 미리 앎)

가정 (발표 때 밝힐 것): 우회한 작업의 비용은 D 로 고정(우회 경로의 대기 없음), 우회가 다른 로봇의 대기를 바꾸는 효과(되먹임)는 무시.
그래서 절대값보다 "같은 조건에서 예측이 정확할수록 결정이 좋아진다" 를 보이는 용도다.

    /tmp/aivenv/bin/python experiments/route_counterfactual.py logs/stress_1201_* --zone zone-door-2 --detour 10 20 30
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import analyze_congestion as AC  # noqa: E402


def predictions(rows):
    from sklearn.ensemble import HistGradientBoostingRegressor
    zones = sorted({r["zone_id"] for r in rows})
    names = sorted({r["run"] for r in rows})
    y = np.array([r["label"] for r in rows])
    run_idx = np.array([names.index(r["run"]) for r in rows])
    ai, rule = np.zeros(len(rows)), np.zeros(len(rows))
    for k in range(len(names)):
        te, tr = run_idx == k, run_idx != k
        tr_rows = [r for r, m in zip(rows, tr) if m]
        te_rows = [r for r, m in zip(rows, te) if m]
        m = HistGradientBoostingRegressor(loss="absolute_error", max_iter=300, learning_rate=0.05, max_leaf_nodes=31,
                                          min_samples_leaf=20, random_state=0,
                                          categorical_features=[len(AC.NUM) + len(AC.GLOBAL)])
        m.fit(AC.matrix(tr_rows, zones), y[tr])
        ai[te] = np.maximum(m.predict(AC.matrix(te_rows, zones)), 0)
        rule[te] = AC.rule_pred(te_rows, tr_rows)
    return y, rule, ai


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("runs", nargs="+")
    ap.add_argument("--zone", default="zone-door-2")
    ap.add_argument("--detour", type=float, nargs="+", default=[10, 20, 30], help="우회 비용 D (초, 벽시계)")
    ap.add_argument("--out")
    a = ap.parse_args()
    runs = [Path(p) for p in a.runs if (Path(p) / "events.json").exists()]
    rows = [r for p in runs for r in AC.load_run(p)]
    y, rule, ai = predictions(rows)
    m = np.array([r["zone_id"] == a.zone for r in rows])
    y, rule, ai = y[m], rule[m], ai[m]
    print(f"운행 {len(runs)}개, {a.zone} 통과 작업 {m.sum()}개, 실제 평균 대기 {y.mean():.1f}초 "
          f"(예측 MAE 규칙 {np.mean(np.abs(rule - y)):.1f} / AI {np.mean(np.abs(ai - y)):.1f})")
    res = {"zone": a.zone, "n": int(m.sum()), "runs": [p.name for p in runs], "by_detour": {}}
    print("  D(초)  door2고정  항상우회  규칙   AI    오라클 | 대기 감소: 규칙  AI   | 우회 비율: 규칙 AI")
    for D in a.detour:
        cost = {"door2": float(y.mean()), "always": D}
        share = {}
        for name, p in (("rule", rule), ("ai", ai), ("oracle", y)):
            go = p > D
            cost[name] = float(np.where(go, D, y).mean())
            share[name] = float(go.mean())
        red = {k: 1 - cost[k] / cost["door2"] for k in ("rule", "ai", "oracle")}
        res["by_detour"][D] = {"cost": cost, "reduction": red, "detour_share": share}
        print(f"  {D:5.0f}  {cost['door2']:8.1f}  {D:8.1f}  {cost['rule']:5.1f}  {cost['ai']:5.1f}  {cost['oracle']:5.1f} |"
              f"        {red['rule']:+.0%}  {red['ai']:+.0%}  |        {share['rule']:.0%} {share['ai']:.0%}")
    if a.out:
        Path(a.out).write_text(json.dumps(res, ensure_ascii=False, indent=2))
    return 0


if __name__ == "__main__":
    sys.exit(main())
