"""문 선택(문 2 / 문 3 우회) 정책 실험의 모델 학습과 정책 비교 (설계서 AI-1 적용 효과, 표 9.1 병목 대기 -10%).

stress_learn_vendor.py --door-policy 로 돌린 운행 폴더의 decisions.json(결정 시점 특징, 고른 문, 하차 대기 지점
도착까지 걸린 시간 trip_s)과 summary.json 을 쓴다. scikit-learn·joblib 필요 (리포 .venv 에는 없다).

    # 리포 루트에서
    PY=/tmp/aivenv/bin/python
    $PY experiments/door_policy.py train logs/stress_A logs/stress_B --out models/door.joblib   # 운행 단위 교차검증 + 저장
    $PY experiments/door_policy.py compare door2:logs/stress_X rule:logs/stress_Y model:logs/stress_Z ...
    $PY experiments/door_policy.py refeature logs/stress_A ...   # 문 통과 특징(pass*_2m, since*)을 events.json 으로 다시 계산

문 zone 은 이름("동쪽 문 2/3")으로 찾는다. summary.json 의 zone_names 가 없으면(2026-12-02 이전 운행) FMS 데이터의
그 맵 annotations.json 에서 찾는다 (cleanroom2 는 zone_id 가 zone-door-2 가 아니다).
"""
from __future__ import annotations

import argparse
import json
import sys
from collections import defaultdict
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from stress_learn_vendor import DOOR_FEATS, DOOR_ZONE_NAMES, FMS_DIR, SITE  # noqa: E402


def door_zones(run: Path) -> dict:
    """{2: 문 2 zone_id, 3: 문 3 zone_id}."""
    s = json.loads((run / "summary.json").read_text())
    names = s.get("zone_names")
    if not names:
        names = {}
        mroot = FMS_DIR / "fms_server" / "maps" / "sites" / SITE / "maps"
        for mdir in mroot.iterdir():
            if json.loads((mdir / "map.json").read_text()).get("name") == s.get("map", "cleanroom"):
                ann = json.loads((mdir / (mdir / "active").read_text().strip() / "annotations.json").read_text())
                names = {z["zone_id"]: z["name"] for z in ann["zones"]}
        if s.get("zones_file"):          # --zones 로 바꾼 운행은 그 파일의 zone 을 썼다
            zf = Path(s["zones_file"])
            if not zf.is_absolute():
                zf = Path(__file__).resolve().parent.parent / zf
            names = {z["zone_id"]: z["name"] for z in json.loads(zf.read_text())["zones"]}
    return {k: next((zid for zid, n in names.items() if n == name), None) for k, name in DOOR_ZONE_NAMES.items()}


def refeature(a):
    """수정 전 stress 스크립트는 문 zone 을 zone-door-2/3 로만 찾아서 cleanroom2 운행의 pass*_2m·since* 가 늘 0·999 였다.
    events.json 의 문 zone 해제 시각(traffic.release)으로 결정 시점 값을 다시 계산해 decisions.json 을 고친다
    (원본은 decisions.orig.json)."""
    for path in a.runs:
        run = Path(path)
        dz = door_zones(run)
        ev = json.loads((run / "events.json").read_text())
        rel = {k: sorted(e["ts"] for e in ev if e["kind"] == "traffic.release"
                         and (e.get("data") or {}).get("lease_kind") == "zone"
                         and zid and (e.get("data") or {}).get("resource", "").endswith(zid))
               for k, zid in dz.items()}
        f = run / "decisions.json"
        dec = json.loads(f.read_text())
        orig = run / "decisions.orig.json"
        if not orig.exists():
            orig.write_text(f.read_text())
        for d in dec:
            for k in (2, 3):
                past = [t for t in rel[k] if t < d["t"]]
                d[f"pass{k}_2m"] = sum(1 for t in past if d["t"] - t < 120)
                d[f"since{k}"] = round(d["t"] - past[-1], 1) if past else 999.0
        f.write_text(json.dumps(dec, ensure_ascii=False))
        print(f"{run.name}: 결정 {len(dec)}개, 문 해제 문2 {len(rel[2])} 문3 {len(rel[3])}")


def load_decisions(paths):
    rows = []
    for p in paths:
        f = Path(p) / "decisions.json"
        if not f.exists():
            continue
        for d in json.loads(f.read_text()):
            if "trip_s" in d:
                d["run"] = Path(p).name
                rows.append(d)
    return rows


def xy(rows):
    X = np.array([[r[k] for k in DOOR_FEATS] + [r["door"]] for r in rows], dtype=float)
    y = np.array([r["trip_s"] for r in rows], dtype=float)
    return X, y


def model_new():
    from sklearn.ensemble import HistGradientBoostingRegressor
    return HistGradientBoostingRegressor(loss="squared_error", max_iter=200, learning_rate=0.05,
                                         max_leaf_nodes=15, min_samples_leaf=10, random_state=0)


def train(a):
    rows = load_decisions(a.runs)
    runs = sorted({r["run"] for r in rows})
    X, y = xy(rows)
    print(f"결정 {len(rows)}개 (문3 {sum(r['door'] == 3 for r in rows)}), 운행 {len(runs)}개, "
          f"도착 시간 평균 {y.mean():.1f}초 (문2 {y[X[:, -1] == 2].mean():.1f}, 문3 {y[X[:, -1] == 3].mean():.1f})")
    ri = np.array([runs.index(r["run"]) for r in rows])
    pred = np.zeros(len(y))
    for k in range(len(runs)):
        m = model_new().fit(X[ri != k], y[ri != k])
        pred[ri == k] = m.predict(X[ri == k])
    base = np.array([y[(ri != k)].mean() for k in ri])
    print(f"도착 시간 MAE: 모델 {np.mean(np.abs(pred - y)):.1f}초, 평균값 {np.mean(np.abs(base - y)):.1f}초")
    if a.out:
        import joblib
        Path(a.out).parent.mkdir(parents=True, exist_ok=True)
        joblib.dump(model_new().fit(X, y), a.out)
        print("저장:", a.out)


def stand_wait(run: Path):
    """zone 별로 서서 기다린 시간 합 (at_wait + before_wait), 초(벽시계)."""
    ev = json.loads((run / "events.json").read_text())
    out = defaultdict(float)
    for e in ev:
        d = e.get("data") or {}
        if e["kind"] == "traffic.wait_end" and d.get("phase") in ("at_wait", "before_wait"):
            out[d.get("zone_id")] += d.get("seconds") or 0
    return out


def compare(a):
    by = defaultdict(list)
    for spec in a.runs:
        pol, path = spec.split(":", 1)
        p = Path(path)
        s = json.loads((p / "summary.json").read_text())
        dec = json.loads((p / "decisions.json").read_text()) if (p / "decisions.json").exists() else []
        trips = [d["trip_s"] for d in dec if "trip_s" in d]
        w = stand_wait(p)
        dz = door_zones(p)
        by[pol].append({"run": p.name, "per_sim_hour": s.get("per_sim_hour") or s["per_hour"] / s.get("time_scale", 1),
                        "done": s["done"], "deadlocks": s["deadlocks"], "failed": len(s["failed"]),
                        "bay_wait": s["bay_wait"]["avg_s"], "door_stand_s": w.get(dz[2], 0) + w.get(dz[3], 0),
                        "all_stand_s": sum(w.values()), "trip_s": float(np.mean(trips)) if trips else None,
                        "door3": s.get("door3_share")})
    keys = ["per_sim_hour", "done", "deadlocks", "failed", "bay_wait", "door_stand_s", "all_stand_s", "trip_s", "door3"]
    print("정책    운행  " + "  ".join(keys))
    res = {}
    for pol, rs in by.items():
        avg = {k: (float(np.mean([r[k] for r in rs if r[k] is not None])) if any(r[k] is not None for r in rs) else None)
               for k in keys}
        res[pol] = {"runs": rs, "mean": avg}
        print(f"{pol:7s} {len(rs):3d}  " + "  ".join("-" if avg[k] is None else f"{avg[k]:.1f}" for k in keys))
    if a.out:
        Path(a.out).write_text(json.dumps(res, ensure_ascii=False, indent=2))


def main():
    ap = argparse.ArgumentParser()
    sub = ap.add_subparsers(dest="cmd", required=True)
    t = sub.add_parser("train")
    t.add_argument("runs", nargs="+")
    t.add_argument("--out")
    c = sub.add_parser("compare")
    c.add_argument("runs", nargs="+", help="정책:운행폴더")
    c.add_argument("--out")
    r = sub.add_parser("refeature")
    r.add_argument("runs", nargs="+")
    a = ap.parse_args()
    return {"train": train, "compare": compare, "refeature": refeature}[a.cmd](a)


if __name__ == "__main__":
    sys.exit(main())
