#!/usr/bin/env python3
"""learn_vendor zone 안을 FMS ZonePlanner 로 오프라인 검사한다 (로봇·브로커 없이, 몇 초).

    ../AMR-fms/.venv/bin/python experiments/check_learn_vendor_routes.py experiments/learn_vendor_zones/v3_drop_bays_narrow.json

리포 루트에서 AMR-fms 의 venv 파이썬으로 실행한다 (FMS 모듈 import).
- 상차 지점 전부 -> 하차 지점 전부, 하차 -> 상차, 충전소 -> 상차, 하차 -> 충전소 경로를 FMS 가 거절하지 않는지 본다.
- 경로마다 지나는 점유 존 이름을 세어 존별 통과 빈도(병목 후보)를 출력한다.
"""
from __future__ import annotations

import json
import math
import os
import sys
from collections import Counter
from pathlib import Path

REPO = Path(__file__).resolve().parent.parent
FMS_DIR = Path(os.environ.get("AMR_FMS_DIR", REPO.parent / "AMR-fms"))
sys.path.insert(0, str(FMS_DIR))

from common.map_annotations import Zone, ZoneType  # noqa: E402
from common.map_model import MapModel  # noqa: E402
from fms_server.traffic import TrafficError, ZonePlanner  # noqa: E402

SITE_DIR = FMS_DIR / "fms_server" / "maps" / "sites" / "learn_vendor"


class _State:
    width, length = 0.52, 0.72


class _P:
    def __init__(self, x, y, theta=0.0):
        self.x, self.y, self.theta = x, y, theta


def main():
    zones_file = Path(sys.argv[1])
    mdir = next((SITE_DIR / "maps").iterdir())
    vdir = mdir / (mdir / "active").read_text().strip()
    model = MapModel.load(vdir / "fms_map.json")
    zones = [Zone.model_validate(z) for z in json.loads(zones_file.read_text())["zones"]]
    occ = [z for z in zones if z.type == ZoneType.OCCUPANCY]
    work = [z for z in zones if z.type == ZoneType.WORK]
    planner = ZonePlanner(model, occ, _State(), work)

    locs = json.loads((SITE_DIR / "locations.json").read_text())["locations"]
    picks = {n: v for n, v in locs.items() if n.startswith("상차")}
    drops = {n: v for n, v in locs.items() if n.startswith("하차")}
    # 상차 지점이 아직 1번만 있으면 레인 가운데를 하네스와 같은 규칙으로 만든다.
    if len(picks) < len(work):
        sys.path.insert(0, str(REPO / "experiments"))
        from PIL import Image
        from stress_learn_vendor import free_center_y
        meta = json.loads((vdir / "fms_map.json").read_text())
        img = Image.open(vdir / meta["image"]).convert("L")
        for z in work:
            lane = z.name.split()[-1]
            col = locs[f"상차 지점 {lane[0]}1"]
            ys = [p.y for p in z.polygon]
            picks[f"상차 지점 {lane}"] = {"x": col["x"], "y": free_center_y(img, meta, col["x"], (min(ys) + max(ys)) / 2),
                                       "theta": col["theta"]}
    base = locs["충전소 A"]
    chargers = {f"충전소 {chr(65 + i)}": {"x": base["x"] + 3 * i, "y": base["y"], "theta": base["theta"]}
                for i in range(10)}

    def pose(v):
        return _P(v["x"], v["y"], v.get("theta", 0.0))

    use = Counter()
    bad = []
    n = 0
    pairs = ([(a, b) for a in picks for b in drops] + [(a, b) for a in drops for b in picks]
             + [(a, b) for a in chargers for b in picks] + [(a, b) for a in drops for b in chargers])
    all_locs = {**picks, **drops, **chargers}
    for a, b in pairs:
        n += 1
        try:
            route = planner.route(pose(all_locs[a]), pose(all_locs[b]))
        except TrafficError as exc:
            bad.append((a, b, str(exc)))
            continue
        for z, _gate in route:
            use[z.name] += 1
    print(f"경로 {n}개, 거절 {len(bad)}")
    for a, b, e in bad[:30]:
        print(f"  거절 {a} -> {b}: {e}")
    print("존별 통과 횟수:")
    for name, c in use.most_common():
        print(f"  {name}: {c}")
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
