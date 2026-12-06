#!/usr/bin/env python3
"""학습용벤더(learn_vendor) cleanroom 현장 연속 운전 시험: 로봇 N대가 상차 -> 하차 작업을 쉬지 않고 받는다.

    .venv/bin/python experiments/stress_learn_vendor.py run [--robots 10] [--minutes 30] [--viewer] [--keep]
    .venv/bin/python experiments/stress_learn_vendor.py setup --fms http://127.0.0.1:8000   # 실제 FMS 에 배치만 반영

명령은 리포 루트에서 실행한다.

run:
- 실제 FMS 데이터(../AMR-fms/fms_server/maps 또는 --src-root)의 learn_vendor 현장을 임시 폴더로 복사해서
  격리 브로커·FMS(빈 포트)로 띄운다. 실제 FMS(8000)·브로커(1883)는 건드리지 않는다.
- --zones FILE 이면 복사본의 annotations.json zones 를 그 파일 내용으로 바꾼다 (zone 조정안 시험).
- setup 과 같은 배치(상차 지점 레인 가운데, 충전소 3 m 간격, 로봇 등록, 충전 정책)를 한 뒤 로봇 N대를 충전소에 띄운다.
- 작업 중인 로봇이 로봇 수보다 적으면 상차 작업을 게시한다. 상차 지점은 진행 중 작업이 안 쓰는 곳을 고른다.
  하차 칸 배정기(기본): 상차를 마친 로봇은 상차 지점에서 기다렸다가 빈 하차 칸으로 하차 작업을 받는다
  (--no-dispatch 면 상차 -> 무작위 하차를 한 작업으로).
- 30 초마다 진행 상황, 끝나면 처리량·로봇 가동률·교착/정체·존별 대기 시간을 출력하고 logs 폴더에 summary.json 을 남긴다.
- 같은 logs 폴더에 mqtt.jsonl.gz(fms/v1/# 원시 메시지, AIS-01, --no-mqtt-log 로 끔)와 meta.json(시나리오·seed·대수·조건·
  리포 커밋 해시·CPU 최대 사용률, AIS-02. CPU 90% 초과면 status INVALID)을 쓴다.
- 교착(traffic.deadlock) 또는 진전 없음(--stuck-s 동안 완료 0)이면 일찍 멈춘다 (--keep 이면 Enter 까지 그대로 둔다).

setup: 같은 배치를 지정한 FMS 에 한다 (이미 있는 이름은 건너뛴다). --zones FILE 이면 zone 도 그 파일과 같게 맞춘다
(--dry-run 으로 바뀔 목록만 먼저 본다).
"""
from __future__ import annotations

import argparse
import json
import math
import os
import random
import shutil
import signal
import socket
import subprocess
import sys
import tempfile
import time
import urllib.request
from collections import Counter, defaultdict
from pathlib import Path

from PIL import Image

sys.path.insert(0, str(Path(__file__).resolve().parent))
from mqtt_logger import MqttLogger  # noqa: E402
from provision import Fms, ProvisionError  # noqa: E402
from run_meta import RunMeta  # noqa: E402

REPO = Path(__file__).resolve().parent.parent
FMS_DIR = Path(os.environ.get("AMR_FMS_DIR", REPO.parent / "AMR-fms"))
SITE = "learn_vendor"
MAP_NAME = "cleanroom"   # 시험 복사본에 넣을 맵 기본값 (--map). 현장에 맵이 여럿이어도 이것만 복사
# 같은 현장에 올린 시험 구성 맵은 위치 이름이 현장 전체에서 유일해야 해서 접두를 붙였다. 복사본에서는 떼어 쓴다.
MAP_PREFIX = {"cleanroom2": "C2 "}
CHARGER_GAP = 3.0
PICK_S = DROP_S = 5
TERMINAL = ("success", "failed", "canceled")
DOOR_FEATS = ["x", "y", "n2", "pass2_2m", "since2", "dist2", "n3", "pass3_2m", "since3", "dist3", "n_await"]
# 로봇 사양(크기·속도·가속)은 사용자가 이 현장에 띄운 AMR-001 런처 설정과 같게 둔다.
# 단 --no-center-path·--sensor-range 1.5 는 빼고 기본값(중앙 주행, 감지 3 m)을 쓴다: 출발 직후 로봇끼리 우회하다 모퉁이 벽을 긁었다.
ROBOT_ARGS = ["--robot-width", "0.52", "--robot-length", "0.72", "--max-velocity", "1.2",
              "--max-acceleration", "0.65", "--battery-low", "10", "--battery-critical", "5",
              "--speed-noise", "0.05", "--friction", "0.95", "--mass", "100",
              "--local-plan-radius", "5", "--obstacle-memory", "30"]
# 충전은 빈 로봇만: 짐을 실은 로봇은 항상 작업(wait 포함)을 들고 있고, 배터리가 READY_MIN 미만인 빈 로봇은 상차
# 후보(ready 그룹)에서 빠져 FMS 가 low(35) 미만 유휴 로봇으로 충전하러 보낸다. min_job_charge 는 짐 실은 로봇이
# 하차 작업을 못 받는 일이 없게 낮게 둔다 (한 사이클 소모 약 15%).
READY_MIN = 35
CHARGING = {"enabled": True, "opportunity": False, "idle_after": 60, "low": READY_MIN, "critical": 10,
            "release": 70, "min_job_charge": 8}


def robot_args(a) -> list[str]:
    """ROBOT_ARGS 에 속도·가속·배속·배터리 소모 배율 옵션을 덮어쓴다 (기본값이면 ROBOT_ARGS 그대로)."""
    args = list(ROBOT_ARGS)

    def put(flag, value):
        if flag in args:
            args[args.index(flag) + 1] = value
        else:
            args.extend([flag, value])

    if a.max_velocity:
        put("--max-velocity", str(a.max_velocity))
    if a.max_acceleration:
        put("--max-acceleration", str(a.max_acceleration))
    if a.time_scale != 1:
        put("--time-scale", str(a.time_scale))
    if a.battery_drain_scale != 1:
        # 로봇 기본 소모율(idle 0.01, move 0.05 %/s)에 배율을 곱한다
        put("--battery-idle-drain", f"{0.01 * a.battery_drain_scale:.6f}")
        put("--battery-move-drain", f"{0.05 * a.battery_drain_scale:.6f}")
    extra = a.robot_extra.split()
    for i in range(0, len(extra) - 1, 2):
        put(extra[i], extra[i + 1])
    return args


def free_port() -> int:
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


def wait_http(url, timeout):
    end = time.time() + timeout
    while time.time() < end:
        try:
            urllib.request.urlopen(url, timeout=1).read()
            return True
        except Exception:
            time.sleep(0.3)
    return False


# ---------------------------------------------------------------- 배치

def site_map(fms: Fms, site: str):
    maps = fms.get(f"/sites/{site}/maps")
    if len(maps) != 1:
        raise SystemExit(f"현장 {site} 맵이 1개가 아니다: {[m['name'] for m in maps]}")
    return maps[0]["map_id"], maps[0]["active_version"]


def version_dir(data_root: Path, site: str, map_id: str, version: str) -> Path:
    return data_root / "sites" / site / "maps" / map_id / version


def free_center_y(img, meta, x, y):
    """(x, y) 를 지나는 세로 FREE 구간의 가운데 y. 레인 중앙선을 찾는 데 쓴다."""
    r, ox, oy = meta["resolution"], meta["origin_x"], meta["origin_y"]
    px = int((x - ox) / r)

    def free(yy):
        return img.getpixel((px, int((yy - oy) / r))) >= meta["free_thresh"]

    if not free(y):
        raise SystemExit(f"레인 중심 ({x:.2f}, {y:.2f}) 이 FREE 가 아니다")
    lo = hi = y
    while free(lo - r):
        lo -= r
    while free(hi + r):
        hi += r
    return round((lo + hi) / 2, 3)


def loading_points(fms: Fms, data_root: Path, site: str):
    """작업 전용 구역(레인)마다 상차 지점 하나. x 는 같은 열(A/B/C/D) 1번 상차 지점의 x, y 는 레인 FREE 중앙."""
    map_id, ver = site_map(fms, site)
    vdir = version_dir(data_root, site, map_id, ver)
    ann = json.loads((vdir / "annotations.json").read_text())
    meta = json.loads((vdir / "fms_map.json").read_text())
    img = Image.open(vdir / meta["image"]).convert("L")
    locs = {l["name"]: l for l in fms.get(f"/sites/{site}/locations")}
    out = []
    for z in ann["zones"]:
        if z["type"] != "work":
            continue
        lane = z["name"].split()[-1]                # "작업 전용 구역 B3" -> B3
        col = locs.get(f"상차 지점 {lane[0]}1")
        if col is None:
            raise SystemExit(f"열 {lane[0]} 의 기준 상차 지점({lane[0]}1)이 없다")
        ys = [p["y"] for p in z["polygon"]]
        y = free_center_y(img, meta, col["x"], (min(ys) + max(ys)) / 2)
        out.append({"name": f"상차 지점 {lane}", "x": col["x"], "y": y, "theta": col["theta"]})
    return sorted(out, key=lambda p: p["name"])


def charger_poses(fms: Fms, site: str, n: int):
    locs = {l["name"]: l for l in fms.get(f"/sites/{site}/locations")}
    base = locs.get("충전소 A")
    if base is None:
        raise SystemExit("기준 충전소(충전소 A)가 없다")
    return [{"name": f"충전소 {chr(ord('A') + i)}", "x": round(base["x"] + CHARGER_GAP * i, 3), "y": base["y"],
             "theta": base["theta"]} for i in range(n)]


# 하차 대기 지점: 하차 칸 남쪽 공터 동쪽 벽을 따라 일렬 (서쪽 5.7 m 는 문 2 쪽 통행로로 남긴다). 북향 = 하차 칸 쪽.
STAGING = [{"name": f"하차 대기 {i + 1}", "x": 173.8, "y": 34.0 + 2.5 * i, "theta": -1.5708} for i in range(7)]
# 문 일방통행(--oneway-doors): 하차 구역으로 갈 때는 문 2(y 53.5)를, 돌아올 때는 문 1(y 26)을 쓰게 경유점을 넣는다.
# 양방향으로 쓰면 반대편에서 나오는 로봇의 퇴장 위치가 이쪽 대기 위치와 겹쳐 한 방향씩 번갈아 지나간다.
# 문 2 서쪽 진입 칸: 여기서 하차 대기 지점까지의 최단 경로가 문 2 를 지나도록 문 2 가까이 둔다.
# 로봇마다 빈 칸을 따로 준다. 한 점을 같이 쓰면 문 2 차례를 기다리며 그 점에 선 로봇이 뒤 로봇의 목적지를
# 막아 서로 묶인다 (v8 첫 시험, FMS 교착 감지에도 안 잡힘). 오른쪽 통로(x 138.5~149.3) 동쪽 벽을 따라 둔다.
# 칸 사이는 2.9 m 이상 (1.4 m 로 두었을 때 이웃 칸으로 동시에 들어오던 두 로봇이 부딪혔다: v14 시험).
DOOR_IN = [{"name": f"문2 진입 {i + 1}", "x": x, "y": y, "theta": 1.5708}
           for i, (x, y) in enumerate(((147.8, 46.5), (147.8, 49.5), (145.3, 48.0), (145.3, 51.0)))]
# 문 3 우회 (--door-policy): 문 2 대신 남쪽 문 3(y 68~70)으로 들어가 남쪽 공터를 거쳐 하차 대기 지점으로 간다.
# 진입 칸 2개(문 3 서쪽) + 문 3 동쪽 통과점 1개. 통과점이 없으면 FMS 최단 경로가 다시 문 2 로 간다 (ZonePlanner 확인).
DOOR3_IN = [{"name": f"문3 진입 {i + 1}", "x": x, "y": y, "theta": 0.0}
            for i, (x, y) in enumerate(((147.8, 66.0), (147.8, 71.5)))]
DOOR3_PASS = {"name": "문3 통과", "x": 158.0, "y": 66.8, "theta": 0.0}
DOOR2_X, DOOR2_Y, DOOR3_Y = 151.0, 53.5, 69.0
# 문 zone 은 이름으로 찾는다 (zone_id 는 맵마다 다르다: 원래 cleanroom 은 zone-door-2, API 로 올린 cleanroom2 는 무작위 id)
DOOR_ZONE_NAMES = {2: "동쪽 문 2", 3: "동쪽 문 3"}
STAGE_HOLD_S = 1800      # 하차 대기 지점에서의 wait 길이 (칸이 나면 배정기가 끊는다)
RETURN = [{"name": f"복귀 지점 {i + 1}", "x": 145.5, "y": 21.5 + 4.0 * i, "theta": 3.14159} for i in range(3)]


def setup(fms: Fms, data_root: Path, site: str, robots: list[str], n_chargers: int, staging: bool = True,
          oneway: bool = False):
    map_id, _ = site_map(fms, site)
    have = {l["name"] for l in fms.get(f"/sites/{site}/locations")}
    for p in (STAGING if staging else []) + ([*DOOR_IN, *RETURN, *DOOR3_IN, DOOR3_PASS] if oneway else []):
        if p["name"] not in have:
            _, ver = site_map(fms, site)
            fms.post(f"/sites/{site}/maps/{map_id}/locations", dict(p, type="waypoint", base_version=ver))
            print(f"  하차 대기 지점 추가 {p['name']} ({p['x']}, {p['y']})")
    for p in loading_points(fms, data_root, site):
        if p["name"] not in have:
            _, ver = site_map(fms, site)
            fms.post(f"/sites/{site}/maps/{map_id}/locations", dict(p, type="station", base_version=ver))
            print(f"  상차 지점 추가 {p['name']} ({p['x']}, {p['y']})")
    for c in charger_poses(fms, site, n_chargers):
        if c["name"] not in have:
            _, ver = site_map(fms, site)
            fms.post(f"/sites/{site}/maps/{map_id}/docking-stations", dict(c, entry="FORWARD", base_version=ver))
            print(f"  충전소 추가 {c['name']} ({c['x']}, {c['y']})")
    for rid in robots:
        fms.post(f"/sites/{site}/robots", {"robot_id": rid, "map_id": map_id})
    if robots:
        fms._send("PUT", f"/sites/{site}/charging", json.dumps(CHARGING).encode(), "application/json")
    return map_id


def apply_fms_ops(fms: Fms, site: str, ops_file: Path, fms_data_root=None) -> None:
    """--fms-ops: 주차 위치·경유점을 더하고 location 대기 지점(wait_point)·동시 접근 상한(max_inbound)을 건다 (FR-S-24).

    러너의 하차 칸 배정기 없이 FMS 가 몰림을 다루는지 볼 때 쓴다. 이미 있는 이름은 건너뛴다."""
    ops = json.loads(ops_file.read_text(encoding="utf-8"))
    map_id, _ = site_map(fms, site)
    have = {l["name"] for l in fms.get(f"/sites/{site}/locations")}
    for kind, items in (("parking", ops.get("parking", [])), ("waypoint", ops.get("waypoints", []))):
        for p in items:
            if p["name"] in have:
                continue
            _, ver = site_map(fms, site)
            fms.post(f"/sites/{site}/maps/{map_id}/locations",
                     {k: p[k] for k in ("name", "x", "y", "theta")} | {"type": kind, "base_version": ver})
            print(f"  {kind} 추가 {p['name']} ({p['x']}, {p['y']})")
    zones_now = {z["name"] for z in json.loads((version_dir(Path(fms_data_root), site, map_id, site_map(fms, site)[1])
                                                 / "annotations.json").read_text())["zones"]} if fms_data_root else set()
    if ops.get("delete_zones") and fms_data_root:
        cur = json.loads((version_dir(Path(fms_data_root), site, map_id, site_map(fms, site)[1])
                          / "annotations.json").read_text())["zones"]
        for z in cur:
            if z["name"] in ops["delete_zones"]:
                _, ver = site_map(fms, site)
                fms._send("DELETE", f"/sites/{site}/maps/{map_id}/zones/{z['zone_id']}?base_version={ver}", None, None)
                zones_now.discard(z["name"])
                print(f"  zone 삭제 {z['name']}")
    for z in ops.get("zones", []):   # 축 정렬 사각형 zone (gate 없는 점유 존 = 노드 없는 점유 존)
        if z["name"] in zones_now:
            continue
        _, ver = site_map(fms, site)
        fms.post(f"/sites/{site}/maps/{map_id}/zones",
                 {k: z[k] for k in ("name", "type", "x", "y", "width", "height", "gates", "speed_limit") if k in z}
                 | {"base_version": ver})
        print(f"  zone 추가 {z['name']} ({z['type']}, {z['x']},{z['y']} {z['width']}x{z['height']})")
    if ops.get("traffic"):   # 맵 교통 옵션 (route_policy: distance | rule | ai 등, FR-S-15)
        fms._send("PUT", f"/sites/{site}/maps/{map_id}/traffic", json.dumps(ops["traffic"]).encode(), "application/json")
        print(f"  교통 옵션 {ops['traffic']}")
    if ops.get("staging"):   # FMS 유휴 로봇 주차 복귀 (충전 정책의 staging): 막다른 하차 칸에 선 채 남지 않게
        policy = fms.get(f"/sites/{site}/charging")
        policy["staging"] = dict(policy.get("staging") or {}, **ops["staging"])
        fms._send("PUT", f"/sites/{site}/charging", json.dumps(policy).encode(), "application/json")
        print(f"  주차 복귀 {policy['staging']}")
    for name in sorted(set(ops.get("wait_points", {})) | set(ops.get("max_inbound", {}))):
        body = {}
        if name in ops.get("wait_points", {}):
            body["wait_point"] = ops["wait_points"][name]
        if name in ops.get("max_inbound", {}):
            body["max_inbound"] = ops["max_inbound"][name]
        fms._send("PUT", f"/sites/{site}/locations/{urllib.request.quote(name)}", json.dumps(body).encode(),
                  "application/json")
        print(f"  {name}: {body}")


def _zone_key(z):
    xs, ys = [p["x"] for p in z["polygon"]], [p["y"] for p in z["polygon"]]
    gates = tuple((g["gate_id"], *(round(g[k][c], 3) for k in ("wait", "exit") for c in ("x", "y", "theta")))
                  for g in z.get("gates") or [])
    return (z["name"], z["type"], gates, round(min(xs), 3), round(min(ys), 3),
            round(max(xs), 3), round(max(ys), 3), z.get("speed_limit"))


def apply_zones(fms: Fms, data_root: Path, site: str, zones_file: Path, dry_run: bool):
    """FMS 구역 API 로 현재 zone 을 zones_file 과 같게 만든다 (이름·종류·사각형이 같은 것은 둔다).

    축 정렬 사각형만 다룬다 (이 현장의 zone 이 전부 그렇다). 자동문은 지원하지 않는다. 편집마다 새 맵 버전이 구워진다.
    점유 존 편집은 진행 중 작업·이동 중 로봇이 없어야 한다 (FMS 가 409 로 거절)."""
    map_id, ver = site_map(fms, site)
    cur = json.loads((version_dir(data_root, site, map_id, ver) / "annotations.json").read_text())["zones"]
    want = json.loads(zones_file.read_text())["zones"]
    if any(z.get("door") for z in want):
        raise SystemExit("자동문 zone 은 지원하지 않는다")
    want_keys = {_zone_key(z) for z in want}
    cur_keys = {_zone_key(z) for z in cur}
    delete = [z for z in cur if _zone_key(z) not in want_keys]
    create = [z for z in want if _zone_key(z) not in cur_keys]
    print(f"zone: 유지 {len(cur) - len(delete)}, 삭제 {len(delete)}, 추가 {len(create)}")
    for z in delete:
        print(f"  삭제 {z['name']} ({z['type']})")
    for z in create:
        print(f"  추가 {z['name']} ({z['type']})")
    if dry_run:
        return
    for z in delete:
        _, ver = site_map(fms, site)
        fms._send("DELETE", f"/sites/{site}/maps/{map_id}/zones/{z['zone_id']}?base_version={ver}", None, None)
    for z in create:
        _, ver = site_map(fms, site)
        xs, ys = [p["x"] for p in z["polygon"]], [p["y"] for p in z["polygon"]]
        kind = z["type"]
        if kind == "occupancy" and not z.get("gates"):
            kind = "occupancy_auto"
        body = {"base_version": ver, "name": z["name"], "type": kind, "x": min(xs), "y": min(ys),
                "width": round(max(xs) - min(xs), 6), "height": round(max(ys) - min(ys), 6)}
        if z.get("gates"):
            body["gates"] = z["gates"]
        if z.get("speed_limit"):
            body["speed_limit"] = z["speed_limit"]
        fms.post(f"/sites/{site}/maps/{map_id}/zones", body)


# ---------------------------------------------------------------- 시험

def copy_site(src_root: Path, dst_root: Path, site: str, zones_file: Path | None, map_name: str = MAP_NAME):
    src = src_root / "sites" / site
    dst = dst_root / "sites" / site
    (dst / "maps").mkdir(parents=True)
    keep_maps = {m.name for m in (src / "maps").iterdir()
                 if json.loads((m / "map.json").read_text()).get("name") == map_name}
    if not keep_maps:
        raise SystemExit(f"현장 {site} 에 맵 {map_name} 이 없다")
    prefix = MAP_PREFIX.get(map_name, "")

    def strip(name):
        return name[len(prefix):] if prefix and name.startswith(prefix) else name

    locs = json.loads((src / "locations.json").read_text())
    locs["locations"] = {strip(k): v for k, v in locs["locations"].items() if v.get("map_id") in keep_maps}
    (dst / "locations.json").write_text(json.dumps(locs, ensure_ascii=False, indent=2))
    info = json.loads((src / "site.json").read_text())
    info["robots"] = {}
    (dst / "site.json").write_text(json.dumps(info, ensure_ascii=False, indent=2))
    for mdir in (src / "maps").iterdir():
        if json.loads((mdir / "map.json").read_text()).get("name") != map_name:
            continue
        active = (mdir / "active").read_text().strip()
        out = dst / "maps" / mdir.name
        out.mkdir()
        shutil.copy(mdir / "map.json", out / "map.json")
        shutil.copy(mdir / "active", out / "active")
        shutil.copytree(mdir / active, out / active)
        if prefix:
            # 충전소 이름도 접두를 뗀다 (chargers.json 은 도킹 스테이션 이름을 들고 있다)
            for cp in (out / active / "chargers.json", out / active / "source" / "chargers.json"):
                if cp.exists():
                    cp.write_text(cp.read_text().replace(f'"{prefix}', '"'))
            man_path = out / active / "manifest.json"
            man = json.loads(man_path.read_text())
            man.get("files", {}).pop("chargers.json", None)
            man_path.write_text(json.dumps(man, ensure_ascii=False, indent=2))
        if zones_file:
            # 존을 바꾸면 버전 해시가 어긋나지만 FMS 는 활성 버전 폴더 내용을 그대로 쓴다 (시험용 복사본에서만).
            # 새 버전(충전소 추가 등)은 source/zone_meta.json 에서 다시 구우므로 그것도 바꾼다.
            zones = json.loads(zones_file.read_text())["zones"]
            ann_path = out / active / "annotations.json"
            ann = json.loads(ann_path.read_text())
            ann["zones"] = zones
            ann_path.write_text(json.dumps(ann, ensure_ascii=False, indent=2))
            meta = {"zones": [{"id": z["zone_id"], "name": z["name"], "type": z["type"],
                               "polygon": [[p["x"], p["y"]] for p in z["polygon"]], "gates": z.get("gates", []),
                               "speed_limit": z.get("speed_limit"), "door": z.get("door")} for z in zones]}
            (out / active / "source" / "zone_meta.json").write_text(json.dumps(meta, ensure_ascii=False))
            man_path = out / active / "manifest.json"
            man = json.loads(man_path.read_text())
            man.get("files", {}).pop("annotations.json", None)
            man_path.write_text(json.dumps(man, ensure_ascii=False, indent=2))


class Monitor:
    def __init__(self, fms: Fms, site: str, robots: list[str], zone_names: dict):
        self.fms, self.site, self.robots, self.zone_names = fms, site, robots, zone_names
        self.jobs = {}                       # job_id -> 마지막 상태
        self.done, self.failed = [], []
        self.busy = Counter()                # 로봇별 작업 보유 샘플 수
        self.samples = 0
        self.last_pose = {}                  # rid -> (x, y, t)
        self.stuck = {}                      # rid -> 시작 시각
        self.after_id = 0
        self.events = []

    def poll_events(self):
        ev = self.fms.get(f"/events?site={self.site}&after_id={self.after_id}&limit=5000")["events"]
        ev = sorted(ev, key=lambda e: e["id"])
        if ev:
            self.after_id = ev[-1]["id"]
        self.events += ev
        return ev


def run(a):
    src_root = Path(a.src_root)
    tmp = Path(tempfile.mkdtemp(prefix="stress_lv_"))
    logs = REPO / "logs" / f"stress_{time.strftime('%m%d_%H%M%S')}"
    logs.mkdir(parents=True)
    mport, hport = free_port(), free_port()
    procs = []

    def spawn(name, cmd, cwd, env=None):
        f = open(logs / f"{name}.log", "w")
        p = subprocess.Popen(cmd, cwd=cwd, env=env, stdout=f, stderr=subprocess.STDOUT)
        procs.append(p)
        return p

    robots = [f"AMR-{i:03d}" for i in range(1, a.robots + 1)]
    rng = random.Random(a.seed)
    summary = {}
    # 실행 메타 (AIS-02): 시작 시점 커밋 해시를 고정하고 CPU 사용률 표본을 모은다. 끝나면 meta.json
    meta = RunMeta(logs, scenario=f"{SITE}/{a.map}", seed=a.seed, robots=a.robots, condition=a.door_policy,
                   extra={"runner": "stress_learn_vendor", "minutes_planned": a.minutes, "time_scale": a.time_scale,
                          "dispatch": a.dispatch, "zones_file": a.zones, "robot_args": robot_args(a)}).start()
    mlog = None
    run_status = "FAILED"
    try:
        copy_site(src_root, tmp / "fms", SITE, Path(a.zones) if a.zones else None, a.map)
        conf = tmp / "mosquitto.conf"
        conf.write_text(f"listener {mport} 127.0.0.1\nallow_anonymous true\npersistence false\n")
        spawn("broker", [shutil.which("mosquitto") or "/opt/homebrew/sbin/mosquitto", "-c", str(conf)], REPO)
        if a.mqtt_log:  # 원시 메시지 기록 (AIS-01): 로봇보다 먼저 구독해야 첫 State·Factsheet 부터 남는다
            for _ in range(50):
                try:
                    mlog = MqttLogger(logs, "127.0.0.1", mport, exclude=tuple(a.mqtt_exclude)).start(timeout=2)
                    break
                except (ConnectionError, OSError):
                    time.sleep(0.1)
            else:
                print("mqtt_logger: 브로커 접속 실패 -- 원시 기록 없이 진행", flush=True)
        env = dict(os.environ, FMS_MQTT_HOST="127.0.0.1", FMS_MQTT_PORT=str(mport), FMS_DATA_ROOT=str(tmp / "fms"),
                   FMS_PUBLIC_URL=f"http://127.0.0.1:{hport}", FMS_ELEVATOR_SIM="0", FMS_DOOR_SIM="0")
        spawn("fms", [str(FMS_DIR / ".venv/bin/uvicorn"), "fms_server.main:app", "--host", "127.0.0.1",
                      "--port", str(hport)], FMS_DIR, env)
        base = f"http://127.0.0.1:{hport}"
        if not wait_http(base + "/health", 30):
            print("FMS 기동 실패:", (logs / "fms.log").read_text()[-2000:])
            return 1
        fms = Fms(base)
        print(f"격리 FMS {base}/  브로커 127.0.0.1:{mport}  데이터 {tmp}  로그 {logs}", flush=True)
        print("로봇 인자:", " ".join(robot_args(a)), flush=True)
        map_id = setup(fms, tmp / "fms", SITE, robots, a.robots, staging=a.staging and a.dispatch,
                       oneway=a.oneway_doors)
        if a.fms_ops:
            apply_fms_ops(fms, SITE, Path(a.fms_ops), tmp / "fms")
        _, ver = site_map(fms, SITE)
        vdir = version_dir(tmp / "fms", SITE, map_id, ver)
        ann = json.loads((vdir / "annotations.json").read_text())
        zone_names = {z["zone_id"]: z["name"] for z in ann["zones"]}
        door_zone = {k: next((zid for zid, n in zone_names.items() if n == name), None)
                     for k, name in DOOR_ZONE_NAMES.items()}
        mmeta = json.loads((vdir / "fms_map.json").read_text())
        mimg = Image.open(vdir / mmeta["image"]).convert("L")

        def clear_at(x, y, rad=0.45):
            r, ox, oy = mmeta["resolution"], mmeta["origin_x"], mmeta["origin_y"]
            n = int(rad / r)
            cx, cy = int((x - ox) / r), int((y - oy) / r)
            for dy in range(-n, n + 1, 2):
                for dx in range(-n, n + 1, 2):
                    if dx * dx + dy * dy > n * n:
                        continue
                    px, py = cx + dx, cy + dy
                    if not (0 <= px < mimg.width and 0 <= py < mimg.height):
                        return False
                    if mimg.getpixel((px, py)) < mmeta["free_thresh"]:
                        return False
            return True

        def separate(rid, rs):
            """로봇끼리 부딪혀 겹친 채 서로를 장애물로 보고 못 움직이는 경우, 작업자가 떼어 놓는 것을 흉내 낸다:
            상대 반대쪽(없으면 옆) FREE 자리로 순간이동 (sim/v1/{id}/teleport). 다른 로봇과 1 m 이상 떨어진 곳만."""
            me = (rs[rid].get("state") or {}).get("pose") or {}
            others = [((r.get("state") or {}).get("pose") or {}) for k, r in rs.items() if k != rid]
            near = min(others, key=lambda p: math.hypot(p.get("x", 1e9) - me["x"], p.get("y", 1e9) - me["y"]))
            base = math.atan2(me["y"] - near.get("y", me["y"]), me["x"] - near.get("x", me["x"]))
            for d in (0.9, 1.3, 1.8):
                for off in (0, 0.6, -0.6, 1.57, -1.57, 3.14):
                    x, y = me["x"] + d * math.cos(base + off), me["y"] + d * math.sin(base + off)
                    if clear_at(x, y) and all(math.hypot(p.get("x", 1e9) - x, p.get("y", 1e9) - y) > 1.0 for p in others):
                        subprocess.run(["mosquitto_pub", "-h", "127.0.0.1", "-p", str(mport), "-t", f"sim/v1/{rid}/teleport",
                                        "-m", json.dumps({"x": round(x, 3), "y": round(y, 3), "theta": me.get("theta", 0)})],
                                       check=False)
                        return (round(x, 2), round(y, 2))
            return None
        locs = {l["name"]: l for l in fms.get(f"/sites/{SITE}/locations")}
        picks = sorted(n for n in locs if n.startswith("상차 지점"))
        drops = sorted(n for n in locs if n.startswith("하차 지점"))
        chargers = charger_poses(fms, SITE, a.robots)
        print(f"상차 {len(picks)}곳, 하차 {len(drops)}곳, 충전소 {len(chargers)}곳, 로봇 {len(robots)}대", flush=True)

        for rid, c in zip(robots, chargers):
            batt = round(rng.uniform(a.battery_min, 100), 1)
            spawn(rid, [str(REPO / "build/bin/robot_client"), "--id", rid, "--host", "127.0.0.1", "--port", str(mport),
                        "--x", str(c["x"]), "--y", str(c["y"]), "--theta", str(c["theta"]),
                        "--map-cache", str(tmp / f"cache-{rid}"), "--seed", str(a.seed),
                        "--battery", str(batt), *robot_args(a)], REPO)
            time.sleep(0.3)
        if a.viewer:
            spawn("viewer", [str(REPO / ".venv/bin/python"), "tools/fleet_monitor_qt.py",
                             "--host", "127.0.0.1", "--port", str(mport), "--fms", base,
                             "--map-cache", str(tmp / f"cache-{robots[0]}")], REPO / "viewer")
        end = time.time() + 120
        while time.time() < end:
            rs = {r["robot_id"]: r for r in fms.get("/robots")["robots"]}
            if all((rs.get(r) or {}).get("map_synced") for r in robots):
                break
            time.sleep(1)
        else:
            print("맵 동기화 안 된 로봇:", [r for r in robots if not (rs.get(r) or {}).get("map_synced")])
            return 1

        # 하차 칸 배정기 (--dispatch, 기본): 상차와 하차를 작업 두 개로 나눈다.
        # 상차를 마친 로봇은 그 상차 지점에서 기다리다가, 비어 있는(작업이 향하지 않고 로봇도 없는) 하차 칸이
        # 생기면 그 칸으로 하차 작업을 받는다. 막다른 하차 칸으로 두 대가 몰리면 들어오는 로봇의 대기 위치가
        # 나가는 로봇의 퇴장 위치(칸 입구)와 겹쳐 교착하기 때문이다 (FMS 노드 없는 점유구역의 한계).
        # 적재한 로봇이 다른 상차 작업을 받지 않게 상차 작업은 그룹 "ready", 하차 작업은 그 로봇 ID 그룹으로 낸다.
        def set_groups(rid, groups):
            fms._send("PUT", f"/sites/{SITE}/robots/{rid}", json.dumps({"groups": groups}).encode(),
                      "application/json")

        groups = {}            # rid -> 마지막으로 넣은 그룹
        picked = set()         # 상차를 마친 상차 작업 (wait 진행 중)
        handed = {}            # 이번 회차에 하차 작업을 넘긴 로봇 (아직 active 목록에 없다)
        if a.dispatch:
            for rid in robots:
                set_groups(rid, ["ready", rid])
                groups[rid] = ["ready", rid]
        jobkind = {}           # job_id -> ("pick", 상차) | ("drop", 하차) | ("both", 상차)
        awaiting = {}          # rid -> {"pick": 상차, "since": 시각}  (상차 끝, 하차 칸 대기)
        bay_waits = []         # 하차 칸을 기다린 시간 (초)
        our_cancels = set()    # 배정기가 끊은 대기 작업 (실패로 세지 않는다)
        ramped = 0             # 게시한 상차 작업 수 (ramp 용)
        resets = Counter()     # 로봇별 RESET_ERROR 횟수
        separations = Counter()  # 로봇별 떼어 놓기(--separate) 횟수
        decisions = []           # 문 선택 기록 (--door-policy): 특징, 고른 문, 하차 대기 지점 도착까지 걸린 시간
        open_dec = {}            # rid -> decisions 의 기록 (도착 전)
        door_rel = {2: [], 3: []}  # 문 zone 해제 시각 (FMS 이벤트) = 통과 완료
        door_model = None
        if a.door_policy.startswith("model:"):
            import joblib
            door_model = joblib.load(a.door_policy.split(":", 1)[1])
        err_since = {}         # rid -> 오류를 처음 본 시각
        mon = Monitor(fms, SITE, robots, zone_names)
        mon.poll_events()
        t0 = time.time()
        last_print = t0
        last_done_t = t0
        stop_reason = "시간 종료"
        while time.time() - t0 < a.minutes * 60:
            jobs = [j for j in fms.get(f"/sites/{SITE}/jobs") if not j.get("system")]
            active = [j for j in jobs if j["status"] not in TERMINAL]
            rs = {r["robot_id"]: r for r in fms.get("/robots")["robots"] if r["robot_id"] in robots}
            now = time.time()
            for j in jobs:
                prev = mon.jobs.get(j["job_id"])
                kind = jobkind.get(j["job_id"], ("both",))
                rid = j.get("robot_id")
                if (a.dispatch and kind[0] == "pick" and j["status"] not in TERMINAL and rid
                        and j.get("done_commands", 0) >= 1 and j["job_id"] not in picked):
                    # 상차를 마쳤다. 작업은 wait 로 이어져 로봇이 짐을 실은 채 "작업 없음" 이 되지 않는다.
                    picked.add(j["job_id"])
                    awaiting[rid] = {"pick": kind[1], "since": now, "where": "lane", "stage": None,
                                     "hold": j["job_id"]}
                if prev is not None and prev not in TERMINAL and j["status"] in TERMINAL:
                    rec = {"job": j["job_id"], "robot": rid, "status": j["status"], "kind": kind[0],
                           "cmds": [c.get("target") for c in j["commands"]], "error": j.get("error"),
                           "t": round(now - t0)}
                    ok = j["status"] == "success"
                    if j["job_id"] in our_cancels:
                        pass                                   # 배정기가 다음 작업을 주며 wait 를 끊은 것
                    elif kind[0] == "pick":
                        if ok and j["job_id"] not in picked:    # wait 없는 상차 (--no-staging)
                            awaiting[rid] = {"pick": kind[1], "since": now, "where": "lane", "stage": None,
                                             "hold": None}
                        elif not ok:
                            mon.failed.append(rec)
                            print(f"  !! {j['status']} {rec}", flush=True)
                            awaiting.pop(rid, None)
                    elif kind[0] == "stage":
                        if rid in awaiting:
                            if ok:
                                awaiting[rid].update(where="stage", hold=None)
                            else:
                                awaiting[rid].update(where="lane", stage=None, hold=None)
                        if not ok:
                            mon.failed.append(rec)
                            print(f"  !! {j['status']} {rec}", flush=True)
                    else:
                        if ok:
                            mon.done.append(rec)
                            last_done_t = now
                        else:
                            mon.failed.append(rec)
                            print(f"  !! {j['status']} {rec}", flush=True)
                mon.jobs[j["job_id"]] = j["status"]
            cycle_kinds = ("pick", "stage", "drop", "both")
            busy_r = {j["robot_id"] for j in active if j.get("robot_id")
                      and jobkind.get(j["job_id"], ("x",))[0] in cycle_kinds}
            unassigned = sum(1 for j in active if not j.get("robot_id")
                             and jobkind.get(j["job_id"], ("x",))[0] in ("pick", "both"))
            if a.dispatch:
                # 남은 명령의 목적지만 예약으로 본다. 대기 지점 이동 작업은 wait 때문에 끝나지 않아서, 지나간 문 2 진입
                # 칸까지 예약으로 세면 칸이 바닥나 배정이 멈췄다 (v14 시험).
                targeted = {c.get("target") for j in active for c in j["commands"][j.get("done_commands", 0):]}

                # 칸 앞 3.5 m 까지 본다: 하차 뒤 나가다 멈춘(충돌 등) 로봇이 칸 입구를 막고 있는데 칸을 내주면
                # 들어오려는 로봇과 칸 zone·대기 지점을 서로 잡고 교착한다 (v21).
                def bay_busy(name):
                    b = locs[name]
                    return name in targeted or any(
                        -3.5 < (r.get("state") or {}).get("pose", {}).get("x", 0) - b["x"] < 1.2
                        and abs((r.get("state") or {}).get("pose", {}).get("y", 0) - b["y"]) < 1.0
                        for r in rs.values())

                # 하차 대기 지점을 쓰면 칸은 대기 지점에 도착한 로봇에게만 준다 (칸을 먼 거리 이동 내내 잡지 않게).
                def spot_busy(sp):
                    return (sp["name"] in targeted or any(w["stage"] == sp["name"] for w in awaiting.values())
                            or any(math.hypot((r.get("state") or {}).get("pose", {}).get("x", 0) - sp["x"],
                                              (r.get("state") or {}).get("pose", {}).get("y", 0) - sp["y"]) < 0.8
                                   for r in rs.values()))

                def at_stage(rid, w):
                    sp = next((q for q in STAGING if q["name"] == w["stage"]), None)
                    pose = (rs.get(rid, {}).get("state") or {}).get("pose") or {}
                    return sp is not None and math.hypot(pose.get("x", 0) - sp["x"], pose.get("y", 0) - sp["y"]) < 1.0

                def handoff(rid, w, cmds, kindv):
                    # 다음 작업을 로봇 지정으로 먼저 내고 들고 있던 wait 를 끊는다. 로봇 지정 pending 작업이 있는
                    # 로봇은 FMS 가 자동 충전에 쓰지 않는다 (끊은 순간 충전하러 가 칸을 묶던 문제: v12 시험).
                    # 우선순위를 상차보다 높인다: 로봇이 풀리는 순간 먼저 게시된 상차 작업이 대신 배정되지 않게.
                    job = fms.post(f"/sites/{SITE}/jobs", {"auto_assign": True, "robot_id": rid, "priority": 10,
                                                           "commands": cmds})
                    jobkind[job["job_id"]] = kindv
                    mon.jobs[job["job_id"]] = job["status"]
                    hold = w.get("hold")
                    if hold and mon.jobs.get(hold) not in TERMINAL:
                        try:
                            fms.post(f"/sites/{SITE}/jobs/{hold}/cancel", {})
                            our_cancels.add(hold)
                        except ProvisionError as exc:
                            print(f"  !! wait 취소 실패 {rid}: {exc}", flush=True)
                    return job

                for rid_, w_ in list(awaiting.items()):
                    rec_ = open_dec.get(rid_)
                    if rec_ and w_["where"] in ("to_stage", "stage") and at_stage(rid_, w_):
                        rec_["trip_s"] = round(now - rec_["t"], 2)
                        del open_dec[rid_]

                def door_features(rid):
                    pose = (rs.get(rid, {}).get("state") or {}).get("pose") or {}
                    x, y = pose.get("x", 0), pose.get("y", 0)
                    f = {"x": round(x, 2), "y": round(y, 2)}
                    for k, dy in ((2, DOOR2_Y), (3, DOOR3_Y)):
                        # 그 문으로 가고 있는데 아직 문 서쪽에 있는 로봇 수 (= 앞에 설 줄)
                        f[f"n{k}"] = sum(1 for r_, w_ in awaiting.items() if w_.get("door") == k and r_ != rid
                                         and ((rs.get(r_, {}).get("state") or {}).get("pose") or {}).get("x", 0) < DOOR2_X + 1.5)
                        rel = [t for t in door_rel[k] if now - t < 120]
                        f[f"pass{k}_2m"] = len(rel)
                        f[f"since{k}"] = round(now - door_rel[k][-1], 1) if door_rel[k] else 999.0
                        f[f"dist{k}"] = round(abs(DOOR2_X - 2 - x) + abs(dy - y), 1)
                    f["n_await"] = len(awaiting)
                    return f

                def pick_door(rid, f, door3_ok):
                    pol = a.door_policy
                    if not door3_ok or pol == "door2":
                        return 2
                    if pol == "random":
                        return rng.choice((2, 3))
                    v = 1.2 * a.time_scale  # 벽시계 기준 주행 속도 (m/s)
                    if pol == "rule":
                        # 예약 수 규칙 (설계서 AI-1 기준선): 앞에 설 로봇 수 × 평균 통과 간격 + 주행 시간.
                        # 문 3 은 남쪽 공터를 돌아 하차 대기 지점까지 더 가야 하므로 그 거리(약 25 m)를 더한다.
                        gap2 = (120 / max(f["pass2_2m"], 1)) if f["pass2_2m"] else 20.0
                        gap3 = 20.0
                        est2 = f["n2"] * gap2 + f["dist2"] / v
                        est3 = f["n3"] * gap3 + (f["dist3"] + 25) / v
                        return 2 if est2 <= est3 else 3
                    # model: 두 문 각각의 도착 시간 예측 중 작은 쪽
                    import numpy as np
                    rows = [[f[k] for k in DOOR_FEATS] + [door] for door in (2, 3)]
                    p2, p3 = door_model.predict(np.array(rows, dtype=float))
                    f["pred2"], f["pred3"] = round(float(p2), 1), round(float(p3), 1)
                    return 2 if p2 <= p3 else 3

                ready_for_bay = [kv for kv in sorted(awaiting.items(), key=lambda kv: kv[1]["since"])
                                 if not a.staging or (kv[1]["where"] in ("to_stage", "stage") and at_stage(*kv))]
                for rid, w in ready_for_bay:
                    free_bays = [d for d in drops if not bay_busy(d)]
                    if not free_bays:
                        break
                    d = rng.choice(free_bays)
                    cmds = [{"type": "drop", "target": d, "duration": DROP_S}]
                    if a.oneway_doors:
                        back = next((sp for sp in RETURN if not spot_busy(sp)), None)
                        if back is None:
                            break
                        cmds.append({"type": "move", "target": back["name"]})
                        targeted.add(back["name"])
                    handoff(rid, w, cmds, ("drop", d))
                    handed[rid] = d
                    targeted.add(d)
                    bay_waits.append(now - w["since"])
                    del awaiting[rid]
                    busy_r.add(rid)
                if a.staging:
                    for rid, w in sorted(awaiting.items(), key=lambda kv: kv[1]["since"]):
                        if w["where"] != "lane":
                            continue
                        spot = next((sp for sp in STAGING if not spot_busy(sp)), None)
                        if spot is None:
                            break
                        cmds = [{"type": "move", "target": spot["name"]}, {"type": "wait", "duration": STAGE_HOLD_S * a.time_scale}]
                        door = 2
                        if a.oneway_doors:
                            in2 = next((d for d in DOOR_IN if not spot_busy(d)), None)
                            in3 = next((d for d in DOOR3_IN if not spot_busy(d)), None)
                            f = door_features(rid)
                            door = pick_door(rid, f, in3 is not None and not spot_busy(DOOR3_PASS))
                            if door == 2 and in2 is None:
                                if a.door_policy == "door2" or in3 is None:
                                    break
                                door = 3
                            if door == 2:
                                cmds.insert(0, {"type": "move", "target": in2["name"]})
                                targeted.add(in2["name"])
                            else:
                                cmds[0:0] = [{"type": "move", "target": in3["name"]},
                                             {"type": "move", "target": DOOR3_PASS["name"]}]
                                targeted.add(in3["name"])
                            rec = dict(f, t=now, rid=rid, door=door, policy=a.door_policy, stage=spot["name"])
                            decisions.append(rec)
                            open_dec[rid] = rec
                        job = handoff(rid, w, cmds, ("stage", spot["name"]))
                        w.update(where="to_stage", stage=spot["name"], hold=job["job_id"], door=door)
                # 그룹: 짐을 실었거나(하차 대기·대기 이동·하차 작업 중) 배터리가 READY_MIN 미만이면 상차 작업
                # 후보에서 뺀다. 빈 로봇만 상차 작업을 받고 빈 로봇만 충전하러 간다.
                loaded = set(awaiting) | {j["robot_id"] for j in active if j.get("robot_id")
                                          and jobkind.get(j["job_id"], ("x",))[0] in ("stage", "drop")}
                loaded |= {rid for rid, k in handed.items()}
                handed.clear()
                for rid in robots:
                    batt = ((rs.get(rid, {}).get("state") or {}).get("battery") or {}).get("charge", 0)
                    want = [rid] if (rid in loaded or batt < READY_MIN) else ["ready", rid]
                    if groups.get(rid) != want:
                        set_groups(rid, want)
                        groups[rid] = want
                used = ({c.get("target") for j in active for c in j["commands"]}
                        | {w["pick"] for w in awaiting.values()})
            else:
                used = {c.get("target") for j in active for c in j["commands"]}
            in_cycle = len(busy_r | set(awaiting)) + unassigned
            n_new = a.robots - in_cycle
            if a.ramp_s > 0:
                # 첫 작업을 ramp_s 간격으로 하나씩 (충전소에서 동시에 출발해 좁은 통로에서 부딪히지 않게)
                n_new = min(n_new, int((now - t0) / a.ramp_s) + 1 - ramped)
            for _ in range(max(n_new, 0)):
                ramped += 1
                free = [p for p in picks if p not in used] or picks
                p = rng.choice(free)
                used.add(p)
                if a.dispatch:
                    body = {"auto_assign": True, "robot_group": "ready", "commands": [
                        {"type": "pickup", "target": p, "duration": PICK_S}]}
                    if a.staging:
                        body["commands"].append({"type": "wait", "duration": STAGE_HOLD_S * a.time_scale})
                    kind = ("pick", p)
                else:
                    body = {"auto_assign": True, "commands": [
                        {"type": "pickup", "target": p, "duration": PICK_S},
                        {"type": "drop", "target": rng.choice(drops), "duration": DROP_S}]}
                    kind = ("both", p)
                job = fms.post(f"/sites/{SITE}/jobs", body)
                jobkind[job["job_id"]] = kind
                mon.jobs[job["job_id"]] = job["status"]
            mon.samples += 1
            for rid, r in rs.items():
                s = r.get("state") or {}
                if s.get("order_id") and not (s.get("battery") or {}).get("charging"):
                    mon.busy[rid] += 1
                p = s.get("pose") or {}
                lp = mon.last_pose.get(rid)
                if lp is None or abs(p.get("x", 0) - lp[0]) + abs(p.get("y", 0) - lp[1]) > 0.3:
                    mon.last_pose[rid] = (p.get("x", 0), p.get("y", 0), now)
                    mon.stuck.pop(rid, None)
                elif s.get("order_id") and now - lp[2] > a.robot_stuck_s and rid not in mon.stuck:
                    mon.stuck[rid] = now
                    print(f"  !! {rid} {now - lp[2]:.0f}초째 제자리 (상태 {s.get('state')}, 오류 "
                          f"{[e.get('error_type') for e in s.get('errors', [])]})", flush=True)
            if a.auto_reset:
                for rid, r in rs.items():
                    if (r.get("state") or {}).get("errors"):
                        first = err_since.setdefault(rid, now)
                        if now - first > 10:
                            if a.separate and any("hit robot" in (x.get("description") or "")
                                                  for x in r["state"]["errors"]):
                                moved = separate(rid, rs)
                                separations[rid] += 1
                                print(f"  .. {rid} 로봇 충돌 -> 떼어 놓기 {moved}", flush=True)
                                time.sleep(0.5)
                            fms.post(f"/robots/{rid}/reset-error", {})
                            resets[rid] += 1
                            err_since[rid] = now + 20          # 다음 시도는 30 초 뒤
                            print(f"  .. {rid} RESET_ERROR ({resets[rid]}회)", flush=True)
                    else:
                        err_since.pop(rid, None)
            ev = mon.poll_events()
            for e in ev:
                d_ = e.get("data") or {}
                if e["kind"] == "traffic.release" and d_.get("lease_kind") == "zone":
                    for k, zid in door_zone.items():
                        if zid and d_.get("resource", "").endswith(zid):
                            door_rel[k].append(e["ts"])
            dead = [e for e in ev if e["kind"] == "traffic.deadlock"]
            for e in ev:
                if e["kind"] in ("traffic.deadlock", "traffic.stall"):
                    print(f"  !! {e['kind']} {e.get('robot_id')} {json.dumps(e['data'], ensure_ascii=False)[:300]}",
                          flush=True)
            errs = {rid: [x.get("error_type") for x in (r.get("state") or {}).get("errors", [])]
                    for rid, r in rs.items() if (r.get("state") or {}).get("errors")}
            if now - last_print >= 30:
                last_print = now
                states = Counter((r.get("state") or {}).get("state") for r in rs.values())
                print(f"[{(now - t0) / 60:5.1f}분] 완료 {len(mon.done)} 실패 {len(mon.failed)} 진행 "
                      f"{len(active)} 하차칸대기 {len(awaiting)} | {dict(states)} | 오류 {errs or '-'}", flush=True)
            if dead and a.stop_on_deadlock:
                stop_reason = "교착 감지"
                break
            if now - last_done_t > a.stuck_s:
                stop_reason = f"{a.stuck_s}초 동안 완료 없음"
                break
            time.sleep(2)

        elapsed = time.time() - t0
        waits = defaultdict(lambda: [0, 0.0])
        for e in mon.events:
            if e["kind"] == "traffic.wait_end":
                d = e["data"]
                key = f"{d.get('reason')} @ {mon.zone_names.get(d.get('zone_id'), d.get('zone_id') or '-')}"
                waits[key][0] += 1
                waits[key][1] += d.get("seconds") or 0
        kinds = Counter(e["kind"] for e in mon.events)
        util = {rid: round(100 * mon.busy[rid] / max(mon.samples, 1)) for rid in robots}
        summary = {"stop_reason": stop_reason, "minutes": round(elapsed / 60, 1), "done": len(mon.done),
                   "failed": mon.failed, "per_hour": round(len(mon.done) * 3600 / elapsed, 1),
                   "time_scale": a.time_scale,
                   "per_sim_hour": round(len(mon.done) * 3600 / elapsed / a.time_scale, 1),
                   "robot_args": robot_args(a),
                   "utilization_pct": util, "deadlocks": kinds.get("traffic.deadlock", 0),
                   "stalls": kinds.get("traffic.stall", 0), "stuck_robots": sorted(mon.stuck),
                   "waits": {k: {"n": v[0], "total_s": round(v[1]), "avg_s": round(v[1] / v[0], 1)}
                             for k, v in sorted(waits.items(), key=lambda kv: -kv[1][1])},
                   "bay_wait": {"n": len(bay_waits), "avg_s": round(sum(bay_waits) / max(len(bay_waits), 1), 1),
                                "max_s": round(max(bay_waits, default=0), 1)},
                   "collisions": sum(1 for f in mon.failed if f.get("error") == "COLLISION"),
                   "resets": dict(resets), "separations": dict(separations),
                   "door_policy": a.door_policy, "door3_share": round(sum(d["door"] == 3 for d in decisions) / max(len(decisions), 1), 2),
                   "trip_s_mean": round(sum(d["trip_s"] for d in decisions if "trip_s" in d) / max(sum("trip_s" in d for d in decisions), 1), 1),
                   "dispatch": a.dispatch, "event_kinds": dict(kinds), "zones_file": a.zones,
                   "map": a.map, "robots": a.robots, "seed": a.seed, "zone_names": zone_names}
        run_status = "DONE" if stop_reason == "시간 종료" else "FAILED"
        summary["commits"] = meta.commits
        summary.update({k: v for k, v in meta.cpu_stats().items() if k in ("cpu_max", "cpu_max_raw", "cpu_mean")})
        (logs / "summary.json").write_text(json.dumps(summary, ensure_ascii=False, indent=2))
        (logs / "events.json").write_text(json.dumps(mon.events, ensure_ascii=False))
        (logs / "decisions.json").write_text(json.dumps(decisions, ensure_ascii=False))
        print("\n=== 결과:", stop_reason)
        if a.time_scale != 1:
            print(f"배속 {a.time_scale}: 시뮬 {elapsed * a.time_scale / 60:.1f}분, 시뮬 시간당 {summary['per_sim_hour']}건 "
                  "(아래 분·시간당·대기 초는 벽시계 기준)")
        print(f"{elapsed / 60:.1f}분, 완료 {len(mon.done)} (시간당 {summary['per_hour']}), 실패 {len(mon.failed)}, "
              f"교착 {summary['deadlocks']}, 정체 {summary['stalls']}, 충돌 {summary['collisions']}, "
              f"제자리 로봇 {summary['stuck_robots']}")
        print("가동률(%, 오더 보유·충전 제외):", util)
        if a.dispatch:
            print(f"하차 칸 대기: {summary['bay_wait']['n']}회, 평균 {summary['bay_wait']['avg_s']}초, "
                  f"최대 {summary['bay_wait']['max_s']}초 (상차 지점에서 대기)")
        print("대기 (이유 @ 존: 횟수, 합계 초, 평균 초):")
        for k, v in list(summary["waits"].items())[:15]:
            print(f"  {k}: {v['n']}회, {v['total_s']}초, 평균 {v['avg_s']}초")
        print(f"로그: {logs}", flush=True)
        if a.keep:
            input(f"격리 FMS {base}/ 를 그대로 둔다. Enter 를 누르면 종료...")
        return 0 if stop_reason == "시간 종료" and not summary["deadlocks"] else 1
    finally:
        if mlog:
            mlog_summary = mlog.stop()
            print(f"mqtt_logger: {mlog_summary['messages']}건 -> {mlog.path}", flush=True)
        m = meta.finish(run_status, stop_reason=summary.get("stop_reason"),
                        mqtt_log=mlog.summary() if mlog else None)
        commits = ", ".join(f"{k} {v['describe']}" for k, v in m["commits"].items())
        print(f"meta.json: {m['status']} cpu_max {m['cpu_max']}% ({m['cpu_source']}), 커밋 {commits}", flush=True)
        for p in reversed(procs):
            p.terminate()
        for p in procs:
            try:
                p.wait(5)
            except subprocess.TimeoutExpired:
                p.kill()


def main():
    ap = argparse.ArgumentParser()
    sub = ap.add_subparsers(dest="cmd", required=True)
    r = sub.add_parser("run")
    r.add_argument("--robots", type=int, default=10)
    r.add_argument("--minutes", type=float, default=30)
    r.add_argument("--map", default=MAP_NAME, help="복사할 맵 이름 (cleanroom | cleanroom2: 시험 구성을 올린 맵, 위치 접두 C2 를 뗀다)")
    r.add_argument("--zones", help="복사본 annotations.json 의 zones 를 바꿀 JSON ({\"zones\": [...]})")
    r.add_argument("--src-root", default=str(FMS_DIR / "fms_server" / "maps"), help="복사할 FMS 데이터 루트")
    r.add_argument("--seed", type=int, default=1)
    r.add_argument("--battery-min", type=float, default=35, help="시작 배터리 하한 (상한 100, 무작위)")
    r.add_argument("--stuck-s", type=float, default=300, help="이 시간 동안 완료가 없으면 멈춘다")
    r.add_argument("--robot-stuck-s", type=float, default=90, help="작업 중 이 시간 동안 0.3 m 도 못 가면 알린다")
    r.add_argument("--no-stop-on-deadlock", dest="stop_on_deadlock", action="store_false")
    r.add_argument("--no-dispatch", dest="dispatch", action="store_false",
                   help="하차 칸 배정기 없이 상차->하차 한 작업으로 (하차 칸 무작위)")
    r.add_argument("--no-staging", dest="staging", action="store_false",
                   help="하차 대기 지점 없이 상차 지점에서 빈 칸을 기다린다")
    r.add_argument("--oneway-doors", action="store_true",
                   help="하차 구역 갈 때 문 2, 돌아올 때 문 1 (작업에 경유점을 넣는다, 하차 대기 지점과 같이 쓴다)")
    r.add_argument("--ramp-s", type=float, default=6.0, help="첫 상차 작업 게시 간격 (초, 0 이면 한꺼번에)")
    r.add_argument("--auto-reset", action="store_true", help="오류(충돌 등) 10 초 뒤 RESET_ERROR 로 복귀시켜 시험을 잇는다")
    r.add_argument("--max-velocity", type=float, help="로봇 최고 속도 m/s (기본 ROBOT_ARGS 1.2)")
    r.add_argument("--max-acceleration", type=float,
                   help="로봇 가속 m/s² (기본 0.65). 속도 상한 sqrt(1.6·a·(센서 3 m − 0.5)) 때문에 2.5 m/s 면 1.6 이상")
    r.add_argument("--time-scale", type=float, default=1.0,
                   help="로봇 시뮬 배속. FMS 는 벽시계라 교통 판정이 배속만큼 늦게 따라온다 (실험용)")
    r.add_argument("--battery-drain-scale", type=float, default=1.0,
                   help="배터리 소모율 배율 (1/3 이면 3 배 느리게)")
    r.add_argument("--robot-extra", default="",
                   help="로봇 인자 덮어쓰기/추가, '--플래그 값' 쌍만 (예: '--loc-rate 20 --loc-gain 0.3')")
    r.add_argument("--door-policy", default="door2",
                   help="--oneway-doors 때 하차 구역 진입 문 선택: door2(고정) | random | rule(예약 수 규칙) | model:파일.joblib")
    r.add_argument("--separate", action="store_true",
                   help="--auto-reset 때 로봇끼리 충돌(hit robot)이면 RESET 전에 상대 반대쪽 FREE 자리로 순간이동 (작업자 개입 흉내, 횟수 기록)")
    r.add_argument("--no-mqtt-log", dest="mqtt_log", action="store_false",
                   help="fms/v1/# 원시 기록(mqtt.jsonl.gz, AIS-01)을 끈다")
    r.add_argument("--mqtt-exclude", nargs="*", default=[],
                   help="원시 기록에서 뺄 토픽 마지막 단계 (예: physics -- 20 Hz 디버그 토픽)")
    r.add_argument("--fms-ops", help="FMS 운영 요소 JSON (주차·대기 지점·동시 접근 상한, 예: experiments/sites/cleanroom2_ops.json)")
    r.add_argument("--viewer", action="store_true")
    r.add_argument("--keep", action="store_true")
    s = sub.add_parser("setup")
    s.add_argument("--fms", default="http://127.0.0.1:8000")
    s.add_argument("--data-root", default=str(FMS_DIR / "fms_server" / "maps"))
    s.add_argument("--chargers", type=int, default=10)
    s.add_argument("--zones", help="이 JSON 의 zone 과 같게 맞춘다 (구역 API, 바뀐 것만)")
    s.add_argument("--dry-run", action="store_true", help="zone 변경 목록만 출력")
    a = ap.parse_args()
    # 백그라운드(&)로 띄우면 SIGINT 가 무시 상태로 물려받아진다. INT/TERM 둘 다 KeyboardInterrupt 로 바꿔
    # run() 의 finally 가 로봇·FMS·브로커를 정리하게 한다.
    def _stop(*_):
        raise KeyboardInterrupt
    signal.signal(signal.SIGINT, _stop)
    signal.signal(signal.SIGTERM, _stop)
    if a.cmd == "run":
        return run(a)
    try:
        if a.zones:
            apply_zones(Fms(a.fms), Path(a.data_root), SITE, Path(a.zones), a.dry_run)
            if a.dry_run:
                return 0
        setup(Fms(a.fms), Path(a.data_root), SITE, [], a.chargers)
    except ProvisionError as exc:
        raise SystemExit(str(exc))
    return 0


if __name__ == "__main__":
    sys.exit(main())
