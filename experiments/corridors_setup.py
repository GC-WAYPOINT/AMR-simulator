#!/usr/bin/env python3
"""factory_corridors 맵을 FMS 에 세팅한다 (맵은 이미 올라가 있어야 함).

리포 루트에서:  .venv/bin/python experiments/corridors_setup.py --map-id <UUID> [--fms http://127.0.0.1:8000]

만드는 것
  - 이름은 현장 안에서 유일해야 해서 앞에 '통로맵 ' 을 붙인다 (angled 맵에 같은 이름이 있음)
  - 충전소 12개: 서쪽 6 (x=2.8) + 동쪽 6 (x=57.2), y 25~35 간격 2 m, 진입 노드는 안쪽 0.85 m
  - 목적지 20개: 서쪽 상차 1~10 (x=12), 동쪽 하차 1~10 (x=48), y 21~39 간격 2 m (한 지점에 동시에 한 대만: max_inbound=1)
  - 점유 존 10개 "통로 1~10": 통로마다 하나, 양방향 gate (a2b 서→동, b2a 동→서)
    대기·출구 node 는 존 경계에서 0.8 m 밖, 대기열은 통로 축 방향 3칸(간격 1.2 m)
상차·하차가 맵 중앙 띠(y 21~39)에 있어서 가운데 통로(5·6번)가 최단 경로다.
"""
import argparse, json, math, sys, urllib.parse, urllib.request, urllib.error

ap = argparse.ArgumentParser()
ap.add_argument("--fms", default="http://127.0.0.1:8000")
ap.add_argument("--site", default="learn_vendor")
ap.add_argument("--map-id", required=True)
a = ap.parse_args()
base = f"{a.fms}/api/v1/sites/{a.site}/maps/{a.map_id}"
info = json.load(open("maps/factory_corridors/gen_info.json"))

def call(method, path, body=None):
    req = urllib.request.Request(base + path, method=method, data=json.dumps(body).encode() if body is not None else None,
                                 headers={"Content-Type": "application/json"})
    try:
        return json.load(urllib.request.urlopen(req))
    except urllib.error.HTTPError as e:
        sys.exit(f"{method} {path} {e.code}: {e.read().decode()[:400]}")

def active():
    for m in json.load(urllib.request.urlopen(f"{a.fms}/api/v1/sites/{a.site}/maps")):
        if m["map_id"] == a.map_id:
            return m["active_version"]
ver = active()
ys = [25 + 2 * i for i in range(6)]                     # 충전소 y
STATION_YS = ys + [23.0, 37.0, 21.0, 39.0]                # 상차·하차 지점 y (번호 1~10)

for side, x, th, ax in (("서쪽", 2.8, math.pi, 3.65), ("동쪽", 57.2, 0.0, 56.35)):
    for i, y in enumerate(ys):
        r = call("POST", "/docking-stations", {"base_version": ver, "name": f"통로맵 {side} 충전소 {'ABCDEF'[i]}",
                 "x": x, "y": float(y), "theta": th, "entry": "FORWARD", "approach_x": ax, "approach_y": float(y)})
        ver = r["version"]
for side, x, th, tag in (("서쪽", 12.0, 0.0, "상차"), ("동쪽", 48.0, math.pi, "하차")):
    for i, y in enumerate(STATION_YS):
        name = f"통로맵 {side} {tag} {i+1}"
        call("POST", "/locations", {"base_version": ver, "name": name, "x": x, "y": float(y),
                                    "theta": th, "type": "station"})
        # 한 지점에 동시에 한 대만: 둘이 오면 뒤 로봇이 줄 앞쪽에 서서 지점의 로봇이 출발을 못 한다 (교착)
        put = urllib.request.Request(f"{a.fms}/api/v1/sites/{a.site}/locations/" + urllib.parse.quote(name), method="PUT",
                                     data=json.dumps({"max_inbound": 1}).encode(), headers={"Content-Type": "application/json"})
        urllib.request.urlopen(put).read()

x0, x1 = info["corridor_x"]
OFF, GAP, N = 0.8, 1.2, 3
for c in info["corridors_y"]:
    cy = (c["y0"] + c["y1"]) / 2
    P = lambda x, t: {"x": round(x, 3), "y": round(cy, 3), "theta": t}
    gates = [
        {"gate_id": "a2b", "wait": P(x0 - OFF, 0.0), "exit": P(x1 + OFF, 0.0),
         "queue": [P(x0 - OFF - GAP * (k + 1), 0.0) for k in range(N)]},
        {"gate_id": "b2a", "wait": P(x1 + OFF, math.pi), "exit": P(x0 - OFF, math.pi),
         "queue": [P(x1 + OFF + GAP * (k + 1), math.pi) for k in range(N)]},
    ]
    r = call("POST", "/zones", {"base_version": ver, "name": f"통로 {c['id']}", "type": "occupancy", "gates": gates,
                                "x": x0, "y": c["y0"], "width": x1 - x0, "height": c["y1"] - c["y0"]})
    ver = r["version"]
    for w in r.get("warnings", []):
        print("경고", c["id"], w)
print("완료. 활성 버전", ver)
