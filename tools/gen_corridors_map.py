#!/usr/bin/env python3
"""서쪽 공터 - 통로 N개 - 동쪽 공터 맵 생성 (AI 우회 경로 선택 검증용).

리포 루트에서:  .venv/bin/python tools/gen_corridors_map.py [--out maps/factory_corridors]

기본값: 내부 60x60 m, 통로 10개, 폭 1.5 m, 길이 10 m, 통로 사이 벽 두께(간격) 2 m.
좌표(m)는 맵 원점 (origin_x, origin_y) 기준 월드 좌표이고 PNG 는 y 를 뒤집지 않는다.
"""
import argparse, json, os
import numpy as np
from PIL import Image

ap = argparse.ArgumentParser()
ap.add_argument("--out", default="maps/factory_corridors")
ap.add_argument("--n", type=int, default=10)
ap.add_argument("--width", type=float, default=1.5)
ap.add_argument("--length", type=float, default=10.0)
ap.add_argument("--gap", type=float, default=2.0, help="통로 사이 벽 두께")
ap.add_argument("--size", type=float, default=60.0, help="내부 전체 한 변 (정사각). 공터 가로와 위아래 여유를 이 값에서 계산")
ap.add_argument("--res", type=float, default=0.05)
a = ap.parse_args()

OX = OY = -2.0                      # 맵 원점
WALL = 0.3                          # 외벽 두께
span = a.n * a.width + (a.n - 1) * a.gap
a.clearing_w = (a.size - a.length) / 2     # 서/동 공터 가로
a.pad = (a.size - span) / 2                # 통로 묶음 위아래 여유
assert a.clearing_w > 0 and a.pad > 0, "size 가 통로 묶음보다 작다"
H = span + 2 * a.pad                # 공터 세로
W = 2 * a.clearing_w + a.length     # 전체 가로
MARGIN = 2.0
px = lambda v, o: int(round((v - o) / a.res))
wpx = px(W + 2 * WALL + 2 * MARGIN - 2.0, OX) + 1
hpx = px(H + 2 * WALL + 2 * MARGIN - 2.0, OY) + 1
img = np.full((hpx, wpx), 128, np.uint8)          # 바깥 = 미탐색
def box(x0, y0, x1, y1, v):
    img[px(y0, OY):px(y1, OY), px(x0, OX):px(x1, OX)] = v
box(-WALL, -WALL, W + WALL, H + WALL, 0)          # 외벽 덩어리
box(0, 0, W, H, 255)                              # 내부 전부 통로
x0, x1 = a.clearing_w, a.clearing_w + a.length
box(x0, 0, x1, H, 0)                              # 통로 구간 전체를 벽으로
corr = []
for i in range(a.n):
    y = a.pad + i * (a.width + a.gap)
    box(x0, y, x1, y + a.width, 255)              # 통로 i 개통
    corr.append((i + 1, round(y, 3), round(y + a.width, 3)))

os.makedirs(a.out, exist_ok=True)
for f in ("edited_navi_gridmap.png", "grid.png"):
    Image.fromarray(img, "L").save(os.path.join(a.out, f))
name = os.path.basename(a.out.rstrip("/"))
json.dump({"name": name, "image": "edited_navi_gridmap.png", "resolution": a.res,
           "origin_x": OX, "origin_y": OY, "width_px": wpx, "height_px": hpx,
           "occupied_thresh": 64, "free_thresh": 192},
          open(os.path.join(a.out, "fms_map.json"), "w"), indent=2)
json.dump({"source": "synthetic: 서쪽 공터-통로 %d개-동쪽 공터" % a.n, "generator": "gen_corridors_map.py",
           "width_m": W, "height_m": H, "clearing_w": a.clearing_w, "corridor_x": [x0, x1],
           "corridor_width": a.width, "corridor_gap": a.gap,
           "corridors_y": [{"id": i, "y0": y0, "y1": y1} for i, y0, y1 in corr]},
          open(os.path.join(a.out, "gen_info.json"), "w"), indent=2, ensure_ascii=False)
print(name, "px", wpx, "x", hpx, "| 내부 %.1f x %.1f m | 통로 x %.1f~%.1f" % (W, H, x0, x1))
