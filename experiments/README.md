# 실험 (FMS 연동, AI 학습 데이터 수집)

설계서 3장(데이터 수집)·9장(실험)의 실행 도구. FMS 는 형제 폴더 `../AMR-fms` (`AMR_FMS_DIR` 로 변경)에 있어야 한다.
명령은 전부 리포 루트에서 실행한다.

| 파일 | 내용 |
|---|---|
| `sites/synth3.json` | synth3 현장 스펙: 점유 존 3개(gate 별 대기·출구 node), 작업 지점 W/E-01~05, 주차 P-W/E1~3, 충전기 C-W/C-E, 로봇 시작 자리 |
| `sites/synth3_ops.json` | synth3 + 스테이션 대기 지점 SW/SE-01~05(FR-S-24 `wait_point`, 스테이션 바깥쪽 1.5 m), 보관 W/E-K1~2(작업 구역 가운데)·버퍼 W/E-B1(바깥 열), 경로와 겹치지 않는 시작 자리 10곳. 러너 기본 스펙 |
| `inventories/synth3-a.csv` | synth3_ops 초기 재고 (컨테이너 4개, BOLT·NUT) |
| `provision.py` | 스펙을 FMS REST 로 등록 (현장 → 맵 업로드·활성화 → 존 → 충전기 → 목적지 → 로봇). `--no-zones` = 조건 ① |
| `smoke_synth3.py` | 격리 브로커·FMS(빈 포트, 임시 데이터 폴더) + 로봇 2대로 주 통로 양방향 동시 주문 1회. `--record-run`으로 AI 데이터셋 입력도 저장. 종료 코드 0 = 통과 |
| `smoke_estop.py` | FR-U-13 확인: 같은 격리 환경 + 로봇 1대. 주행 중 FMS API-065 로 비상정지 → 정지·오더·작업 유지 → 해제 → 이어서 주행해 작업 success, 무응답 알림 없음 (12개 검사) |
| `stress_learn_vendor.py` | 학습용벤더(learn_vendor) cleanroom 연속 운전 시험 (로봇 N대, 상차 → 하차, 하차 칸 배정기) + 실제 FMS 에 배치 반영(`setup`). 아래 절 |
| `mqtt_logger.py` | AIS-01: `fms/v1/#` 원시 메시지를 받은 시각과 함께 `{run}/mqtt.jsonl.gz` 로 기록 (한 줄 `{ts_recv, topic, payload}`, 설계서 표 3.5). 단독 실행 또는 `MqttLogger` 클래스. 아래 절 |
| `run_meta.py` | AIS-02: 실행 메타 `{run}/meta.json` (시나리오·seed·대수·조건·리포 커밋 해시·CPU 최대 사용률, 90% 초과면 `INVALID`). `RunMeta` 클래스 |
| `test_run_logging.py` | 위 둘의 시험 (자체 mosquitto 빈 포트). `.venv/bin/python experiments/test_run_logging.py` |
| `runner.py` | **SIM-12 실험 러너**: 시나리오 YAML(FL-05, 파일 또는 FMS 에 저장한 이름) → seed 마다 격리 브로커·FMS·로봇 N대, 미션(게시판 작업 대역)·장애 주입·교통 설정, 실행 폴더(meta·mqtt·state·events·faults·reservations·summary) + 판정. 아래 절 |
| `upload_run.py` | FR-S-17·AIS-03: 실행 폴더 → `gs://$WAYPOINT_BUCKET/raw/{run_id}/` (`gcloud storage rsync`, `--dry-run`, `--dest` 로컬 복사) |
| `scenarios/*.yaml` | 러너 시나리오: `ext08-r10`(EXT-08 10대 교통 부하, 운반 작업), `ext08-missions-r10`(10대 + 미션 API·초기 재고·재고 일치), `smoke-r2`(2대 2분 확인용) |
| `test_runner.py` | 러너·업로드 순수 함수 시험 (브로커 없음). `.venv/bin/python experiments/test_runner.py` |
| `smoke_faults.py` | FR-A-22 확인: 주행 중 API-067 속도 저하 → 해제 → FATAL (11개 검사) |
| `ui_session.py` | 화면 확인용 격리 세션 (브로커·FMS(인증 켬)·로봇 N대·관리자 admin/admin1234), Ctrl-C 로 종료 |
| `check_learn_vendor_routes.py` | learn_vendor zone 안을 FMS `ZonePlanner` 로 오프라인 검사 (경로 거절·존별 통과 빈도, 수십 초) |
| `learn_vendor_zones/*.json` | 시험한 zone 안 v1(원안)~v26 (v26_airshower = 문 2·3 에어샤워 감속, AI 적용 실험 조건). 1 배속은 v16_final, **1.2 m/s·2 배속 연속 운전은 v22_fast** (v16 + 남쪽 틈·복도 띠·하차 칸 앞 감속 구역) |
| `analyze_congestion.py` | AI-1 검증: 운행 폴더들의 배정 스냅샷 → 존 입구 대기 시간 예측, 예약 수 규칙 vs 회귀 트리 MAE (운행 단위 교차검증). scikit-learn 필요 |
| `door_policy.py` | AI 적용 실험: 하차 구역 진입 문(문 2 / 문 3 우회) 선택 정책 `train`(도착 시간 모델) / `compare`(처리량·대기 비교) / `refeature`(문 통과 특징 재계산). scikit-learn 필요 |
| `route_counterfactual.py` | AI-1 예측을 우회 결정에 썼을 때의 대기 감소를 실제 기록으로 오프라인 계산 (문 2 고정 / 항상 우회 / 규칙 / AI / 오라클) |
| `learn_vendor_ai_feasibility.md` | **원래 목표(AI 로 규칙 기반 FMS 의 병목·대기 감소) 검토와 실측 결과 보고서** (2026-12-01) |

```bash
.venv/bin/python experiments/smoke_synth3.py --viewer            # 점유 존 관제: 한 대가 대기 node 에서 기다렸다 진입
.venv/bin/python experiments/smoke_synth3.py --viewer --no-zones # 조건 ①: 로봇끼리 서로 피한다
.venv/bin/python experiments/smoke_estop.py --viewer             # 비상정지·해제 후 이어서 완료 (FR-U-13)
.venv/bin/python experiments/smoke_synth3.py --seed 101 --record-run logs/ai-runs/seed-101
.venv/bin/python experiments/provision.py experiments/sites/synth3.json --fms http://127.0.0.1:8765 --site exp --robots AMR-01,AMR-02
```

## 실험 러너 (SIM-12)

```bash
# 리포 루트에서. 10대 e2e(EXT-08), 창으로 보며, 판정 실패면 종료 코드 1
.venv/bin/python experiments/runner.py run --scenario experiments/scenarios/ext08-r10.yaml --viewer --strict
.venv/bin/python experiments/runner.py run --scenario experiments/scenarios/smoke-r2.yaml      # 2대 2분
.venv/bin/python experiments/runner.py run --scenario cond4-r10 --fms http://<FMS>:8000 --key <API 키> --all-seeds
.venv/bin/python experiments/runner.py run --scenario … --upload [--bucket waypoint-data]       # 끝난 뒤 Cloud Storage
.venv/bin/python experiments/runner.py run --scenario cond4-r10 --fms http://<FMS>:8000 --monitor http://<FMS>:8000   # 실행 모니터
```

- `--monitor URL` (FR-A-19, `run_monitor.py`): 실행을 그 FMS 에 등록하고(API-134) 5초마다 진행률·CPU·실시간 지표(완료·실패·시간당·교착·정체)를 보고한다(API-136). 관리자가 SC-A13(`/react/#/admin/experiments/runs`)에서 중지를 요청하면(API-137) 다음 보고 때 마무리 대기 없이 끝내고 FAILED 로 보고한다. 끝나면 `summary.json` 의 숫자 값을 `experiment_metric` 으로 보낸다. 시나리오가 그 FMS 에 저장돼 있어야 등록되고, 등록·보고가 실패해도 실험은 계속한다. 키는 `--monitor-key`(없으면 `--key`).

- 시나리오의 `site_id`/`map_id` 는 `--spec`(기본 `sites/synth3.json` = 현장 `exp`, 맵 `floor-1`, 시작 자리 10곳)이 등록하는 현장이어야 한다. YAML 은 격리 FMS 의 검증 API(API-139)로 먼저 검사한다 (화면 SC-A12 와 같은 규칙).
- 미션 주입 `--missions auto|api|jobs`: 스펙에 보관 슬롯이 있고 시나리오에 `inventory` 가 있으면(auto) **미션 요청 API**(FR-U-08, `POST /sites/{site}/missions`)로 넣고 분해·재고 잠금은 FMS 가 한다. 아니면 **게시판 작업 대역**: 유형별로 보관→스테이션(SUPPLY)·스테이션→버퍼(RETRIEVE)·스테이션→보관(RETURN), EXCHANGE 는 두 작업, 보관·버퍼가 없으면 스테이션 사이 운반. `allocator`·`ai` 는 meta 에 기록만 한다 (러너가 경고).
- `traffic_control: RESERVATION` 이면 러너가 맵에서 작업용 로드맵을 자동 생성·저장하고 작업 경로 적용을 켠 뒤 교통 방식을 바꾼다 (`scenarios/smoke-resv-r2.yaml`, 뷰어 예약 표시 SIM-16 확인용).
- `--staging-idle 15`: FMS 유휴 대기 위치 복귀를 켠다 (일을 마친 로봇이 스테이션에 서 있지 않고 주차 지점으로).
- 실행 시간이 끝나면 새 미션 없이 남은 작업을 `--drain`(180초)까지 기다린 뒤 지표를 낸다 (처리량은 실행 시간으로 나눔).
- 판정(`summary.json` `checks`): 최소 간격 ≥ 몸체 지름 0.42 m(physics 참 자세), 충돌 0, 주입하지 않은 FATAL 0, 교착(`traffic.deadlock`) 0, 진행 멈춤 없음(완료 사이 공백 ≤ `--max-gap` 180초 — 교착 감지가 못 잡는 정체), 완료율 ≥ `--min-completion`(0.8), 초기 재고가 있으면 재고 불일치 경보(`inventory_mismatch`) 0.
- 실행 폴더 `runs/{이름}-s{seed}-{시각}/` 은 AMR-fms `ai/dataset.py` 입력 계약 그대로다 (`preprocess_run` 확인, 장애 구간 `faults.jsonl` 이 AI-3 라벨). `runs/` 는 gitignore.

## 원시 기록과 실행 메타 (AIS-01·02)

실험 실행 하나 = 폴더 하나(`logs/{run_id}/`)다. `stress_learn_vendor.py run` 은 이 폴더에 `mqtt.jsonl.gz`·`meta.json` 을 자동으로 쓴다
(`--no-mqtt-log` 로 원시 기록 끄기, `--mqtt-exclude physics` 로 20 Hz 디버그 토픽 빼기 — 2 대 1 분 실행에서 전체 3465 건 중 physics 가 2833 건).
다른 러너에서 쓰거나 손으로 기록할 때:

```bash
# 리포 루트에서. 브로커에 붙어 Ctrl+C(또는 --duration 초)까지 기록
.venv/bin/python experiments/mqtt_logger.py --out logs/my_run --port 1883 [--exclude physics]
```

```python
from mqtt_logger import MqttLogger
from run_meta import RunMeta
meta = RunMeta(run_dir, scenario="learn_vendor/cleanroom", seed=1, robots=10, condition="cond3").start()
log = MqttLogger(run_dir, "127.0.0.1", port).start()   # 로봇을 띄우기 전에 (첫 State·Factsheet 부터)
...
log.stop(); meta.finish("DONE", mqtt_log=log.summary())
```

- `meta.json` 키: `run_id scenario seed robots condition commits{AMR-simulator,AMR-fms: commit branch describe dirty} cpu_max cpu_max_raw cpu_mean
  cpu_samples cpu_window_s cpu_source status invalid_reason started_at finished_at host platform` + 러너가 더한 값. 커밋은 실행 시작 때 고정한다.
- CPU 는 시스템 전체 사용률을 1 초마다 잰다(psutil, `requirements.txt`). `cpu_max` = 5 초 이동 평균의 최댓값이라 순간 튐 하나로는 무효가 되지 않는다.
  psutil 이 없으면 Linux `/proc/stat`, 그것도 없으면 load average 근사(`cpu_source` 에 적힌다).
- Cloud Storage 업로드(`raw/{run_id}/`)와 FMS 실행 기록(API-134·136)은 아직 없다.

`--record-run`은 `meta.json`, `events.jsonl`, `state.jsonl`, `faults.jsonl`을 남긴다. 다른 seed로
반복한 디렉터리들은 FMS의 `python -m ai.dataset --runs ...`에 바로 넘겨
seed 단위 train/val 분리와 특징 추출을 검증할 수 있다.

## synth3 좌표 (world m, 맵 `maps/synth3`, 레이아웃 `tools/map_layouts/synth3.txt`)

- 서쪽 작업 구역 x 0.5~8.5, 동쪽 x 32.5~40.5, y 0.5~21.5. 통로 3개(폭 1 m, 실제 FREE 약 0.86 m, 길이 24 m): 북 y=1, 주 y=11, 남 y=21.
- 점유 존: x 8.5~32.5, 각 통로 축 ±1 m. 대기 node x 7.1 / 33.9 (통로 축 위), 출구 node 는 반대편 작업 구역에서 축에서 2 m 비켜난 곳.
  대기·출구 node 최소 거리 2.0 m (같은 자리면 양방향 교착 — 설계서 부록 A.4).
- 작업 지점 W-01~05 (3, 3·7·11·15·19), E-01~05 (38, 같은 y). 주차 P-W1~3 (1.2, 5·9·13), P-E1~3 (39.8, 같은 y). 충전기 C-W (7.9, 15.5) / C-E (33.1, 15.5), BACKWARD.
- FMS 가 zone_id 를 운행마다 새로 만든다. `provision()` 반환값 `zone_names` 로 이름(Z1 주 통로 등)에 묶는다.

## 확인 결과 (2026-11-26)

- 점유 존 관제: 두 작업 성공(92 초). AMR-01 바로 진입(`queued_s` 0), AMR-02 반대편 대기 node 에서 24.6 초 대기 후 진입. 배정 스냅샷 `reserved_ahead` 0 / 1.
- 조건 ① (`--no-zones`): 두 작업 성공(109 초). 주 통로에서 3 m 거리로 마주치자 둘 다 상대를 장애물로 보고 남쪽 통로로 동시에 우회,
  거기서 다시 마주쳐 또 우회했다. 영구 교착이 아니라 "서로 피하다 시간 낭비"(대칭 우회)다. 대수가 늘면 충돌·교착이 섞일 수 있다(추정).

## learn_vendor 연속 운전과 AI 검증 (2026-12-01)

`stress_learn_vendor.py run` 은 실제 FMS 데이터(`../AMR-fms/fms_server/maps`)를 임시 폴더에 복사해 격리 FMS·브로커(빈 포트)를 띄우고
로봇 N 대에 상차 → (하차 대기 지점) → 하차 칸 작업을 계속 낸다. 실제 FMS(8000)는 건드리지 않는다. 결과는 `logs/stress_<시각>/`
(`events.json` FMS 이벤트, `summary.json`, 문 선택 정책이면 `decisions.json`).

```bash
# 결론 설정: 1.2 m/s, 2 배속, 배터리 소모 1/3, 위치보정 20 Hz (리포 루트에서, 20 분 = 시뮬 40 분)
.venv/bin/python experiments/stress_learn_vendor.py run --robots 10 --minutes 20 --oneway-doors --auto-reset --separate \
  --no-stop-on-deadlock --seed 2 --zones experiments/learn_vendor_zones/v22_fast.json --time-scale 2 \
  --battery-drain-scale 0.3333 --robot-extra "--loc-rate 20 --loc-gain 0.3" [--door-policy door2|random|rule|model:파일.joblib]

# AI 검증 (scikit-learn 이 든 venv 따로: python3 -m venv /tmp/aivenv && /tmp/aivenv/bin/pip install scikit-learn joblib)
/tmp/aivenv/bin/python experiments/analyze_congestion.py logs/stress_A logs/stress_B ...     # AI-1 대기 예측 MAE
/tmp/aivenv/bin/python experiments/door_policy.py train logs/stress_R1 ... --out /tmp/door.joblib
/tmp/aivenv/bin/python experiments/door_policy.py compare door2:logs/stress_X random:logs/stress_Y model:logs/stress_Z
```

| 옵션 | 뜻 |
|---|---|
| `--max-velocity`, `--max-acceleration` | 로봇 속도·가속 (기본 1.2 m/s). 2.5 m/s 는 정면 충돌이 남아 쓰지 않는다 (보고서) |
| `--time-scale N` | 로봇 `--time-scale` 과 하차 대기 wait 길이를 같이 바꾼다. 처리량은 `per_sim_hour`(시뮬 시간당) 로 본다 |
| `--battery-drain-scale` | 배터리 idle/move 소모율 배수 |
| `--robot-extra "..."` | 로봇 인자 추가 (빠를 때 `--loc-rate 20 --loc-gain 0.3` 필수: 기본 5 Hz 면 추정이 0.5 m 넘게 벌어져 보정이 거절되고 벽에 박는다) |
| `--auto-reset` / `--separate` | 오류 10 초 뒤 RESET_ERROR / 로봇끼리 충돌("hit robot")이면 리셋 전에 한쪽을 빈 자리로 순간이동 (겹친 채 대기 lease 를 쥐고 서 있어 전체가 멈추는 것 방지) |
| `--door-policy` | `--oneway-doors` 때 하차 구역 진입 문 선택. door2 고정 / random / rule(앞 줄 × 통과 간격 + 거리) / model(도착 시간 예측) |
| `--map` | 복사할 맵. cleanroom(기본) / cleanroom2(실제 FMS 에 올린 시험 구성, 위치 접두 `C2 ` 를 복사본에서 뗀다). 문 zone 은 이름으로 찾는다 |
| `--stuck-s` | 이 시간 동안 완료가 없으면 멈춘다 (운행 시작부터 센다. 20 대는 첫 완료까지 5 분 넘게 걸려 600 으로 둔다) |

결과 요약 (상세와 해석은 `learn_vendor_ai_feasibility.md`): 10 대 연속 운전 6 회(seed 1~6) 교착 0, 시뮬 시간당 76~84 건.
AI-1 대기 예측 MAE 규칙 8.30 초 → AI 5.08 초 (+39%, 기준 +20% 통과). 문 3 우회를 열면 문 대기 −40% 지만 무작위 선택도 같았고 처리량은 그대로였다 (모델 정책도 무작위와 구분 안 됨). 병목은 하차 칸 배정 대기(로봇 시간 45%)로 본다. 문이 병목인 조건(v26_airshower)에서는 AI 모델이 문 2 고정보다 처리량 +7.5%, 문 앞 대기 −43% (보고서 추가 절).
**cleanroom2 20 대, 설계서 절차(수집 → 학습 → AI 운행, seed 3 쌍)** (2026-12-02): AI-1 MAE +28%, AI 문 선택 운행의 문 앞 대기 −27%(3 쌍 모두 감소), 처리량 +11%(1 쌍은 감소, 유의하지 않음), 교착 0 → 1 회.

## factory 맵 3종 현장 편집 (사람이 직접)

`maps/factory_cleanroom`, `factory_angled`, `factory_textile` 은 점유 존·작업 지점을 사람이 FMS 웹 UI 에서 찍는다.

```bash
.venv/bin/python experiments/edit_fms.py                   # 편집용 FMS http://127.0.0.1:8790/ (Ctrl+C 로 종료, 데이터 ../exp_fms_edit/ 에 유지)
.venv/bin/python experiments/export_site.py cleanroom      # 찍은 것을 experiments/sites/factory_cleanroom.json 으로 저장 + 규칙 검사
```

현장 이름은 `cleanroom` / `angled` / `textile`, 맵 이름은 `floor-1`(맵 id 는 FMS 가 발급하는 UUID). 웹 UI 의 실시간 맵에서 구역(점유 존 + gate), 목적지, 도킹 스테이션을 추가한다 (웹 입력 각도는 도).
MQTT 는 빈 포트(18890)라 1883 의 실제 로봇과 섞이지 않는다. 로봇 없이 편집만 한다.

찍는 규칙 (`export_site.py` 가 검사한다. 오류가 있으면 고치고 다시 내보낸다):

| 대상 | 규칙 |
|---|---|
| 점유 존 | 문(1.0 / 1.8 m)이나 랙 사이 좁은 통로를 덮는 사각형. 맵당 10 개 이하 (FMS 경로 계산 고속화 전). 양방향이면 gate 2 개 |
| 대기 node | 존 경계에서 0.53 m(차체 반경) 넘게 바깥, 권장 1.0 ~ 1.5 m. 통로 축 위. 존 진입 방향을 본다 |
| 출구 node | 반대편 존 밖. **어떤 대기 node 와도 2 m 이상** (1.1 m 미만이면 양방향 교착 — 오류). 통로 축에서 비켜 둔다 |
| 작업 지점 (station) | 점유 존 밖 (존 안이면 FMS 가 목적지로 거절). 존 양쪽에 고르게 두어 주문이 존을 지나가게 한다 |
| 주차 (parking) | **로봇 대수 이상 (10 대면 10 개 이상)**. 로봇 시작 자리로 쓴다. 통로 입구를 막지 않는 곳 |
| 충전기 (도킹 스테이션) | 벽을 등지고 BACKWARD, 벽면에서 0.4 m 이상 |
| 공통 | 모든 점은 로봇 폭 팽창(0.25 m) 후 주행 가능해야 한다. 벽에 너무 붙이지 않는다 |
