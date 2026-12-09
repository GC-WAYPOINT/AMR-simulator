# 시험 지침 (FMS 정책 비교·성능·회귀)

2026-12-09 까지의 cleanroom2 시험(규칙 FMS 성능 안정화, AI 문·경로 선택 비교)에서 얻은 절차와 주의다. 명령은 리포 루트(`AMR-simulator/`)에서 실행한다. 프로젝트 방향은 [direction.md](../../AMR-fms/docs/direction.md).

## 1. 시험 종류

| 종류 | 언제 | 명령 | 소요 |
|---|---|---|---|
| 로봇 단위 | C++ 로봇 코드 변경 | `make -C robot test` | 1초 |
| 로봇 통합 | 이동·도착·충돌·도킹 변경 | `.venv/bin/python robot/tests/physics_test.py [이름...]` | 전체 약 20분 |
| 시나리오 | 다중 로봇 충돌 회피 | `.venv/bin/python tools/run_scenario.py scripts/scenarios/head_on.json --time-scale 2` | 분 단위 |
| FMS 단위 | FMS 코드 변경 (push 전 전체) | AMR-fms 에서 `.venv/bin/python -m pytest fms_server/tests/ -q` | 약 24분. 백그라운드로 돌린다 |
| 정책·성능 비교 | 배정·경로·AI 변경 | 아래 2~4절 `c2_batch.py` | 회차당 30분 |

## 2. 정책 비교 환경 (고정)

- 맵·현장: cleanroom2 (`learn_vendor` 현장, 맵 `1fc66b00-525b-4a3c-836b-b13d318cacbc`). 로봇 10대 `AMR-C2xx`, 하차 칸 1~20.
- 브로커 `127.0.0.1:1883`, FMS `127.0.0.1:8000` 을 **미리** 띄운다 (`c2_batch` 는 시작할 때 FMS API 로 초기화하므로 꺼져 있으면 연결 거부로 실패한다). 회차 사이 재시작은 `c2_batch` 가 한다.

```bash
# AMR-fms 에서 (FMS_JOBS_PERSIST_DELAY: jobs.json 쓰기 묶음)
FMS_JOBS_PERSIST_DELAY=0.5 nohup .venv/bin/uvicorn fms_server.main:app --host 127.0.0.1 --port 8000 >> logs/fms_8000.log 2>&1 &
```

- FMS 가 멈춰 SIGTERM 을 무시하면 `kill -9` 한다.
- 로봇 기본 옵션은 `experiments/c2_live_run.py` `ROBOT_ARGS` 가 원본이다: 폭 0.52 m·길이 0.72 m, 최고 1.2 m/s, 가속 0.65, 마찰 0.95, 질량 100, 속도 노이즈 0.05, 위치보정 `--loc-rate 5 --loc-noise-xy 0.02 --loc-noise-theta 0.01 --loc-gain 0.15 --loc-dropout 0.05`, `--no-center-path --path-refine`, 배속 1.
- 시나리오 인자(`--live-args`)는 `experiments/c2_live_args_group.txt` 에 고정돼 있다: 감지 7 m, 충전 속도 0.1 %/s, 시작 배터리 30~100(로봇마다 seed 로 고정), `--profile wave`(5분마다 6건 묶음 오더), 충전 정책(`idle_after 3, low 30, critical 15, release 90, min_job_charge 30`), 하차 묶음 `하차A=1~5·11~15`, `하차B=6~10·16~20`. 배터리 소모는 `c2_batch --idle-drain 0.0037 --move-drain 0.0187`.
- 조건을 하나라도 바꾸면 이전 결과와 비교하지 않는다 (새 기준선을 다시 잰다).

## 3. 실행

```bash
# 정책 3종 × seed 3개 짝 비교 (9회 × 30분 ≈ 5시간)
.venv/bin/python experiments/c2_batch.py --arms distance,rule,ai --seeds 901,902,903 --minutes 30 \
  --idle-drain 0.0037 --move-drain 0.0187 --live-args "$(cat experiments/c2_live_args_group.txt)"
# 확인용 하나: --seeds 902 --minutes 35. 시간 제한이 있으면 회차 수 × (분 + 약 2분)으로 계산한다
```

- 정책: `distance`(거리만), `rule`(규칙 예측 대기), `ai`(혼잡 예측 모델). 같은 seed 는 오더 순서와 시작 배터리가 같다. FMS 로그는 `logs/fms_8000.log` (`C2_FMS_LOG` 로 변경), 다른 FMS 작업 폴더는 `C2_FMS_DIR`.
- 결과: `logs/c2batch_<시각>/batch_report.md`(전체 비교·seed 짝 t 검정), `run<N>/{report.md, summary.json, events.jsonl}`.
- 대시보드 부하 재현: `experiments/dashboard_load.py` (브라우저 조회 약 1.5/s 를 흉내). 비교 시험은 부하 없이 돌리고, 부하 영향은 따로 같은 조건으로 한 번 더 잰다.

### AI 모델을 새로 만들 때 (수집 → 학습 → 평가 → 활성화)

1. 규칙·거리 정책으로 30분씩 수집한다 (seed 는 비교 seed 와 겹치지 않게: 수집 111·112, 비교 901~903).
2. AMR-fms 에서 `PYTHONPATH=. .venv/bin/python -m ai.dataset --runs <폴더> --out datasets/<버전> --version <버전> --validation-seed <seed> --commit $(git rev-parse --short HEAD)`.
3. `ai.train_congestion --data datasets/<버전> --map <map_id> --out models/congestion/<버전>`, `ai.evaluate models/congestion/<버전> --data datasets/<버전>`. `model_card.json` 의 `accepted: true` 일 때만 `POST /api/v1/ai/models/activate`.
4. 현재 활성 모델은 `c2_group_v1` (`models/active.json`).

## 4. 결과 해석 규칙

- **무효 판정 먼저**: 회차마다 `report.md` 에서 충돌 0, 교착 0, MQTT 끊김, FMS 느린 주기(`배정 주기` 경고) 수를 본다. 느린 주기가 많은 회차(2초 넘는 주기 수십 회 이상)나 로봇 CPU 90% 초과(`meta.json` `INVALID`)는 FMS·PC 지연이 결과를 지배한 것이라 정책 비교에 쓰지 않는다. 2026-12-09 낮의 24~46건/h 는 이것으로 무효였다.
- 지표: 시간당 완료(주), 완료 오더 소요 중앙값, 배정 대기 중앙값, 문·존 대기 합, 문 통과 분포, AI 값 사용 비율(forecast 행의 ai/rule).
- **결론 규칙**: 단일 seed 는 방향만 본다. 같은 조건 재실행도 36~46건/h 로 흔들린 적이 있다 (seed 간 표준편차 약 28/h 였던 구간도 있다). AI 효과 주장은 seed 3개 이상 짝 비교(`batch_report.md` 짝 t 검정)와 p값이 있을 때만 한다. 효과 크기가 같은 조건 흔들림보다 작으면 "차이 없음"으로 쓴다.
- 보고에는 조건(FMS 커밋, 모델, seed, 분, 인자 파일), 무효 회차, 결과표, 해석 한계를 같이 쓴다.

## 5. 기준선 (2026-12-09, FMS `f4b2262`, 모델 `c2_group_v1`, seed 902, 35분, 부하 없음)

| 정책 | 시간당 완료 | 소요 중앙값 | 배정 대기 중앙값 | 문 대기 합 |
|---|---|---|---|---|
| distance | 90.9 | 660 s | 318 s | 7,945 s |
| rule | 97.7 | 601 s | 302 s | 7,737 s |
| ai | 97.7 | 588 s | 315 s | 7,284 s |

충돌·교착 모두 0. ai 는 forecast 의 약 31% 만 AI 값. 같은 조건에서 FMS 배정 락 수정 전 rule 은 30분 42건/h 였다. 이 기준선보다 나빠지면 먼저 FMS 느린 주기 로그를 본다.

## 6. 시험 중 에이전트 규칙

- 사용자가 "직접 테스트하겠다"고 한 화면·브라우저 시험은 에이전트가 브라우저를 띄우지 않는다.
- 시험 재시작·실험 시작은 사용자 지시가 있을 때만 한다. 긴 실행은 백그라운드로 돌리고 `sleep` 연쇄 대신 완료 알림·파일 감시를 쓴다.
- 오래된 프로세스(`mosquitto`, `robot_client`, 멈춘 `uvicorn`)는 `pgrep -fl` 로 확인해 시험 전에 정리하고, 사용자 로봇이 붙은 1883 브로커는 건드리지 않는다.
- 시험 결과가 바뀌는 수정(FMS 성능·배정·경로 비용)은 같은 조건 30분을 전후로 한 번씩 돌려 숫자를 커밋 메시지에 쓴다.
