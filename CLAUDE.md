# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

AMR 시뮬레이터 모노레포. AI 코딩 에이전트용 안내이며 기준일은 2026-12-09 (`v0.9.1` 이후)다. 프로젝트 목적과 앞으로의 방향은 [../AMR-fms/docs/direction.md](../AMR-fms/docs/direction.md), 실험·시험 절차는 [docs/test-guide.md](docs/test-guide.md).

## 개요

세 부분이 MQTT+JSON 으로만 통신한다: 이 리포(로봇 시뮬레이터·뷰어·실험 도구), 형제 폴더 `../AMR-fms`(FMS, private), 브로커(`broker/`). FMS 가 없으면 `build/bin/send_order` 가 대신한다.

| 경로 | 내용 |
|---|---|
| `robot/` | C++20 로봇 클라이언트. 프로세스 1개 = 로봇 1대. 이동은 MuJoCo 물리 |
| `tools/` | Python 도구: 맵 생성·정리·편집기, 통합 런처(`./launcher`), 시나리오 러너 |
| `scripts/` | `launch.sh`/`stop.sh`(N대 실행), `scenarios/`(다중 로봇 시나리오 JSON), `demo_cleanroom/` |
| `viewer/` | 라이브 플릿 뷰어(PySide6). 유일한 발행은 월드 장애물 배치/삭제 |
| `broker/` | 개발용 mosquitto 설정 (`127.0.0.1:1883`, 익명) |
| `experiments/` | FMS 연동 실험·AI 데이터 수집. 목록과 사용법은 `experiments/README.md`, 정책 비교는 [docs/test-guide.md](docs/test-guide.md) |
| `maps/` | 클라이언트·뷰어 공용 맵. 구성은 [docs/reference.md](docs/reference.md#맵과-좌표계) |

## 작업 규칙

- 한국어로 소통하고, 주석·README 도 한국어로 쓴다. 기존 스타일을 따른다.
- push, 태그, 공개 리포 대상 작업은 사용자 확인 후에 한다. 이 리포는 public 이다.
- 버전은 annotated 태그, AMR-fms 와 같은 번호 `v0.x.y`. 태그 메시지에 변경 요약을 쓴다. 규칙은 `docs/team-agent-guide.md` 4-1절.
- 기능을 바꾸면 README 와 해당 문서도 같이 고친다.
- `CLAUDE.md` 와 `AGENTS.md` 는 머리말만 다른 사본이다. 한쪽을 고치면 다른 쪽도 같이 고친다.
- 이 폴더에 임시 메모·계획 md 를 두지 않는다 (끝난 계획은 지운다). 임시 파일은 스크래치 폴더에 둔다.
- 로봇 프로토콜(`schemas`)을 바꾸면 AMR-fms `common/` 이 원본이다. 순서는 AMR-fms CLAUDE.md "계약".

## Git 운영

- `origin` = `GC-WAYPOINT/AMR-simulator` (public, 팀 메인). 작업 단위는 GitHub 프로젝트 `GC-WAYPOINT/projects/3` Task 이슈(`[요구ID] 기능`).
- 구성원은 `dev/<이름>` 에 push 만 한다 (PR 없음). 팀장(DaeHwanZZang)이 매일 23시 리뷰 후 `main` 에 직접 병합하고 태그를 붙인다. 구성원 에이전트는 태그·force push 를 하지 않는다.
- 최신화는 `git merge origin/main` (rebase·force push 금지). 22시까지 push 하고 이슈에 요약·시험 결과를 댓글로 남긴다. 덜 된 작업은 push 하지 않는다.
- 절차 상세·기술 결정은 [docs/team-agent-guide.md](docs/team-agent-guide.md).
- 팀장 로컬 작업은 `main` 에서 하고, 사용자가 지시하기 전에는 push·태그 하지 않는다.

## 명령 (리포 루트)

```bash
robot/tools/setup_mujoco.sh                      # 최초 1회. MuJoCo 설치 (macOS: brew install mosquitto cjson qt)
make -C robot                                    # build/bin/{robot_client,send_order,place_obstacle,obstacle_zone,plan_bench}
make -C robot test                               # 단위 테스트 (브로커 불필요, 1초 안쪽)
python3 -m venv .venv && .venv/bin/pip install -r requirements.txt   # Python 3.11+
mosquitto -c broker/mosquitto.conf -v            # 브로커
build/bin/robot_client --id AMR-001 --map maps/warehouse/warehouse.json --x 1.2 --y -4.0   # -h 로 전체 옵션
build/bin/robot_client --id AMR-003 --host <FMS IP>   # --map 없음: FMS 가 SET_MAP 으로 전달
build/bin/send_order AMR-001 --path 2,1 5,1 --order-id o1     # FMS 대역. --instant PAUSE|RESUME|EMERGENCY_STOP|INJECT_FAULT ...
.venv/bin/python tools/run_scenario.py scripts/scenarios/head_on.json --viewer   # 다중 로봇 시나리오 (--time-scale N, --keep)
./launcher                                       # 통합 런처 GUI
```

- 맵 도구(`gen_map`·`synth_map`·`plan_map`·`clean_map`·`map_editor`) 사용법은 [docs/reference.md](docs/reference.md)와 README.
- 빌드는 `clang++` 고정, cmake 없음. `-MMD -MP` 로 헤더 의존성을 추적한다 (없으면 stale `.o` 로 세그폴트).
- 런타임에 `curl`/`unzip`/`jq` 가 필요하다. 없으면 조용히 실패한다.
- 런처로 띄운 프로세스는 별도 세션이라 `pgrep -fl robot_client` 로 찾는다.

## 시험

- 로봇 코드(이동·도착·충돌·도킹)를 고치면: `make -C robot test` + `.venv/bin/python robot/tests/physics_test.py [시나리오...]` (전체 약 20분, 이름 목록은 `physics_test.py` 맨 아래 `ALL`).
- 정책·FMS 비교 실험은 [docs/test-guide.md](docs/test-guide.md) 의 고정 조건을 따른다. 조건을 바꾸면 이전 결과와 비교하지 않는다.
- 사용자가 직접 보겠다고 한 시험은 에이전트가 브라우저·GUI 를 띄우지 않는다. 시험 재시작은 사용자가 지시할 때만 한다.

## 상세 참고

[docs/reference.md](docs/reference.md): 검증 절차, 맵과 좌표계(원점 좌상단·y 아래로 증가), C++ 클라이언트·Python 도구 아키텍처, 알려진 문제. FMS 쪽은 `../AMR-fms/CLAUDE.md`.
