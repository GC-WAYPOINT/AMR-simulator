#!/bin/zsh
# angled 맵 AI 성능 평가 파이프라인 (cleanroom2 와 같은 절차, 로봇 12대):
#   수집(rule seed 111, distance seed 112, 30분씩) -> 데이터셋·학습·평가 -> 채택되면 FMS 모델 활성화
#   -> 비교(rule, ai x seed 901,902,903, 30분씩). 약 4.5시간.
# 리포 루트(AMR-simulator)에서 실행. 브로커(1883)와 FMS(8000)는 미리 띄워 둔다. 로그는 호출한 쪽에서 리다이렉트.
set -u
SIM=$(cd "$(dirname "$0")/.." && pwd)
FMS=${AMR_FMS_DIR:-$SIM/../AMR-fms}
MAP=b701217f-65e6-490d-bd08-c063e86a44ad
V=${ANGLED_MODEL:-angled_v1}
BATCH=(--map angled --minutes 30 --idle-drain 0.0037 --move-drain 0.0187 --robots 12 --interval 30 --max-pending 12)
log() { echo "$(date +%H:%M:%S) $*"; }

cd $SIM
log "수집 1/2 (rule, seed 111)"
.venv/bin/python experiments/c2_batch.py "${BATCH[@]}" --arms rule --seeds 111 --live-args=--dataset
COL1=$(ls -d logs/angledbatch_* 2>/dev/null | tail -1); [ -f "$COL1/run1/summary.json" ] || { log "수집 1 실패: $COL1/run1/summary.json 없음"; exit 1; }
log "수집 2/2 (distance, seed 112)"
.venv/bin/python experiments/c2_batch.py "${BATCH[@]}" --arms distance --seeds 112 --live-args=--dataset
COL2=$(ls -d logs/angledbatch_* 2>/dev/null | tail -1); [ -f "$COL2/run1/summary.json" ] || { log "수집 2 실패: $COL2/run1/summary.json 없음"; exit 1; }

R=$SIM/logs/${V}_runs; rm -rf $R; mkdir -p $R
for d in $SIM/$COL1/run1 $SIM/$COL2/run1; do
  [ -f $d/meta.json ] && ln -sfn $d $R/$(basename $(dirname $d))_$(basename $d)
done
ls $R

cd $FMS
log "데이터셋·학습 ($V, 검증 seed 112)"
PYTHONPATH=. .venv/bin/python -m ai.dataset --runs $R --out datasets/$V --version $V --validation-seed 112 \
  --commit $(git rev-parse --short HEAD) | tail -12
PYTHONPATH=. .venv/bin/python -m ai.train_congestion --data datasets/$V --map $MAP \
  --out models/congestion/$V --commit $(git rev-parse --short HEAD) | grep -A4 '"metrics"'
PYTHONPATH=. .venv/bin/python -m ai.evaluate models/congestion/$V --data datasets/$V | grep '"accepted"\|val_'
if grep -q '"accepted": true' models/congestion/$V/model_card.json; then
  log "채택: $V 활성화"
  curl -s -X POST localhost:8000/api/v1/ai/models/reload > /dev/null
  curl -s -X POST localhost:8000/api/v1/ai/models/activate -H 'Content-Type: application/json' \
    -d "{\"model_id\":\"congestion/$V\"}"; echo
else
  log "미채택: $V — 비교는 모델 없이(ai 정책이 규칙값으로 대체) 진행하지 않고 여기서 멈춘다"
  exit 1
fi
curl -s localhost:8000/api/v1/ai/status; echo

cd $SIM
log "비교 (rule, ai x seed 901,902,903, 30분)"
.venv/bin/python experiments/c2_batch.py "${BATCH[@]}" --arms rule,ai --seeds 901,902,903 --live-args=--dataset
log "끝: $(ls -d logs/angledbatch_* | tail -1)/batch_report.md"
