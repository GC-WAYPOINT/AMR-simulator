#!/bin/zsh
# corridors 맵(서쪽 공터 - 통로 10개 - 동쪽 공터) AI 성능 평가 파이프라인, 로봇 10대:
#   수집(rule seed 111, distance seed 112, rule seed 113: 30분씩) -> 데이터셋·학습·평가 -> 채택되면 FMS 모델 활성화
#   -> 비교(rule, ai x seed 901,902,903: 30분씩). 약 5시간.
# 모델 이름: CORRIDORS_MODEL (기본 corridors_v1)
# 리포 루트(AMR-simulator)에서 실행. 브로커(1883)와 FMS(8000)는 미리 띄워 둔다. 로그는 호출한 쪽에서 리다이렉트.
set -u
SIM=$(cd "$(dirname "$0")/.." && pwd)
FMS=${AMR_FMS_DIR:-$SIM/../AMR-fms}
MAP=118fa336-e266-41bf-8347-cbe3f359be22
SCEN=cross
V=${CORRIDORS_MODEL:-corridors_v1}
BATCH=(--map corridors --minutes 30 --idle-drain 0.0037 --move-drain 0.0187 --robots 10 --interval 10 --max-pending 10)
LIVE="--live-args=--dataset --scenario $SCEN"
log() { echo "$(date +%H:%M:%S) $*"; }

cd $SIM
SKIP=${SKIP_COLLECT:-0}   # 이미 끝난 수집 회차 수 (이어 돌릴 때: 링크 폴더를 지우지 않고 그 뒤부터 돈다)
R=$SIM/logs/${V}_runs; [ "$SKIP" = 0 ] && rm -rf $R; mkdir -p $R
i=0
for step in rule:111 distance:112 rule:113; do
  i=$((i+1)); arm=${step%%:*}; seed=${step##*:}
  [ $i -le $SKIP ] && continue
  log "수집 $i/3 ($arm, seed $seed, 시나리오 $SCEN)"
  .venv/bin/python experiments/c2_batch.py "${BATCH[@]}" --arms $arm --seeds $seed "$LIVE"
  COL=$(ls -dt logs/corridorsbatch_* 2>/dev/null | head -1)
  [ -f "$COL/run1/summary.json" ] || { log "수집 $i 실패: $COL/run1/summary.json 없음"; exit 1; }
  ln -sfn $SIM/$COL/run1 $R/${i}_${arm}_s${seed}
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
  log "미채택: $V — 비교는 모델 없이 진행하지 않고 여기서 멈춘다"
  exit 1
fi
curl -s localhost:8000/api/v1/ai/status; echo

cd $SIM
log "비교 (rule, ai x seed 901,902,903, 30분, 시나리오 $SCEN)"
.venv/bin/python experiments/c2_batch.py "${BATCH[@]}" --arms rule,ai --seeds 901,902,903 "$LIVE"
log "끝: $(ls -dt logs/corridorsbatch_* | head -1)/batch_report.md"
