#!/usr/bin/env bash
# v1.8 pure SAC [512,512,256] polish: 2.0M -> 2.5M (lr 1e-4) -> 3.0M (lr 5e-5), eval after each stage.
# Original 2.0M checkpoint and replay buffer are only read, never modified or deleted.
set -euo pipefail
cd "$(dirname "$0")/.."
RUN=runs/v18_autonomous_campaign_20261213
PIPE=tools/run_autonomous_breakthrough_pipeline.py
PY=python3
NICE="nice -n 10"

stage() { echo "[$(date '+%F %T')] $*"; }

# Stage 1: 2.0M -> 2.5M, lr 1e-4 (spec prepared earlier)
if [ ! -f "$RUN/scratch_net512_2500k_seed_104.zip" ]; then
  stage "TRAIN 2.0M -> 2.5M (lr 1e-4)"
  $NICE $PY $PIPE --worker-train "$RUN/_spec_scratch_net512_2500k_seed_104.json"
fi
if [ ! -f "$RUN/eval_scratch_net512_2500k.json" ]; then
  stage "EVAL 2.5M"
  $NICE $PY $PIPE --worker-eval "$RUN/scratch_net512_2500k_seed_104.zip" "$RUN/eval_scratch_net512_2500k.json"
fi

# Stage 2: 2.5M -> 3.0M, lr 5e-5 (same settings, new base + replay buffer)
SPEC3="$RUN/_spec_scratch_net512_3000k_seed_105.json"
$PY - "$RUN" "$SPEC3" <<'EOF'
import json,sys,pathlib
run=pathlib.Path(sys.argv[1]).resolve();out=pathlib.Path(sys.argv[2])
spec=json.loads((run/'_spec_scratch_net512_2500k_seed_104.json').read_text())
spec.update(arm_name='scratch_net512_3000k',seed=105,lr=5e-5,
            base_ckpt=str(run/'scratch_net512_2500k_seed_104.zip'),
            rb_path=str(run/'scratch_net512_2500k_seed_104_rb.pkl'))
out.write_text(json.dumps(spec,indent=2,ensure_ascii=False))
EOF
if [ ! -f "$RUN/scratch_net512_3000k_seed_105.zip" ]; then
  stage "TRAIN 2.5M -> 3.0M (lr 5e-5)"
  $NICE $PY $PIPE --worker-train "$SPEC3"
fi
if [ ! -f "$RUN/eval_scratch_net512_3000k.json" ]; then
  stage "EVAL 3.0M"
  $NICE $PY $PIPE --worker-eval "$RUN/scratch_net512_3000k_seed_105.zip" "$RUN/eval_scratch_net512_3000k.json"
fi
stage "DONE"
