#!/usr/bin/env bash
# Eval-only: run weak-cell diagnosis on 2.5M and 3.0M once their standard evals exist.
set -uo pipefail
cd "$(dirname "$0")/.."
RUN=runs/v18_autonomous_campaign_20261213; D=runs/diag_weak_20261215
for pair in "2500k:scratch_net512_2500k_seed_104" "3000k:scratch_net512_3000k_seed_105"; do
  tag=${pair%%:*}; ck=${pair#*:}
  until [ -f "$RUN/eval_scratch_net512_${tag}.json" ]; do
    pgrep -f run_v18_polish_2M_to_3M >/dev/null || { [ -f "$RUN/eval_scratch_net512_${tag}.json" ] || { echo "polish stopped before $tag eval"; exit 1; }; }
    sleep 60
  done
  [ -f "$D/diag_${tag}.json" ] && continue
  echo "[$(date '+%F %T')] weakset diag $tag"
  nice -n 15 python3 tools/diagnose_weak_cells.py --ckpt "$RUN/${ck}.zip" --out "$D/diag_${tag}.json" \
      --weakset "$D/weakset_eval_only.json" --procs 4 2>&1 | grep -vi warn > "$D/diag_${tag}.log"
  python3 tools/classify_weak_failures.py "$D/diag_${tag}.json" >> "$D/diag_${tag}.log"
done
echo "[$(date '+%F %T')] followups done"
