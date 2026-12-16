#!/usr/bin/env bash
# Branch B (NOT auto-started): 2.5M -> 3.0M identical to branch A except tight_start emphasis on L3/L4.
set -euo pipefail
cd "$(dirname "$0")/.."
RUN=runs/v18_autonomous_campaign_20261213; D=runs/diag_weak_20261215
PIPE=tools/run_autonomous_breakthrough_pipeline.py
SPEC="$RUN/_spec_scratch_net512_3000k_tight_seed_105.json"
# Avoid CPU contention: wait until branch A (polish script) has finished.
while pgrep -f run_v18_polish_2M_to_3M >/dev/null; do sleep 60; done
python3 - "$RUN" "$SPEC" <<'PY'
import json,sys,pathlib
run=pathlib.Path(sys.argv[1]).resolve()
spec=json.loads((run/'_spec_scratch_net512_3000k_seed_105.json').read_text())
spec.update(arm_name='scratch_net512_3000k_tight',tight_start={'p_tight':0.5,'max_clear_m':0.6})
pathlib.Path(sys.argv[2]).write_text(json.dumps(spec,indent=2,ensure_ascii=False))
PY
[ -f "$RUN/scratch_net512_3000k_tight_seed_105.zip" ] || nice -n 10 python3 $PIPE --worker-train "$SPEC"
[ -f "$RUN/eval_scratch_net512_3000k_tight.json" ] || nice -n 10 python3 $PIPE --worker-eval "$RUN/scratch_net512_3000k_tight_seed_105.zip" "$RUN/eval_scratch_net512_3000k_tight.json"
[ -f "$D/diag_3000k_tight.json" ] || { nice -n 15 python3 tools/diagnose_weak_cells.py --ckpt "$RUN/scratch_net512_3000k_tight_seed_105.zip" --out "$D/diag_3000k_tight.json" --weakset "$D/weakset_eval_only.json" --procs 4 2>&1 | grep -vi warn > "$D/diag_3000k_tight.log"; python3 tools/classify_weak_failures.py "$D/diag_3000k_tight.json" >> "$D/diag_3000k_tight.log"; }
echo "[$(date '+%F %T')] branch B done"
