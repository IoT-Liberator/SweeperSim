#!/bin/bash
# SPDX-License-Identifier: Apache-2.0
# Run independent, deterministic scene perturbations. Existing seed folders are never overwritten.
# SWEEPERSIM_ENSEMBLE_ROBOT copies the model per seed with noise_seed = 24301 + seed.
# SWEEPERSIM_ENSEMBLE_VIBRATION=1 and SWEEPERSIM_ENSEMBLE_NOISE=1 enable those model features.
set -u
[ "$#" -ge 3 ] || { echo 'usage: run-ensemble.sh NAME BINARY COUNT [simulator options]' >&2; exit 2; }
name=$1; binary=$2; count=$3; shift 3
case $count in ''|*[!0-9]*) echo 'COUNT must be a nonnegative integer' >&2; exit 2;; esac
jobs=${SWEEPERSIM_ENSEMBLE_JOBS:-2}
case $jobs in ''|*[!0-9]*|0) echo 'SWEEPERSIM_ENSEMBLE_JOBS must be a positive integer' >&2; exit 2;; esac
case $name in ''|.|..|*/*) echo 'NAME must be a single directory name' >&2; exit 2;; esac
script_dir=$(cd "$(dirname "$0")" && pwd)
project=${SWEEPERSIM_PROJECT_ROOT:-$(cd "$script_dir/../../.." && pwd)}
run_root=${SWEEPERSIM_RUN_ROOT:-"$project/target/validate"}
robot=${SWEEPERSIM_ENSEMBLE_ROBOT:-}
vibration=${SWEEPERSIM_ENSEMBLE_VIBRATION:-0}; noise=${SWEEPERSIM_ENSEMBLE_NOISE:-0}
if [ -n "$robot" ]; then
  for arg in "$@"; do
    case $arg in --robot|--robot=*) echo 'SWEEPERSIM_ENSEMBLE_ROBOT cannot be combined with --robot' >&2; exit 2;; esac
  done
  python3 "$script_dir/ensemble-robot.py" "$robot" - 0 "$vibration" "$noise" || exit 1
fi
mkdir -p "$run_root/$name" || exit 1
run_root=$(cd "$run_root" && pwd)
out=$run_root/$name
scene=$(cd "$project" && . ./env.sh >/dev/null 2>&1 && printf '%s' "$SWEEPERSIM_V6_SCENE") || exit 1
scene=${SWEEPERSIM_SCENE_FILE:-$scene}
trace=0
for arg in "$@"; do [ "$arg" != '--trace-mcu' ] || trace=1; done
# Preserve the exact argument vector for the manifest, including whitespace.
python3 - "$out/options.json" "$@" <<'PY'
import json, sys
from pathlib import Path
p = Path(sys.argv[1]); options = sys.argv[2:]
if p.exists() and json.loads(p.read_text()) != options:
    raise SystemExit('Existing ensemble has different simulator options')
p.write_text(json.dumps(options) + '\n')
PY
[ "$?" -eq 0 ] || exit 1
run_one() {
  seed=$1; shift; dir=$out/seed-$seed
  if ! mkdir "$dir" 2>/dev/null; then
    if [ -f "$dir/exit-status.txt" ] && [ -f "$dir/metrics.json" ] && [ -f "$dir/offsets.json" ] && { [ "$trace" -eq 0 ] || [ -f "$dir/mcu-events.json" ]; }; then
      echo "seed-$seed: already complete, skipped"
    else
      echo "seed-$seed: existing incomplete folder, left untouched" >&2
      return 1
    fi
    return 0
  fi
  python3 "$script_dir/perturb-scene.py" "$scene" "$dir/scene.json" --seed "$seed" --xy-mm "${SWEEPERSIM_ENSEMBLE_XY_MM:-2}" --yaw-deg "${SWEEPERSIM_ENSEMBLE_YAW_DEG:-0.2}" > "$dir/offsets.json" || return 1
  if [ -n "$robot" ]; then
    python3 "$script_dir/ensemble-robot.py" "$robot" "$dir/robot.sdf" "$seed" "$vibration" "$noise" || return 1
    set -- "$@" --robot "$dir/robot.sdf"
  fi
  SWEEPERSIM_PROJECT_ROOT="$project" SWEEPERSIM_RUN_ROOT="$out" SWEEPERSIM_SCENE_FILE="$dir/scene.json" "$script_dir/run-config.sh" "seed-$seed" "$binary" "$@"
  status=$?
  python3 "$script_dir/metrics.py" "$dir" || return 1
  if [ "$trace" -eq 1 ]; then
    python3 "$script_dir/mcu_events.py" "$dir/run.log" --json "$dir/mcu-events.json" > "$dir/mcu-events.txt" || return 1
  fi
  return "$status"
}
first=1
[ "${SWEEPERSIM_ENSEMBLE_BASE:-0}" != 1 ] || first=0
pids=(); failed=0
for (( seed=first; seed<=count; seed++ )); do
  run_one "$seed" "$@" & pids+=("$!")
  if [ "${#pids[@]}" -ge "$jobs" ]; then
    for pid in "${pids[@]}"; do wait "$pid" || failed=1; done
    pids=()
  fi
done
for pid in "${pids[@]}"; do wait "$pid" || failed=1; done
python3 - "$out" "$first" "$count" <<'PY'
import json, sys
from pathlib import Path
out = Path(sys.argv[1]); rows = []
for seed in range(int(sys.argv[2]), int(sys.argv[3]) + 1):
    run = out / f'seed-{seed}'
    def read_json(name):
        try: return json.loads((run / name).read_text())
        except (OSError, ValueError): return None
    try: status = int((run / 'exit-status.txt').read_text())
    except (OSError, ValueError): status = None
    row = {'seed': seed, 'offsets': read_json('offsets.json'), 'exit_status': status}
    settings = read_json('robot-settings.json')
    if settings is not None: row.update(settings)
    rows.append(row)
(out / 'ensemble.json').write_text(json.dumps({'options': json.loads((out / 'options.json').read_text()), 'runs': rows}, indent=2) + '\n')
PY
[ "$?" -eq 0 ] || failed=1
exit "$failed"
