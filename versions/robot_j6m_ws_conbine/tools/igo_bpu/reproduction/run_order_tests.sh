#!/usr/bin/env bash
# Standalone diagnosis. No navigation, clocks, governors or sensor changes.
set -euo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")"
: "${RUNTIME_LIB_DIR:?Set matching DNN/UCP 3.15.8 and HBRT 4.11.11 libraries}"
export LD_LIBRARY_PATH="${RUNTIME_LIB_DIR}${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
export PYTHONPATH="$PWD${PYTHON_EXTRA_PATH:+:$PYTHON_EXTRA_PATH}${PYTHONPATH:+:$PYTHONPATH}"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1
result_dir=$(mktemp -d "${TMPDIR:-/tmp}/igo-order-XXXXXXXX")
cp model.hbm tensor_executor.so native_tensor.py board_experiment.py \
   order_probe.so order_probe_v2.so order_metrics.so "$result_dir/"
for round in 0 1 2 3 4; do
  python3 order_probe.py --root "$result_dir" --out "$result_dir/v3_free_r$round" --round "$round"
done
for round in 0 1 2 3 4; do
  python3 order_probe.py --root "$result_dir" --out "$result_dir/v3_pin2_r$round" --round "$round" --cpu 2
done
for round in 0 1 2 3 4; do
  python3 order_metrics.py --root "$result_dir" --out "$result_dir/metrics_r$round" --round "$round"
done
for round in 0 1 2 3 4; do
  python3 order_warm.py --root "$result_dir" --out "$result_dir/warm_r$round" --round "$round"
done
python3 order_summary.py --root "$result_dir" --out "$result_dir/summary.json"
printf 'Results: %s\n' "$result_dir"
