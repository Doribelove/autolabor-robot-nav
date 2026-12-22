#!/usr/bin/env bash
# Run inside this source directory on a compatible aarch64 J6 board.
set -euo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")"
: "${RUNTIME_LIB_DIR:?Set the directory containing the matching DNN/UCP 3.15.8 and HBRT 4.11.11 libraries}"
export LD_LIBRARY_PATH="${RUNTIME_LIB_DIR}${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
export PYTHONPATH="$PWD${PYTHON_EXTRA_PATH:+:$PYTHON_EXTRA_PATH}${PYTHONPATH:+:$PYTHONPATH}"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1
result_dir=$(mktemp -d "${TMPDIR:-/tmp}/igo-cost-reproduction-XXXXXXXX")
cp model.hbm tensor_executor.so native_tensor.py board_experiment.py interleaved.py "$result_dir/"
if [[ "${REBUILD_BENCH:-0}" == 1 ]]; then
  g++ -std=c++14 -O3 -ffp-contract=off -fPIC -shared -Wall -Wextra -Werror \
    bench.cpp -L. -l:tensor_executor.so -Wl,-rpath,'$ORIGIN' -o "$result_dir/bench.so"
else
  cp bench.so "$result_dir/"
fi
for round in 0 1 2 3 4; do
  python3 board_experiment.py --root "$result_dir" --round "$round"
done
for round in 0 1 2 3 4; do
  python3 interleaved.py --root "$result_dir" --round "$round"
done
printf 'Raw results: %s\n' "$result_dir"
# Diagnostic stages are optional and separate from the original-executor timings.
if [[ -f instrumented_executor.so ]]; then
  cp instrumented_executor.so "$result_dir/"
  python3 stages.py --root "$result_dir"
fi
if [[ -n "${HRT_MODEL_EXEC:-}" ]]; then
  python3 pack_input.py --root "$result_dir"
  "$HRT_MODEL_EXEC" model_info --model_file "$result_dir/model.hbm" > "$result_dir/model_info.log" 2>&1
  "$HRT_MODEL_EXEC" perf --model_file "$result_dir/model.hbm" \
    --input_file "$result_dir/input_aligned.bin" --core_id 1 --thread_num 1 \
    --frame_count 1050 --profile_path "$result_dir/official_profile" > "$result_dir/profile.log" 2>&1
fi
