#!/usr/bin/env bash
# Select the existing local planner and localization mode, then restart normally.
set -euo pipefail
navigation_ws=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)

usage() {
  cat <<'EOF'
用法：bash scripts/navigation_mode.sh teb|igo mapped|mapless [--global-planner navfn|hybrid_astar] [--dry-run]
  teb / igo       原TEB / 最新IGO局部规划
  mapped          有图定位：8月29日室内地图，Qt按钮匹配位姿
  mapless         无图定位：本次FAST-LIO坐标系与滚动代价地图
  --dry-run       只显示命令，不停止或启动程序
  --global-planner 全局规划选择，默认navfn；hybrid_astar使用J6混合A*

执行时正常重启主Qt和导航，启用原底盘接口，并打开后台四路BEV与识别。
已有相机保持运行；不发送目标、不开始清扫、不自动录包。
停止导航：bash scripts/conbine_live.sh stop
EOF
}

if [[ ${1:-} == --help || ${1:-} == -h ]]; then usage; exit 0; fi
if (( $# < 2 )); then usage >&2; exit 2; fi
navigation_planner=$1
navigation_mode=$2
case "$navigation_planner" in teb|igo) ;; *) usage >&2; exit 2 ;; esac
case "$navigation_mode" in mapped|mapless) ;; *) usage >&2; exit 2 ;; esac
shift 2
navigation_global=navfn
navigation_dry_run=false
while (( $# )); do
  case "$1" in
    --dry-run) navigation_dry_run=true; shift ;;
    --global-planner) [[ $# -ge 2 ]] || { usage >&2; exit 2; }; navigation_global=$2; shift 2 ;;
    *) usage >&2; exit 2 ;;
  esac
done
case "$navigation_global" in navfn|hybrid_astar) ;; *) usage >&2; exit 2 ;; esac
navigation_config="$navigation_ws/config/navigation_${navigation_planner}.json"
if [[ $navigation_global == hybrid_astar ]]; then
  navigation_config="$navigation_ws/config/navigation_${navigation_planner}_hybrid.json"
fi
# Validate the selected file before ending the current session.
python3 - "$navigation_config" "$navigation_planner" <<'PY'
import json,sys
with open(sys.argv[1]) as stream:
    config=json.load(stream)
if config['local_planner'] != sys.argv[2]:
    raise SystemExit('导航配置中的规划器与所选入口不一致')
for name in ('sensor_layout', 'board_session_root', 'default_map_id',
             'board_map_directory', 'map_sha256'):
    config[name]
PY
navigation_args=(start --config "$navigation_config")
if [[ $navigation_mode == mapless ]]; then
  navigation_args+=(--mapping)
else
  navigation_args+=(--mapped)
fi

if [[ $navigation_dry_run == true ]]; then
  printf '%q ' bash "$navigation_ws/scripts/conbine_live.sh" stop; printf '\n'
  printf '%q ' bash "$navigation_ws/scripts/conbine_live.sh" "${navigation_args[@]}"; printf '\n'
  exit 0
fi

printf '正在切换到 %s / %s，重启主Qt与导航。\n' "$navigation_planner" "$navigation_mode"
bash "$navigation_ws/scripts/conbine_live.sh" stop
bash "$navigation_ws/scripts/conbine_live.sh" "${navigation_args[@]}"
# conbine_live starts background perception in both ordinary modes.
printf '启动请求已提交。Qt和导航在后台初始化；是否就绪请查看界面中的实际传感器与定位状态。\n'
