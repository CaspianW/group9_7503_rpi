#!/usr/bin/env bash
# 查看/切换 rack_dock_require_live_clearance（钻货架时的实时架腿间隙检查）。
#   off：回到 jO5cZ2 那轮的对接方式（对接后用里程计收尾，那轮成功举起了 A）
#   on ：REB0AE 那轮的方式（每一步都实时查架腿，那轮在 A 对接时报 RACK_DOCK_LEG_CLEARANCE 停下）
# 注意：BlueRoute 要求这一项是 on；以后要跑 BlueRoute 先改回 on。
# 用法：bash live_clearance.sh show|off|on
set -eo pipefail
repo="${JAR_REPO:-$HOME/JackandRos}"
mission="${JAR_MISSION_CONFIG:-$repo/config/mission_real_20261124.yaml}"
key=rack_dock_require_live_clearance
pattern="^[[:space:]]*$key:"
count=$(grep -cE "$pattern" "$mission" || true)
case ${1:-show} in
  show)
    if (( count == 0 )); then echo "$key 未设置（代码默认 false = off）"
    else grep -nE "$pattern" "$mission"; fi ;;
  off|on)
    want=$([[ $1 == on ]] && echo true || echo false)
    if (( count == 0 )); then
      if [[ $want == false ]]; then echo "$key 未设置，默认就是 off，不用改"; exit 0; fi
      echo "$key 未设置，不自动添加；请人工决定" >&2; exit 1
    fi
    if (( count != 1 )); then echo "$key 在 $mission 里出现 $count 次，不自动改" >&2; exit 1; fi
    backup="$mission.bak_$(date +%Y%m%d_%H%M%S)"
    cp -p -- "$mission" "$backup"
    sed -i -E "s/^([[:space:]]*$key:[[:space:]]*).*/\1$want/" "$mission"
    diff -- "$backup" "$mission" || true
    grep -nE "$pattern" "$mission"
    echo "已备份到 $backup"
    echo "撤销：cp -- '$backup' '$mission'" ;;
  *) echo "用法：bash live_clearance.sh show|off|on" >&2; exit 2 ;;
esac
