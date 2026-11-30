#!/usr/bin/env bash
# 给一轮自动任务补人工备注（电量、为什么停、撞到哪里），之后 runs_summary.py 会一起显示。
# 用法：bash note_run.sh "备注内容"                        写到最新一轮
#       bash note_run.sh -t motion_trace_XXXXXX "备注内容"   写到指定一轮
set -eo pipefail
cfg="${JAR_PI_CONFIG:-$HOME/.config/jackandros/pi.yaml}"
runs=$(python3 -c "import sys,yaml; print(yaml.safe_load(open(sys.argv[1])).get('runs',''))" "$cfg" 2>/dev/null || true)
runs=${runs:-$HOME/jar_runs}
target=''
if [[ ${1:-} == -t ]]; then target=$2; shift 2; fi
note=${1:?用法：bash note_run.sh \"备注内容\"}
if [[ -n $target ]]; then
  trace="$runs/$target"
else
  trace=$(ls -td "$runs"/motion_trace_* 2>/dev/null | head -1)
fi
[[ -d $trace ]] || { echo "找不到运行目录：${trace:-$runs/motion_trace_*}" >&2; exit 1; }
throttled=$(vcgencmd get_throttled 2>/dev/null || echo 'get_throttled=未知')
repo="${JAR_REPO:-$HOME/JackandRos}"
commit=$(git -C "$repo" rev-parse --short HEAD 2>/dev/null || echo '无git')
dirty=$(git -C "$repo" status --porcelain 2>/dev/null | grep -c . || true)
printf '%s  %s  [%s] [代码 %s，未提交改动 %s 个]\n' "$(date '+%F %T')" "$note" "$throttled" "$commit" "${dirty:-?}" >> "$trace/NOTES.txt"
echo "已写入 $trace/NOTES.txt："
cat "$trace/NOTES.txt"
