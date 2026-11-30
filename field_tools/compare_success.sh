#!/usr/bin/env bash
# 只读：把 11-25 整轮成功版本（motion_trace_9v7bBH）的备份解到 /tmp，和现在的代码/配置比，列出差异。
# 不改 ~/JackandRos 里的任何文件。用法：bash compare_success.sh [备份目录]
set -eo pipefail
repo="${JAR_REPO:-$HOME/JackandRos}"
backup=${1:-$(ls -d /home/*/jar_backups/success_9v7bBH_20261125 2>/dev/null | head -1)}
if [[ -z $backup || ! -d $backup ]]; then
  echo "树莓派上没找到 success_9v7bBH_20261125 备份。"
  echo "组长笔记本上可能在 H/success_9v7bBH_20261125（见 docs/HANDOFF_OPTIMIZATION_GPT_ZH_20261125.md 第187行）。"
  exit 1
fi
echo "备份目录：$backup"
ls -la "$backup"
archive="$backup/pi_success_runtime.tar.gz"
[[ -f $archive ]] || { echo "没有 $archive，停止" >&2; exit 1; }
out=/tmp/success_9v7bBH
rm -rf -- "$out"; mkdir -p "$out"
tar -xzf "$archive" -C "$out" --exclude='*/ros2_ws/build' --exclude='*/ros2_ws/install' --exclude='*/ros2_ws/log'
old=$(dirname "$(find "$out" -maxdepth 4 -name start_mission.sh -print -quit)")
[[ -d $old ]] || { echo "解包后找不到 start_mission.sh，目录结构：" >&2; find "$out" -maxdepth 3 | head -30; exit 1; }
echo "成功版本项目：$old"
echo
echo "===== 不同的源码/脚本文件 ====="
for part in ros2_ws/src scripts; do
  diff -rq -x __pycache__ -x '*.pyc' "$old/$part" "$repo/$part" || true
done
for f in start_mission.sh prepare_online.sh begin_online.sh; do
  cmp -s "$old/$f" "$repo/$f" || echo "不同：$f"
done
echo
echo "===== mission_node.py 改动行数 ====="
diff -u "$old/ros2_ws/src/jar_mission_control/jar_mission_control/mission_node.py" \
        "$repo/ros2_ws/src/jar_mission_control/jar_mission_control/mission_node.py" | diffstat 2>/dev/null \
  || diff "$old/ros2_ws/src/jar_mission_control/jar_mission_control/mission_node.py" \
          "$repo/ros2_ws/src/jar_mission_control/jar_mission_control/mission_node.py" | grep -c '^[<>]' || true
echo
echo "===== 任务配置差异（成功版本 vs 现在） ====="
diff "$old/config/mission_real_20261124.yaml" "$repo/config/mission_real_20261124.yaml" || true
echo
echo "解包内容留在 $out，可以删除。"
