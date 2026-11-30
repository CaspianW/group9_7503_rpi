#!/usr/bin/env bash
# 场外检查：不会让车动，也不会改任何文件。
#   bash precheck.sh          静态检查（设备、残留进程、供电降频、磁盘、任务配置、最近几轮结果）
#   bash precheck.sh live     在线检查（先在另一个终端开着 open_terminal_remote.sh 或 prepare_online.sh）
set -o pipefail
here=$(cd -- "$(dirname -- "$0")" && pwd)
repo="${JAR_REPO:-$HOME/JackandRos}"
cfg="${JAR_PI_CONFIG:-$HOME/.config/jackandros/pi.yaml}"
mission="${JAR_MISSION_CONFIG:-$repo/config/mission_real_20261124.yaml}"
fail=0
warn=0
ok()   { echo "[通过] $*"; }
bad()  { echo "[失败] $*"; fail=$((fail+1)); }
note() { echo "[注意] $*"; warn=$((warn+1)); }

ros_env() {
  source /opt/ros/jazzy/setup.bash
  for s in "${JAR_DRIVERS_WORKSPACE:-$HOME/jar_drivers_ws}/install/setup.bash" \
           "${JAR_CAMERA_WORKSPACE:-$HOME/camera_ws}/install/setup.bash" \
           "$HOME/jar_camera_ws/install/setup.bash" "$repo/ros2_ws/install/setup.bash"; do
    if [[ -f "$s" ]]; then source "$s"; fi
  done
  # ssh 非交互登录不会执行 ~/.bashrc 里的 export；照着 .bashrc 补上，保证和人的终端在同一个 ROS 域
  for var in ROS_DOMAIN_ID ROS_AUTOMATIC_DISCOVERY_RANGE; do
    if [[ -z ${!var:-} ]]; then
      value=$(grep -hoE "^[[:space:]]*export[[:space:]]+$var=[A-Za-z0-9_]+" "$HOME/.bashrc" 2>/dev/null | tail -1 | cut -d= -f2)
      if [[ -n $value ]]; then export "$var=$value"; fi
    fi
  done
  export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"
  export ROS_AUTOMATIC_DISCOVERY_RANGE="${ROS_AUTOMATIC_DISCOVERY_RANGE:-SUBNET}"
}

if [[ ${1:-} == live ]]; then
  ros_env
  echo "ROS_DOMAIN_ID=$ROS_DOMAIN_ID（必须和正在运行的遥控/任务终端一致）"
  exec python3 "$here/live_check.py" "${2:-5}"
fi

echo "===== 场外静态检查 $(date '+%F %T') ====="
echo "[人工] 底盘电池电压、雷达充电宝电量软件读不到：请人看电量灯/万用表，不满就先换或充。"

# 1. 项目文件
for f in "$repo/start_mission.sh" "$repo/prepare_online.sh" "$repo/begin_online.sh" \
         "$repo/open_terminal_remote.sh" "$repo/ros2_ws/install/setup.bash" "$mission" "$cfg"; do
  if [[ -r "$f" ]]; then ok "存在 $f"; else bad "缺少 $f"; fi
done

# 2. 设备配置与串口
devices=$(python3 - "$cfg" <<'PY' 2>/dev/null
import sys, yaml
c = yaml.safe_load(open(sys.argv[1]))
print(c.get('serial_dev', ''))
print(c.get('lidar_dev', ''))
print(c.get('runs', ''))
PY
)
serial_dev=$(sed -n 1p <<< "$devices")
lidar_dev=$(sed -n 2p <<< "$devices")
runs=$(sed -n 3p <<< "$devices")
runs=${runs:-$HOME/jar_runs}
for pair in "ESP32:$serial_dev" "雷达:$lidar_dev"; do
  label=${pair%%:*}; dev=${pair#*:}
  if [[ -c "$dev" ]]; then
    ok "$label 设备在 $dev"
    if users=$(fuser "$dev" 2>/dev/null) && [[ -n "$users" ]]; then
      note "$label 串口正被进程占用：$users（如果遥控或任务正开着，这是正常的）"
    fi
  else
    bad "$label 设备不在：$dev（查 USB 线、雷达供电、底盘电源开关）"
  fi
done

# 3. 残留进程与会话锁
patterns='(ros2 launch|mission_node|v8_serial_bridge|oradar_scan|camera_node|qr_scanner|motion_supervisor|terminal_remote.py|start_teach|blue_start|teach_localize|ros2 bag record|/amcl|controller_server)'
procs=$(pgrep -af "$patterns" | grep -v -e pgrep -e precheck.sh || true)
if [[ -z "$procs" ]]; then
  ok "没有残留的机器人进程"
else
  note "有正在运行的机器人进程（遥控/示教要先 Ctrl+C 退出；prepare_online.sh 启动时会强制清理）："
  echo "$procs" | sed 's/^/        /'
fi
if [[ -e "$runs/session.lock" ]] && ! flock -n "$runs/session.lock" true 2>/dev/null; then
  note "任务会话锁被占用：有一个 start_mission/prepare_online 正在运行"
fi

# 4. 树莓派供电/温度（降压会让 USB 设备掉线）
if command -v vcgencmd >/dev/null; then
  raw=$(vcgencmd get_throttled 2>/dev/null | cut -d= -f2)
  temp=$(vcgencmd measure_temp 2>/dev/null)
  if [[ -n "$raw" ]]; then
    value=$((raw))
    if (( value == 0 )); then ok "树莓派供电正常 get_throttled=$raw，$temp"
    else
      (( value & 0x1 )) && bad "树莓派现在欠压（get_throttled=$raw）"
      (( value & 0x10000 )) && note "开机以来出现过欠压（get_throttled=$raw）：USB 设备可能掉过线"
      (( value & 0x4 )) && note "树莓派现在降频（get_throttled=$raw）"
      (( value & 0x8 )) && note "温度到软限制（$temp）"
      (( value & 0x40000 )) && note "开机以来降过频（get_throttled=$raw）"
    fi
  fi
else
  note "没有 vcgencmd，跳过树莓派供电检查"
fi

# 5. 磁盘（录包写满会让记录器退出，整轮被判失败）
avail_kb=$(df -Pk "$runs" 2>/dev/null | awk 'NR==2 {print $4}')
if [[ -n "$avail_kb" ]]; then
  avail_gb=$((avail_kb / 1024 / 1024))
  if (( avail_gb < 2 )); then bad "磁盘只剩 ${avail_gb} GB（$runs），先清理旧的 bag"
  elif (( avail_gb < 5 )); then note "磁盘剩 ${avail_gb} GB"
  else ok "磁盘剩 ${avail_gb} GB"; fi
fi

# 6. 任务配置关键项
python3 - "$mission" <<'PY'
import sys, yaml
p = yaml.safe_load(open(sys.argv[1]))['mission_control']['ros__parameters']
def show(key):
    print(f"        {key} = {p.get(key, '未设置')}")
print(f"[信息] 任务配置 {sys.argv[1]}")
for key in ('start_pose', 'lifter_up_angle', 'lifter_down_angle', 'rack_dock_require_live_clearance',
            'rack_qr_face_on', 'rack_qr_require_expected', 'game_duration_s', 'pickup_order'):
    show(key)
problem = False
if (p.get('lifter_up_angle'), p.get('lifter_down_angle')) != (20, 160):
    print('[失败] 升降角不是 20/160，prepare_online.sh 会拒绝启动'); problem = True
if any(p.get(k, False) for k in ('sim_mode', 'use_sim_time', 'online_slam')):
    print('[失败] sim_mode/use_sim_time/online_slam 必须是 false'); problem = True
raise SystemExit(2 if problem else 0)
PY
rc=$?
if (( rc == 2 )); then fail=$((fail+1)); elif (( rc != 0 )); then bad "任务配置读不出来：$mission"; fi

# 7. ROS 域（BlueRoute 用 87；正式流程默认 0，开始和任务必须同一个值）
dom=$(grep -h "ROS_DOMAIN_ID" "$HOME/.bashrc" 2>/dev/null | tail -1)
echo "[信息] ~/.bashrc 里的 ROS_DOMAIN_ID：${dom:-没有设置（正式流程用默认 0）}；当前 shell：${ROS_DOMAIN_ID:-未设置}"

# 8. ESP32 回应（只发 STOP/PING/STATUS，不会动；串口被占用时跳过）
if [[ -c "$serial_dev" ]] && ! fuser "$serial_dev" >/dev/null 2>&1 && [[ -f "$repo/scripts/check_esp32_serial.py" ]]; then
  reply=$(timeout 8 python3 "$repo/scripts/check_esp32_serial.py" --device "$serial_dev" --seconds 2 2>&1)
  status_line=$(grep -m1 "^STATUS" <<< "$reply")
  if [[ -n "$status_line" ]]; then ok "ESP32 有回应：$status_line（第5个数是升降角，放下应约160）"
  else bad "ESP32 没有 STATUS 回应（查底盘电源/电池、USB 线）：$(head -c 200 <<< "$reply")"; fi
else
  echo "[跳过] ESP32 串口在用或不存在，跳过直连检查（用 live 模式查）"
fi

# 9. 相机（相机正被占用时跳过）
if pgrep -f camera_node >/dev/null; then
  echo "[跳过] 相机正被 camera_node 使用"
elif command -v cam >/dev/null; then
  if timeout 10 cam -l 2>/dev/null | grep -qi "imx\|camera"; then ok "libcamera 能看到相机"
  else bad "libcamera 看不到相机（查排线）"; fi
elif command -v rpicam-hello >/dev/null; then
  if timeout 10 rpicam-hello --list-cameras 2>&1 | grep -qi "imx"; then ok "能看到相机"
  else bad "看不到相机（查排线）"; fi
else
  echo "[跳过] 没有 cam/rpicam-hello 命令，相机用遥控扫码来验证"
fi

# 10a. 代码版本（用 git 管理以后，每轮结果能对上是哪一版代码）
if git -C "$repo" rev-parse HEAD >/dev/null 2>&1; then
  dirty=$(git -C "$repo" status --porcelain | grep -c . || true)
  echo "[信息] 代码版本 $(git -C "$repo" log -1 --format='%h %ci %s')"
  if (( dirty > 0 )); then note "树莓派上有 $dirty 个未提交改动（git pull 可能失败；改代码请在电脑上改再推送）"; fi
else
  echo "[信息] ~/JackandRos 还不是 git 仓库"
fi

# 10. 11-25 成功版本备份在不在
backup=$(ls -d /home/*/jar_backups/success_9v7bBH_20261125 2>/dev/null | head -1)
echo "[信息] 9v7bBH 成功版本备份：${backup:-树莓派上没找到}"

# 11. 最近几轮
echo
echo "===== 最近 3 轮自动任务 ====="
python3 "$here/runs_summary.py" "$runs" -n 3

echo
echo "===== 结果：$fail 项失败，$warn 项注意 ====="
exit $(( fail > 0 ))
