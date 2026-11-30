#!/usr/bin/env bash
set -eo pipefail
repo=$(cd -- "$(dirname -- "$0")" && pwd)
config="${JAR_PI_CONFIG:-$HOME/.config/jackandros/pi.yaml}"
mission_config="${JAR_MISSION_CONFIG:-$repo/config/mission_real_20261124.yaml}"
wait_for_start=true
map_arg=()
for arg in "$@"; do
  case "$arg" in
    mission_params:=*) mission_config=${arg#*:=} ;;
    wait_for_start_command:=true) wait_for_start=true ;;
    wait_for_start_command:=false) wait_for_start=false ;;
    map:=*) map_arg=("$arg") ;;
    -h|--help)
      echo 'Usage: bash start_mission.sh [mission_params:=PATH] [map:=PATH]'
      echo 'For prewarming: bash prepare_online.sh; after PREPARED: bash begin_online.sh or remote O'
      exit 0 ;;
    *) echo "[未启动] 不支持的参数：$arg。使用 --help 查看入口参数。" >&2; exit 2 ;;
  esac
done
source /opt/ros/jazzy/setup.bash
driver_setup="${JAR_DRIVERS_WORKSPACE:-$HOME/jar_drivers_ws}/install/setup.bash"
if [[ -f "$driver_setup" ]]; then source "$driver_setup"; fi
camera_setup="${JAR_CAMERA_WORKSPACE:-$HOME/camera_ws}/install/setup.bash"
if [[ -f "$camera_setup" ]]; then source "$camera_setup"; fi
if [[ -z "${JAR_CAMERA_WORKSPACE:-}" && -f "$HOME/jar_camera_ws/install/setup.bash" ]]; then
  source "$HOME/jar_camera_ws/install/setup.bash"
fi
source "$repo/ros2_ws/install/setup.bash"
source "$repo/scripts/camera_runtime.sh"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"
export ROS_AUTOMATIC_DISCOVERY_RANGE="${ROS_AUTOMATIC_DISCOVERY_RANGE:-SUBNET}"
settings=$(python3 - "$config" "$mission_config" <<'PY'
import math, sys, yaml
from pathlib import Path
config=Path(sys.argv[1]).expanduser().resolve()
def path(value):
    p=Path(value).expanduser()
    return str((p if p.is_absolute() else config.parent/p).resolve())
c=yaml.safe_load(config.read_text())
mount=yaml.safe_load(Path(path(c['mapping'])).read_text())
mission_path=Path(sys.argv[2]).expanduser().resolve()
mission=yaml.safe_load(mission_path.read_text())['mission_control']['ros__parameters']
if (mission['lifter_up_angle'],mission['lifter_down_angle'])!=(20,160):
    raise ValueError('Real mission requires A,20 up / A,160 down')
if any(mission.get(k,False) for k in ('sim_mode','use_sim_time','online_slam')):
    raise ValueError('Real prior-map mission requires sim_mode/use_sim_time/online_slam=false')
values=[]
for k in ('serial_dev', 'lidar_dev', 'camera'):
    values.append(path(c[k]))
if values[0]==values[1]:raise ValueError('ESP32 and lidar must use different devices')
Path(values[2]).read_text()
for k in ('laser_x', 'laser_y', 'laser_z', 'laser_yaw'):
    if not math.isfinite(mount[k]):raise ValueError('Invalid laser mount: '+k)
    values.append(f'{k}:={mount[k]}')
odom=path(c['odom_params']) if c.get('odom_params') else ''
if odom:yaml.safe_load(Path(odom).read_text())
values.append(odom)
for k in ('rack_leg_x','rack_leg_y','rack_leg_radius'):
    if not math.isfinite(mission[k]) or mission[k]<=0:raise ValueError('Invalid rack geometry: '+k)
    values.append(f'{k}:={mission[k]}')
values.extend([path(c.get('runs',str(Path.home()/'jar_runs'))),str(mission_path),str(config),path(c['mapping'])])
if any('\n' in v or '\r' in v for v in values):raise ValueError('Newline in configured path')
print('\n'.join(values))
PY
) || { echo '[未启动] 无法读取设备、任务或雷达安装配置' >&2; exit 1; }
mapfile -t args <<< "$settings"
if [[ ${#args[@]} -ne 15 ]]; then echo '[未启动] 配置输出不完整' >&2; exit 1; fi
runs=${args[11]}
mission_config=${args[12]}
mkdir -p "$runs"
exec 9>"$runs/session.lock"
flock -n 9 || { echo '[未启动] 已有机器人会话；预热后请运行 begin_online.sh 或按遥控 O' >&2; exit 1; }
echo "[准备中] 课程先验地图、AMCL 与导航；任务配置：$mission_config"
echo '[起点] 四架复位，小车空载放在配置的 START 起点及朝向。'
if [[ $wait_for_start == true ]]; then
  echo '[下一步] 等待 PREPARED 后，保留此终端，在另一终端运行 bash begin_online.sh，或按遥控 O。'
else
  echo '[自动开始] 初始化完成后等待真实 START 码，然后连续搬运 A/B/C/D 并扫描 END。'
fi
odom_arg=()
if [[ -n "${args[7]}" ]]; then odom_arg=("odom_params_file:=${args[7]}"); fi
chassis_arg=()
if [[ -n ${JAR_CHASSIS_BOUNDS_JSON:-} ]]; then
  chassis_arg=("chassis_bounds_json:=$JAR_CHASSIS_BOUNDS_JSON")
fi
# 上一轮异常退出常留下同名节点：lifecycle 查询会打到旧进程，表现为服务超时。
patterns='(bringup.launch.py|mission_node|/map_server|/amcl|controller_server|planner_server|behavior_server|bt_navigator|velocity_smoother|lifecycle_manager|v8_serial_bridge|oradar_scan|qr_scanner_node|camera_node|motion_supervisor)'
stale=$(pgrep -f "$patterns" || true)
if [[ -n "$stale" ]]; then
  echo "[清理] 发现上一轮残留的机器人进程，共 $(wc -w <<< "$stale") 个，先结束它们再启动"
  kill -TERM $stale 2>/dev/null || true
  sleep 3
  still=$(pgrep -f "$patterns" || true)
  if [[ -n "$still" ]]; then kill -KILL $still 2>/dev/null || true; sleep 1; fi
fi
# 上次异常退出留下的 DDS 共享内存会让新进程端口初始化失败、偶发丢包。
rm -f /dev/shm/fastrtps_* /dev/shm/sem.fastrtps_* 2>/dev/null || true
trace=$(mktemp -d "$runs/motion_trace_XXXXXX")
cp -- "$mission_config" "$trace/mission.yaml"
cp -- "${args[13]}" "$trace/pi_config.yaml"
cp -- "${args[14]}" "$trace/mapping.yaml"
cp -- "${args[2]}" "$trace/camera.yaml"
if [[ -n "${args[7]}" ]]; then cp -- "${args[7]}" "$trace/odometry.yaml"; fi
echo "[诊断] 本轮配置、日志、数据和报告保存到 $trace"
bringup=''
mission=''
recorder=''
cleanup() {
  trap '' INT TERM
  if [[ -n "$recorder" ]]; then kill -INT -- "-$recorder" 2>/dev/null || true; fi
  for pid in "$mission" "$bringup"; do
    [[ -z "$pid" ]] || kill -TERM -- "-$pid" 2>/dev/null || true
  done
  # Give ROS and rosbag time to stop and flush, then bound shutdown.
  for ((i=0; i<50; i++)); do
    alive=false
    for pid in "$mission" "$bringup" "$recorder"; do
      if [[ -n "$pid" ]] && kill -0 -- "-$pid" 2>/dev/null; then alive=true; fi
    done
    [[ $alive == true ]] || break
    sleep .1
  done
  for pid in "$mission" "$bringup" "$recorder"; do
    if [[ -n "$pid" ]]; then
      kill -KILL -- "-$pid" 2>/dev/null || true
      wait "$pid" 2>/dev/null || true
    fi
  done
}
trap cleanup EXIT
trap 'exit 130' INT TERM
setsid ros2 launch jar_bringup bringup.launch.py base_transport:=v8 \
  "serial_dev:=${args[0]}" "lidar_dev:=${args[1]}" camera:=true \
  "camera_params_file:=${args[2]}" qr_identity_only:=true \
  self_filter_mode:=geometry self_filter_required:=false dock_map_fallback:=true \
  "${chassis_arg[@]}" \
  "${args[8]}" "${args[9]}" "${args[10]}" \
  known_obstacles_only:=true nav_map_check:=false nav_scan_check:=false \
  "${args[3]}" "${args[4]}" "${args[5]}" "${args[6]}" "${odom_arg[@]}" > >(tee "$trace/bringup.log" 9>&- | awk '/QR code decoded:/ { print "[扫码成功] " substr($0, index($0, "QR code decoded:")+17); fflush() }' 9>&-) 2>&1 9>&- &
bringup=$!
setsid ros2 bag record -o "$trace/bag" --topics /mission_state /motion_source /motion_status /cmd_vel_nav /cmd_vel_smoothed /cmd_vel_dock /cmd_vel /odom /scan /scan_filtered /v8_status /lifter_state /global_costmap/costmap /local_costmap/costmap /tf /tf_static /payload_loaded /plan /qr_code /qr_end_enabled /known_obstacle_map >"$trace/recorder.log" 2>&1 9>&- &
recorder=$!
setsid ros2 launch jar_mission_control prior_mission.launch.py mission_params:="$trace/mission.yaml" \
  report_path:="$trace/mission_result.json" wait_for_start_command:="$wait_for_start" "${map_arg[@]}" > >(tee "$trace/mission.log" 9>&- | awk '/inflation radius .* is smaller than the (computed inscribed|circumscribed) radius/ {
    key=$0
    sub(/\[[0-9]+\.[0-9]+\]/, "", key)
    if (seen[key]++) next
}
{ print; fflush() }' 9>&-) 2>&1 9>&- &
mission=$!
status=0
finished=''
wait -n -p finished "$bringup" "$mission" "$recorder" || status=$?
if [[ $finished != "$mission" ]]; then
  echo '[未完成] 设备或记录器提前退出；请查看 bringup.log / recorder.log' >&2
  status=1
fi
if [[ $status -eq 0 ]]; then
  for pid in "$bringup" "$recorder"; do
    if ! kill -0 "$pid" 2>/dev/null; then
      echo '[未完成] 设备或记录器已退出，不能确认本轮完整记录' >&2
      status=1
    fi
  done
fi
if [[ $status -eq 0 ]]; then
  python3 - "$trace/mission_result.json" <<'PY' || status=1
import json,sys
from pathlib import Path
p=Path(sys.argv[1])
result=json.loads(p.read_text()) if p.exists() else {}
confirmed=any(e.get('state')=='QR_CONFIRMED' and e.get('code')=='END' for e in result.get('events',[]))
if not (result.get('success') is True and result.get('delivered')==['A','B','C','D'] and confirmed):
    print('[未完成] '+str(result.get('reason') or '缺少四架送达和真实 END 扫码记录'),file=sys.stderr)
    raise SystemExit(1)
print('[完成] A/B/C/D 已送达，真实 END 扫码确认；报告：'+str(p))
PY
fi
if [[ $status -ne 0 ]]; then
  echo "[结束] 搬运未完成（状态 $status）；日志：$trace"
else
  echo "[结束] 启动流程已退出。"
fi
exit "$status"
