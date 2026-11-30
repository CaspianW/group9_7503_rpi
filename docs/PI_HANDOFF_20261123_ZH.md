# 树莓派部署：在线定位、避障和键盘遥控

本包供 Ubuntu 24.04 arm64、ROS 2 Jazzy 的树莓派使用。先解压到新目录，保留原工程和 `~/.config/jackandros`；不刷写 ESP32。现场仍须核对 v8 固件、雷达与相机驱动、串口、雷达外参、货架位置和升降端点。下述路径假设包解压为 `~/jar_pi_20261123`。

在线 SLAM 通过激光匹配更新 map→odom，降低累积轮式里程计漂移对地图定位的影响；它不改变原始 `/odom`，不能保证消除所有漂移。`jar_gazebo` 的里程计误差注入仅供仿真，真机不要启动。自动导航使用实时激光和代价地图避障；手动避障默认开启，可按下文单独关闭。

## 1. 构建

将 ZIP 复制到树莓派后，在树莓派终端执行（按实际 ZIP 路径替换第一行）：

```bash
mkdir -p ~/jar_pi_20261123
unzip /path/to/JackandRos_pi_20261123.zip -d ~/jar_pi_20261123
source /opt/ros/jazzy/setup.bash
source ~/jar_drivers_ws/install/setup.bash
cd ~/jar_pi_20261123/ros2_ws
colcon build --symlink-install --packages-ignore jar_gazebo
```

已有 ROS 和外部驱动时使用以上命令；缺依赖参见 `docs/DEPLOYMENT.md`，首次配置参见 `scripts/setup_pi.sh`。每个新终端均执行：

```bash
source /opt/ros/jazzy/setup.bash
source ~/jar_drivers_ws/install/setup.bash
source ~/jar_pi_20261123/ros2_ws/install/setup.bash
export ROS_DOMAIN_ID=0
```

## 2. 先检查底盘、雷达和相机

场地现场保持可急停，确认设备已连接且没有旧进程占用串口。以下外参仅适用于交接记录所述安装方式，先与实物核对：

```bash
ros2 launch jar_bringup bringup.launch.py \
  base_transport:=v8 lidar_dev:=/dev/oradar qr_identity_only:=true \
  self_filter_required:=true \
  self_filter_profile:="$HOME/.config/jackandros/self_filter_v8.yaml" \
  laser_x:=0.10819 laser_y:=-0.0049 laser_z:=0.094 laser_yaw:=1.5707963267948966
```

在另一终端查看 `ros2 topic echo /self_filter_status --once --qos-durability transient_local`，确认 profile 加载成功；核对 `/scan`、`/odom`、`/camera/image_raw` 和 `/qr_status` 持续更新。`/odom` 和 `/cmd_vel` 必须各只有一个发布者。若 profile 不适用，不要忽略错误；按 `docs/ONLINE_MISSION_ZH.md` 检查并选择几何过滤模式。

## 3. 在线建图与自动任务

先按照 `docs/ONLINE_MISSION_ZH.md` 核对起点、货架与卸货坐标，并保留完整行驶 bag。下面命令会启动自动搬运与升降初始化，只在现场准备好且起点与配置一致后运行：

```bash
ros2 launch jar_mission_control online_mission.launch.py start_at_known_pose:=true rviz:=true
```

若现场没有图形显示，使用 `rviz:=false`。默认坐标是配置假设，不能直接当作实测场地坐标。查看 `/map`、`/tf`、`/motion_status` 和 `/mission_state`，地图重影、定位跳变或传感器丢帧时停车排查。详细命令与录包见 `docs/ONLINE_MISSION_ZH.md`。

## 4. 键盘遥控

在树莓派图形桌面终端运行，或通过 Windows 远程桌面连接树莓派后在远程桌面终端运行。不要同时运行两个遥控窗口；手动接管会中断自动任务。以下端点针对记录中的 v8 A0–250 固件，实际设备先空载确认；若固件不同，替换为实测端点：

```bash
ros2 run jar_bringup remote_control --ros-args -p up_angle:=25 -p down_angle:=200 -p swap_lift_keys:=true
```

点击窗口，按住 W/S 前后、A/D 平移、Q/E 转向，松开停车；空格停车。按实机方向，F 升杆（A,25），R 降杆（A,200）。二维码由 bringup 的扫码节点提供，稳定识别后窗口显示内容。自动任务仍使用独立的升降配置，启动自动搬运前必须按实机方向重新核验。

手动避障默认开启。如果明确需要由现场操作员接管碰撞判断，可在另一个已 source 的终端关闭手动避障：

```bash
ros2 param set /motion_supervisor teleop_no_obstacle_check true
ros2 param get /motion_supervisor teleop_no_obstacle_check
```

关闭后小车不会因障碍物或地图碰撞检查停车，必须现场观察全车和盲区。急停、遥控断联、雷达/里程计超时等其他停车条件仍有效。要恢复：

```bash
ros2 param set /motion_supervisor teleop_no_obstacle_check false
```

重启 supervisor 后参数恢复默认开启避障。树莓派远程桌面配置参见 `docs/TEAM_DEPLOYMENT_ZH.md` 的 7.2.1；此方案让程序运行在 Pi 桌面上，电脑仅显示和发送键鼠输入。本次尚未在实际树莓派或无线网络验证。
