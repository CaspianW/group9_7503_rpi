# v8 实车里程计比例标定

适用于此前部署的树莓派 `~/jar_pi_20261123`，v8 A0–250 固件、921600 串口。保留 ESP32 固件及已有四轮标定。脚本通过 `/cmd_vel_teleop` 和 `/teleop_active` 控制现有 `motion_supervisor`，不会关闭避障，不控制升降，不使用 SLAM 位姿作为标定真值。

## 更新和启动

将标定补丁 ZIP 解压覆盖到工程根目录；更新前保留同名文件备份。停止旧底盘与遥控程序后构建：

```bash
source /opt/ros/jazzy/setup.bash
cd ~/jar_pi_20261123/ros2_ws
colcon build --symlink-install --packages-select jar_bringup
source install/setup.bash
```

使用原有 bringup 命令重启底盘和雷达（保留现场串口、外参和遮挡参数）。标定需要 `/odom` 和 `/motion_status` 连续更新、保护状态 `ready`，不需要启动自动任务、SLAM 或相机。关闭其他遥控和自动任务。空载，在平地上留出至少一米的行程和全车转动空间，升降台实际处于下降端点 200°（25° 为上升）。脚本不自动解除急停或机械联锁。

如果沿用本次交接现场参数，启动示例为：

```bash
source /opt/ros/jazzy/setup.bash
source ~/jar_drivers_ws/install/setup.bash
source ~/jar_pi_20261123/ros2_ws/install/setup.bash
ros2 launch jar_bringup bringup.launch.py \
  base_transport:=v8 camera:=false qr_scanner:=false \
  lidar_dev:=/dev/serial/by-id/usb-1a86_USB_Single_Serial_5AE2007959-if00 \
  self_filter_required:=true \
  self_filter_profile:="$HOME/.config/jackandros/self_filter_v8.yaml" \
  laser_x:=0.10819 laser_y:=-0.0049 laser_z:=0.094 laser_yaw:=1.5707963267948966
```

上例雷达设备路径、遮挡文件和外参须与现场一致；文件不存在或保护拒绝运动时，检查 `/motion_status`，不要通过关闭保护掩盖问题。首次系数默认全为 1。重启时只有显式加载候选或最终 YAML 才会恢复标定系数。

另开终端：

```bash
source /opt/ros/jazzy/setup.bash
source ~/jar_pi_20261123/ros2_ws/install/setup.bash
export ROS_DOMAIN_ID=0
python3 ~/jar_pi_20261123/scripts/calibrate_odometry.py
```

两个终端须在相同 ROS domain（默认 0）。脚本启动只请求停车；每轮输入 `go` 才移动。Ctrl+C 停车并退出。进程退出后保持手动接管，避免自动任务恢复运动。

## 交互命令与测量

| 命令 | 行为 |
| --- | --- |
| `yaw` / `yaw -` | 逆时针 / 顺时针旋转 180° |
| `x` / `x -` | 前进 / 后退 1 m |
| `y` / `y -` | 向车体左侧 / 右侧横移 1 m |
| `set x 0.95` | 修改前进里程计比例；用 `y`、`yaw` 修改另外两项 |
| `show` | 从运行中的桥接读取当前三项系数 |
| `final` | 三个方向均有当前系数下确认通过的实测后，保存最终结果 |
| `quit` | 停车退出 |

建议先调旋转，再调前进、横移。标记车体中心、初始朝向及测量轴；以相同参考点量终点沿初始前进/横移轴的位移，不能把弯曲路程当作直线位移。旋转要量实际扫过的角度，保留超过 180° 的过转量。测量值按本轮指定方向输入**正数**，平移单位 m、旋转单位度。负向动作也是如此。

每轮停车后显示初始车体系下的前进、横移和累计转角；输入实测值后显示建议系数，不自动采用。例如 `x` 实测 0.9 m，停车后里程计为 1.0 m，旧系数为 1.0，则建议 `set x 0.9`。修改后再次运行 `x`，直到效果满意，再回答 `yes`。最后三项系数固定后，重新各做一轮 `yaw`、`x`、`y` 并确认，然后输入 `final`。推荐另做反向复测；前后/左右/正反转差异很大时，一个比例系数不够，应检查轮子、接触和打滑。

计算定义：

```text
修正车体速度 = 原始轮速解算车体速度 × 对应系数
建议新系数 = 本轮旧系数 × 实测量 / 停车后的本轮里程计量
```

三个系数在积分前分别作用于 vx、vy、wz，同时修正 `/odom` 的位姿和速度。它们不修改电机命令、不重置里程计原点，也不追溯修正既有轨迹。桥接拒绝非有限值、范围外值（允许 0.2–5.0）以及运动中调参。调好后重启底盘；原来用错误尺度建立的地图可能需要重新建图。

## 保存和后续使用

每次启动生成独立目录：`~/.config/jackandros/odom_calibration/年月日_时分秒_微秒/`。

- 每轮 UUID 命名的 JSON：动作、方向、系数、起点、停车后里程计位移、耗时、保护状态、实测量、建议系数与确认状态。中断轮次保存 `aborted`。
- `candidate.yaml`：每次 `set` 后保存的当前候选值。
- `final.json`：你确认的三个实测结果和最终系数。
- `final.yaml`：可供 v8 桥接直接加载的 ROS 参数文件。

后续在原来的 bringup 命令末尾追加（替换为真实输出目录）：

```bash
odom_params_file:="$HOME/.config/jackandros/odom_calibration/实际目录/final.yaml"
```

中途退出后可用 `candidate.yaml` 恢复参数，但新会话需要重新实测三个动作才能输出最终结果。脚本不会将未测量或未确认的候选值当作最终结果。已经保存的 final 文件是当时确认的快照；后续修改系数后需重新验证并再次 `final`。

这三项标定修正系统性比例误差，不能消除地面打滑、左右不一致或随时间变化的漂移。实车“准确到 1 m / 180°”的结论必须来自你的尺量/角度测量；单元测试和模拟反馈不等于实车验证。
