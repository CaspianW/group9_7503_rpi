# 真实边界 SIL：把实车那一段放进回路

## 要解决的问题

仿真里 `Twist → 底盘 → 传感器数据` 由一个 Gazebo 插件整体替换，实车的问题几乎都发生在被替换掉的那一段：

```
Twist → 串口 → ESP32 固件 → 电机 → 编码器 → 串口 → v8_serial_bridge → /odom → TF
```

`sim_sil.launch.py` 保留 Gazebo 当物理世界（扫描、相机、碰撞仍然物理仿真），但把这一段换成**生产代码**：

```
/cmd_vel → v8_serial_bridge → 板级模型(pty) → /sil/actuated → Gazebo
                                  ↑                              │
                        STATUS/MOTOR 轮速                  /sil/plant_odom
                                  │                              │
                              /odom ←────────────────────────────┘
                                  ↓
                     motion_supervisor → odom→base_link TF
```

Gazebo **不再发布** `/odom` 和 `/tf`（见 `config/bridge_sil.yaml`），否则会把真值直接灌进 SLAM，又回到原来那个盲点。

## 与原来仿真底座的差别

| 项目 | `sim_field.launch.py` | `sim_sil.launch.py` |
|---|---|---|
| `/odom` 来源 | Gazebo `MecanumDrive` 插件 | 生产 `v8_serial_bridge` 积分固件回报的轮速 |
| `odom→base_link` | Gazebo `/tf` | `motion_supervisor`（`publish_odom_tf:=true`，实车同一条代码路径） |
| 轮速误差 | 无，odom≈真值 | 每轮比例、偏置、滑移、量化、噪声、传输延迟、采样保持 |
| 标定门控 | 不存在 | `calibrated_mask==15` 才发 `/odom`，否则整条 TF 树断裂 |
| 未标定启动 | 不可能 | 默认状态（`wipe_nvs:=true` 就是“刚刷完固件”） |
| 固件握手 | 不存在 | `STOP`/`OK,STOP`、`E,1`/`ERR,NOT_ENABLED`、150 ms 看门狗、升降联锁 |
| 串口 | 不存在 | 真 pty + 真 `serial.Serial(exclusive=True)` |
| 雷达 | Gazebo `gpu_lidar` | 可选：真 MS200 驱动接 pty 上的协议帧（`lidar:=driver`） |
| 评估真值 | Gazebo 位姿 | 仍是 Gazebo 位姿（`/sim_gt_pose`），但现在**只用于评估**，不进入闭环 |

## 启动

```bash
source /opt/ros/jazzy/setup.bash
cd ~/JackandRos_Slam-main/ros2_ws
colcon build --symlink-install --packages-select jar_gazebo jar_bringup jar_navigation
source install/setup.bash
export ROS_DOMAIN_ID=97 GZ_PARTITION=jar_sil
```

默认（理想雷达，未标定开局，和刚刷完固件一致）：

```bash
xvfb-run -a -s '-screen 0 1280x720x24' \
  ros2 launch jar_gazebo sim_sil.launch.py gui:=false rviz:=false wipe_nvs:=true
```

此时应当看到的现象：**`/v8_status` 里 `calibrated_mask=0`、`drive_ready=false`，`/odom` 一条都没有，`/tf` 里没有 `odom→base_link`**。这就是今天实车上那类“底盘不动、AMCL 不更新、Nav2 报无变换”的根因，现在它在仿真里可复现、可自动判定。

放开标定：

```bash
ros2 service call /sil/calibrate std_srvs/srv/Trigger
```

标定按轮序进行（每轮 `cal_seconds`），完成后写 NVS（`~/.config/jackandros/sil/nvs.json`）。之后 `/odom` 出现，`motion_supervisor` 开始发 TF。

带计量误差运行：

```bash
ros2 launch jar_gazebo sim_sil.launch.py gui:=false \
  slip:=0.03 wheel_scale_spread:=0.06 quantum:=0.002 lag_tau:=0.06 latency:=0.02
```

* `slip`：轮子转得比车走得快，odom 系统性多报里程（比例 `1/(1-slip)`）；
* `wheel_scale_spread`：四个轮子比例不一致，纯直行也会产生 yaw 漂移（桥接只有一个统一比例，修不掉）；
* `quantum`：编码器速度量化；
* `lag_tau`：执行器一阶滞后（Gazebo 默认是瞬间响应）；
* `latency`：采样到 STATUS 出线的传输延迟。

带真雷达驱动：

```bash
# 需要 oradar_lidar 已安装
ros2 launch jar_gazebo sim_sil.launch.py gui:=false lidar:=driver
```

## 故障注入

```bash
# 模拟整块板子失联（UART 不再回帧）
ros2 topic pub --once /sil/fault std_msgs/msg/String "{data: 'drop'}"
ros2 topic pub --once /sil/fault std_msgs/msg/String "{data: 'undrop'}"
# 电机故障：驱动拒绝使能
ros2 topic pub --once /sil/fault std_msgs/msg/String "{data: 'motor_fault'}"
# 模拟一次完整重刷（NVS 里的标定丢失）
ros2 service call /sil/wipe_nvs std_srvs/srv/Trigger
```

## 自动验收

```bash
xvfb-run -a -s '-screen 0 1280x720x24' \
  python3 scripts/validate_sil_boundary.py --output runs/sil_boundary
```

脚本自己拉起整套栈并检查：未标定门控、标定后 `/odom` 释放、TF 由 supervisor 提供、直行时 odom 与真值的比例误差、纯平移的 yaw 泄漏、断链后 odom 停止与 `sensor_timeout`、恢复后 odom 回来。结果写 `report.json`。

判读要点：`scale_ratio` 应接近 `1/(1-slip)`；`odom_yaw_deg` 与 `truth_yaw_deg` 的差应明显非零（说明轮速不一致真的进了里程计）；`gated_odom` 必须为 true。

## 2026-11-24 首次实测（VMware + Gazebo，未接实车）

同一份源码在虚拟机里跑 `sim_sil.launch.py`（`wipe_nvs:=true`），复现了两类实车现象：

1. **未标定 → 整条底部位姿链消失**：`/v8_status` 为 `calibrated_mask=0, drive_ready=false`，
   4 秒内 `/odom` 0 条、`odom→base_link` 不存在、`/motion_status=sensor_timeout`；
   调用 `/sil/calibrate` 后 `mask=15`，4 秒内 `/odom` 65 条、TF 出现。
   这正是 Gazebo 原底座不可能出现的现象，因为插件无条件发布里程计。
2. **频繁 `obstacle` 停止**：自车滤波未加载时，前进 20 秒 410 个控制周期里
   `ready=202 / obstacle=198`，原地旋转 `ready=47 / obstacle=353`；加载一份安装位不匹配的
   profile 后两段都变成 `obstacle≈100%`。

根因可从扫描直接读出：原始与滤波后扫描的最近回波都在 **0.071 m、约 -45°**（换算到车体系
约 `x=0.158 m`），而几何自车过滤框只有 `CHASSIS_HALF_X=0.1425`、`CHASSIS_HALF_Y=0.128`
（`jar_navigation/safety.py`），CAD 碰撞盒本身已到 `x=0.1465 m`。也就是说**外廓超出过滤框的
那几个厘米没有被当成自车**，落进 `swept_collision` 的扫掠车体里，于是每个控制周期都判 `obstacle`。
这不是“profile 没加载”一件事，而是框尺寸与真实外廓不一致，加载 profile 也补不上。

VM 里 Gazebo 的实时率只有 0.03–0.4（软件渲染 + 4 vCPU），所以位移量不能用来评价尺度误差；
`/motion_status` 由墙钟定时器发布，其比例统计仍然有效。

## 仍然不覆盖的

这个 SIL 让**代码边界**真实了，但没有让**电气和机械**真实：

* 执行的是板级协议模型，不是 ESP32 机器码；刷机、分区、NVS 掉电时序未覆盖；
* CP2102/USB 电气、地环、掉压、上电时序未覆盖；
* 电机电流、堵转、轮子打滑的物理过程用参数近似，不是接触力学；
* 升降限位仍是软件估计（与实车一致，这不改变“没有机械到位传感器”的事实）；
* 相机与二维码仍是渲染画面，光学/曝光/反光问题要到实车验证；
* 雷达在 `lidar:=gz` 时是理想射线，`lidar:=driver` 只让驱动和协议真实，不改变射线本身。

这些仍在 `docs/RELEASE_ACCEPTANCE_20261124.md` 的“发布前必须完成”里，不能被本 SIL 替代。
