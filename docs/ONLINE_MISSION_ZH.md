# 2026-11-19 真机接手：持续建图搬运候选版

本版目标是复用现有四货架搬运状态机，在搬运过程中持续运行 SLAM，由 SLAM 提供地图与定位。当前交付是经过离线 ROS 验证的候选版，未完成真机搬运验收。

## 现场记录给出的结论

- 原现场已经运行 `slam_toolbox` 的在线异步建图。仅换成“在线”不能解释或消除漂移。
- `slam.log` 有 **131** 条扫描束数不匹配记录。停车后 MCAP 的 111 帧原始扫描有 **449–455 束**，角度起点和步长每帧变化，`angle_max` 与最后一束的索引约差一束。SLAM 对同一雷达缓存初始几何，这是一个需要修复的输入兼容问题。
- 自车遮挡文件已经保存并加载，包含 42 个角度区间。不能把这次故障笼统归为“没有标定”。实际雷达外参为 `(0.10819, -0.0049, 0.094, π/2)`，与源码默认值不同。
- 保存地图为 249×225 像素，分辨率 2 cm；墙线有明显重影。MCAP 只有停车后 11.014 秒，所有速度命令为零，里程计和原有 map→odom 在该片段内不变，没有建图行驶过程，也没有相机图像。它不能支持完整的漂移归因或相机内参标定。
- 最终部署对话记录了：部分约定目标落入未知区域或地图外；改用理想地图后四条路线仍未规划通过；相机内参未得到有效结果。材料不含那轮规划器的具体错误日志，不能把某一种猜测当作已证实根因。

## 本次实现

数据链为 `/scan → 自车过滤 → /scan_filtered → SLAM适配 → /scan_slam → SLAM → /map、/pose、map→odom`。

`/scan_slam` 固定为 450 个角度格，按实际角度归格，同格取较近有效回波。缺失、遮挡和无效回波保持 NaN，不插值补墙、不把盲区填成空地。原始和避障输入保留。归格后的 `time_increment=0`，因为驱动已重排扫描，无法据此恢复真实逐束时序；这不是运动去畸变算法。

`online_mission.launch.py` 启动 SLAM、Nav2 规划控制器和原有搬运任务，不启动 AMCL 和 map_server。启动文件各自隔离参数作用域，避免同名 `params_file` 将 SLAM 配置传给 Nav2。SLAM 的 `/pose` 使用 volatile QoS，与实际发布端匹配。

SLAM 由独立 lifecycle manager 启动，避免在冷启动时漏过激活事件。任务先用 SLAM 对齐并发布货架层，再等待导航激活，避免互相等待。在线任务栅格采用 5 cm，减少 450 束雷达在场地距离上形成的细栅格空洞；并不代表定位达到 5 cm 精度。START 后先做 ±0.35 rad 的有界原地扫描，正常避障保持启用，再等待带新时间戳的地图。

必须把车放在任务配置的已知起点与朝向。系统用当时实测 SLAM 位姿，将全部货架、卸货位和 END 目标从场地坐标转换到地图坐标。不能把任意停车位声明为已知起点；这不是自动识别场地坐标。

目标尚未被扫描到时，任务在已观测到且有净空的连通区域选择接近点，更新地图后继续，最多 12 次；不允许规划穿越未知区域。无可推进通道时明确报告 `ONLINE_MAP_BLOCKED`。狭窄通道、初始盲区或不完整边界可能使它拒绝推进，必须实测，不能保证从任意位置完成自主探索。

接近点筛选检查圆形内侧净空，不能代替完整车体检查。候选点始终交给 Nav2，使用实际空载/载货多边形、方向、障碍层和运动监督决定是否能行驶；不会把筛选得到的直线直接作为速度指令。

已知货架表面的回波只从建图输入排除，避免移动货架写入永久地图。初始遮罩使用已知起点与第一帧里程计对齐，后续随任务中的货架位置更新。实时避障仍保留货架回波；遮挡后的墙要从其他视角实际扫描。此功能依赖货架实际摆位与配置一致，摆位偏差、移动人群与里程计误差仍需现场验证。

在线任务默认使用激光对接。相机读取 START、货架和 END 的身份并保存扫码证据，`/qr_status` 显示 `READY_IDENTITY_ONLY`。这个模式不需要 CameraInfo 或棋盘标定。扫码确认货架后，程序用 `/scan_filtered` 与激光安装外参拟合货架中心线。至少三个货架腿必须在三帧新鲜扫描中匹配配置尺寸且结果一致，然后用短距离里程计控制车体对接。回波不足、几何歧义或里程计未到达端点时，任务会报告具体原因并停止在抬升前。

现场先测量激光平面处的腿间距与腿半径，并确认工况下能稳定看到至少三条腿。现配置基于 114 × 306 mm 腿中心间距和 8 mm 半径。需要从货架前方记录一段扫描，验证 `RACK_LIDAR_POSE` 与尺量一致，再启用搬运。若要沿用有内参的相机测距，启动时用 `qr_identity_only:=false` 和 `rack_docking_source:=camera`。

启动等待每秒报告 `BOOT_WAIT`，真机在线入口的启动时限为 20 秒。导航、扫码和升降各有超时，失败保存到 `~/mission_result.json`。

默认卸货门槛依据新鲜 SLAM 匹配协方差。仿真启用 `online_drop_wall_localization` 后，Nav2 把小车带到距卸货位约 7 cm 的交接范围。激光实测东墙与相邻南墙或北墙，求出放货时的位置和朝向。两次独立扫描都需与目标相差不超过 25 mm 和 0.08 rad，且彼此一致。真机启用前须核对激光外参、场地墙长 `drop_wall_offset`、场地墙宽 `online_drop_field_width_m` 和卸货位坐标，并静态验证满载时能够看到两面墙。

仿真冷启动入口允许 600 秒；上述 20 秒限时用于真机。相机最终步骤见 [Camera Module 3 标定方案](CAMERA_MODULE3_CALIBRATION_ZH.md)。

四个货架均可双侧扫码。当前场地配置中 B、D 从反侧进入，A、C 沿用原进场方向，扫码距离保持 0.46 m。四个仿真模型均在两面贴同码标签。START 柱位于俯视图中绿色起点区的右上角 (0.60, 1.40)，码面朝左下。仿真车从绿色区内的 (0.29, 1.09) 面向柱子启动。END 的扫码停车点为 (1.90, 1.40, 45°)，面向 (2.20, 1.70) 处的 END 柱。

绕行配置使小车先导航到起点柱西侧的 (0.31, 1.66)，再前往货架。A 的扫码等待点向左偏置 8 cm，驶近后用激光重新对准货架中心线。该配置经过仿真验证。真机按实测场地坐标启用 `use_start_exit_pose` 并设置 `start_exit_pose`，移动仍由 Nav2 和实时避障检查。

卸货先使用外排南、北两位，再使用内排南、北两位。外排中心 x 为 2.67 m，内排为 2.32 m，均比上一版向西移 5 cm。内排北位 y 为 1.29 m，为 END 柱旁的载货横移留出净空。

仿真启用 `online_drop_stage_in_aisle`：载货时先到中间通道转到卸货朝向，再保持朝向，用当前地图位姿闭环低速入位。整个过程使用原有激光与代价地图避障。最后继续用两面墙的实测回波复核放货位置。

Nav2 在行动中持续重算路径。在线任务若超时或报告到达后复核仍超差，会停车、结束旧目标，等待一份更新后的 SLAM 地图，从当前位姿再规划一次。若卸货入位段走不到，也只允许返回中间通道重新规划一次。地图过期或仍无法完成时任务停车，载货时保持举升。

## 部署步骤

把交付 ZIP 解压到树莓派的**新目录**，保留现场原目录和 `~/.config/jackandros`。不需要为本次软件改造重刷 ESP32。

```bash
cd ~/JackandRos_Slam-online-20261120
source /opt/ros/jazzy/setup.bash
source ~/jar_drivers_ws/install/setup.bash
cd ros2_ws
colcon build --symlink-install --packages-select jar_navigation jar_mission_control jar_qr_scanner jar_bringup
source install/setup.bash
```

每个终端都 source 上述 ROS、驱动和这个新工作区。不要同时运行旧 SLAM、AMCL、map_server、旧任务节点或占用串口的测试程序。

**终端 1：先开始记录，再进行本轮操作。**

```bash
RUN="$HOME/jar_runs/online_$(date +%Y%m%d_%H%M%S)"
mkdir -p "$RUN"
ros2 bag record -s mcap -o "$RUN/bag" \
  /scan /scan_filtered /scan_slam /odom /tf /tf_static /pose /map \
  /cmd_vel /cmd_vel_nav /cmd_vel_smoothed /motion_source /motion_status \
  /self_filter_status /mission_state /qr_observation /qr_status /camera/camera_info \
  /lifter_command /lifter_state /lifter_feedback_verified /payload_loaded /slam_rack_masks
```

记录任务从开始到结束，不能再用停车后的片段替代全过程。二维码照片仍保存在 `~/qr_captures`；如需相机标定，另外采集标定板多视角图像，不能从本次不含图像的 MCAP 恢复内参。

**终端 2：底盘、雷达和相机。** 以下外参来自本次交接包，只有安装位置未变时才使用：

```bash
ros2 launch jar_bringup bringup.launch.py \
  base_transport:=v8 lidar_dev:=/dev/oradar qr_identity_only:=true \
  self_filter_required:=true \
  self_filter_profile:="$HOME/.config/jackandros/self_filter_v8.yaml" \
  laser_x:=0.10819 laser_y:=-0.0049 laser_z:=0.094 laser_yaw:=1.5707963267948966
```

先检查 `/self_filter_status` 为 `loaded=true`。包内 `deployment_evidence/game.self_filter.yaml` 是交接保存的副本，使用前须核对外参及当前安装状态。相机配置保持 1280×720，确认 `/qr_status` 出现 `READY_IDENTITY_ONLY`。若选用旧的相机测距模式，可通过 `camera_params_file` 中的 `camera_info_url` 加载实测标定。

内部走线经常变化时，可以启动纯几何模式。先核对底盘在激光平面上的实际边界和雷达外参，再用以下命令：

```bash
ros2 launch jar_bringup bringup.launch.py \
  base_transport:=v8 lidar_dev:=/dev/oradar qr_identity_only:=true \
  self_filter_mode:=geometry self_filter_required:=false \
  laser_x:=0.10819 laser_y:=-0.0049 laser_z:=0.094 laser_yaw:=1.5707963267948966
```

几何模式屏蔽落在 285 × 256 mm 底盘轮廓内的回波。载货时额外屏蔽随车移动的四条货架腿周围的小范围，保留腿间和车外其他区域的回波。被屏蔽的射线保持未知。检查 `/self_filter_status` 中 `mode=geometry`，其 `loaded=false` 表示没有读取角度配置文件。静止时对照 `/scan` 与 `/scan_filtered`，在车前和侧边轮廓外放置可见障碍，确认输出保留这些回波。起点二维码柱仍是场地障碍。伸出底盘边界的线束要固定在轮廓内，雷达被线束遮住的视野仍需要从其他角度补扫。

**终端 3：持续建图与搬运。** 这个命令会运行原有自动任务及升降初始化，因此应在现场准备好后执行。默认场地起点是 `(0.26, 1.06, 45°)`，并要求货架按任务配置摆放：

```bash
ros2 launch jar_mission_control online_mission.launch.py \
  start_at_known_pose:=true rviz:=true
```

自定义坐标用 `mission_params:=/绝对路径/mission_params.yaml`，应基于包内完整配置修改。新入口只支持 full 雷达模式与直接卸货流程。v8 升降端点为上升 25、下降 200，反馈仍然是固件估计，不等于实测机械到位。

**观察状态和保存：**

```bash
ros2 topic echo /mission_state --qos-durability transient_local
ros2 topic echo /qr_status --qos-durability transient_local
ros2 run nav2_map_server map_saver_cli -f "$HOME/jar_runs/online_latest"
```

RViz 默认使用 `online_mission.rviz`：红色 `/scan`、黄色 `/scan_filtered`、青色 `/scan_slam`，同时显示 `/map`、全局/局部代价地图、全局/局部路径、车体足迹、方向与 SLAM 位姿。扫描用 Best Effort QoS。固定坐标系是 `map`；灰色表示没有实际观测到，不填入理想墙线。任务结束后停止录包，再复制 `mission_result.json` 和 `qr_captures` 到本轮记录目录。

## 复现 Gazebo + RViz 并排录制

仅在仿真电脑执行，先构建 `jar_gazebo` 及上文四个包并 source install/setup.bash：

```bash
sudo apt install xvfb ffmpeg ros-jazzy-rmw-cyclonedds-cpp
python3 scripts/record_online_mission.py --output "$HOME/jar_runs/online_video_new"
```

输出目录必须不存在。脚本录制 Gazebo 相机和 RViz 窗口。画面 2240×720，按 ROS 时间 1 倍速、10 fps，标注 SIMULATION。中央显示任务、扫码、升降、搬运数量、地图更新计数、有效激光束数和数据年龄。`recording.json` 保存缺帧与覆盖范围，`mission_result.json` 保存任务事件，`physical_result.json` 独立核验货架最终位置与放货状态。仿真用 Gazebo 真值核验任务和货架挂接，定位与导航使用雷达、里程计和实时地图。

仿真车载相机采用 Camera Module 3 普通视角 IMX708 的全视场名义针孔模型，输出 1280×720、10 Hz。`/camera/camera_info` 发布 `fx=fy=940.476`、`cx=639.5`、`cy=359.5`，光学坐标系为 `camera_optical_frame`。本模型假设 `D=0`，真实传感器的裁剪、焦点和镜头畸变仍待实测。[SDFormat 相机内参定义](https://sdformat.org/spec/1.11/sensor/) · [相机参数来源](CAMERA_MODULE3_CALIBRATION_ZH.md)

该 VMware 环境采用 Xvfb 上的 OpenGL 渲染；EGL 无显示渲染曾产生空白车载相机和全无穷激光。多轮 Fast DDS 启动还出现节点发现/初始化异常，录制环境改用独立 ROS 域 85 和 Cyclone DDS，后者实测录像源最大帧间隔约 0.1 s。不要将这个中间件选择当作真机已验收。

### 复现里程计漂移

```bash
RUN="$HOME/jar_runs/online_video_drift"
python3 scripts/record_online_mission.py --output "$RUN" \
  --geometry-self-filter --odom-drift \
  --odom-linear-scale 1.012 --odom-yaw-bias-rad-per-m 0.018
python3 scripts/analyze_sim_drift.py "$RUN"
```

实验使每段里程计位移放大 1.2%，每走 1 m 累加约 1.03° 航向偏差。`/odom` 和 `odom→base_link` 同时使用该偏差。SLAM 在线更新 `map→odom`，Nav2 用该变换和实时地图导航。对比脚本在首个共同样本上分别对齐原点和航向，再用每次记录时最新的 Gazebo 真值统计带偏差里程计与 SLAM 位姿的误差。定位和导航不读 Gazebo 真值。该场景覆盖系统性偏差，未模拟瞬间打滑或转弯时轮地接触变化。

首轮试验完成了 A、B、C。C 放下后，车后角的避障余量与代价地图中的架脚栅格重叠，导致去 D 的导航及重试均被拦停。根据当时保存的两份代价地图，将车向前平移 4 cm 后，同一条速度指令能通过原有碰撞检查。因此仿真配置把卸货后沿原朝向退出的距离从 34 cm 加到 38 cm。真机部署前需要实测卸货位到通道另一侧的净空。

### 多随机种子压力测试

在已构建并载入 ROS 工作区的 Ubuntu 仿真电脑上运行。图像汇总脚本需要 Pillow 10.1 或更高版本。

```bash
RUN="$HOME/jar_runs/drift_campaign"
python3 scripts/run_drift_campaign.py --output "$RUN" --jobs 3
python3 scripts/report_drift_campaign.py "$RUN"
```

基线使用 +1.2% 速度比例误差和 +1.03°/m 航向偏差。中档以 ±4% 和 ±3°/m 为中心，随机项上限分别为 1 个百分点与 1°/m。强档以 ±8% 和 ±5°/m 为中心，随机项上限为 1.5 个百分点与 0.75°/m。每隔 0.5 m 采样一对偏差并线性过渡，种子 11、37、73 的方向组合记录在 `plan.json`。种子固定漂移曲线，ROS 和 Gazebo 的调度仍会影响行驶轨迹。批测降低取证俯拍相机的帧率，任务仍使用原来的车载相机、激光和避障设置。

仿真保留任务结果、物理验收、速度和位姿时序、地图快照及故障日志。地图使用第一份共同位姿样本对齐 Gazebo 坐标一次，之后保持变换固定。对场地内墙去掉角点后取 180 个间隔 5 cm 的参考点，计算到最近占用栅格中心的距离。墙线 RMS 统计 25 cm 内有回波支持的采样点，同时报告落在 10 cm 与 25 cm 内的覆盖率。地图本身采用 5 cm 栅格，墙线指标包含栅格化误差。

本轮基线完成四架。中档种子 37 在 140.2 仿真秒完成四架，种子 11、73 未通过 A 的挂接检查。强档三轮均停在 A 的最后对接。种子 37 的中档全程位置均方根误差从 23.85 cm 降至 1.72 cm，航向从 23.39° 降至 1.12°。所有轮次结束时的墙线 RMS 为 2.19–2.44 cm，10 cm 覆盖率为 100%。五次提前停止时，小车只走了约 1.2–1.35 m。它们的末图只反映 A 对接前的建图效果。基线首次启动未收到仿真时钟，使用新的 ROS 和 Gazebo 隔离域重跑，首次日志也一并保存。

### 实时感知闭环对接

仿真配置启用 `rack_lidar_closed_loop`。Nav2 根据在线 SLAM 地图到达扫码位，相机确认当前货架身份。随后初始定位使用连续三帧的架腿几何，至少匹配三腿。开始跟踪后，每帧用新鲜激光更新货架相对于底盘的位置。局部遮挡时，可用与上一帧中心唯一吻合的横向架腿对继续更新。横移、转向和入架速度均根据当前测量计算。

横移被代价地图拦截且前方距离充足时，尝试保持货架朝向低速前进，避开车侧障碍后再横移。前移距离由架腿测量限制，所有动作继续经过扫掠碰撞检查。到位后停车，连续三帧均满足纵向 8 mm、横向 9 mm 和航向 0.045 rad 的门槛才允许抬升。跟踪丢失、无法安全到位或超时都会停止在抬升前。多码入镜时，二维码识别器按任务正在确认的目标筛选。如果常规解码没有目标码，会用局部阈值增强图像再试。仿真挂接前等待升降接触角误差进入 1° 以内，以匹配模拟器挂接高度窗口。实车入口可显式启用架腿闭环，先以实车雷达静态验证从扫码位到抬升位的可见性。

重试横移按剩余距离限速，限制预测的车体扫掠范围。两次转头仍未读到目标码时，可用已匹配的架腿选择一次稍远的取景位重新扫码。只有读到目标码才开始对接和抬升。

从中间通道入位的卸货场景允许最多两次墙面复测和修正，每次平移最多 8 cm。初次偏差在 10–14 cm 时，先以两次独立墙面测量确认一致。最终放货仍要求两次独立测量通过 25 mm 和 0.08 rad 门槛。

仅重跑原强档三组种子：

```bash
RUN="$HOME/jar_runs/drift_closed_loop_strong"
python3 scripts/run_drift_campaign.py --output "$RUN" --jobs 3 \
  --case strong_11 --case strong_37 --case strong_73
python3 scripts/report_drift_campaign.py "$RUN"
```

沿用强档 ±8% 速度比例漂移及 ±5°/m 航向漂移，并保留各随机扰动。改动前种子 11、37、73 均停在 A。迭代中取三组最后一次通过完整物理验收的记录，分别用时 121.4、142.0、116.9 仿真秒。三轮均完成 A/B/C/D 和 END，无墙面接触。种子 37 的通过记录实际触发了先前移、再限速横移的重试。各轮用于验证对应修正，证据包保留不同迭代的结果和失败日志。仿真试验覆盖设定的传感器漂移，实车稳定性仍待验证。

## 已验证与未验证

离线验证在本机 Ubuntu 24.04 / ROS 2 Jazzy 虚拟机的新目录进行，使用独立 `ROS_DOMAIN_ID=83` 和本机通信，没有连接或驱动实车。

- 5 个 ROS 包构建成功，198 项回归测试通过。覆盖了在线导航超时取消、新地图重试、到位偏差闭环修正、入位受阻的有限重试、自车轮廓边界和里程计漂移注入。
- 几何模式在真机停车包的 111 帧原始激光上屏蔽了 8,067 个底盘内有效回波，保留 32,210 个底盘外有效回波。此结果对应包内既有的雷达外参和空载停车状态。
- 先前未注入误差的中间通道版从 START 到 END 用时 124.3 仿真秒，连续录像 129.1 秒。四架都落在蓝区，最小载货墙距为 12.7 cm。
- 几何屏蔽与漂移同时启用的最终复跑用时 129.4 仿真秒，四架都落在蓝区，END 确认一次，未记录墙面接触或运输落地。A/B/C/D 载货墙距最小值依次为 19.7、12.7、34.7、42.7 cm，均通过 11 cm 仿真验收门槛。134.6 秒并排录像覆盖 START 到 DONE。`deployment_evidence/simulation/physical_result.json` 保存验收结果。
- 650 个仿真记录样本的平面位置均方根误差从带偏差里程计的 7.86 cm 降至 SLAM 位姿的 2.05 cm，航向均方根误差从 7.55° 降至 1.10°。对比报告见 `deployment_evidence/simulation/odom_drift_metrics.json`。
- 真实停车包回放：107 帧全部输出固定 450 束、单一角度几何；束数不匹配为 0；实际收到 13 次地图与 39 次 SLAM 位姿更新。不是只做文本/语法检查。
- 完整启动链回放：Nav2 的规划、控制、行为、平滑及 BT 节点均成功激活；任务到达 `FIELD_ALIGNED → WAIT_START`，运行图中没有 AMCL 和 map_server。这次启动测试用模拟的 25° 升降反馈，不代表实车升降或后续搬运成功；测试未发送 START。
- 最终 5 cm 配置的启动回放：105 帧固定 450 束、12 次地图、39 次位姿更新，地图 74×68；没有束数错误。初版 2 cm 回放的 107/13/39 记录作为历史对照保留。
- 同一回放末帧的 x/y 协方差约 0.0042/0.0040 m²，对应轴向标准差约 6.5/6.3 cm，高于现有卸货阈值 3 cm。不能据此通过精准卸货验收，也不能称为实测位置误差。
- 原完整行驶 bag 缺失，无法复现整段漂移或恢复一张可信的完整原地图。新模式的连续扫描处理负载、运动畸变、轮式里程计比例与转弯误差、实际货架遮罩和搬运成功率尚未验证。

下一次现场先确认固定扫描几何、移动后地图墙线质量，以及 Nav2 目标是否可达。再实测货架码能否稳定识别、三条货架腿能否稳定观测、对接误差是否符合要求。通过单货架取放后，再验证四货架与 180 秒约束。失败时保留全过程 bag 和具体错误。

实现依据：[Nav2 Jazzy 边建图边导航](https://docs.nav2.org/jazzy/tutorials/general_tutorials/navigation2_with_slam/navigation2_with_slam/)；[SLAM Toolbox 雷达几何处理](https://github.com/SteveMacenski/slam_toolbox/blob/jazzy/src/laser_utils.cpp)。
