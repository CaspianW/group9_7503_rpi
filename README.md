# JackandRos — ROS 2 Jazzy 顶部升降搬运机器人

**当前实车入口：[部署、标定、建图、搬运操作单](START_HERE_ZH.md)**。`bash start_mission.sh` 或遥控界面按钮 / 字母 **O** 开始搬运；实车指令统一为 **5上升、180下降**；`robot.sh mission` 使用同一入口。完整配置见 [最终 ABCD 方案](docs/REAL_ABCD_FINAL_ZH.md)。

**2026-11-20 在线搬运版**在 Gazebo 中完成 START、四件货架取放和 END，用时 124.3 仿真秒。载货先在中间通道转正，再低速入位。四趟中实测最小货架墙距为 12.7 cm。相机只认码，激光负责货架对接。真机部署前请核对实车的激光观测与现场尺寸。[部署与验证记录](docs/ONLINE_MISSION_ZH.md)

**组员从零部署请先读：[中文逐步操作指南](docs/TEAM_DEPLOYMENT_ZH.md)**。硬件配置与仿真配置分开，实车当前使用 ROS domain 0。

## 树莓派连接 v8 固件

实车默认使用 **921600 文本串口**，当前实车发送 A,5 上升、A,180 下降；固件命名端点仍为25/200，以直接角度回执为准。配套源码与四个烧录文件见 `firmware/v8_s3`，地址及哈希见 `dist/manifest.json`；旧压缩包不代表当前版本。激光雷达使用自己的串口。请先关闭控制板串口监视器和旧 agent。

```bash
bash scripts/setup_pi.sh
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
ros2 launch jar_bringup bringup.launch.py lidar:=false camera:=false qr_scanner:=false
```

上面是空载台架联调入口，默认 ESP32 设备为 `usb-Silicon_Labs_ea60_0001-if00-port0` 对应的 `/dev/serial/by-id/` 路径。若 USB 转串口器不同，传入 `serial_dev:=/dev/serial/by-id/实际设备`。先用 `ros2 topic echo /odom --once` 验证轮速里程计。固定小车、确认机构空间后，可从另一终端发送 `ros2 topic pub --once /lifter_command std_msgs/msg/Int32 '{data: 5}'` 请求上升，用 `ros2 topic echo /lifter_state --once` 检查固件估计角度，并观察实际轴位置。`/lifter_feedback_verified` 为 `false`。

启动自动任务前，空载验证5上升、180下降及下降后的行驶许可。不能把历史250/130端点或仿真0/90端点用于本实车配置；软件反馈是估计值，不能代替机械到位验收。

正式建图或任务按部署指南启用雷达和所需传感器。自动建图使用 `scripts/auto_map.sh --mode pi` 并等待新鲜的收起反馈；冷启动初始化由维护脚本请求180°下降并核对反馈。旧 micro-ROS 固件使用 `base_transport:=microros`，默认 115200；Gazebo 使用现有仿真入口。详见 [部署说明](docs/DEPLOYMENT.md)。

当前方案统一为 **原生雷达视野＋自车遮挡处理**。不人为截成前 120°：保留所有可用扫描，升降机构与四根支柱造成的遮挡按真实几何处理。屏蔽只防止把车体回波当作地图障碍，无法恢复盲区视野。

原生任务默认使用 **MPPI 全向轨迹优化**，同时比较前进、后退、横移和转动，继续执行自车屏蔽、行驶方向观测、地图与载货轮廓检查。同图完整对比：131.0 → **125.8 秒**，明显原地转向 13 → **8 次**；详细口径、配置和复现方法见 [全向导航说明](docs/OMNI_NAVIGATION.md)。传入 `controller_mode:=forward` 可复现原路径跟踪器。

机器人已改为用户确认的 STEP 装配结构，包含顶部平台和剪叉连杆。CAD 包络约 285.29 × 250.53 mm，最低/最高高度约 176.89/253.51 mm，仿真平台行程 100.06 mm；覆盖此前的竖直导柱示意和 78.65 mm 行程。横移可用。START 在起始区左上角柱子，约 45° 朝向右下方小车。关节、碰撞近似和传感器假设见 [CAD 模型说明](docs/CAD_MODEL.md)。

当前现场任务流程：固定先验地图＋AMCL → 真实 START → A、B、C、D 依序扫码、微调对接、顶升、运输、放下并退出 → **最后确认一次 END**。本场地配置的 `game_duration_s: 0` 表示不启用整轮计时上限，旧仿真／维护配置的180秒规则不作为当前实车配置。默认通过地图和 AMCL 直达各卸货位，不再每趟绕行终点准备点。定位不确定度超限时才前往经测定的墙面进行校正；不依赖提前扫描 END。

卸货前检查定位消息新鲜度、位置协方差最大主轴和朝向标准差，默认门槛分别为 1 秒、3 厘米和 0.08 弧度。静止时 AMCL 暂停发布可通过一次激光更新刷新。每趟最多进行一次墙面校正，恢复失败则保留载荷并停止任务。参数见 `mission_params.yaml`；实车墙面回退默认关闭，测量墙面与地图坐标后才能开启。协方差是滤波器估计，不是实际误差上限。

当前场地将最后两个内侧卸货位对调：第 3 个为 `(2.37, 1.45)`，第 4 个为 `(2.37, 0.55)`，使 C、B 分别就近放到同侧。排程同时计算空车、载货行程和转向代价，保留货架取货通道的可通行性检查，避免只优化空车返回而让载货跨场绕行。具体通行路径仍由 Nav2 和扫掠范围检查决定。

## 建图阶段学习，任务阶段复用

新增**根据场地先验一键建图**，无需遥控：

```bash
# 更新后先 colcon build；输出目录必须是新目录
bash scripts/auto_map.sh --mode sim --output /workspace/maps/auto_field_01
# 不启动 ROS/机器人，只查看路线（也支持 Windows）
python scripts/auto_map.py --plan-only --output /absolute/new/preview
```

自动完成空载遮挡标定、多点巡视、补扫、回起点、覆盖率检查和地图保存。先验只负责规划和保护，输出来自实际激光建图；保存时对齐场地坐标，未知区域保持未知。加 `--record` 保存建图全过程视频。树莓派使用 `--mode pi`，并配置实测起点、固定柱、雷达安装和串口。详见 [一键建图说明](docs/AUTO_MAPPING.md)；实跑状态与证据以 [测试记录](docs/VALIDATION.md) 为准。

以下为保留的人工遥控建图方式：

实车完整步骤、远程 RViz、学习后清图、坐标复核及手动地图搬运入口见 [中文指南第 7.2 节](docs/TEAM_DEPLOYMENT_ZH.md)。下面仅是仿真的简短示例。

空载、升降台收起，使用原始扫描角度范围，在开阔处转一圈、平移至少 15 cm、再转一圈。学习器要求至少 40 个不同位姿、270° 朝向覆盖；仅学习随车固定、持续出现的近距离回波。等待 `/self_filter_calibration` 的 `SAVED` 状态，再保存地图。

```bash
ros2 launch jar_gazebo sim_slam.launch.py gui:=false rviz:=false self_filter_profile:=/workspace/maps/game.self_filter.yaml
# 另一个终端遥控建图：
ros2 topic pub --once /motion_source std_msgs/msg/String '{data: teleop}'
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/cmd_vel_teleop
# 建图完成后：
bash scripts/save_map.sh /workspace/maps/game true /workspace/maps/game.self_filter.yaml
```

保存结果为 `game.yaml`、`game.pgm`、`game.self_filter.yaml`。停止 SLAM，导航加载地图，底盘 supervisor 加载配套屏蔽文件。任务中不启动学习器；改变雷达安装或支柱结构后重新学习。文件包含近距离范围门限，同方向更远处的墙不会被一起删掉。`/self_filter_status` 提供文件 SHA256 和实际过滤次数。

## 已部署服务器：完整仿真任务

```bash
/root/autodl-tmp/jar-jazzy/enter
cd /workspace/JackandRos_Slam
bash scripts/run_sim.sh native map:=/workspace/evidence/cad_mapping05/game.yaml self_filter_profile:=/workspace/evidence/cad_mapping05/game.self_filter.yaml self_filter_required:=true
```

`native` 是当前运行入口，底层沿用 `full` 参数名；它并不表示物理 360° 无盲区。旧 120° 配置仅保留用于历史复现，不再是当前任务或验收分支。服务器示例标定仅适用于这个仿真模型，不能当作实车标定。

自动任务的横移、原地转向和倒退同时检查可用雷达回波与地图中的完整扫掠范围。预建地图不能发现盲区内新出现的障碍。所有底盘指令经过唯一的 `motion_supervisor`，过期传感器、错误标定、碰撞预测和执行失败均不得记作任务成功。

## 构建与完整录像验收

Ubuntu 24.04 + ROS 2 Jazzy + Gazebo Harmonic：

```bash
source /opt/ros/jazzy/setup.bash
cd ros2_ws && colcon build --symlink-install
source install/setup.bash
cd ..
python3 -m pytest -q tests
python3 scripts/validate_sim.py --mode native --record --self-filter-profile /workspace/maps/sim_body.self_filter.yaml --output /workspace/evidence/NEW_NATIVE_RUN
```

输出目录必须是新目录。独立验收检查四件货架的最终角点、运输离地间隙、脱离状态、墙面接触、二维码证据、END 顺序、180 秒期限及标定复用指纹。`mission.mp4` 是实际 Gazebo 俯视与车载相机画面，1280×720、10 fps、按仿真时间 1 倍速播放，包含 START 到 DONE 全过程。缺帧和录像覆盖范围另有记录。

## 树莓派

树莓派 5 使用 Ubuntu 24.04 arm64 + Jazzy，运行 `scripts/setup_pi.sh`。自动建图使用 `scripts/auto_map.sh --mode pi`，由脚本启动驱动和 SLAM；不要同时手动再启动一套。保留的手动建图方式先启动 `jar_bringup bringup.launch.py`，再启动 `jar_navigation slam.launch.py`，两者传入相同的 `self_filter_profile` 与实测 `laser_x/y/z/yaw`。硬件保存地图时将 `true` 改为 `false`。任务重启 bringup，启用 `self_filter_required:=true`，再启动导航与任务节点；完整四终端命令及自定义相机/二维码配置见中文指南。

MS200、Camera Module 3/libcamera、相机标定、坐标测量和两种 ESP32-S3 固件的部署步骤见 [部署说明](docs/DEPLOYMENT.md)。具体证据、失败与取消的试验、完整录像位置见 [测试记录](docs/VALIDATION.md)。
## 持续建图搬运

交接诊断、在线 SLAM 搬运入口和录包命令见 [持续建图部署说明](docs/ONLINE_MISSION_ZH.md)。交付包附真机停车数据回放及完整 Gazebo 仿真验证记录。

照片确认的 Camera Module 3 采用[固定焦点与成像模式的标定方案](docs/CAMERA_MODULE3_CALIBRATION_ZH.md)，包括限时采集、保存和独立误差验收。

