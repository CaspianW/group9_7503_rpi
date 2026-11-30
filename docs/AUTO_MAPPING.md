# 根据场地先验一键建图

组员首次安装和实车启动，请先按 [中文逐步部署指南](TEAM_DEPLOYMENT_ZH.md) 完成驱动、烧录、端点/里程计/相机与场地标定；本页详述建图算法和输出。

入口为 `bash scripts/auto_map.sh`。它启动底盘/仿真、SLAM 和自车回波学习器，自动完成标定、巡视、必要的补扫、返回起点、检查和保存，不需要遥控。运行前需要已经安装驱动、构建工作空间；实车需要完成底盘和雷达安装标定。

当前使用用户确认的 STEP 小车，关节、碰撞近似和传感器位置见 [CAD 模型说明](CAD_MODEL.md)。完整运行证据和失败记录以 [测试记录](VALIDATION.md) 为准。实车验收仍需要实际底盘、相机和升降机构测试。

## 仿真一键运行

首次更新后先构建：

```bash
source /opt/ros/jazzy/setup.bash
cd ros2_ws
colcon build --symlink-install
cd ..
bash scripts/auto_map.sh --mode sim --record --output /workspace/maps/auto_field_01
```

输出必须是**新目录**，脚本拒绝覆盖旧地图。加 `--gui` 显示 Gazebo；默认无界面运行。脚本会生成临时场地，保留墙、START/END 固定柱和机器人，移除四个货架及其挂接插件。原始任务场地不变。

这使用当前 `jar_gazebo/config/field_config.yaml` 中的 3.02 × 2.00 m 场地、START 柱和起点位置。更改仿真几何必须同步重新生成场地、构建资源，不能仅改脚本中的先验配置。不要同时运行其他导航、任务或建图节点；入口检测到同一 ROS domain 的控制/定位节点时会退出。

## 树莓派一键运行

先将四个可搬货架移出场地，保持固定二维码柱在测定位置，机器人空载、升降台收起。按 `field_config.yaml` 的 `robot_spawn` 放置机器人，校准起点位置与角度；脚本以这个已知起点建立先验与 SLAM 坐标的关系，不会自动寻找 START 或识别任意初始摆放位置。位置放错会使先验避障失效。

复制并修改两份配置：

- `field_config.yaml`：实测墙尺寸、固定柱位置/尺寸、起点位姿。仓库坐标是仿真设定，不代表已测量实物。
- `auto_mapping.yaml`：实测 `laser_x/y/z/yaw`，运动速度和遮挡学习参数。雷达坐标同时传给 bringup 和学习器。

驱动工作空间按部署说明安装并 source，然后运行：

```bash
bash scripts/auto_map.sh --mode pi \
  --field /home/ubuntu/config/field_config.yaml \
  --config /home/ubuntu/config/auto_mapping.yaml \
  --lidar-dev /dev/serial/by-id/YOUR_MS200 \
  --output /home/ubuntu/maps/auto_field_01
```

实车默认用 v8 固件，通过 CP2102 的 by-id 设备以 921600 波特率通信。串口不同可通过 `--serial-dev` 覆盖。建图需要新鲜的 200° 下降反馈（25° 为上升）。启动前确认空载且升降行程安全；当前 auto_mapper 会在状态未知时自动发送 200 初始化请求，并等待稳定反馈。无需另外手动补发。旧 micro-ROS 固件使用 `--base-transport microros`，收起反馈目标为 0°。

脚本启动底盘、MS200、TF、运动保护和 SLAM；建图不启动摄像头、扫码或搬运任务。固件必须已标定并允许输出，且持续提供 `/odom` 和升降台收起反馈。现有 MG996 开环反馈的物理验证局限仍适用。

运行一次完整巡视通常需要数分钟，属于比赛前准备，不受正式搬运任务的 180 秒限制。默认速度 0.10 m/s、转速 0.30 rad/s；每段和总流程有超时。运行中 `Ctrl+C` 取消，速度归零并关闭本脚本启动的进程；传感器过期、急停、外部接管和无法通过的障碍都不会被记为成功。

## 自动流程与运动保护

1. 等待实时 SLAM、TF、雷达、里程计、supervisor 和升降台收起反馈。
2. 在已知起点旋转一圈，向可通行的标定点移动至少 20 cm，再旋转一圈。
3. 等待自回波配置保存，核对 supervisor 已实际加载同一个文件的 SHA256；重置 SLAM，清除标定完成前的旧回波，再巡视建图。
4. 按场地生成多行巡视点，用膨胀后的 A* 路径绕开固定柱和实际扫描到的障碍；不同位置补充完整旋转，改变传感器视点以减少本体盲区。
5. 检查实际 SLAM 地图，覆盖不足时最多增加 4 个观察点；返回起点和初始朝向，等待地图更新后再次验收。
6. 保存实测地图和配套自回波配置，停车并退出。

`/cmd_vel_mapping` 使用独立的 `mapping` 控制权，由唯一的 `motion_supervisor` 输出 `/cmd_vel`。所有自动建图指令，包括前进，都需要新鲜的 `/mapping_safety_map` 和 TF，并检查完整车体扫掠范围；不走人工 teleop 的例外。规划还使用包含底盘四角的外接圆，加 15 mm 余量和栅格补偿，保证原地旋转有空间。横移未被禁用，用于路径方向的小幅修正。

巡视运动根据已知起点和轮式里程计闭环执行；实际 SLAM 障碍叠加到先验保护图。默认 `--pose-source scan_matching` 用扫描匹配和闭环构建地图；`--pose-source odometry` 是里程计约束的诊断选项。底盘里程计标定是两种模式的前提，不能用关闭扫描匹配来代替轮径、接触几何和编码器校准。原地学习期间先使用先验保护图与实时激光，标定后才使用重新建立的 SLAM 障碍。

保护地图在先验已知自由空间上叠加实际 SLAM 障碍；新测出的占据格覆盖先验自由格。它与输出的实测地图是两个不同数据源。先验只适合确认过的静态场地，不能检测雷达盲区中新出现的人或物；实际场地发生变化时，需要清场/更新先验再运行。

## 输出与复用

成功以进程退出码 `0` 且 `mapping_report.json` 的 `success: true` 为准。失败目录保留日志，不能把其中的中间文件当作验收完成的地图。

| 文件 | 内容 |
| --- | --- |
| `game.yaml`、`game.pgm` | 实际 SLAM 格点，转换到先验场地横纵轴；供 Nav2/AMCL 使用 |
| `game.self_filter.yaml` | 本次建图学习、任务可复用的本体回波范围门限 |
| `frames.yaml` | 先验到本次 SLAM 坐标的转换，以及输出地图的起点约定 |
| `mapping_report.json` | 保存验收、覆盖率、文件 SHA256、失败原因 |
| `survey.json`、`survey.log` | 标定、巡视点、补扫、回起点等事件 |
| `slam_snapshot.json` | 保存时的原始 SLAM 栅格，供复核坐标转换 |
| `slam_params.yaml` | 实际使用的建图参数，记录是否启用扫描匹配 |
| `mapping.mp4`、`recording.json` | `--record` 的完整建图相机视频和起止覆盖检查 |
| `plan.svg`、`plan.json` | 先验路线预览，不是实际行驶轨迹或成功证据 |
| `field.yaml`、`config.yaml` | 本次使用的配置副本 |
| `bringup.log`、`slam.log` | 驱动/仿真和 SLAM 日志 |

验收默认要求场内采样区域至少 **97% 已观测、90% 为实测自由空间**，并存在障碍观测。统计区域排除离墙 10 cm 的边缘和固定柱邻域；它不是每一个墙角都被扫描的保证。必须完成巡视和返回，不能仅凭覆盖率提前成功。坐标转换后的最终保存地图也再次检查覆盖率。

输出地图通过重采样实测格点对齐场地坐标。**未观测的格子仍为 unknown，绝不从先验复制自由空间。** 地图采用 Nav2 trinary 格式，白色 254、占据 0、未知 205；自由/占据阈值设为 0.196/0.65，使 205 灰色重新加载后保持未知。这与 [Jazzy map_server 的阈值判定](https://api.nav2.org/nav2-jazzy/html/map__io_8cpp_source.html)一致。任务坐标沿用同一套实测场地坐标。

完成后，重新启动任务的 bringup，传入 `self_filter_profile:=/absolute/auto_field_01/game.self_filter.yaml self_filter_required:=true`；导航传入 `map:=/absolute/auto_field_01/game.yaml`。机器人应重新放在该场地配置的起点，任务点必须来自同一份实测配置。自回波学习器仅在建图阶段运行；不得把仿真的屏蔽文件直接用于实车。

## 无 ROS 的路线预览与测试

```bash
python scripts/auto_map.py --plan-only --output /absolute/new/preview
python -m pytest -q tests
```

`--plan-only` 支持 Windows，完全不启动机器人。测试覆盖绕柱、未知区域、障碍改道、堵路失败、起点拒绝、旋转坐标转换、PGM 行序、实测地图导出，以及使用实际规划/控制函数的全路线运动学闭环。Jazzy 专用测试另检查自动建图前进不能跳过地图保护，以及过期反馈/外部接管停止。

原 `scripts/validate_mapping.py` 保留为旋转/短移、保存和重载的冒烟测试；完整全场巡视使用本页面的新入口。

## 建图到搬运的连续验收

```bash
bash scripts/validate_cad_pipeline.sh /workspace/evidence/NEW_CAD_PIPELINE
```

先保存并验收 `mapping/game.yaml`、`mapping/game.self_filter.yaml` 和 `mapping/mapping.mp4`，成功后启动新的搬运仿真，显式加载这两个文件，保存 `transport/mission.mp4`。搬运独立评估器记录实际 `/map` 格点 SHA256；验证器与地图文件解码后的格点逐一核对，并核对实际加载的遮挡文件 SHA256。新目录不可覆盖；任一步失败都返回非零状态并保留证据。视频为仿真时间 1 倍速，软件渲染时实际等待时间会更长。
