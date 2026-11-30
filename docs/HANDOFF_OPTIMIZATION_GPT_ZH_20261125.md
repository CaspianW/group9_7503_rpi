# JackandRos 实车优化调试交接

更新日期：2026-11-25，Asia/Shanghai。接收人：下一位负责优化、调试的同学及其 GPT。

## 接手先读

**最新组合版本已连续实车成功：`motion_trace_9v7bBH`，319.731900 秒，START→A→B→C→D→真实 END，`success=true`、`carrying=false`。** 本地时间为2026-11-25 08:01:34至08:06:54。比旧成功轮 `motion_trace_rriPdj` 的426.597923秒减少106.87秒（25.1%）；这是两次实跑对比，不能全部归因于单项修改。当前成功版本已归档，后续优化应保留该基线。

180 秒只是效率目标。超过 180 秒仍应尽力完成，正式配置 `game_duration_s=0`，不得添加总任务到点强停。最新用户要求是“成功了，备份当前代码，更新交接文档”；本轮仅归档和更新文档，不启动下一轮、不再改算法。后续继续优化时以新录包为依据。

本文汇总当前生效状态。执行时先读取项目 `AGENTS.md` 和当前源码；同一事项按用户最新约定裁决。操作单和最终方案的当前结果已同步；后半部历史优化记录保留当时的验收边界，不应覆盖本文最新结果。

## 可直接交给下一位 GPT 的开场指令

> 你接手 JackandRos 实车优化调试。先阅读本交接文档、AGENTS.md和最近运行记录。当前成功基线是 motion_trace_9v7bBH：319.73秒，从START连续完成ABCD和真实END，空载结束；代码、设备配置、固件产物和完整录包已备份到H/success_9v7bBH_20261125。保留180秒仅为效率目标、A,5上升/A,180下降、真实扫码、载货外形及故障保护。后续卸货通道附加余量为1 cm；停稳后若仅通道不足，可在实时净空检查通过后执行一次有界横向修正。该修正分支在本轮没有触发，仅有软件回归证据。下一步按用户新授权处理，先核对现场状态与当前源码，不自动开车、不重放旧检查点；需要优化时先分析新录包的耗时，再作通用小改动并保留此成功基线。

## 项目与设备位置

| 内容 | 位置或说明 |
|---|---|
| Windows 工作区根目录 W | `F:\New Life\HKU\7503` |
| 本地项目根目录 R | `F:\New Life\HKU\7503\JackandRos_Slam-main` |
| 树莓派账户与地址 | `jackandros@172.20.10.11`；地址来自本次现场连接，换网后需重新核对 |
| 树莓派正式项目 P | `/home/jackandros/JackandRos_pi_20261124` |
| 树莓派硬件配置 | `/home/jackandros/.config/jackandros/pi.yaml` |
| 正式任务配置 | `P/config/mission_real_20261124.yaml`；文件名为 11-24，内容已更新至 11-25 |
| 实车记录 | `/home/jackandros/jar_runs/motion_trace_*/` |
| 本地备份与证据 H | `F:\New Life\HKU\7503\_hist` |
| 当前测试暂存目录 | `/home/jackandros/jar_review/drop_lane_fix_20261125`；不是正式启动目录，使用前核对版本 |
| 环境 | 树莓派 ROS 2 Jazzy，`/opt/ros/jazzy/setup.bash`；本地 Windows PowerShell |

下文 `R/`、`P/`、`H/` 指上述根目录。交接时 R 与 W 都不是 Git 仓库，不能用 `git status` 代替文件核验；本轮使用修改前备份、统一 diff 和 SHA256 记录。

本次检查最新运行目录是 `motion_trace_9v7bBH`，未发现 `mission_node` 或 `ros2 launch` 任务进程。此前按用户指令执行A,180，回执`STATUS,0,0,5,0,180.0`确认软件稳定；不据此宣称机械测量。任务结束记录为空载，四架已送达；不假定现场已复位，后续运动前重查。

ESP32 的已用串口是 `/dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0`，本次指向 `ttyUSB0`；另有 `usb-1a86_USB_Single_Serial_5AE2007959-if00` 指向 `ttyACM0`。设备角色以 `pi.yaml` 和实际驱动配置核对，不能仅靠 tty 编号猜测。现用 v8 文本协议为 921600 波特率，不是旧 micro-ROS 115200 协议。

连接辅助脚本在 `W/pi.py`、`W/pi_upload.py`、`W/pi_push.py`。认证按现场既有配置处理，本文不复制密码。**`pi.py` 即使远端失败也可能以本地退出码 0 结束，必须读它打印的 `[rc=...]` 和实际测试/构建输出。**

## 当前生效约定

1. **正式流程**：真实 START → A/B/C/D 按序搬运 → 真实 END。初始化后首个运动目标直接是 A 扫码点；`start_departure_xy=[0,0]`，不先走旧 `(0.40,1.06)` 起步点。START 身份、初始定位和柱子障碍仍保留。
2. **通用修复**：按实时位姿、障碍、扫描和反馈决策。现场坐标保存在配置中，不能把固定坐标分支、旧轮速回放或临时续跑顺序当作算法修复。最新跳点是有条件跳过中间点，不是删掉所有关键点。
3. **扫码**：相机实际解码，按 `RACKA_` 至 `RACKD_` 前缀识别；单帧成功解码即可发布，不为此增加多帧等待。人工说“这是 C”不代替识别；C 仍从正面扫码；最终 END 不能省略。
4. **定位与障碍**：当前正式方案是课程固定先验地图＋AMCL，不从空地图重新巡视。规划和监督使用固定障碍及已知货架；沿用已确认的干净场地假设，不把未建模激光回波持续写入导航障碍层。激光仍用于定位、架腿拟合和相关净空核验，不能把该配置解释为允许任意忽略现场新障碍。
5. **升降**：`A,5` 上升、`A,180` 下降，等待新鲜软件反馈。固件源文件的命名端点仍有 25/200，导航使用直接角度指令；不能调用旧端点命名替换 5/180。状态 5 是软件稳定估计，不是机械到位传感器。仿真/micro-ROS 约定不直接替换。
6. **进架**：真实身份确认、架外激光测量、有限微调范围和停止核验保留。近中心允许使用此前测得的架位与新鲜里程计完成微调，事件是 `RACK_DOCK_ODOM_VERIFIED`，不得称为新一轮激光测量。举升前仍要求前后 8 mm、横向 9 mm、航向 0.045 rad 内。
7. **卸货**：整架在 END 区、退出通道及后续载货接近通道通过检查后才下降。放置允许横向8 cm、靠墙方向2 cm、航向0.05 rad；后续载货通道的附加余量为1 cm，退出仍为2 cm。释放前停稳并完整复验，仅后续通道不足可触发一次朝计划横向中心的修正：最多8 cm、0.03 m/s、6秒；地图/雷达新鲜且净空可行，保留2秒无进展与偏离停车，修正后再停稳复验。这不是取货举升容差。
8. **保护与恢复**：保留急停、手动接管、串口独占、通信/传感器超时、升降和电机故障、碰撞监督及无进展停车。导航恢复最多 15 cm，先核验实际短时扫掠及整段通道；按原目标选择方向，受阻时才考虑其他横移/前后候选。偏航先暂停平移并纠偏。Nav2 取消完成、旧目标结果结束且确认停车后，才能交给局部控制器。
9. **遥操**：前后/横移 0.5 m/s，转向 0.8 rad/s。用户要求遥操关闭障碍检查，入口须设置并读回 `motion_supervisor.teleop_no_obstacle_check=true`；只适用于 teleop，其他联锁保留。人工接管会终止自动任务，不自动从旧位置恢复。
10. **权限与现场**：代码修改和部署不自动授权额外实车动作或重启。沿用对话已有授权；现场运动需确认空间、复位、供电温控、轮向标定及本地停车能力，SSH 不能是唯一停车方式。旧续跑检查点全部过期，禁止重放。

## 当前速度和精度

| 控制阶段 | 当前配置或上限 |
|---|---|
| Nav2 前后及横移 | 1.2 m/s；取代之前的 0.5/0.6 配置，配置值不代表实测可达速度 |
| 路径及载货原地转向 | 0.70 rad/s |
| 空载原地转向 | 1.60 rad/s |
| 速度平滑器 | x/y ±1.2 m/s，角速度 ±1.6 rad/s |
| 平移加减速 | 0.60 m/s² |
| 角加减速 | 1.50 rad/s² |
| 架外位置微调 | 前后 0.20、横向 0.14 m/s，保持误差方向；不是两轴同时顶满的矩形限速 |
| 架外横向对齐 | 0.08 m/s |
| 入架前进 | 0.18 m/s |
| 放置前后接近 | 0.12 m/s |
| 下降后退出 | 0.06 m/s，目标距离 0.34 m |
| 近中心分段精对齐 | 合成平移 0.05 m/s，角速度 0.20 rad/s |
| 一般架外位置微调容差 | 0.015 m、0.03 rad；精对齐调用仍有更严标准 |
| 转向结束 | 误差小于 0.012 rad，持续输出零速并保持 0.3 s |

末端控制按里程计实际速度、0.10 秒反应余量及既有减速度提前制动；不要只按命令速度估算停车距离。曾出现 0.025 m/s 指令对应约 0.152 m/s 里程计峰值，导致入架超调。

串口桥接、底盘和轮速目标已取消额外速度截断，编码器闭环、加减速、硬件 PWM 范围和联锁仍在。PWM 上限 10 位 1023，不能称作固定满功率驱动。`H/nav_speed_060_20261125/validation.json` 记录固件编译、烧录校验、校准恢复通过；该目录名仍含 060，但最终导航配置是 1.2。之后的最近几轮算法优化未重烧固件。

## 现场点位

以下位置单位 m、角度单位 rad，属于 map 坐标系。精确数值以正式 YAML 为准；取货架中心和放置架中心都不能直接当作车体 `base_link` 目标。

START 车体初始位姿 `(0.26,1.06,π/4)`。START 柱子保护包络 `[0.60,1.40,0.12]` 只加入规划/监督地图，不加入 AMCL 定位地图。

| 架 | 初始架中心 | 车体扫码点 | 车体架外接近点 | 额外要求 |
|---|---|---|---|---|
| A | (1.88,1.47)，yaw 0 | (1.13,1.12)，面向架中心，约 0.437 | (1.42,1.47)，yaw 0 | 直接扫码起步；去接近点的直线可能切入 D 保护区，应由通道检查选路 |
| B | (1.18,0.61)，yaw π | (1.93,0.69)，约 -3.035 | (1.52,0.68)，yaw π | 最终微调点 (1.50,0.65) 保留；最新逻辑仅在实时通道可行时跳过前一个接近点 |
| C | (1.68,0.31)，yaw π | (2.50,0.31)，yaw π | (2.14,0.31)，yaw π | 保留正面真实扫码 |
| D | (1.08,1.62)，yaw π | (1.83,1.62)，yaw π | (1.54,1.62)，yaw π | 卸货前仍保留通道接近点 (2.04,0.58) |

| 架 | 放置架中心 x | 放置架中心 y | yaw |
|---|---:|---:|---:|
| A | 2.786495598 | 0.571440163 | -3.139453006 |
| B | 2.728825601 | 1.020976607 | -3.100369853 |
| C | 2.360884744 | 1.216689186 | 3.134024493 |
| D | 2.402442923 | 0.634928646 | 3.131906664 |

A 的落点是用户手动移近右墙后重新测得的约定位置，应保留。车体目标由 `base_for_rack()` 和 `SUPPORT_X=0.042848375`、`SUPPORT_Y=0.00010579114` 转换。END 合法区 `x∈[2.2,2.99], y∈[0.3,1.7]`，下降前需整架角点在区内。

最终 END 扫码车位是 `(1.85,1.30,π/4)`，不能用 YAML 中其他 END 标志位置替换。载货应在墙外通道转好方向再接近落点，不能到了右墙再原地转 180°。

## 已完成工作与验收边界

| 阶段 | 改动或结果 | 证据目录和验证范围 |
|---|---|---|
| 早期分段完成 | 多次续跑完成 ABCD 和 END，另有保留 A 后连续 BCD | `H/complete_d_20261125`、`H/bcd_success_20261125`；不是完整 START 整轮基线 |
| 速度链升级 | 1.2 m/s，空载转向 1.6，载货 0.7，放置容差优化；固件已烧录校验 | `H/nav_speed_060_20261125`；193 项检查，构建/烧录/校准有记录；未实测证明目标速度 |
| F7masI 导航修复 | QR 目标最后 30 cm 经核验后取消 Nav2 并局部接管；脱困同时检查近端扫掠及整段通道 | `H/fix_F7masI_20261125`；240 项相关检查 |
| 连续成功基线 | `motion_trace_rriPdj`，426.60 秒，START→ABCD→真实 END，空载结束 | `H/efficiency_rriPdj_20261125/mission_result.json`；进程早于 F7masI 修复部署，未加载该修复 |
| 旋转与微调提效 | 移除位置导航的 GoalAngleCritic，到点由任务统一转向；微调提速，按反馈制动 | `H/efficiency_rriPdj_20261125`；287 项检查；模型残差对齐由 2.25–4.675 s 降至 1.30–2.55 s，不是实车节省量 |
| 直接去 A 和前后提速 | 禁用固定 START 离开点；架外前后 0.20、入架 0.18、放置 0.12、退出 0.06；增加反馈刹车 | `H/forward_start_20261125`；213 项相关检查，正式构建部署通过 |
| 本次跳过冗余点 | 新增 `approach_rack_view()`；通道允许时直接到 refine 点；已在容差内不再额外强制精细转向 | `H/skip_redundant_20261125`；179 个不同相关用例通过，正式构建及六文件哈希核验通过 |
| 卸货通道修复 | kDdXzM停车后毫米级变化使A触及B通道保护边界；后续通道余量2→1 cm，停稳复验及一次有界修正 | `H/drop_lane_fix_20261125`；237项回归通过，两ROS包构建及安装哈希检查通过 |
| 最新连续成功 | `motion_trace_9v7bBH`，319.73秒，真实START及ABCD/END，空载结束；B跳点事件已出现 | `H/success_9v7bBH_20261125`；完整运行记录和成功版本归档；本轮无`DROP_LANE_CORRECTION`事件 |

这些阶段的测试集合有重叠，不能相加成总覆盖数。最近 179 项由已有相关套件 178 项通过，再新增 B 实际录包用例后专项 20 项通过组成，去重为 179。

最新跳点要求空载、固定地图、允许横移、完整雷达，且地图和扫描新鲜，最终点在0.6 m内，完整转向和平移通道通过。满足时记录`RACK_APPROACH_WAYPOINT_SKIPPED`；不满足沿用原路线。9v7bBH在START后107.699秒实际跳过B前置点，仍完成最终微调、激光测量和举升核验；不能把整轮25.1%的改善归为跳点单项收益。

最新轮累计送达时刻：A 84.243秒、B 174.699秒、C 242.873秒、D 301.656秒，真实END在319.729秒。相邻送达阶段耗时分别84.243、90.456、68.174、58.783秒，最终去END约18.076秒；这些阶段包含导航、扫码、入架和卸货，不能当作单项控制耗时。需要继续优化时优先细分A/B阶段。

## 从哪些代码和记录开始

| 文件或目录，相对 R | 用途 |
|---|---|
| `AGENTS.md` | 用户约定及更新，优先阅读全文，按时间理解覆盖关系 |
| `config/mission_real_20261124.yaml` | 顺序、扫码和落点、START、升降、放置区域与微调开关 |
| `ros2_ws/src/jar_mission_control/jar_mission_control/mission_node.py` | 主流程；重点函数 `run`、`goto`、`approach_rack_view`、`short_navigation_clear`、`navigate_goal`、`reposition`、`rotate_odom`、`dock_with_live_lidar`、`dock_with_stopped_lidar`、`navigate_drop`、`approach_region_drop`、`settled_release_pose`、`correct_drop_lane`、`verified_release_pose`、`leave_released_rack` |
| `ros2_ws/src/jar_mission_control/jar_mission_control/rack_lidar.py` | 架腿拟合及局部架位更新 |
| `ros2_ws/src/jar_navigation/config/nav2_omni.yaml` | MPPI、critic、代价地图、速度平滑器 |
| `ros2_ws/src/jar_navigation/jar_navigation/safety.py` | 车体/载荷几何、扫掠碰撞、架中心转车体 |
| `ros2_ws/src/jar_bringup/jar_bringup/v8_serial_bridge.py` | 串口、使能、反馈和电机故障锁存；不要再引用并不存在的 `jar_bringup/config/v8_serial.yaml` |
| `firmware/v8_s3/yahboom_robot_arduino/` | 当前固件源码；配套构建产物在 `firmware/v8_s3/dist/` |
| `start_mission.sh`、`prepare_online.sh`、`scripts/robot_session.py` | 正式启动、会话、设备与记录器生命周期 |
| `tests/test_skip_redundant.py`、`tests/fixtures/b_refine_rriPdj.json` | 最近跳点、容差、新鲜度及实际 B 录包回归 |
| `tests/test_forward_start.py`、`tests/test_efficiency_rriPdj.py` | 直接起步、前后提速、延迟和超调模型 |
| `tests/test_nav_F7masI.py`、`tests/test_nav_qr_recovery.py`、`tests/test_mission_efficiency.py` | 导航失败、取消顺序、脱困扫掠与短距离接近 |
| `tests/test_ros_regressions.py`、`tests/test_dock_settle.py` | 完整状态机、停止、入架、放置和 END 判定 |
| `tests/test_drop_lane_settle.py`、`tests/test_release_exit.py`、`tests/fixtures/drop_lane_kDdXzM.json` | 停稳后变化、1 cm通道边界、真正重叠拒绝、修正途中障碍/过期/偏离/无进展 |

每次实跑看同一 `motion_trace_*` 目录的 `mission_result.json`、`mission.log`、`bringup.log`、`recorder.log`、`bag/` 和 `mission.yaml` 等配置快照。不能仅依据顶层旧 `~/jar_runs/mission_result.json` 判断新任务。

`H/efficiency_rriPdj_20261125/rriPdj_analysis.json` 和 `rriPdj_nav_fixtures.json` 已有成功轮分段与抽取的地图，优先复用，避免重新从整包解析起。旧轮 B/C 扫码导航分别约 42.44/50.50 秒；C 首段与 D 卸货导航累计里程计转角约 375.6°/360.6°，包含修正和波动，不能理解成精确绕了一整圈。B 原接近点到最终 refine 仅相差约 3.6 cm，但随后一段事件间隔约 4.3 s；这也是最近跳点优化的依据，不等于新版本保证节省 4.3 s。

## 启动和调试方法

确认车空载、四架复位、现场停车可用，并按已有授权开始后，在树莓派运行：

```bash
bash ~/JackandRos_pi_20261124/start_mission.sh
```

它启动整套设备、记录器、AMCL、Nav2 和任务，准备后等待真实 START，不需要再开终端发开始服务。`robot.sh mission` 走同一入口。可用 `JAR_MISSION_CONFIG=/绝对路径/mission.yaml` 或 `mission_params:=/绝对路径/mission.yaml` 显式覆盖任务配置；不要让旧的 `pi.yaml` mission 字段覆盖当前正式流程。

预热使用 `prepare_online.sh`，等 PREPARED 后通过 `begin_online.sh` 开始；已有会话优先复用，避免第二套串口或设备进程。图形遥控入口 `open_remote.sh`，终端遥控入口 `open_terminal_remote.sh`。O 开始；W/S/A/D/Q/E 人工移动会接管任务；R/F 升降；空格或终端 X 停车。脚本 Ctrl+C 清理本会话并让记录器落盘。放开人工控制不会续跑已取消任务。

本地 PowerShell 用明确工作目录执行，当前聊天可能已经切到可视化目录，不能默认 cwd 就是项目：

```powershell
Set-Location 'F:\New Life\HKU\7503'
python pi.py -t 15 'ls -td ~/jar_runs/motion_trace_* | head -3'
```

ROS 测试应在树莓派或相同 ROS 环境运行；本地缺少 rclpy 时的 skip 不算通过。若本次只改任务逻辑，可在与正式源码一致的测试副本中选择受影响套件，例如：

```bash
source /opt/ros/jazzy/setup.bash
source ~/JackandRos_pi_20261124/ros2_ws/install/setup.bash
cd ~/jar_review/drop_lane_fix_20261125
python3 -m pytest -q tests/test_drop_lane_settle.py tests/test_release_exit.py tests/test_ros_regressions.py
```

上例不是要求每轮固定重跑全部文件。按实际修改缩小或增加覆盖；导航接管变动要覆盖取消失败、地图突变、定位过期，末端速度变动要覆盖停车残差、延迟和偏高响应。ROS 检查与某些旧桥接 stub 检查应分开解释器运行，避免模块污染。

修改前备份；比较正式 Pi 文件与预期旧版本，防止覆盖他人更新；上传、构建受影响包，再检查安装后导入路径和内容、源码与配置哈希。只改任务包时通常构建 `jar_mission_control`；其他改动按依赖范围构建。运行中 Python 进程不会因磁盘源码更新自动加载新代码，尤其不能在旧进程运行时把新源码结果归给它。

## 下一轮工作优先级

1. **保留319.73秒成功基线**：已有新版本连续ABCD/END成功，不再从“组合版本未验收”开始。新测试先核对代码、现场复位与用户授权；若需重复实跑，用于衡量稳定性和耗时波动。通道纠偏分支尚无本轮实触发证据。
2. **按新录包决定进一步改什么**：优先看 B/C 扫码导航、C 导航与 D 卸货的多余旋转、到点后反复修正。上一轮已取消 GoalAngleCritic 和加了 QR 最后 30 cm 接管，先确认生效，再判断是否仍有相同瓶颈；不要重复修复旧进程中的旧行为。
3. **分析实际运动而非只抬限速**：对照命令、里程计、监督器拒绝原因、路径长度、目标误差和停车漂移。若指令提高但位移仍慢，区分规划绕行、监督器拦截、加速度、启停握手和底盘响应，不随意再翻倍。
4. **对真正瓶颈做通用修复**：例如根据实时通道跳过可替代中间点、减少重复朝向优化、避免已达容差后的继续修正。每次保留一个可比较基线，复现失败后再改，用相同场景复验。
5. **更新正式入口和交接记录**：保留备份、diff、测试结果、构建和安装验证；若实跑，附对应 run ID、配置快照、分段耗时、成功/失败和载荷状态。不要只留下一个现场临时脚本。

暂不优先处理历史文档排版、无关重构、重新标定一切或重跑所有仿真。旧 `test_geometry_and_drift.py` 曾有载货横梁 `(0.042,0.16)` 期望与滤波行为冲突的既有失败；若触及该区域，先确认当前是否仍存在，不把历史失败当作本次改动回归，也不顺手扩大滤波范围。

## 回退和交付证据

- **当前成功基线**：`H/success_9v7bBH_20261125/`，Pi另存`/home/jackandros/jar_backups/success_9v7bBH_20261125/`。`pi_success_runtime.tar.gz`保存交接修改前的实车项目（含固件产物和构建目录）、设备配置与既有烧录证据；`run_9v7bBH.tar.gz`保存完整日志、配置和rosbag；`local_current_code.zip`保存本地项目及更新后的交接文档。清单见`snapshot_manifest.json`、`local_manifest.json`和`SHA256SUMS`。
- **恢复方式**：先解压到新目录并校验清单；Pi归档内顶层为`project/`、`device_config/`、`flash_evidence/`。不要直接复用带原绝对路径链接的`ros2_ws/build`、`install`、`log`，恢复源码时排除这三个目录，重新source Jazzy并在`project/ros2_ws`运行`colcon build --symlink-install`。核对设备配置与外部驱动/相机工作区后，再决定是否切换正式入口；归档中的旧续跑脚本仅留作历史，不得执行。无需为代码恢复自动重刷固件或启动搬运。
- 旧连续成功轮归档：`H/efficiency_rriPdj_20261125/successful_run_runtime_source.zip`，426.60秒，用于历史比较。
- 同轮优化前备份：`H/efficiency_rriPdj_20261125/before_optimization.zip`。
- 上一轮直接起步和前后提速：`H/forward_start_20261125/before/`、`changes.diff`、`tests.log`、`deploy.log`。
- 最近跳点优化：`H/skip_redundant_20261125/before/`、`changes.diff`、`tests.log`、`recorded_test.log`、`deploy.log`、`validation.json`。
- Pi 最近算法修改前备份：`/home/jackandros/jar_runs/drop_lane_fix_20261125/before/`；源码差异及237项验证见`H/drop_lane_fix_20261125/`。
- 当前 `mission_node.py` SHA256：`624941748ff48b32853bea85396acddd4a38d24a05de3e98fdb1f361d63589f4`；`safety.py`：`3165d0e33ae06c02bb1fc8e9a5809035ec4cf94b7bdee4752c704e930e99ff11`。接手若不同，先检查后续改动，不直接覆盖。

回退应保持代码、配置、安装包与固件兼容，不能将旧ZIP整包覆盖现场配置。`device_config/mission.yaml`可能落后于正式仓库任务配置；正式启动以`project/config/mission_real_20261124.yaml`及成功轮`mission.yaml`为准，恢复时不要反向覆盖。本次仅备份与同步文档，没有启动小车、重启设备、改算法或刷写固件。
