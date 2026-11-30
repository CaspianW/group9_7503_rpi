# 实车操作单：START → A → B → C → D → END

当前现场使用固定课程先验地图＋AMCL、相机确认身份、激光对接及近中心里程计微调。升降统一为 **A,5 上升、A,180 下降**。扫码点、放置点和路径见[最终 ABCD 方案](docs/REAL_ABCD_FINAL_ZH.md)。

最新成功基线：`motion_trace_9v7bBH`，2026-11-25从START连续完成ABCD及真实END，**319.73秒**、空载结束。代码与完整录包已备份；版本和恢复说明见[交接文档](docs/HANDOFF_OPTIMIZATION_GPT_ZH_20261125.md)。

## 一条命令开始

四架按原取货位置复位，小车空载放到 START 标记及配置朝向，在树莓派执行：

```bash
bash ~/JackandRos_pi_20261124/start_mission.sh
```

脚本启动底盘、雷达、相机、扫码器、运动监督器、记录器、AMCL 和 Nav2；初始化完成后等待真实 START，连续完成 A/B/C/D 搬运及 END 扫码。无需另开终端发送开始指令。`bash robot.sh mission` 和 `python3 scripts/robot_session.py mission` 使用同一入口。

默认任务配置是仓库 `config/mission_real_20261124.yaml`，文件名保留，内容已更新到 2026-11-25。`pi.yaml` 提供设备、雷达安装配置、相机、里程计和日志目录；其中旧的 `mission` 字段仅用于保存地图维护流程，不覆盖当前正式配置。

```bash
# 可选：使用另一份经过测量的同场地任务配置
JAR_MISSION_CONFIG=/绝对路径/mission.yaml bash start_mission.sh
# 等价写法；货架尺寸会同时传给底盘监督器和任务节点
bash start_mission.sh mission_params:=/绝对路径/mission.yaml
```

需要自定义硬件配置时设置 `JAR_PI_CONFIG=/绝对路径/pi.yaml`。所有终端使用相同 `ROS_DOMAIN_ID`（默认0）和 `ROS_AUTOMATIC_DISCOVERY_RANGE`（默认SUBNET）。自定义驱动工作区可用 `JAR_DRIVERS_WORKSPACE`、`JAR_CAMERA_WORKSPACE`。

## 遥控或提前预热

树莓派图形桌面／远程桌面运行：

```bash
bash ~/JackandRos_pi_20261124/open_remote.sh
```

按 **O** 或点击“开始自动搬运”启动同一脚本；如果已有预热会话，则向它发送开始请求，不再启动第二套设备。正在初始化时请求会明确返回“Still preparing”，等到 PREPARED 后再次按 O。任务运行期间重复请求不会重置任务。

需要提前预热时：

```bash
bash ~/JackandRos_pi_20261124/prepare_online.sh
# 等待 PREPARED，保留这个终端；在另一终端执行，或按遥控 O：
bash ~/JackandRos_pi_20261124/begin_online.sh
```

`begin_online.sh` 最多等待服务10秒、响应10秒；不存在会话、尚未准备或响应超时会以非零状态退出。开始请求不能代替真实 START 扫码。

| 操作 | 效果 |
|---|---|
| O | 开始单脚本任务，或启动已有预热会话 |
| W/S/A/D、Q/E | 按住移动／旋转；人工接管终止自动任务 |
| R / F | 上升5 / 下降180；人工接管终止自动任务 |
| 空格 | 请求停车及人工控制，取消界面启动的任务 |
| Release manual | 释放人工控制，不续跑被取消的任务 |
| 关闭窗口 | 请求停车并取消界面启动的任务 |
| 脚本 Ctrl+C | 停止本会话子进程，并给记录器时间写完数据 |

失败时保留载荷状态，先核对现场再重新开始。上一轮续跑脚本和检查点已过期；四架尚未复位时不能重放 START。软件升降反馈是估计值，不是机械到位传感器。

## 无桌面按键遥控与自动扫码

在树莓派交互终端（或 SSH 带 `-t`）执行：

```bash
bash ~/JackandRos_pi_20261124/open_terminal_remote.sh
```

无需回车：按住 W/S 前进／后退、A/D 左右平移、Q/E 转向；R 上升5°、F 下降180°；空格或X停车；Ctrl+C退出。终端没有松键事件，使用按键重复续行，停止重复后最多0.25秒发送零速；首次长按可能因系统重复延迟短暂停顿。

已有底盘时复用，首次按控制键才请求人工接管；这会按原有规则终止自动任务。无底盘时启动独立硬件和相机，会检查串口占用，退出只回收自身启动的进程。扫码在独立 `/terminal/qr_code` 通道显示 `[扫码成功] 实际内容`，不修改自动任务的扫码状态。启动时不自动升降。

扫码按用户约定采用单帧：一帧成功解码即发布、显示并供任务确认，不等待多帧。

`start_mission.sh` 也会将扫码器实际识别结果以 `[扫码成功] ...` 输出到运行终端，同时保留完整设备日志和任务确认事件。已经在运行的旧进程不热更新；不为更新输出而重启当前任务。

## 日志和完成判定

每轮目录为 `pi.yaml` 的 `runs` 下 `motion_trace_XXXXXX/`，默认 `~/jar_runs/`。保存：

- `mission.yaml`、`pi_config.yaml`、`mapping.yaml`、`camera.yaml`，以及选用时的 `odometry.yaml`：本轮配置快照。
- `bringup.log`、`mission.log`、`recorder.log`：设备、任务和记录器日志。
- `bag/`：话题记录；`mission_result.json`：任务结果。

遥控启动的早期输出另存仓库 `run/mission_remote_*.log`。同一日志根目录的会话锁防止重复启动。设备或记录器提前退出会停止整轮；任务进程退出码0仍须验证 `success:true`、四架依序送达和真实 END 确认，才能显示“完成”。

## 部署及维护

现有树莓派目录可直接使用上述入口。新设备按[部署指南](docs/TEAM_DEPLOYMENT_ZH.md)安装；`scripts/deploy_pi.sh ESP32_DEVICE MS200_DEVICE` 安装和构建，但不烧录或驱动小车。设备必须不同，优先使用实际存在的 `/dev/serial/by-id/` 路径。重复部署保留现场配置。

维护命令保留：

```bash
bash robot.sh check
bash robot.sh camera
bash robot.sh calibrate
bash start_mapping.sh
# 仅用于已有验收地图包的旧流程；不是当前现场默认入口：
bash robot.sh saved-map-mission --map "$HOME/jar_runs/map_site_01"
```

维护命令继续读取 `pi.yaml` 的 `site_reviewed` 和现场文件；相机标定见[相机指南](docs/CAMERA_MODULE3_CALIBRATION_ZH.md)，里程计标定见[标定指南](docs/ODOMETRY_CALIBRATION_ZH.md)。当前身份扫码模式不使用二维码尺寸测距，棋盘内参标定不是本场地正式入口的强制前提。保存地图维护流程仍要求其自车滤波、地图哈希及标定一致性。

当前组合版本已有9v7bBH连续实车成功证据。后续任务仍需现场复位和对应授权，不自动重放；卸货通道有界纠偏分支在该成功轮没有触发，仅有软件回归证据。
