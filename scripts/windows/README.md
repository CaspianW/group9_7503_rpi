# Windows 一键启动脚本（Group 9 / Yahboom v8）

无需外部 Python 依赖（仅标准库 + Windows 自带 OpenSSH），启动后会自动弹出独立的第二个 **QR Code Monitor** 窗口实时显示 6 点位扫码清单。

## 1. 一键手动遥控（50 Hz 实时按下/松手即停）

```powershell
python "scripts\windows\win_teleop.py" --host <Pi用户名>@<Pi地址> --remote-dir ~/group9_7503_rpi
```

- 按住 `W/S/A/D` 前后左右移动（默认 `0.50 m/s`），`Q/E` 旋转（默认 `0.80 rad/s`），按住 `Shift` 慢速微调（`0.45x`）
- **松手 10 ms 内立即停车**，切出窗口（Alt+Tab）自动停车
- `R` 抬升（20°），`F` 下降（160°），`X` 急停，`G` 解除急停，`P` 打印扫码汇总，`ESC` / `Ctrl+C` 干净退出
- 树莓派端自动调用 `scripts/remote_teleop_rx.py`：走 `/cmd_vel_teleop` + `/teleop_active` → `motion_supervisor`（自动关闭遥操避障并校验），升降走 `/lifter_command`（20°/160°），自动启动扫码并实时同步到 Windows 第二个窗口

## 2. 一键自动任务（START → A/B/C/D → END）

```powershell
# 默认启动正式任务 start_mission.sh
python "scripts\windows\win_auto_mission.py" --host <Pi用户名>@<Pi地址> --remote-dir ~/group9_7503_rpi

# 可选：启动 AutoMapV2
python "scripts\windows\win_auto_mission.py" --host <Pi用户名>@<Pi地址> --mode v2

# 可选：仅预热 prepare_online.sh
python "scripts\windows\win_auto_mission.py" --host <Pi用户名>@<Pi地址> --mode prepare
```

- 可通过环境变量 `GROUP9_PI_HOST` 和 `GROUP9_PI_DIR` 固定默认主机和树莓派目录，省去每次传 `--host` / `--remote-dir`。
- 按 `Ctrl+C` 会向树莓派发送 `ABORT`，触发 `start_mission.sh` 的 `cleanup` 钩子安全停车并保存日志和 rosbag。
