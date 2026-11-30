# 手动开车标点与自动停车点校准

适用版本：2026-11-30 之后的当前源码。

## 1. 这个流程解决什么

先关闭自动任务，手动把小车开到希望自动任务停车的位置。车完全停稳后，记录 `map → base_link` 的：

```text
x      平面 X，单位 m
y      平面 Y，单位 m
yaw    车体朝向，单位 rad
```

然后把这些测量值写入 `config/mission_real_20261124.yaml`。下一次运行 `start_mission.sh` 时，自动任务读取新的点位。

## 2. 启动标点会话

先结束自动任务，把小车放在已核对的 START 标记上，车头对齐 `start_pose` 对应的朝向。在第一个树莓派终端执行：

```bash
cd ~/JackandRos
bash start_teach.sh --at-start
```

脚本启动 ESP32 底盘桥、MS200 雷达、AMCL 和 Nav2，并以配置中的 START 位姿初始化 AMCL。等待该终端进入遥控界面。

若要单独维护定位会话并从另一终端遥控，在第一个终端使用：

```bash
cd ~/JackandRos
bash start_teach.sh --localization-only --at-start
```

保持这个终端运行。会话就绪后，可从另一终端接入，见下节。

## 3. 核对定位并遥控

另开树莓派终端。如需核对标点会话，执行：

```bash
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=89 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
timeout 10s ros2 topic echo /odom --once
timeout 10s ros2 topic echo /scan --once
timeout 10s ros2 lifecycle get /map_server
timeout 10s ros2 lifecycle get /amcl
timeout 10s ros2 run tf2_ros tf2_echo map base_link
```

`/odom` 和 `/scan` 应有数据，`/map_server` 和 `/amcl` 应显示 `active`，`tf2_echo` 应持续输出车体位姿。两个终端使用相同的 ROS 域和发现范围。

接入已经由操作员启动并保留的定位会话时，在另一交互终端执行：

```bash
cd ~/JackandRos
bash start_teach.sh --teleop
```

遥控按键

```text
W/S    前后移动
A/D    左右横移
Q/E    转向
空格   停车
R/F    上升 20° / 下降 160°
```

## 4. 采集一个点位

在遥控终端以外的树莓派终端采集。先按目标表选择要修改的字段。

| 目标参数 | 写入字段 | 用途 |
|---|---|---|
| `start` | `start_pose` | 每轮 START 初始车体位姿 |
| `end-view` | `end_view_pose` | 最后识别 END 的车体停车位姿 |
| `end` | `end_pose` | END 的备用世界坐标位姿 |
| `qr-A` 至 `qr-D` | `rack_qr_view_xy` | A/B/C/D 的扫码停车点 `x,y` |
| `dock-view-A` 至 `dock-view-D` | `rack_dock_view_xy` | 架外接近停车点 `x,y` |
| `dock-refine-A` 至 `dock-refine-D` | `rack_dock_refine_xy` | 激光入架前的最终微调点 `x,y` |
| `drop-stage-A` 至 `drop-stage-D` | `drop_stage_xy` | 卸货前在通道中转正的车体点 `x,y` |
| `drop-A` 至 `drop-D` | `drop_x/drop_y/drop_yaw` | 卸货最终车体停车位姿，自动换算成货架中心 |

采集命令示例：

```bash
cd ~/JackandRos
timeout 30s bash teach_waypoint.sh --target drop-A --write
```

流程必须是：

1. 在遥控终端手动把车开到目标位置。
2. 松开所有移动键。
3. 按一次空格，确认车已经完全停止。
4. 至少等待 1 秒，让定位和滤波稳定。
5. 在采集终端执行 `teach_waypoint.sh`。
6. 检查输出的位置离散度。
7. 进入下一个点位，重复以上步骤。

## 5. 输出怎么判断

正常输出示例：

```text
target: drop-A
base_link: x=2.743000, y=0.571000, yaw=-3.139000 rad (-179.851 deg)
spread: x=0.42 mm, y=0.35 mm, yaw=0.081 deg
old: [2.7864955978824324, 0.5714401626405281, -3.139453006216251]
new: [2.700152..., 0.570783..., -3.139000...]
report: /home/ubuntu/jar_runs/waypoint_teach/drop-a_....json
updated: /home/ubuntu/JackandRos/config/mission_real_20261124.yaml
backup: /home/ubuntu/JackandRos/config/mission_real_20261124.yaml.before_teach_...
```

默认允许：

```text
x/y 离散度均不超过 10 mm
yaw 离散度不超过 0.5°
```

超过限制会拒绝写入。此时重新完全停车，等待 1 秒再采集，不能直接放宽门限。

不加 `--write` 时会显示测量值并保存采集报告。可先核对结果，再加 `--write` 写入任务配置。

```bash
timeout 30s bash teach_waypoint.sh --target drop-A
```

每次写入都在配置目录保留一份 `before_teach_*` 备份。采集原始样本和前后值保存在：

```text
~/jar_runs/waypoint_teach/
```

## 6. 不同点位的方向要求

### `start` 和 `end-view`

直接记录完整 `x/y/yaw`。车头方向就是以后自动任务采用的停车方向。

### `qr-A` 至 `qr-D`

只记录 `x,y`。自动任务会根据货架中心重新计算朝向，必须让车头指向对应货架中心。

采集器会检查当前 yaw。如果偏差超过默认 4.5°，拒绝写入。

### `dock-view-A` 至 `dock-view-D`

只记录 `x,y`，自动任务使用对应 `rack_yaw`。采集时车头必须接近该入架方向。

### `dock-refine-A` 至 `dock-refine-D`

这是激光闭环入架之前的最后车体点，只记录 `x,y`。最终进架位置仍由激光测量和闭环控制决定，不是固定 map 点。

### `drop-stage-A` 至 `drop-stage-D`

记录卸货通道中的转正停车点 `x,y`，车头必须与对应 `drop_yaw` 接近。

### `drop-A` 至 `drop-D`

把车体原点 `base_link` 开到希望的最终卸货停车位置，记录完整 `x/y/yaw`。

程序使用承载中心偏移反算：

```text
rack_x = base_x + cos(yaw) * SUPPORT_X - sin(yaw) * SUPPORT_Y
rack_y = base_y + sin(yaw) * SUPPORT_X + cos(yaw) * SUPPORT_Y
rack_yaw = base_yaw
```

`drop_x/drop_y` 保存换算后的货架中心坐标。

## 7. 一次标完多个点的顺序

建议按任务顺序：

```text
1. start
2. qr-A
3. dock-view-A
4. drop-stage-A
5. drop-A
6. qr-B
7. dock-view-B
8. drop-stage-B
9. drop-B
10. qr-C
11. dock-view-C
12. drop-stage-C
13. drop-C
14. qr-D
15. dock-view-D
16. drop-stage-D
17. drop-D
18. end-view
```

只标需要修正的点即可，不需要每轮全部重教。

每条命令替换目标名：

```bash
cd ~/JackandRos
timeout 30s bash teach_waypoint.sh --target qr-A --write
timeout 30s bash teach_waypoint.sh --target dock-view-A --write
timeout 30s bash teach_waypoint.sh --target drop-stage-A --write
timeout 30s bash teach_waypoint.sh --target drop-A --write
```

## 8. 标完后启动自动任务

先在遥控终端按 `Ctrl+C` 退出遥控。如果另有终端负责启动会话，再在那里按 `Ctrl+C`。确认标点节点已退出：

```bash
timeout 10s pgrep -af 'mission_node|controller_server|amcl|v8_serial_bridge|oradar_scan'
```

然后重新启动正式任务：

```bash
cd ~/JackandRos
timeout 3600s bash start_mission.sh
```

每次任务目录中的 `mission.yaml` 保存当轮实际使用的点位，可用于对比是否加载了新配置。

## 9. 不能直接手工标死的部分

取货进架最终位置不是普通固定 waypoint。它是：

```text
真实二维码确认
→ 架外激光测量架腿
→ 实时横向/航向/前后闭环
→ 举升容差核验
```

因此不要把取货进架终点硬写成一个 map 停车点。需要提高取货精度时，应校准：

- `rack_leg_x`
- `rack_leg_y`
- `rack_leg_radius`
- 雷达安装 `laser_x/y/z/yaw`
- 货物承载中心 `SUPPORT_X/SUPPORT_Y`

卸货最终停车点可以用 `drop-A` 至 `drop-D` 直接标定。
