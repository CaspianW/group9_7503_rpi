# 近起点细障碍返航：几何复盘与修复

复现对象是上一轮 `rotation_obstacle`：场景在 `(0.412, 1.212)` 放置 12 × 12 mm 障碍，起点为 `(0.29, 1.09, 45°)`。原程序完成 12 个测绘点，返航时报告 `Survey pose blocked by prior or measured obstacle`。

## 失败快照揭示的两层问题

| 表示 | 原始终点车体与障碍表示的最小距离 |
|---|---:|
| Gazebo 场景精确几何 | 21.55 mm |
| 原始 20 mm SLAM 占用格 | 7.60 mm |
| 再投影到 25 mm 规划网格 | 0 mm，格子与车体重叠 |

20 mm 占用格的外接范围再次投影到另一网格，会把相交的整个目标格标为占用。随后保护层又按格子半对角线补偿，对近距细障碍过于保守。另一方面，圆形膨胀网格证明的是车体在该位置可任意旋转；它不允许“先在宽处对正朝向，再平移进入”的终点。

原始 SLAM 格也不是数学中心无条件可停的证据：7.60 mm 小于保留的 8 mm 运动安全余量，且还有格子覆盖补偿。因此没有强行允许驶向中心，而是使用既有 **25 mm 到位容差**。该容差未扩大。

![同一失败快照的重投影网格与原始网格对比](../validation/return_clearance_20261124/return_clearance.png)

## 实现

- 圆形膨胀网格继续用于全局路线和旋转净空检查。
- 定向车体检查与运动监督器改用同一张原始 SLAM 格网。保留原分辨率、格子位置和旋转角度；已测占用格全部原样保留。格网外的已测场地由原有场地先验覆盖，场外仍不可通行。
- 返航先寻找能在固定朝向下接入终点到位区域的连接段，在外侧完成朝向调整，再以不超过 0.03 m/s 平移进入。四分之一原有到位容差预留给跟踪误差，最终仍检查原始起点的位置和朝向误差。
- 未缩小车体、8 mm 运动余量或栅格半对角线补偿，未关闭扫描/地图碰撞检查。

离线失败快照得到连接点 `(0.2625, 0.9875)`、末端参考 `(0.2775, 1.09, 45°)`，后者离原始起点 12.5 mm。1000 个原始占用格全部保留；在原目标内部加入真实占用格时，规划仍拒绝，场外目标也仍拒绝。

## 验证记录

相关离线测试 46 项通过；独立工作区构建五个 ROS 包成功；Linux ROS 全量测试 260 项通过。

原失败细障碍场景完整复测通过：12点、返航、保存完成，已知/自由覆盖率均100%。实际运行中的末端目标仍是原始 `(0.29, 1.09, 45°)`，无需偏移候选点；不同运行的 SLAM 占用格会有所变化，旧快照回放的12.5 mm偏移仅为该旧地图的可行解。

四个 Gazebo 场景均已结束，使用同一版本代码，没有为各场景分别调小余量。

| 场景 | 任务结果 | 真值返航位置/朝向误差 | 注入障碍最小采样间隙 | 重叠样本 |
|---|---|---|---:|---:|
| 近起点12 mm细障碍 | 完整通过，12点、返航、保存；覆盖100% | 3.94 mm / 1.31° | 11.41 mm | 0 / 9863 |
| 普通建图 | 完整通过，覆盖100% | 6.88 mm / 1.28° | 无注入障碍 | 0 / 8636 |
| 中央障碍绕行 | 完整通过；已知99.06%、自由98.37% | 6.55 mm / 1.34° | 77.93 mm | 0 / 10517 |
| 永久堵路 | 三次恢复后明确失败，未写成任务完成 | 未返航，不适用 | 36.18 mm | 0 / 1261 |

堵路场景最终报 `Obstacle recovery exhausted; inspect scan/profile and surroundings`，运动状态为 `obstacle`。其失败发生在标定阶段，不是完整测绘完成；这里只证明这次改动没有放行该真实阻挡。三个成功场景均完成自车遮挡标定文件的保存、加载验证；仿真文件不应直接当成实车标定结果。

真值观察器只订阅 Gazebo 位姿，不向控制或定位发布任何数据。它以约 50 Hz 样本计算矩形车体与注入障碍的几何间隙，并独立计算最终位置/朝向误差；这不是物理接触传感器，也不代表实车电气或机械验收。

## 证据与复现

运行环境为 Ubuntu 24.04 虚拟机、ROS Jazzy、Gazebo Harmonic，独立工作区 `/home/student/return-20261124`。虚拟显示与软件渲染保证雷达有效出数。全部场景实验进程已结束。

- [旧失败快照几何回放](../validation/return_clearance_20261124/replay.json)及[回放脚本](../validation/return_clearance_20261124/replay.py)
- [近起点任务记录](../validation/return_clearance_20261124/runs/rotation_obstacle/mapping_report.json)及[独立真值记录](../validation/return_clearance_20261124/runs/rotation_obstacle/geometry.json)
- [中央绕障任务记录](../validation/return_clearance_20261124/runs/detour/mapping_report.json)
- [永久堵路失败记录](../validation/return_clearance_20261124/runs/blocked_corridor/survey.json)
- [260项测试日志](../validation/return_clearance_20261124/tests.log)、[五包构建日志](../validation/return_clearance_20261124/build.log)、[实现差异](../validation/return_clearance_20261124/implementation.diff)
- [源码一致性校验](../validation/return_clearance_20261124/verification.json)：56个源码/测试文件与本地逐文件SHA256匹配。

原始归档 `return-evidence.tar.gz` 的 SHA256 为 `abad142b35c5dc7f953f8f5f8abedf42dafdd63db4a298de65fe3393cf3aafd1`。当前证据是四个固定场景各一次完整运行及旧快照回归，不代表全部障碍分布、定位噪声或实车载荷均已覆盖。实际 Pi 安装、供电、USB和机械验收仍见[发布验收表](RELEASE_ACCEPTANCE_20261124.md)。
