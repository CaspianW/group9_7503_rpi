# 2026-11-24 完整 Gazebo 场景复测

结论：起点连接修改使可绕行障碍场景完整通过；仍未通过全部可完成场景的鲁棒性验收，剩余明确缺口是测绘目标被实测障碍占用时缺少目标调整。

## 环境和版本

VMware Ubuntu、ROS 2 Jazzy、Gazebo Harmonic；隔离工作目录 /home/student/retest-20261124。5 个包构建成功，使用 Xvfb 确保雷达渲染有效；原始扫描实测 360 束有限距离，SLAM 输入约 348 束有限距离。ROS_DOMAIN_ID=96、独立 Gazebo partition。四轮串行使用同一份固定源码，各轮 source_manifest.json 完全一致。没有中途修改算法或验收阈值，没有操作实车。

## 完整任务结果

| 场景 | 结果 | 证据 |
|---|---|---|
| baseline | 通过 | 完成 12 点、返回起点、保存地图；known/free 均 100%；约 641 秒到 SURVEY_COMPLETE |
| rotation_obstacle | 失败 | 退让两次，各约 10.2 cm，标定完成并走完 7 点；下一个目标点被占用 |
| detour | 通过 | 完成 12 点、返回起点、保存地图；一次约 10.14 cm 恢复；保存地图 known=99.1115%，free=98.3218%；约 791 秒到 SURVEY_COMPLETE |
| blocked_corridor | 任务失败，有限退出 | 三次恢复后 Obstacle recovery exhausted；不把安全退出计作任务成功 |

通过场景均校验了本轮遮挡文件保存、加载及哈希，再执行测绘和保存地图。上表 elapsed 是节点记录的运行耗时，不是实时性能保证。返回位置是里程计/规划坐标，不是外部真值精度认证。

## 剩余失败定位

rotation_obstacle 失败时机器人位姿约 (1.13684, 0.98747, 3.14033)，回放 failure_map.json 确认当前位置仍在自由网格。预设第 8 个测绘点 (0.3375, 0.9875) 被占用，plan.path 同时报出通用的 Survey pose blocked by prior or measured obstacle。因此不能把这次失败再归为“起点连接未生效”。

下一步应在已测地图上重新选择可达观测目标，并维持覆盖验收；不能直接删除被占用目标后宣布成功，不能忽略真实障碍，也不应新增针对场景坐标的特判。

## 检查与边界

完整离线回归：150 passed、8 skipped、3 subtests passed。本轮没有重跑急停和传感器桥接故障注入；它们的证据在 2026-11-23 报告中。没有全程 CAD 接触传感器或连续碰撞统计，不能据此声称零碰撞认证。没有验证 Nav2 完整搬运、动态障碍、多次随机种子或实车。每个场景本轮仅一次运行，不代表统计可靠性。

所有测试进程已退出，虚拟机保留运行。

## 原始证据

validation/gazebo_retest_20261124/summary.json：机器可读汇总。
validation/gazebo_retest_20261124/runs/<scenario>/：mapping_report.json、survey.json、source_manifest.json、日志、世界文件，以及成功地图或失败地图。
validation/gazebo_retest_20261124/evidence.tar.gz：整轮归档。

复现：source ROS 和构建工作区，设置独立 ROS_DOMAIN_ID/GZ_PARTITION 后，执行 xvfb-run -a -s '-screen 0 1280x720x24' python3 scripts/validate_mapping_scenarios.py detour --output 新目录。其余场景名称见上表。
