# Gazebo 鲁棒性验证：2026-11-23

结论：未通过鲁棒性验收。正常场景有效，但真实障碍更新后的规划起点处理仍会导致任务失败。未部署实车。

## 实测环境与方法

Windows 宿主机 VMware Ubuntu 24.04、ROS 2 Jazzy、Gazebo 8.15.0。源码在 /home/student/recovery-validation-20261123 独立构建，5 个包构建成功。测试用独立 ROS domain 和 Gazebo partition。障碍为 Gazebo 静态 collision/visual 实体；未按场景名称修改控制算法。

## 结果

| 场景 | 实测结果 | 判定 |
|---|---|---|
| 初始 EGL 无头渲染 | 原始扫描 360 束均 inf，SLAM 全 unknown；曾产生空遮挡配置 | 环境无效，不计入几何算法通过率 |
| 正常场景 Xvfb | 360 束有限距离；遮挡标定保存加载、12 个测绘点、回到起点、地图保存；known/free fraction 均 1.0，2026 个采样点，返回位置误差约 0.0238 m | 本次完整任务通过 |
| 急停 | 持续发运动请求时输出归零 | 通过 |
| 传感器桥接和时钟暂停 | 修改前未触发有效超时；稳态时钟看门狗修复后归零 | 修复后通过 |
| 桥接恢复 | 恢复后重新收到非零运动输出 | 通过 |
| 起点旁细障碍 | 修改前退让终点不断后移而被地图拒绝；固定终点后一次退让 0.102 m，完成自车标定并进入 SURVEY；随后规划起点被膨胀障碍占用 | 恢复阶段通过，完整任务失败 |
| 封闭通道 | 有限退出：No observed collision-free recovery direction | 任务失败，没有无限重试；不作为任务成功 |
| 中央可绕行障碍 | 到达 waypoint 5 后开始绕行，在 (1.7213, 0.5960) 附近报 Survey pose blocked by prior or measured obstacle | 完整任务失败 |

没有针对整段测试采集 CAD 接触传感器或连续碰撞统计，因此不宣称“零碰撞认证”。故障注入的四项检查覆盖输出行为，不等同于电机物理停车距离测试。基础场景在最终新增观测门禁/恢复终点修改前运行；新恢复终点另有同场景定向复测，不能声称最终源码全部场景重复通过。

## 保留的最小修改

- 安全监督器用 STEADY_TIME 驱动检查，检测 ROS 时钟超过 2 秒未推进；原传感器及命令超时条件仍保留。
- 自动建图及遮挡学习拒绝完全无有限回波的扫描，避免把消息到达误认为观测有效。
- 显示环境存在时 Gazebo 使用 X/GL 路径，无显示时仍使用 headless-rendering；VMware 本次用 Xvfb 获得有效 GPU lidar 数据。
- 恢复控制保持连续低速输出，动作时长使用仿真时钟加墙钟看门狗；固定最多约 0.1 m 的恢复终点，按剩余距离检查扫掠，不把终点不断后移。
- 恢复的前向也检查可观测性；失败日志分别记录 observed、scan_clear、map_clear。
- 曾尝试允许间距增加的安全余量退出条件，但未解决实测失败，已撤回；未放宽正式碰撞门禁。

## 尚未解决的算法问题

SurveyPlan.path 要求起点在圆形膨胀后的自由网格；新 SLAM 障碍更新或定位偏移使当前位姿落入膨胀格时，立即异常退出。此时物理车体未必真正碰撞，但现有连接器没有从当前 SE(2) 位姿连接到可行路径的能力。应统一用车体扫掠可行性验证起点连接/局部轨迹，并明确空可行集的失败条件；不能简单忽略起点占用、删除障碍、缩小车体或添加针对这些坐标的分支。Nav2 自动导航全任务、动态行人、多种里程计漂移、实车雷达盲区尚未完成本轮端到端验收。

## 复现

构建并 source 工作区，在隔离仿真环境执行：

```bash
export ROS_DOMAIN_ID=94 GZ_PARTITION=jar_validation ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export LIBGL_ALWAYS_SOFTWARE=1 QT_QPA_PLATFORM=offscreen
xvfb-run -a -s '-screen 0 1280x720x24' python3 scripts/validate_mapping_scenarios.py detour --output /tmp/jar_detour_new
```

场景可选 baseline、rotation_obstacle、blocked_corridor、detour；输出目录必须全新。故障测试入口 scripts/validate_sim_faults.py，结果写入当前目录 runs/sensor_faults，需独立 domain/partition，重复运行先保留旧结果并切换新的工作目录。

## 验证与证据

离线完整测试：149 passed，8 skipped，3 subtests passed。Python 编译检查通过。测试脚本、恢复门禁和源码均在本项目中；所有原始报告、地图和日志在 validation/gazebo_robustness_20261123/runs。最终虚拟机源码摘要为 final_source_manifest.json，它不是此前每次运行的精确版本摘要。新场景入口已增加逐次源码哈希记录。

所有本轮 Gazebo 测试进程已退出，虚拟机保留运行。未启动或操作实车。
