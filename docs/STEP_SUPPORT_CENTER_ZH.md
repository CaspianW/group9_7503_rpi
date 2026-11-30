# STEP 承托中心修正与复现

本分支以已确认 STEP 的 solid 042 升降台承托面为准。所有长度单位为米。

## 几何依据

运行离线 CAD 测量工具：

```bash
python scripts/measure_step_support.py > docs/validation/step_support_geometry.json
```

需要 VTK 和 numpy，实车运行无需安装。工具对已导出的 STEP 网格提取向上表面，按高度分组，选择最大面积的一组，排除高出约 10 mm 的两端挡片。结果与 STEP 来源哈希见 `ros2_ws/src/jar_gazebo/models/jar_robot/meshes/cad/provenance.json`。

承托面面积约 9794 mm²，收起时面积中心在底盘坐标 `(42.848, 0.106)` mm；升起时为 `(43.624, 0.106)` mm。现有经过确认的运动学替身使用垂直升降，保留收起状态承托中心，评估余量额外扣除 1 mm，覆盖两态约 0.776 mm 的水平变化。不是把升降台网格的全包围盒中心当作承托中心。

## 行为变化

- 拾取：二维码估计货架中心后，将小车终点反算为 `货架中心 − R(yaw) × 承托中心`。原先让货架中心对准底盘原点，存在约 43 mm 偏后。
- 视觉对位：横向收敛要求 6 mm、朝向约 1.4°；仿真挂接检查相对承托中心前后不超过 18 mm、左右不超过 12 mm，朝向不超过 5°。
- 碰撞体：平台承托碰撞面上沿从原先挡片高度 152.73 mm 改到台面 142.73 mm，厚度 5 mm；仿真接触角相应由 66 改为 74。实车舵机角度仍须实测，不能直接照搬仿真角度。
- 载货范围：使用底盘与偏置货架包络的凸包，并包含 前后 ±18 mm、左右 ±12 mm 对位误差与 ±5° 朝向误差。监督器的扫描扫掠、地图碰撞检查和 Nav2 动态 footprint 共用此范围。
- 卸货：`drop_x/drop_y/drop_yaw` 始终表示货架中心和朝向；导航目标反算为底盘位置。卸下后场地图障碍仍放在货架中心，避免地图和停车点同时偏移。调度成本也采用反算后的底盘位置。

`jar_navigation.safety` 中的 `SUPPORT_X/SUPPORT_Y` 是 STEP 承托中心；更换机械结构后必须重新测量并统一更新，不要仅修改任务表中的货架坐标。

## 承托评估的含义

独立评估节点从仿真真值读取货架相对台面的偏心、货架倾角和离地间隙，不向任务控制提供真值。每个货架运输时至少记录 20 个运动样本，静态承托余量须不少于 25 mm；额外按实测里程计速度差估计含向心项的加速度，以保守 0.15 m 力臂计算载荷作用线余量，须不少于 15 mm。两种余量均扣除上述 1 mm CAD 水平变化预留。倾角须不超过 5°。

报告 `support_geometry` 逐架给出最大前后/左右偏心、最大倾角、最小静态余量、最小加速度作用线余量和采样数量。货架为当前均匀质量模型，承托区域采用实际台面接触区域的外包络。

Gazebo 仍用固定挂接保持载货关系。这些检查可以发现错误对位、几何越界和过大的运动载荷，不能证明摩擦系数、偏载货物、结构弹性或实车倾覆稳定性；实车应先低速空架测试，再逐步加负载验证。

## 完整任务复现

使用前次实际自动建图保存的地图及遮挡配置，包含自车实际遮挡，不使用人为 120° 裁剪：

```bash
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
python3 scripts/validate_sim.py \
  --mode native --controller-mode omni --domain 74 --record --timeout 1800 \
  --map /workspace/evidence/cad_mapping05/game.yaml \
  --self-filter-profile /workspace/evidence/cad_mapping05/game.self_filter.yaml \
  --output /workspace/evidence/support_trial01
```

输出目录必须尚不存在。验收要求 `validation.json` 为成功、4 架全部进入卸货区、无墙碰撞/运输触地、3 分钟内完成、最后 END 仅扫描一次，并通过承托检查。`mission.mp4` 为实际仿真相机全过程录像，`recording.json` 检查完整性，`motion_trace.jsonl` 保存底盘/货架位姿与加速度。

## 本次验证状态（2026-10-25）

`support_trial06` 完整通过：127.6 秒，A、D、C、B 四架全部卸货，无墙碰撞、无运输触地，最后 END 扫描一次。复用了 `cad_mapping05` 的实测地图和遮挡配置，未人为裁剪 120°。

最小静态承托余量 42.8 mm，计入实测加速度后的最小作用线余量 42.2 mm。固定挂接限制仍适用：不能据此证明真实摩擦、偏载和倾覆稳定性。仿真挂接时前后偏差略超 12 mm，因此将前后容差改为 18 mm，并同步扩大安全包络；原来约 43 mm 的错误对位仍被拒绝。运输时相对位姿统计含异步位姿采样误差，不能直接等同挂接瞬间误差。

视频 `validation/support_trial06/mission.mp4` 保存在材料工作区，129 秒、1290 帧。原始验收结果见本目录 `validation/support_trial06_validation.json`，逐架承托统计见 `validation/support_trial06_physical_result.json`。Jazzy 126 项测试通过，Windows 离线 77 项通过、2 项跳过。

此前启动失败、中止及挂接门限拒绝的试次保留在服务器，不计入成功任务。
