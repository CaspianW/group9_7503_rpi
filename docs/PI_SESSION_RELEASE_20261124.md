# 树莓派一条龙入口验收

## 本次变更

- `robot.sh` 提供 `check / camera / calibrate / map / mission`。所有启动统一读取 `~/.config/jackandros/pi.yaml`，保留原低层ROS命令。
- `start_mapping.sh`、`start_mission.sh` 保留脚本方式；遥控界面“开始自动搬运”及字母 **O** 调用同一个 `start_mission.sh`。
- 纠正 `open_remote.sh` 遗留的下降250及升降键交换，统一R上升25、F下降200。打开窗口不主动抢占控制，空格立即请求人工停车并取消界面任务。
- Linux文件锁拒绝重复会话；运行目录不覆盖；退出回收本会话进程组；只有任务报告明确成功才返回成功。
- 实测里程计 `final.yaml` 自动登记，建图与任务加载相同参数；改动参数后拒绝复用旧地图。
- 成功实车地图才更新当前地图指针；检查地图/遮挡哈希、原始场地和起点一致性、雷达安装参数。新任务不重新学习遮挡，不接受仿真地图或失败地图。
- 搬运启动前检查新鲜有效扫描、编码器就绪后发布的里程计、图像、标定CameraInfo、当前遮挡哈希及 `/cmd_vel`、`/odom`、`/scan` 唯一发布者；之后继续由原任务检查Nav2/定位、升降反馈和真实START码。
- 配置生成保留已有现场文件；首次安装的示例坐标须现场复核。部署补齐Tk、相机标定工具和串口占用检查工具；缺相机驱动时在隔离工作区构建。

## 验证

最终Linux ROS全量 **277 passed in 38.90s**，五个ROS包构建通过。覆盖字母O与按钮共用入口、长按/重复点击只启动一次、真实Bash/Python子进程启动和空格取消、终端Ctrl+C关闭遥控程序时取消任务、跨会话文件锁、异常/中断回收进程、陈旧里程计/无有效扫描/未标定相机/错误遮挡哈希拒绝启动，以及旧端点和不匹配地图/标定拒绝。

证据位于 [validation/pi_session_20261124](../validation/pi_session_20261124/)：包含[测试日志](../validation/pi_session_20261124/tests.log)、[构建日志](../validation/pi_session_20261124/build.log)、[遥控界面截图](../validation/pi_session_20261124/remote.png)和[源码校验](../validation/pi_session_20261124/verification.json)。69个本轮源码/测试文件与运行工作区SHA256完全一致。ROS实时输入门禁使用真实DDS消息验证；它不是CSI/串口硬件输入验收。

本次没有把模拟扫码或模拟标定登记成实车成功；界面真实脚本测试运行的是无运动的测试子进程，验证按钮到进程启动/取消的路径。原搬运算法保持不变，未把此前的Gazebo完整搬运结果冒充本次实车入口的物理搬运结果。

没有改变搬运算法、8 mm运动余量或真实扫码规则。本次自动化面向已有Ubuntu24.04 ARM64/Jazzy系统；没有进行ARM64实机安装、CSI图像、固件烧录或带载验证。固定相机源码安装器尚需在目标Pi上构建验收，不能把脚本语法检查当成驱动构建成功。

相机安装方式依据 [camera_ros上游构建说明](https://github.com/christianrauch/camera_ros#build-instructions)与[libcamera构建依赖](https://libcamera.org/getting-started.html#dependencies)，新工作区固定到camera_ros `9e94b5b6d6cacbe77dc893d54735f06b4a2fd16f`、Raspberry Pi libcamera `670581c2f85fed5b4596bc19275748a7b8316579`；已安装驱动不被强制更新。安装后仍需检查相机实际枚举和内参。

操作顺序与故障定位见[实车操作单](../START_HERE_ZH.md)。已有算法证据见[返航修复](RETURN_CLEARANCE_20261124.md)、[部署串口SIL](DEPLOYMENT_SIL_20261124.md)与[历史完整搬运](REMAINING_EXPERIMENTS_20261124.md)。
