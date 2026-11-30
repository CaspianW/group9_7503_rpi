# 无实车部署链路实验（2026-11-24）

用户确认本轮无实车。实验在 Ubuntu 24.04 x86_64、ROS 2 Jazzy、Gazebo Harmonic 虚拟机中进行；不连接历史树莓派地址，不刷写任何实物。

## 连线与执行边界

| 实际部署链路 | 本轮替代与实际执行内容 |
|---|---|
| Pi USB → CP2102 → ESP32-S3 UART0，921600 8N1 LF | Linux PTY + 原版 `v8_serial_bridge`；协议/状态模型接收 STOP、STATUS、E、A、V |
| ESP32 GPIO43 TX / GPIO44 RX | PTY 字节流替代电气接口；没有模拟电平、线束或 USB 电源 |
| ESP32 电机输出、编码器输入 | Gazebo 执行速度并返回实测运动速度，换算四轮反馈；不模拟真实 PID、电流、打滑标定或编码器中断 |
| S1 GPIO8 升降舵机 | 串口模型按 500 ms 停车等待、45°/s 标称行程、500 ms 稳定等待计算禁行时长，不模拟舵机动力学；状态机另以原始生产 C++ 源码在主机运行，PWM/时钟/底盘禁行接口替身 |
| Pi USB → MS200，230400 | Gazebo 激光回波编码为 47 字节 MS200 帧，经第二 PTY 交给固定版本真实 `oradar_lidar` 驱动 |
| Pi bringup | 原始 `bringup.launch.py` 启动串口桥、MS200、TF、运动监督器；本轮此项关闭相机与 QR，采用几何自车滤波 |

ESP32 配置为 `esp32:esp32:esp32s3:CDCOnBoot=default,FlashSize=4M`，Arduino-ESP32 3.3.12。此构建禁用 USB CDC，源码 `Serial` 分支使用 UART0。**A,25 上升，A,200 下降**。模型和主机测试不等于在仿真器执行 ESP32 二进制。

## 本轮发现与修复

1. 固件源码上升端点仍间接引用 250° 上限：改为 25°，保留 200° 下降及稳定后允许行驶的联锁。新源码已针对 ESP32-S3 编译，匹配的四个刷写文件和哈希位于 `firmware/v8_s3/dist/manifest.json`，未烧录。
2. MS200 原驱动把串口当前积压量直接作为栈缓冲区读取长度，联合实验出现 `stack smashing detected`：限制读取量为缓冲区容量，剩余字节留待下次读取。
3. MS200 原驱动关闭串口后才等待接收线程，实验出现 `FD_SETSIZE` 越界终止：先请求线程退出并等待，再关闭描述符。接收等待有 500 ms 上限。
4. 验证脚本固定等待启动 8 秒会把虚拟机启动慢误报成驱动失败：改为等待实际扫描、里程计和 Gazebo 反馈，最多 30 秒。
5. MS200 已打开的设备断开后，原驱动不会重新打开路径；PTY 重新枚举实验失败。增加扫描超时后的断开与重新连接，以稳定设备路径打开新的端口。连接失败间隔 1 秒，不用忙等；监督器继续负责超时停车。
6. bringup 优先选择安装脚本构建的 `oradar_lidar`，避免同时存在旧 `oradar_lidar_ms200` 包时绕过修复。

驱动修复已固化到 `scripts/install_ms200.sh`，上游固定提交仍为 `4d1751375857857ae674f3826518b8c06e81c905`。安装脚本重复执行仍保留这些修复。

重新枚举实验保留稳定软链接名称、替换其背后的 PTY。实机需同样使用稳定 by-id/by-path 或已配置的 udev 链接；若只配置 `/dev/ttyACM0` 而重插后变成 `/dev/ttyACM1`，驱动不会猜测并连接另一设备。

## 已执行证据

- 串口联合检查：最终 21/21 通过。覆盖启动握手、串口独占、缺失轮校准禁止运动、200 反馈和实际行驶、升降中禁行、25 反馈、状态断流、复位、串口拔插、新命令恢复、CRC 拒收、雷达断流/恢复、桥进程被杀后的模型看门狗和雷达干净退出。358 条射线与原始 Gazebo 扫描配对，距离误差中位数 0.43 mm。
- 恢复时间单独记录：一次固定等待 3 秒的 CRC 恢复检查失败；改为显式测量、10 秒截止后，实际 CRC 恢复 6.27 秒、普通断流恢复 0.95 秒。不能声称所有恢复均在 3 秒内；几何精度仅表示模拟编码/解码一致，不代表 MS200 实物精度。
- 生产 bringup 联合检查：增加雷达重新枚举后 15/15 通过，包含重新打开设备和正常关闭。首轮测试清理时向 launch 和子节点同时发 SIGINT 产生重复中断；改为向 launch 发送一次，由它转发后复验通过。
- 生产底盘/升降 C++：直接编译 `lifter_controller.cpp` 和 `chassis_controller.cpp`。验证端点、停车等待、稳定后解除禁行、中途 STOP、运动中拒绝换目标、PWM/电机故障、无校准禁行、150 ms 看门狗、重新使能不重放旧命令及毫秒计时器回绕。实际电机 PID 和编码器硬件未执行。
- 固件包校验：四个文件地址、大小、SHA256 和源码 SHA256 一致；这只验证构建产物一致性，不代表烧录或 NVS 断电恢复通过。
- Linux ROS 全量测试在虚拟显示下 256/256 通过；之后增加的生产底盘 C++ 测试及固件一致性专项 3/3 通过。

## 复现

在已经安装 ROS Jazzy/Gazebo 并构建项目的 Linux 环境，先执行 `bash scripts/install_ms200.sh`，然后：

```bash
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
source "$HOME/jar_drivers_ws/install/setup.bash"
export ROS_DOMAIN_ID=100 GZ_PARTITION=jar_deployment_sil
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export LIBGL_ALWAYS_SOFTWARE=1 QT_QPA_PLATFORM=offscreen LP_NUM_THREADS=2 OMP_NUM_THREADS=1
xvfb-run -a python3 scripts/validate_v8_sil.py --output runs/uart_new
xvfb-run -a python3 scripts/validate_deployment_sil.py --output runs/deployment_new
python3 -m pytest -q tests/test_firmware_host.py
```

输出目录必须未存在；每次保留 `report.json`、串口命令记录和进程日志。串口模型的里程计积分采用主机时钟，Gazebo 可能低于实时速度，因此不用于声称里程计精度已验证。

## 仍不能由本轮证明的内容

ARM64 干净系统安装、真实 USB 重枚举/权限、CP2102 电气、供电温升、NVS 持久化、编码器极性、舵机力矩与限位、载荷和掉货检测均没有实物证据。几何滤波链路测试不替代真实自车遮挡标定；完整 SLAM/导航/搬运结果另见场景报告，不能将这里的串口检查通过当成完整搬运成功。
