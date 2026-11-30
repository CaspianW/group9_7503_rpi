# 2026-11-23 部署日志审计

依据用户提供的 SESSION_LOG_2026-11-23_ZH(1).md。记录中的命令仅作为历史证据，不作为本次执行指令。

## 已确认与未确认

- 保存：补齐配套 bootloader（0x0）、分区表（0x8000）、boot_app0（0xe000）后，SAVE_CAL 和复位恢复通过。不能把仅刷应用作为新板完整部署；未证明 Flash 硬件损坏。
- 电机：四轮掩码 15、方向 1,1,-1,-1、PWM 上限 716，悬空前进通过；不代表落地里程计已标定。
- 设备：新板 by-id 改变、/dev/oradar 缺失；部署必须显式选择不同设备，并检查权限和占用。
- live1：有 No fresh v8 STATUS/MOTOR response，也有初始升降 UNKNOWN 不发布角度。两个问题不能合并为单一根因。
- live2：CALIBRATE 后 obstacle，尚无 SAVED/loaded 成功证据。自车回波和真实近障碍尚未区分；不得关闭自动避障来强行通过。
- SSH banner 超时：不能据此认定车已断电，也不能证明急停送达。
- 日志中的旧方向定义作废：实车上升 25、下降 200。all-settled 已有稳定角度后的底盘放行修复。

## 一键安装入口

在已安装 ROS 2 Jazzy 的 Ubuntu 24.04 arm64 树莓派，解压源码后执行：

```bash
bash scripts/deploy_pi.sh /dev/serial/by-id/usb-Silicon_Labs_ea60_0001-if00-port0 /dev/ttyACM0
```

脚本检查串口、权限、占用，调用现有安装和固定版本雷达驱动脚本，构建后验证包可发现，生成同时加载驱动和项目工作区的 start_mapping.sh。需要网络及 sudo；缺少 fuser 时先安装 psmisc。雷达若有稳定 by-id 应传稳定路径。安装不会刷固件或启动运动。

现场准备后启动自动建图（会下降机构并尝试行驶）：

```bash
bash start_mapping.sh --output "$HOME/jar_runs/map_$(date +%Y%m%d_%H%M%S)"
```

这只是安装/构建入口，不是实车验收通过证书。首次 ROS 安装、匹配固件刷写、机械检查、标定和近距回波定位不能由当前脚本自动完成。输出目录必须全新；失败后检查 mapping_report.json、survey.json 和日志。自车标定需 SAVED、文件生成及匹配文件 loaded 同时成立。

## 下一次实车验收

2026-11-24 用户确认无实车，本轮已改为虚拟串口连接生产驱动与 Gazebo 的[部署链路实验](DEPLOYMENT_SIL_20261124.md)。配套新固件产物在 `firmware/v8_s3/dist`，未烧录；以下实车项目继续保留为未验收项。

验证冷启动校准恢复、STATUS/MOTOR 持续新鲜、下降 200 后运动许可、scan/odom/TF/map 持续更新、现场停车链路；保存触发 obstacle 时的原始/过滤扫描及监督器状态，确认扇区和距离。通过后才验收完整建图、保存和重新加载定位。源码修改未改变旧固件二进制，禁止混包。
