# 组员从零部署手册：ESP32-S3、树莓派、建图与搬运

2026-11-24 v8 更新：上升 25、下降 200。当前安装入口见[部署日志审计](DEPLOYMENT_AUDIT_20261123.md)，匹配 ESP32-S3 源码与启动文件见 [firmware/v8_s3](../firmware/v8_s3/README.md)，无实车链路实验见[部署 SIL 报告](DEPLOYMENT_SIL_20261124.md)。下文 micro-ROS 固件步骤仍仅供旧协议使用。

适用分支：`feat/omni-reverse-navigation`。核对日期：2026-10-25。按顺序完成第 1～8 步；以后每次开机主要执行第 8 步。命令默认在树莓派 **Ubuntu 24.04、64 位、Bash** 中执行；烧录也可在另一台 Ubuntu 电脑上进行。

每一步报错或检查不通过，先解决再继续；“有文件”“包能编译”不等于通信、标定或实际动作已经通过。

**已烧录 v8 文本固件的组员请先用 [v8 台架联调入口](../README.md#树莓派连接-v8-固件)。** 第 2.4、3、5.1–5.3 节的 micro-ROS 编译、烧录与标定步骤适用于旧固件。更新 v8 时保留车轮标定，按实际固件核对任务参数中的升降端点，空载逐步确认舵机行程和车轮方向，再进行建图和任务部署。

当前已通过的是 Jazzy/Gazebo 仿真：同一实测仿真地图下，四件搬运 125.8 秒，END 最后扫描一次。下面的安装、接线和标定仍需要组员在实物上逐项完成；不能把仿真地图、遮挡文件、轮径或相机位置直接当成实车测量结果。[完整仿真证据](VALIDATION.md)、[全向导航配置](OMNI_NAVIGATION.md)。

## 操作前先认识四个目录

| 目录 | 用途 |
| --- | --- |
| `~/JackandRos_Slam` | 本仓库；ROS 节点和 ESP32-S3 固件 |
| `~/jar_drivers_ws`、`~/microros_ws`、`~/camera_ws` | 雷达、micro-ROS agent、相机驱动 |
| `~/.config/jackandros` | 本组实测参数和统一终端环境 |
| `~/jar_maps/field_01` | 某一次成功建图输出；后续任务成套复用 |

全程用普通用户编译，不要用 `sudo colcon build` 或 `sudo pio`。文中 `YOUR_ESP32`、`YOUR_MS200` 是需要替换的串口占位符。主流程不需要在树莓派安装 Gazebo，也不需要把 STEP 传到实车。

## 1. 安装系统与 ROS 2 Jazzy

### 1.1 系统

用 Raspberry Pi Imager 给树莓派 5 写入 **Ubuntu 24.04 LTS arm64**；需要在树莓派上打开相机标定窗口时，选 Desktop 或配置可显示图形窗口的远程桌面。首次启动完成账号、网络、SSH 设置。

```bash
cat /etc/os-release
uname -m
locale
```

**成功检查点：**`VERSION_ID="24.04"`、`aarch64`，locale 支持 UTF-8。22.04/Humble、32 位系统不属于本指南环境。

### 1.1A 电脑不接数据线：Wi-Fi + SSH

电脑和树莓派可以通过同一个 Wi-Fi 或手机热点通信。树莓派与 ESP32、雷达、摄像头仍需各自的硬件连接；无线连接不替代当前固件使用的串口。下面区分 **Windows 电脑的 PowerShell** 和 **SSH 登录后树莓派的 Bash**，不要在 Windows 本地直接执行 apt/ROS 命令。

首次配置需要以下两条路径中的一条；不是必须有显示器：

**路径 A：Imager 支持此 Ubuntu 镜像的系统自定义。**选择 Pi 5、Ubuntu 24.04 arm64，进入系统自定义，填写主机名（如 `jar-pi`）、自己的用户名、Wi-Fi 名称/密码与地区，并开启 SSH。根据界面选择密码或公钥认证。只有所选镜像提供这些选项时才使用此方式，不能假设所有第三方镜像都支持。[Imager 官方说明](https://www.raspberrypi.com/documentation/computers/getting-started.html)。写卡前确认目标 SD 卡；已有系统与地图先备份，不为开启 SSH 直接覆盖原卡。

**路径 B：Ubuntu Server 镜像不提供自定义界面，使用首次启动 cloud-init。**使用 Ubuntu 24.04 **preinstalled-server-arm64+raspi** 镜像，写卡后、**第一次开机前**，把卡插回电脑。打开能被 Windows 读取的 FAT 启动分区（常见名 `system-boot`），编辑已有 `network-config`、`user-data`，保留 `meta-data`。文件名不加 `.txt`，用 UTF-8 和空格缩进；不要套用 Raspberry Pi OS 的空白 `ssh` 文件方法。[Ubuntu 无显示器配置依据](https://ubuntu.com/hardware/docs/boards/how-to/special_hardware/headless-usage/)。

先在 **Windows PowerShell** 创建 SSH 密钥；已有该密钥时不覆盖：

```powershell
if (-not (Test-Path "$env:USERPROFILE\.ssh\id_ed25519")) {
    ssh-keygen -t ed25519 -f "$env:USERPROFILE\.ssh\id_ed25519"
}
Get-Content "$env:USERPROFILE\.ssh\id_ed25519.pub"
```

设置密钥口令时记住它；之后 SSH 提示的可能是密钥口令而非树莓派账号密码。把 `.pub` 输出的**完整一行公钥**填入下面配置；私钥文件留在电脑，不复制到 SD 卡。

`network-config` 示例（替换 Wi-Fi 名称和密码；这是普通个人 Wi-Fi/热点配置，不适用于需要网页认证的校园网）：

```yaml
version: 2
ethernets:
  eth0:
    dhcp4: true
    optional: true
wifis:
  wlan0:
    dhcp4: true
    optional: false
    access-points:
      "YOUR_WIFI_NAME":
        password: "YOUR_WIFI_PASSWORD"
```

`user-data` 示例（此路径统一创建 `robot` 用户；公钥占位符必须替换）：

```yaml
#cloud-config
hostname: jar-pi
manage_etc_hosts: true
users:
  - name: robot
    groups: [adm, sudo, dialout]
    shell: /bin/bash
    sudo: ["ALL=(ALL) NOPASSWD:ALL"]
    lock_passwd: true
    ssh_authorized_keys:
      - "ssh-ed25519 REPLACE_WITH_YOUR_COMPLETE_PUBLIC_KEY"
ssh_pwauth: false
runcmd:
  - [systemctl, enable, --now, ssh]
```

该示例使用公钥登录、禁用 SSH 密码登录，sudo 沿用免密码管理方式。用户名是 `robot`，不是 `root`、默认 `pi` 或云服务器账号。保存并安全弹出卡，插入树莓派供电，保持热点开启，给首次初始化留出数分钟。Wi-Fi 密码包含引号/反斜线时按 YAML 规则转义，不能原样破坏字符串。

**成功检查点：**路由器/热点能看到新设备，并最终能通过下面的方法登录。cloud-init 主要处理首次启动；已有系统启动过后，重新改 FAT 分区文件不保证重新应用。已有系统有可用本地终端时，可在树莓派执行 `sudo apt install openssh-server`、`sudo systemctl enable --now ssh` 并配置网络；没有网络、显示器或其他管理通道时，需关机取卡离线修复，或备份后按首次启动路径重装，不能从未联网的电脑远程“打开”树莓派 SSH。

### 1.1B 找到树莓派 IP 并首次登录

优先打开路由器管理页面或手机热点的“已连接设备”，查 `jar-pi` / Ubuntu 设备的 IPv4 地址；必要时通过树莓派开关机对比设备列表，区分电脑自身地址。不要把互联网出口 IP 当成本地设备 IP。可以在路由器为该设备保留 DHCP 地址，减少下次换 IP。

下面的 `192.168.1.50` **只是例子，全部替换成查到的地址**。在 Windows PowerShell：

```powershell
Test-NetConnection 192.168.1.50 -Port 22
ssh robot@192.168.1.50
# 明确指定刚才生成的密钥时：
ssh -i "$env:USERPROFILE\.ssh\id_ed25519" robot@192.168.1.50
```

路径 A 使用自己的用户名；密码认证时输入安装时设置的密码，输入过程中屏幕不显示字符是正常现象。第一次连接核对是本机树莓派后接受主机指纹。连接成功显示类似 `robot@jar-pi:~$`，后续本指南 Bash 命令才是在树莓派执行。这里使用默认 SSH 端口 22，与之前云服务器的 17636 无关。

`ssh robot@jar-pi.local` 可作为可选尝试，但依赖主机/客户端的 mDNS 支持；Ubuntu Server 不保证默认可用，`.local` 失败时直接使用设备 IP，不把它视为树莓派未启动。只用 `arp -a` 也不能保证发现尚未通信的设备。

登录后在 **树莓派 Bash** 确认：

```bash
hostname
hostname -I
whoami
cloud-init status --wait
```

**成功检查点：**显示预期主机名/用户名，有无线网卡 IP，首次 cloud-init 完成。若状态为 error，在树莓派检查 `sudo tail -n 80 /var/log/cloud-init-output.log`，不要把仍在初始化当作安装已成功。

| SSH 现象 | 处理 |
| --- | --- |
| `ssh` 命令不存在 | Windows“可选功能”安装 OpenSSH 客户端后重开 PowerShell；也可使用已有 SSH 客户端 |
| 热点没有树莓派 | 检查 SSID/密码、系统镜像和 cloud-init YAML、供电/启动情况；更换普通个人热点，先排除校园网认证 |
| `Connection timed out` / 22 端口不通 | 检查最新 IP、电脑是否在同一可互访局域网；访客 Wi-Fi、校园网或热点可能隔离客户端，换私人网络验证 |
| `Connection refused` | 对应设备已回应，但 SSH 服务可能未就绪/未开启；等待首次初始化，有本地管理通道时检查 `systemctl status ssh` |
| `Permission denied (publickey)` | 核对 robot/自定义用户名、公钥是否完整、客户端是否选中对应私钥；路径 B 本来不接受账号密码 |
| 主机密钥变化提示 | 先确认是否自己重装了这台 Pi、IP 是否被别的设备复用；确认后用 `ssh-keygen -R 192.168.1.50` 清理这个地址的旧记录再连接，不直接删除整个 known_hosts |

### 1.1C 电脑上打开四个远程终端

在 Windows Terminal 点击 `+` 新开四个 PowerShell 标签页，或打开四个 PowerShell 窗口，**每个都执行 SSH 登录**。不要只在第一个标签页登录，另外三个仍停在 Windows 本机。

```powershell
# 这条分别在 A、B、C、D 四个窗口执行；换成实际用户名/IP。
ssh robot@192.168.1.50
```

完成第 4 节的环境文件后，每个远程终端先执行：

```bash
source ~/.config/jackandros/env.sh
echo "$ROS_DISTRO / domain=$ROS_DOMAIN_ID"
```

再按第 8 节分别运行 A=底盘/传感器，B=二维码，C=导航，D=任务。四个终端都是同一台 Pi、同一用户、同一 ROS domain；`exit` 只退出当前会话，Ctrl+C 停止当前前台命令。建图时只需要自动建图入口，不同时运行 A～D。

首次操作保持这些 SSH 窗口打开；网络断开可能导致前台程序退出，恢复连接后先检查进程和机器人状态，不盲目重复启动。SSH 是文字终端，**不会自动显示 RViz 或相机标定窗口**。需要图形窗口时，在 Pi 的图形桌面/已配置远程桌面里运行；无显示器 Server 镜像仍需另行配置图形访问，不能因为 SSH 已通就认为图形环境已就绪。

### 1.2 安装 Jazzy

下列仓库配置根据 [ROS 2 Jazzy 官方安装说明](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html) 整理；如官方仓库配置变化，以该页为准。

```bash
sudo apt update
sudo apt install -y locales software-properties-common curl ca-certificates git python3 nano psmisc
sudo locale-gen en_US.UTF-8
sudo update-locale LANG=en_US.UTF-8
export LANG=en_US.UTF-8
sudo add-apt-repository -y universe

# 下载 ROS 官方 apt 源配置包，不手工拼接旧版 apt-key 配置。
jar_ros_source_ver=$(curl -fsSL https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest | python3 -c 'import json,sys; print(json.load(sys.stdin)["tag_name"])')
jar_ubuntu_codename=$(. /etc/os-release; echo "$VERSION_CODENAME")
curl -fL "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${jar_ros_source_ver}/ros2-apt-source_${jar_ros_source_ver}.${jar_ubuntu_codename}_all.deb" -o /tmp/jar-ros2-apt-source.deb
sudo dpkg -i /tmp/jar-ros2-apt-source.deb
sudo apt update
sudo apt install -y ros-jazzy-ros-base ros-dev-tools python3-venv python3-pip \
  ros-jazzy-camera-calibration ros-jazzy-rqt-image-view ros-jazzy-rosbag2 \
  libzbar0 python3-colcon-meson
source /opt/ros/jazzy/setup.bash
printenv ROS_DISTRO
ros2 --help
```

**成功检查点：**`ROS_DISTRO` 是 `jazzy`，`ros2 --help` 正常显示。

**报错处理：**`Unable to locate package ros-jazzy-*` 先检查系统版本、apt 源安装步骤和 `sudo apt update` 的错误；`ros2: command not found` 先 source `/opt/ros/jazzy/setup.bash`。依赖冲突时核对 Ubuntu 源包含 `noble-updates`，不要混装 Humble 或其他 Ubuntu 版本的软件包。

## 2. 拉取仓库、安装底盘和传感器软件

### 2.1 拉取本分支、构建机器人节点

```bash
cd ~
git clone --branch feat/omni-reverse-navigation --single-branch \
  https://github.com/Oldmonk-Ji/JackandRos_Slam.git
cd ~/JackandRos_Slam
bash scripts/setup_pi.sh
source ros2_ws/install/setup.bash
ros2 pkg prefix jar_bringup
ros2 pkg prefix jar_navigation
ros2 pkg prefix nav2_mppi_controller
```

已有仓库时先查看 `git status`，保存自己的实测修改，再切换/更新本分支；不要强制覆盖组员配置。私有仓库需先用有权限的 GitHub 账号完成 Git 登录。

**成功检查点：**构建结束无失败，以上三个包均能找到。Pi 的构建会跳过 `jar_gazebo`，这是预期行为。源配置改在仓库内时需重新构建；本指南把实测配置放到仓库外，通过参数路径加载。

### 2.2 串口权限及辨认设备

```bash
sudo usermod -aG dialout "$USER"
ls -l /dev/serial/by-id/
```

加组后**注销并重新登录**。分别插拔 ESP32 和 MS200，记录各自 `/dev/serial/by-id/...`；两者不能用同一个端口。若设备没有序列号，用 `/dev/serial/by-path/...` 并固定 USB 插孔。后续环境文件中填完整路径。

**成功检查点：**`groups` 包含 `dialout`；串口路径存在，当前用户可读写。`Permission denied` 不要用 sudo 启动全部 ROS 节点，先修正权限并重新登录。端口被占用用 `fuser /dev/ttyUSB0`（换实际设备）查进程，关闭对应串口监视器/旧 agent。

### 2.3 MS200 驱动

```bash
cd ~/JackandRos_Slam
bash scripts/install_ms200.sh "$HOME/jar_drivers_ws"
source ~/jar_drivers_ws/install/setup.bash
ros2 pkg executables oradar_lidar
```

仓库脚本固定驱动提交，包含 Jazzy 编译适配。**成功检查点：**有 `oradar_scan`。若提示现有驱动版本不同，保留原目录，给脚本指定一个新的工作空间；后文环境文件也同步改路径。不要同时启动厂商完整 launch 和本仓库 bringup，否则可能重复雷达或静态 TF。

### 2.4 旧 micro-ROS 固件：编译 Jazzy agent

```bash
source /opt/ros/jazzy/setup.bash
mkdir -p ~/microros_ws/src
git clone --branch jazzy https://github.com/micro-ROS/micro_ros_setup.git \
  ~/microros_ws/src/micro_ros_setup
if [ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]; then sudo rosdep init; fi
rosdep update
cd ~/microros_ws
rosdep install --from-paths src --ignore-src --rosdistro jazzy -y
colcon build --symlink-install
source install/local_setup.bash
ros2 run micro_ros_setup create_agent_ws.sh
ros2 run micro_ros_setup build_agent.sh
source install/local_setup.bash
ros2 pkg executables micro_ros_agent
```

步骤依据 [micro_ros_setup 的 Jazzy 分支](https://github.com/micro-ROS/micro_ros_setup/tree/jazzy)。这里编译的是 **Pi 上的 agent**；ESP32 固件由下一节的 PlatformIO 编译，不执行 `create_firmware_ws.sh`。

**成功检查点：**有 `micro_ros_agent` 可执行程序。若 `Package ... not found`，确认本终端 source 了 agent 的 `install/setup.bash`；下载失败先修复 GitHub/rosdep 网络再重试，不混用其他 ROS 发行版。

### 2.5 Camera Module 3 驱动

按 [camera_ros 上游源码构建说明](https://github.com/christianrauch/camera_ros#build-instructions)，在同一个工作空间编译 Raspberry Pi 的 libcamera 分支和 camera_ros：

```bash
source /opt/ros/jazzy/setup.bash
mkdir -p ~/camera_ws/src
cd ~/camera_ws/src
git clone https://github.com/raspberrypi/libcamera.git
git clone https://github.com/christianrauch/camera_ros.git
cd ~/camera_ws
rosdep install -y --from-paths src --ignore-src --rosdistro jazzy --skip-keys=libcamera
colcon build --symlink-install --event-handlers console_direct+
source install/setup.bash
ros2 pkg executables camera_ros
git -C src/libcamera rev-parse HEAD
git -C src/camera_ros rev-parse HEAD
```

**成功检查点：**有 `camera_node`。本步外部驱动未在本项目中固定提交；首次实机验证后保存上述两条版本号供全组复现。不要在已有 camera_ws 内重复 clone，已有版本更新前先保存自己的修改。

**报错处理：**`no cameras available` 先检查排线方向、连接和系统是否识别 IMX708；确认加载的是这里构建的 Raspberry Pi libcamera。使用发行版的其他 libcamera 库可能缺少该模块支持；不要只因 ROS 包编译成功就跳过图像检查。

## 3. 旧 micro-ROS 固件：编译和烧录 ESP32-S3

### 底盘控制代码在哪

| 文件 | 职责 |
| --- | --- |
| [jar_mecanum_base.ino](../esp32_microros/jar_mecanum_base/jar_mecanum_base.ino) | 烧录到 ESP32-S3：麦克纳姆轮逆解、电机 PI 闭环、编码器里程计、升降和断连/指令超时停车 |
| [board_config.h](../esp32_microros/jar_mecanum_base/board_config.h) | 引脚、轮径/轮距、编码器计数/方向、升降范围及硬件动作使能 |
| [supervisor.py](../ros2_ws/src/jar_navigation/jar_navigation/supervisor.py) | 在 Pi 上统一控制权、遮挡过滤、方向观测、雷达/地图扫掠检查与看门狗 |
| [bringup.launch.py](../ros2_ws/src/jar_bringup/launch/bringup.launch.py) | 在 Pi 启动串口 agent、传感器、TF 和保护节点 |

控制链：Nav2/任务/人工控制 → motion_supervisor → `/cmd_vel` → micro-ROS 串口 → ESP32 电机闭环。底盘控制不是缺少的独立 Python 电机脚本，固件和 Pi 节点两部分都需要。

### 3.1 固件参数与工具

固件目录是 `esp32_microros`，配置见 [`platformio.ini`](../esp32_microros/platformio.ini)；唯一推荐环境为 **`esp32s3`**，平台固定 `espressif32@6.9.0`，Arduino core 2.0.17，Jazzy micro_ros_platformio 固定提交。不要改选普通 `ESP32 Dev Module` 或直接替换成 Arduino core 3.x。

Ubuntu 烧录机安装 PlatformIO 到独立虚拟环境，避免改系统 Python；工具安装方式见 [PlatformIO 官方说明](https://docs.platformio.org/en/latest/core/installation/index.html)。

```bash
sudo apt install -y build-essential cmake git python3-pip python3-venv
python3 -m venv "$HOME/.venvs/jar-pio"
"$HOME/.venvs/jar-pio/bin/python" -m pip install --upgrade pip platformio
export PATH="$HOME/.venvs/jar-pio/bin:$PATH"
pio --version
pio device list
cd ~/JackandRos_Slam/esp32_microros
nano jar_mecanum_base/board_config.h
```

首次核对 [`board_config.h`](../esp32_microros/jar_mecanum_base/board_config.h)：

| 参数 | 当前值/需要填写的内容 |
| --- | --- |
| 电机顺序 | M1/M2/M3/M4 对应 FL/FR/RL/RR，必须按本车接线核对 |
| `MOTOR_A/B` | `{4,15,9,13}` / `{5,16,10,14}`；与实际控制板一致 |
| `ENCODER_A/B` | `{6,47,11,1}` / `{7,48,12,2}`；与实际编码器一致 |
| `MOTOR_SIGN`、`ENCODER_SIGN` | 每轮 `+1/-1`；第 5 步验证方向后调整 |
| `WHEEL_RADIUS` | 实测轮半径，米；当前 `.0325` 是起始值 |
| `HALF_WHEELBASE`、`HALF_TRACK` | 实测前后轮心距/左右轮心距的一半，米；当前 `.0825/.113` |
| `COUNTS_PER_REV` | 输出轮轴转一圈的有效计数，包含减速比和四倍频；当前 `13*20*4` 不可直接当作实测 |
| `SERVO_PIN` | S1=GPIO8；核对 MG996 供电、共地和信号接线 |
| 升降脉宽与端点 | `SERVO_MIN_US/MAX_US`、`LIFT_DOWN_ANGLE/UP_ANGLE`，依据实物标定 |
| `HARDWARE_CALIBRATED` | 初次烧录保持 **false**，电机和舵机指令均被禁止 |
| 限位开关 | 未安装保持 `USE_LIFT_LIMIT_SWITCHES=false`；装好才启用 GPIO35/36 |

### 3.2 编译、选串口、烧录

先停止使用该串口的 agent 和串口监视器。ESP32 用数据线连接**板上与 `Serial` 对应的 USB 转串口接口**；本工程默认 115200 串口传输，不能假定所有 S3 原生 USB CDC 插孔等同于 UART 接口。

```bash
cd ~/JackandRos_Slam/esp32_microros
export PATH="$HOME/.venvs/jar-pio/bin:$PATH"
pio run -e esp32s3

# 替换成 pio device list 中实际 ESP32 的端口。
export JAR_FLASH_PORT=/dev/serial/by-id/YOUR_ESP32
test -e "$JAR_FLASH_PORT"
pio run -e esp32s3 -t upload --upload-port "$JAR_FLASH_PORT"
```

**成功检查点：**编译和上传均显示 `SUCCESS`，产物为 `.pio/build/esp32s3/firmware.bin`。上传后复位板子；下一步以 agent 能发现 `/jar_base_node`、收到 `/odom` 为通信成功依据。串口用于二进制 micro-ROS 协议，普通串口监视器显示乱码不等于烧录失败，且监视器不能与 agent 同时占口。

**报错处理：**`Failed to connect` 检查数据线和端口，必要时按住 BOOT、短按 RESET/EN 后进入下载模式再上传，上传后正常复位；`ledcSetup/ledcAttachPin not declared` 检查是否误用 Arduino core 3.x；`UnsupportedPackage/工具链下载失败` 先核对平台版本和网络，若 Pi 工具链不受支持，改在 Ubuntu 24.04 x86_64 电脑编译并连接 ESP32 烧录，不随意更换项目锁定版本。微 ROS 库缓存需要重建时，按 [锁定版本的构建说明](https://github.com/micro-ROS/micro_ros_platformio/tree/cfee17faffaa532363b7151dd13af6a85c69d3c1) 执行 `pio run -e esp32s3 -t clean_microros` 再编译。

Windows 组员若已装 PlatformIO，可在工程终端使用相同的 `pio run -e esp32s3`，上传端口改为实际 `COM7` 等；若 micro-ROS 构建依赖失败，使用上述 Ubuntu 路径。仅把 `firmware.bin` 复制到磁盘不会烧录；推荐让 PlatformIO 同时处理 bootloader/分区及固件上传。

## 4. 建立本组配置与统一终端环境

下列复制只在**首次配置**执行，之后不要覆盖已测量的文件。

```bash
mkdir -p ~/.config/jackandros ~/jar_maps ~/jar_runs
cd ~/JackandRos_Slam
cp ros2_ws/src/jar_gazebo/config/field_config.yaml ~/.config/jackandros/field.yaml
cp ros2_ws/src/jar_navigation/config/auto_mapping.yaml ~/.config/jackandros/auto_mapping.yaml
cp ros2_ws/src/jar_mission_control/config/mission_params.yaml ~/.config/jackandros/mission.yaml
cp ros2_ws/src/jar_qr_scanner/config/params.yaml ~/.config/jackandros/qr.yaml
cp ros2_ws/src/jar_bringup/config/camera.yaml ~/.config/jackandros/camera.yaml
```

`field.yaml` 虽来自 jar_gazebo 源目录，Pi 也能直接读取；不需要构建 jar_gazebo。**这些文件的数值仍是示例，必须按第 5～6 步实测修改。**

创建所有终端共同 source 的文件：

```bash
cat > ~/.config/jackandros/env.sh <<'EOF'
export JAR_REPO="$HOME/JackandRos_Slam"
export JAR_CONFIG="$HOME/.config/jackandros"
export JAR_MAP="$HOME/jar_maps/field_01"
export JAR_BASE_TRANSPORT="${JAR_BASE_TRANSPORT:-v8}"
export JAR_ESP32="${JAR_ESP32:-/dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0}"
export JAR_MS200="/dev/serial/by-id/YOUR_MS200"
# 当前固件 rclc_support_init 使用默认 domain 0。服务器仿真的 73 不照抄。
export ROS_DOMAIN_ID=0
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
for jar_setup in /opt/ros/jazzy/setup.bash \
  "$HOME/jar_drivers_ws/install/setup.bash" \
  "$HOME/camera_ws/install/setup.bash" \
  "$JAR_REPO/ros2_ws/install/setup.bash"; do
  if [ ! -f "$jar_setup" ]; then echo "缺少环境文件: $jar_setup"; return 1; fi
  source "$jar_setup"
done
if [ "$JAR_BASE_TRANSPORT" = microros ]; then
  source "$HOME/microros_ws/install/setup.bash" || return 1
fi
read -r JAR_LASER_X JAR_LASER_Y JAR_LASER_Z JAR_LASER_YAW < <(
  python3 - "$JAR_CONFIG/auto_mapping.yaml" <<'PY'
import sys,yaml
d=yaml.safe_load(open(sys.argv[1]))
print(*(d[k] for k in ('laser_x','laser_y','laser_z','laser_yaw')))
PY
)
export JAR_LASER_X JAR_LASER_Y JAR_LASER_Z JAR_LASER_YAW
EOF
nano ~/.config/jackandros/env.sh
source ~/.config/jackandros/env.sh
test -r "$JAR_ESP32" && test -w "$JAR_ESP32"
test -r "$JAR_MS200" && test -w "$JAR_MS200"
echo "$ROS_DISTRO / domain=$ROS_DOMAIN_ID"
```

**需要修改：**两个串口；若工作空间不在上述位置，修改 source 路径；新地图换目录时修改 `JAR_MAP`。**成功检查点：**无“缺少环境文件”、两次串口检查均成功、显示 `jazzy / domain=0`。每个新终端都执行 `source ~/.config/jackandros/env.sh`。

实车默认所有节点在 Pi 本机；`LOCALHOST` 不适用于另一个电脑直接加入 ROS 网络。跨机调试需要同时配置 DDS 网络、统一 domain 和时钟，不只改一个终端的 domain。当前固件若要换 domain，必须相应修改固件初始化后重新编译；本指南统一使用 0。

## 5. 实车底盘、升降与雷达标定

### 5.1 旧 micro-ROS 固件：先验证通信，再允许运动

将小车架稳、四轮离地，先保持 `HARDWARE_CALIBRATED=false`。终端 A：

```bash
source ~/.config/jackandros/env.sh
ros2 launch jar_bringup bringup.launch.py \
  base_transport:=microros serial_dev:="$JAR_ESP32" serial_baud:=115200 \
  lidar_dev:="$JAR_MS200" lidar_baud:=230400 \
  camera:=false qr_scanner:=false lidar_mode:=full \
  self_filter_required:=false \
  laser_x:="$JAR_LASER_X" laser_y:="$JAR_LASER_Y" \
  laser_z:="$JAR_LASER_Z" laser_yaw:="$JAR_LASER_YAW"
```

终端 B：

```bash
source ~/.config/jackandros/env.sh
ros2 node list
ros2 topic echo /odom --once
ros2 topic hz /odom
ros2 topic echo /scan --once --qos-reliability best_effort
ros2 topic hz /scan
```

每个持续 `hz` 命令检查后 Ctrl+C 再执行下一条。**成功检查点：**有 `/jar_base_node`、`/motion_supervisor`；里程计连续更新，雷达扫描连续更新且角度覆盖原生整圈。`HARDWARE_CALIBRATED=false` 时**没有升降到位反馈、没有动作是正常的**，不能把它当成可以启动自动任务的状态。

若 agent 已连上但无话题，检查全部终端 domain=0，并复位 ESP32 让它重新建立会话。串口错误、波特率不同、监视器抢占都会造成 agent 反复断连。不要额外再开第二个 agent。

### 5.2 电机与里程计

核对接线、几何尺寸和舵机初始位置后，在四轮仍离地、空载的情况下，将 `board_config.h` 的 `HARDWARE_CALIBRATED` 改为 `true`，按第 3 步重新编译/烧录，再启动上面的 bringup。该开关是动作使能，不代表软件替你完成了标定。

终端 B 选择人工调试控制权并低速测试；**不直接向 `/cmd_vel` 发指令**：

```bash
source ~/.config/jackandros/env.sh
ros2 topic pub --once /motion_source std_msgs/msg/String '{data: teleop}'
# 一次只跑一项，约 1～2 秒后 Ctrl+C；随后执行“零速度”。
ros2 topic pub -r 10 /cmd_vel_teleop geometry_msgs/msg/Twist '{linear: {x: 0.03}}'
# 零速度
ros2 topic pub --once /cmd_vel_teleop geometry_msgs/msg/Twist '{}'
# 验证左横移
ros2 topic pub -r 10 /cmd_vel_teleop geometry_msgs/msg/Twist '{linear: {y: 0.03}}'
# Ctrl+C 后归零，再验证逆时针旋转
ros2 topic pub --once /cmd_vel_teleop geometry_msgs/msg/Twist '{}'
ros2 topic pub -r 10 /cmd_vel_teleop geometry_msgs/msg/Twist '{angular: {z: 0.15}}'
# Ctrl+C 后归零、交回停止控制权
ros2 topic pub --once /cmd_vel_teleop geometry_msgs/msg/Twist '{}'
ros2 topic pub --once /motion_source std_msgs/msg/String '{data: stop}'
```

**成功检查点：**轮组方向与麦克纳姆布局相符；前进的 `/odom.twist.twist.linear.x` 为正，左移 y 为正，逆时针 z 为正。逐轮修正 `MOTOR_SIGN` / `ENCODER_SIGN` 后重新烧录，不用“让整个 y 取反”掩盖接线或轮组顺序错误。串口用于 micro-ROS，勿添加 Serial 打印来调试编码器。

再把小车放到空旷地面，以同样的低速指令走实测 1 米、转实测一圈，比较 `/odom` 前后位置与角度。编码器角度会回绕到 +/-pi，转圈比较时应累计角度，而非只看最终差值。按实际距离标定轮径、有效轮距、计数和 PI 参数；横移也需实测。调整后再次验证，保存参数和测量结果。不能用关闭 AMCL/扫描匹配来掩盖里程计误差。

**常见停住：**看 `ros2 topic echo /motion_status`。`sensor_timeout` 检查输入频率和时间戳；`travel_direction_unobserved` 表示行驶方向观测不足，不应删除屏蔽来硬走；`obstacle` 先检查真实障碍、错误安装坐标和车体尺寸。无指令时的 `command_timeout` 是正常停车状态。

### 5.3 旧 micro-ROS 固件：升降机构

空载停车时逐步测试，不要一开始带货顶到机械极限。以下 `0/10/90` 是逻辑角度示例，只有确认本车脉宽和机械范围后才执行：

```bash
ros2 topic pub --once /motion_source std_msgs/msg/String '{data: stop}'
ros2 topic pub --once /lifter_command std_msgs/msg/Int32 '{data: 0}'
ros2 topic echo /lifter_state --once
ros2 topic pub --once /lifter_command std_msgs/msg/Int32 '{data: 10}'
# 确认没有干涉后，分段增加；测试完成回到收起。
ros2 topic pub --once /lifter_command std_msgs/msg/Int32 '{data: 0}'
```

旧 micro-ROS 自定义 `mission.yaml` 时按实际脉宽和端点配置 `lifter_down_angle/contact_angle/up_angle`（原始默认端点 0°/90°）。自动建图允许收起反馈与目标相差不超过 2°，旧 micro-ROS 的目标为 0°，v8 的下降目标为 200°（25° 为上升）。

**成功检查点：**收起、接触、抬高实测可重复；平台托住架子后所有脚离地，运输不拖地；放下后平台能退出。仿真的接触角 66°不是实车标定值，硬件 YAML 的旧 57°也不是测量结果。无开关时 `/lifter_state` 只是等待后的指令确认，`/lifter_feedback_verified=false` 是预期；保持 `require_lift_feedback=true`，未装开关保持 `require_verified_lift=false`。安装真实上下限位后才启用对应固件选项和 verified 门槛。

当前实车任务直接执行实测 up/down 端点；`lifter_contact_angle` 用于仿真的挂接/脱离中间步骤，不会让实车自动检测受力或确认已经托住货架。

### 5.4 雷达安装坐标

`base_link`：x 向车前、y 向车左、z 向上；角度单位弧度，逆时针为正。测量雷达**扫描光学平面**相对底盘原点的位置/朝向，将 `laser_x/y/z/yaw` 写入 `~/.config/jackandros/auto_mapping.yaml`，重新 source 环境文件。任务 bringup 和建图由同一份值传入，不能一个用 CAD 值、另一个用默认值。

```bash
nano ~/.config/jackandros/auto_mapping.yaml
source ~/.config/jackandros/env.sh
```

**成功检查点：**车前墙在扫描前向，左右对应正确；轮式里程计与 TF 连续；固定支柱近回波可见但不是整片后方被裁掉。仿真安装值 `0.10819,-0.0049,0.094,0` 仅供比较。移动雷达、更换支柱/机构后重新建图学习遮挡配置。

## 6. 相机、二维码与场地参数

### 6.1 标定相机内参

停止第 5 步的 bringup。确认车辆停车，启动 camera-only 校准：

```bash
source ~/.config/jackandros/env.sh
ros2 launch jar_bringup bringup.launch.py \
  agent:=false lidar:=false camera:=true qr_scanner:=false \
  camera_params_file:="$JAR_CONFIG/camera.yaml"
```

新终端检查图像，再打开校准程序。例子使用 **8×6 内角点、25 mm 方格**；必须换成自己打印标定板的实际内角点数和格长：

```bash
source ~/.config/jackandros/env.sh
ros2 topic hz /camera/image_raw
# Ctrl+C 后查看图像（需要图形桌面）。
ros2 run rqt_image_view rqt_image_view
# 关闭查看窗口或另开终端：
ros2 run camera_calibration cameracalibrator --size 8x6 --square 0.025 \
  image:=/camera/image_raw camera:=/camera
```

按 [camera_calibration 官方说明](https://docs.ros.org/en/jazzy/p/camera_calibration/) 移动标定板，覆盖画面各处和不同倾角；CALIBRATE 完成后 SAVE。检查导出的归档再提取：

```bash
tar -tzf /tmp/calibrationdata.tar.gz
# 默认归档内为 ost.yaml；如果上条显示不同路径，换成实际条目。
tar -xOf /tmp/calibrationdata.tar.gz ost.yaml > "$JAR_CONFIG/camera_intrinsics.yaml"
python3 - <<'PY'
import os,pathlib,yaml
p=pathlib.Path(os.environ['JAR_CONFIG'])
d=yaml.safe_load((p/'camera.yaml').read_text())
d['camera']['ros__parameters']['camera_info_url']=(p/'camera_intrinsics.yaml').as_uri()
(p/'camera.yaml').write_text(yaml.safe_dump(d,sort_keys=False))
PY
```

停止并重启 camera-only launch，加载修改后的 camera.yaml。**成功检查点：**`ros2 topic echo /camera/camera_info --once` 中 K 的 fx/fy 大于 0，尺寸与实际图像一致，画面清晰。`file:///...` 是 URL，不能写成普通文件路径。改变分辨率、裁切、镜头/焦距设置后检查内参是否仍适用；自动对焦相机应使用稳定、与标定一致的工作焦距。

### 6.2 二维码参数与相机安装

编辑 `~/.config/jackandros/qr.yaml`：

```bash
nano ~/.config/jackandros/qr.yaml
nano ~/.config/jackandros/mission.yaml
```

| 参数 | 修改内容 |
| --- | --- |
| `require_camera_info` | 实车保持 `true` |
| `camera_topic` / `camera_info_topic` | `/camera/image_raw` / `/camera/camera_info` |
| `tag_size_m` | 货架二维码纸面完整码宽，**含四模块白色静区**，单位米 |
| `start_tag_size_m` / `end_tag_size_m` | 添加并填写 START/END 各自的完整码宽，不能用货架尺寸替代 |
| `camera_pitch_up` | 实测相机光轴上仰角，向上为正、向下为负，弧度 |
| `save_dir` / `log_file` | 组内证据目录，可用当前用户的绝对路径 |

以上参数放在现有 `qr_scanner: ros__parameters:` 层级内。代码按 version-1 二维码的 21 数据模块、四周各 4 模块白边进行距离换算；使用 `START`、`END` 和 `RACKA_XXXX`～`RACKD_XXXX`（后缀四位字母数字）的项目格式，不任意增加长文本。

在 `mission.yaml` 的 `mission_control: ros__parameters:` 内**添加/修改** `camera_x`、`camera_y` 为相机光学中心相对 base_link 的实测平面位置；必要时测量并修改 `qr_face_offset`（二维码面到货架中心的沿轴距离）。相机内参负责像素到角度/距离的尺度；相机安装参数负责把观测转换到车体和货架位置，两者都会在入架前视觉对准时使用。

启动自定义扫码节点（camera-only bringup 保持运行）：

```bash
ros2 launch jar_qr_scanner qr_scanner.launch.py \
  params_file:="$JAR_CONFIG/qr.yaml" camera_topic:=/camera/image_raw use_sim_time:=false
```

新终端：`ros2 topic echo /qr_observation`。拿实际货架码，在相机正前方多个**已测量距离**检查 `code/forward/left`，居中时 left 应接近 0，forward 与尺量值一致。不能只检查 `/qr_code` 能解码就认定距离正确。实车扫码不出观测时，先查非零 K、标定 URL、码宽、焦点与光照。END 在任务开放门控前不解码是设计行为，不是故障。

### 6.3 场地、起点与任务坐标

编辑 `field.yaml`：实测墙长宽、固定 START/END 柱的位置/尺寸和 `robot_spawn.x/y/yaw`。本自动建图输出与这套场地横纵轴对齐；墙、固定柱、起点需要同一坐标定义。建图时移走可搬货架，但保留固定柱。START 位于起始区左上角柱子、朝小车约 45°；具体数值以实测为准。

```bash
nano ~/.config/jackandros/field.yaml
nano ~/.config/jackandros/mission.yaml
```

编辑 `mission.yaml`，所有数组按 A/B/C/D 的配置顺序填入，单位米/弧度：

| 参数 | 必须核对 |
| --- | --- |
| `start_pose` | 与 field.yaml 的 robot_spawn 完全一致；每次从该位姿启动 |
| `rack_x/y/yaw`、`rack_codes` | 货架中心、朝向、实际完整二维码字符串；不要保留空后缀匹配当正式配置 |
| `drop_x/y/yaw` | 四个不重叠卸货位，留出已放货架和退出通道；按槽位顺序排列 |
| `end_view_pose` | 最后看 END 的实际可达位姿 |
| `dock_distance` / `exit_distance` | 实测可扫码准备距离/放下后完全驶出距离 |
| 升降三角度 | 与固件和机械标定一致 |
| `sim_mode` / `use_sim_time` | 实车都为 `false` |
| `direct_drop_navigation` | `true`，使用地图和 AMCL 直达卸货位 |
| `use_drop_wall_localization` | 未测定墙面时保持 `false`；测定后才能开启 |
| `drop_wall_offset` / `end_wall_normal_yaw` | 启用墙面回退时，填写同一地图坐标系的墙面方程与法线 |

`field.yaml` 中的 mission/racks 条目不会自动替你更新实际运行的 `mission.yaml`，应分别核对。正态任务地图中的货架由任务参数叠加；移动货架不能留在预建静态图中成为旧障碍。当前布局算法假定矩形场地与地图轴对齐，不能把任意旋转的地图直接配入默认卸货布局。

**成功检查点：**实车摆在 start_pose 时，相机能在准备好后看到 START；地图上的固定柱、货架、卸货位与尺量一致。不要把初始化设小协方差当作“已经知道任意摆放位置”。

## 7. 一键自动建图与遮挡学习

停止 camera-only、扫码、所有旧 bringup/导航/任务。只保留下面这个入口；它会自行启动底盘、雷达、TF、保护、SLAM 和遮挡学习器。空载、逻辑升降角为 0，四件货架移出，机器人摆在 field.yaml 的已测起点。

先只预览路线，不让车动：

```bash
source ~/.config/jackandros/env.sh
cd "$JAR_REPO"
python3 scripts/auto_map.py --plan-only \
  --field "$JAR_CONFIG/field.yaml" --config "$JAR_CONFIG/auto_mapping.yaml" \
  --output "$HOME/jar_maps/preview_01"
```

查看 `preview_01/plan.svg`，确认路线不穿过固定柱，起点有整车旋转空间。预览不是实际地图或建图成功证明。修改实测配置后再用**新目录**预览。

开始实车自动建图：

```bash
bash scripts/auto_map.sh --mode pi \
  --field "$JAR_CONFIG/field.yaml" --config "$JAR_CONFIG/auto_mapping.yaml" \
  --base-transport "$JAR_BASE_TRANSPORT" \
  --serial-dev "$JAR_ESP32" --lidar-dev "$JAR_MS200" \
  --output "$JAR_MAP"
echo "建图退出码=$?"
```

v8 冷启动时位置未知。启动前确认空载、升降行程安全；当前自动建图入口会发送 200 下降初始化请求，等待新鲜稳定反馈后再运动。25 为上升，不再作为建图下降端点。

`auto_mapping.yaml` 默认 `linear_speed=0.10`、`angular_speed=0.30`；可按实测底盘调整至文件校验允许范围。地图分辨率、覆盖率门槛和余量不要为通过而盲目降低。脚本自动两次旋转及平移学习近回波，再重置 SLAM、巡视、补扫和回起点，通常需要数分钟，不计入比赛搬运的 180 秒。

**成功检查点：**退出码 0，且报告 `success: true`：

```bash
python3 - <<'PY'
import json,os,pathlib
p=pathlib.Path(os.environ['JAR_MAP'])
d=json.loads((p/'mapping_report.json').read_text())
assert d['success'], d
for name in ['game.yaml','game.pgm','game.self_filter.yaml','frames.yaml']:
    assert (p/name).is_file(),name
print('建图验收成功；地图与遮挡配置成套存在')
PY
sha256sum "$JAR_MAP/game.self_filter.yaml"
```

输出的 `game.yaml + game.pgm` 是实测地图；`game.self_filter.yaml` 是任务复用的本体遮挡标定，`frames.yaml` 记录坐标关系。检查地图墙线、固定柱和未知区；不能只看文件存在。默认还要求巡视完成、回起点及覆盖检查通过，详见 [自动建图说明](AUTO_MAPPING.md)。

**报错处理：**`FileExistsError` 换新的 JAR_MAP 输出目录并更新 env.sh，不删旧成功地图；`Existing control/localization nodes` 用 `ros2 node list` 找到旧任务/SLAM并在所属终端 Ctrl+C；`Mapping requires fresh lift-down feedback` 检查使能固件、逻辑 0 和反馈；`Start pose lacks clearance` 核对实测起点、柱子及车体包络，不直接缩小安全边界；覆盖不足或超时时，查看该目录 `survey.log/bringup.log/slam.log/mapping_report.json`，修复现场/里程计后新目录重跑。失败目录里的中间地图不能用于正式任务。

`--record` 保存仿真相机视频，仅适用于 `--mode sim`；Pi 入口不会自动生成仿真式 mapping.mp4。实车需要记录时使用第 8 节的 rosbag 或外部录像。

### 7.1 根据 RViz 反馈手动建图，会不会更好？

**不一定。**自动与手动都可使用同一套 slam_toolbox 和自车回波过滤；主要差别是运动路线、速度、观察视角和闭环机会。当前自动巡视适合已测量、清空货架的小场地，路线可复现，并自动检查覆盖和回起点。人工能在 RViz 发现漏扫、绕到遮挡另一侧、选择更有特征的位置回环，因此在现场与先验不一致、自动路线遗漏观察角度时，可能得到更完整的地图；并不天然更准确。

| RViz 现象 | 合理处理 |
| --- | --- |
| 空白/unknown 缺口 | 用不同位置和方向观察，缓慢补扫；不要把未知改成自由空间 |
| 返回同一墙面出现双墙、墙线扭曲 | 先查轮径/轮距、打滑、雷达 TF 和时间戳；确认扫描匹配/回环正常，不仅是多绕几圈 |
| 墙角尺寸或整图尺度不对 | 用场地实测尺寸核验；人工驾驶不能修复错误尺度或安装标定 |
| 自车支柱/机构留下近处鬼影 | 检查 mapping-stage 自回波学习与安装配置；从新视点观察真实环境，不能把整个后方当作空闲 |
| 放下/拿走货架后静态图有残影 | 预建静态地图时移走可搬货架；任务使用独立货架障碍层 |

建议首次实车先自动巡视并在 RViz 旁观，结合现场尺寸、墙线一致性、回到起点的定位与后续导航检查判断结果；不只看覆盖率。若仍需人工重建，使用独立的手动 SLAM/teleop 流程，所有移动仍经过 `/cmd_vel_teleop` 和 supervisor，使用同一份实测雷达安装参数与新地图/遮挡输出目录。

当前自动脚本检测到人工夺取控制权会**取消建图**，不是可随时接管后自动续跑的混合模式。不要在自动巡视过程中另开遥控直接抢控制权。手动保存的原始 SLAM 地图也不自动执行本脚本的场地坐标对齐：需要确认矩形墙与 map 轴平行，并重新测定/转换所有任务点；不能原封不动套用自动地图的 start/rack/drop 坐标。雷达本体遮挡不会因手动驾驶消失，只能通过改变观察位置补充视野。

SSH 不显示 RViz 图形界面。默认环境为 `LOCALHOST`，在另一台电脑直接开 RViz 不会自动看到 Pi 话题；优先在 Pi 的图形/远程桌面中查看。跨机 RViz 需要另外配置 ROS 网络发现、domain 与时间同步，本指南不以开启 SSH 代替这些设置。

### 7.2 实车手动建图完整操作

本节是自动建图的**替代流程**，不是自动巡视中途接管。完成第 1～6 节后，停止旧自动建图、SLAM、导航、任务和 bringup，保持空载、逻辑升降角 0；移走四件货架但保留固定柱。手动移动不会获得自动巡视的先验地图保护：本机 teleop 仍经过雷达/方向观测和看门狗，操作员需在现场确认整车、盲区和旋转空间，不能只凭 RViz 远程盲开。

#### 7.2.1 无显示器时远程查看 RViz

**已有 Ubuntu Desktop 远程桌面的组员：**可在“设置 → 系统 → 远程桌面”配置 Desktop Sharing 或 Remote Login，按界面显示的端口/凭据连接。两者的登录条件和凭据可能不同，按 [Ubuntu 24.04 官方说明](https://documentation.ubuntu.com/desktop/en/24.04/how-to/share-your-desktop-remotely/) 操作；不要与下面 xrdp 同时占用 3389。

**只有 Ubuntu Server + SSH 的组员：**以下提供 xrdp/Xfce 的独立图形会话路径，不需要先插显示器。先停车，不在搬运期间安装桌面。在已 SSH 登录的树莓派执行：

```bash
sudo apt update
sudo apt install -y xfce4 xfce4-terminal dbus-x11 xrdp xorgxrdp mesa-utils libgl1-mesa-dri
# 给当前普通用户设置用于 xrdp 登录的 Linux 密码。
# cloud-init 公钥用户可能尚无可用密码；这不会自动开启 SSH 密码认证。
sudo passwd "$USER"
if [ -f "$HOME/.xsession" ]; then cp "$HOME/.xsession" "$HOME/.xsession.jar-backup-$(date +%Y%m%d_%H%M%S)"; fi
printf '%s\n' 'exec startxfce4' > "$HOME/.xsession"
sudo adduser xrdp ssl-cert
sudo systemctl enable xrdp
sudo systemctl restart xrdp
systemctl is-active xrdp
sudo ss -ltnp | grep ':3389'
```

xrdp/Xorg 的组件关系见 [xrdp 项目](https://github.com/neutrinolabs/xrdp) 与 [xorgxrdp 项目](https://github.com/neutrinolabs/xorgxrdp)。这套桌面安装属于实机环境配置，本仓库未在你的 Pi 上实测，不是自动建图依赖。

Windows PowerShell 执行（例子 IP 必须替换）：

```powershell
Test-NetConnection 192.168.1.50 -Port 3389
mstsc /v:192.168.1.50:3389
```

在 xrdp 登录界面选择 **Xorg**，使用树莓派普通用户名和刚设置的 Linux 密码。不要使用云服务器密码或 SSH 私钥口令。看到 Xfce 桌面后，在该远程桌面里打开 Terminal；RViz 命令放在这个终端运行，控制/SLAM 可继续放在 SSH 终端。所有终端使用同一用户与 domain 0，因此无需跨电脑配置 DDS。

**成功检查点：**能操作远程桌面，远程桌面终端 `echo "$DISPLAY"` 非空；`glxinfo -B` 能报告 OpenGL 渲染器。若 3389 不通，先确认服务、最新 IP、客户端隔离和防火墙；已有 UFW 限制时仅允许管理电脑的实际 IP，例如在 Pi 执行 `sudo ufw allow from 192.168.1.20 to any port 3389 proto tcp`（把 .20 换成电脑 IP），不要因此开启公网端口映射。

黑屏/登录即退出时查 `journalctl -u xrdp -u xrdp-sesman --since '10 minutes ago'`、`~/.xsession-errors`，核对 Xorg/Xfce 和是否有同用户其他图形会话；处理图形会话前先停车。普通 SSH 终端的 `could not connect to display` 不通过随便填写 DISPLAY 修复，应回到远程桌面终端启动 RViz。

#### 7.2.2 为本次手动地图建立独立目录

用新目录如 `~/jar_maps/manual_01`，不要覆盖 `field_01`。在 `~/.config/jackandros/env.sh` 中将 JAR_MAP 一行改为：

```bash
export JAR_MAP="$HOME/jar_maps/manual_01"
```

之后所有 SSH/远程桌面终端重新 source；只在一个准备终端执行目录创建与参数复制：

```bash
source ~/.config/jackandros/env.sh
test ! -e "$JAR_MAP" && mkdir -p "$JAR_MAP"
# 上条若非零，先确认目录是否已有数据，换新名字，不继续覆盖。
cp "$JAR_REPO/ros2_ws/src/jar_navigation/config/slam_toolbox_params.yaml" "$JAR_MAP/slam_params.yaml"
python3 - <<'PY'
import os,pathlib,yaml
p=pathlib.Path(os.environ['JAR_MAP'])/'slam_params.yaml'
d=yaml.safe_load(p.read_text())
d['slam_toolbox']['ros__parameters'].update(
    use_scan_matching=True,do_loop_closing=True,use_scan_barycenter=False)
p.write_text(yaml.safe_dump(d,sort_keys=False))
PY
```

这里与当前自动建图一致启用扫描匹配/闭环、关闭扫描重心修正；其它参数沿用仓库。实际尺度仍需轮式里程计和现场尺寸核验。手动地图不会生成自动巡视专属的 `survey.json/mapping_report.json/frames.yaml`，不要用自动报告是否存在判断手动地图成功。

#### 7.2.3 终端 A：底盘、雷达和保护

```bash
source ~/.config/jackandros/env.sh
ros2 launch jar_bringup bringup.launch.py \
  base_transport:="$JAR_BASE_TRANSPORT" serial_dev:="$JAR_ESP32" \
  lidar_dev:="$JAR_MS200" lidar_baud:=230400 \
  camera:=false qr_scanner:=false lidar_mode:=full allow_lateral_motion:=true \
  self_filter_profile:="$JAR_MAP/game.self_filter.yaml" self_filter_required:=false \
  laser_x:="$JAR_LASER_X" laser_y:="$JAR_LASER_Y" \
  laser_z:="$JAR_LASER_Z" laser_yaw:="$JAR_LASER_YAW"
```

第一次还没学习，profile 文件不存在是预期；此时只允许受控标定，不能启动正式任务。核对 `/odom`、`/scan` 连续更新，`/lifter_state` 为新鲜的收起反馈。终端不能同时启动第二个 agent 或 supervisor。

#### 7.2.4 终端 B：SLAM 与遮挡学习器

```bash
source ~/.config/jackandros/env.sh
ros2 launch jar_navigation slam.launch.py \
  params_file:="$JAR_MAP/slam_params.yaml" use_sim_time:=false rviz:=false \
  learn_self_filter:=true self_filter_profile:="$JAR_MAP/game.self_filter.yaml" \
  range_tolerance:=0.006 range_padding:=0.008 \
  laser_x:="$JAR_LASER_X" laser_y:="$JAR_LASER_Y" \
  laser_z:="$JAR_LASER_Z" laser_yaw:="$JAR_LASER_YAW"
```

学习器看原始 `/scan`；SLAM 使用 `/scan_filtered`。两处雷达安装值必须一致，不能省略为 launch 里的默认值。另一个检查终端执行 `ros2 lifecycle get /slam_toolbox`，应为 active；随后远程桌面终端打开 RViz：

```bash
source ~/.config/jackandros/env.sh
LIBGL_ALWAYS_SOFTWARE=1 ros2 run rviz2 rviz2 \
  -d "$JAR_REPO/ros2_ws/src/jar_navigation/rviz/jar_nav.rviz"
```

RViz 固定坐标系设为 `map`。仓库 RViz 模板的 LaserScan 默认是 `/scan`，请将其 Topic 改为 **`/scan_filtered`**、Reliability 改为 **Best Effort**；若需比较原始近回波，另加一个 `/scan` 显示并用不同颜色。Map 订阅 `/map`，Durability 用 Transient Local。Global/Local Plan 在建图期间没有数据属正常，可禁用；当前不启动 Nav2，也不点导航目标。

**成功检查点：**可见随车更新的扫描、TF 和开始生成的地图；`map → odom → base_link → laser` 连通。Pi 软件渲染卡顿时降低 RViz Frame Rate（如 10）/分辨率、关闭不必要显示，不能为显示流畅而关闭传感器看门狗。

#### 7.2.5 终端 C：低速遥控并完成遮挡学习

在现场人员能观察整车的前提下，用 SSH 终端运行键盘遥控；保持该窗口键盘焦点，不是把方向键按在 RViz 里：

```bash
source ~/.config/jackandros/env.sh
ros2 topic pub --once /motion_source std_msgs/msg/String '{data: teleop}'
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args \
  -r cmd_vel:=/cmd_vel_teleop \
  -p speed:=0.05 -p turn:=0.20
```

按程序显示的键位：`i` 前进、`,` 后退，`j/l` 转向，`k` 停车；横移使用其提示的 Shift 组合键，远程终端可能截获组合键，不确定时先验证输出。不要直接发布 `/cmd_vel`。这里的 ROS 2 键盘节点按键时发布指令，持续按住依赖系统键盘重复；不要照搬 ROS 1 的 repeat_rate/key_timeout 参数。本项目 supervisor 在约 0.35 秒没有新指令时归零，固件另有 300 ms 断流保护。系统键重复初始延迟太长时会先停一下，可在键盘设置中调整重复延迟，不能去掉看门狗。SSH 卡顿、失去焦点或断网时停车、检查状态再恢复，不因终端无响应持续按住运动键。

键盘参数与按键行为核对了 [ROS 2 teleop_twist_keyboard 2.4.1 源码](https://github.com/ros2/teleop_twist_keyboard/blob/2.4.1/teleop_twist_keyboard.py)；若系统安装的是其他版本，先核对其支持的参数，不默认额外参数会生效。

空旷处慢转一圈，平移至少 **0.15 m（建议 0.20 m）**，再慢转一圈。保持空载、台面收起，不要紧贴柱子/墙学习，避免把贴车的外物学习成车体。角度覆盖至少 18 个 15° 分箱、40 个不同位姿样本，不能只原地旋转后立即认为完成。

在检查终端查看锁存结果；仍是 LEARNING 时等继续采样后再执行一次，不能只看命令退出：

```bash
source ~/.config/jackandros/env.sh
ros2 topic echo /self_filter_calibration --once --qos-durability transient_local
ros2 topic echo /self_filter_status --once --qos-durability transient_local
sha256sum "$JAR_MAP/game.self_filter.yaml"
```

**成功检查点：**校准状态 `SAVED`，文件存在；supervisor 状态 `loaded=true`、`error` 为空且 SHA256 与该文件一致。学习器在第一次达标时已原子保存 profile，**不需要手工编辑 masks**；几秒后保护节点会重载。masked_bins 为零或异常大时核查原始回波和学习环境，不照抄仿真的 11 个角度。滤除回波不代表其后方已被观测。

#### 7.2.6 清除学习期间的临时地图，再正式巡视

学习完成时地图可能包含过滤前的旧回波。先在 C 按 `k`、Ctrl+C 退出遥控，然后发送停车：

```bash
ros2 topic pub --once /cmd_vel_teleop geometry_msgs/msg/Twist '{}'
ros2 topic pub --once /motion_source std_msgs/msg/String '{data: stop}'
```

停止 B 和 A，保留刚生成的 profile。把小车空载、台面收起地放到选定的**建图基准点**，车头沿场地长边的 +X，现场标记该位置/朝向。正常复位 ESP32 使轮式里程计从新会话开始，等待串口重新出现；不得在运行中的 SLAM/导航下突然重置里程计。

重新执行 A 的完整命令，但把 **`self_filter_required:=false` 改为 `true`**；重新执行 B 的完整命令，但把 **`learn_self_filter:=true` 改为 `false`**。其它路径、实测安装和参数不变。这样开启一张新的 SLAM 地图，使用已固定的遮挡文件，后续不会反复学习覆盖它。RViz 可保持打开；确认新地图已刷新再巡视。

重开 C 的遥控命令，沿可见安全通道缓慢巡视：每条边从多位置观察，缺口换视角补扫，平缓转弯，最后回到已观察过的区域形成闭环。不要在墙/柱旁连续猛转或反复来回制造打滑。地图白色是已测自由、黑色是占据、灰色是未知；目标是墙线单一、尺寸合理、回到原处无明显双墙，而不只是把灰色“刷白”。

**成功检查点：**固定墙和柱位置稳定，实测尺寸与地图一致，返回基准位置时 TF 与现场位置一致。若出现墙线拉伸/重影，先停车检查 odom、TF 和时间戳；严重错误应新目录重建，不能仅修改地图图像的灰度来掩盖。

#### 7.2.7 停车、记录实际起点并保存地图

巡视完成后，把小车停在将来搬运任务的**真实起点**并朝向 START，停止遥控、切换 stop，等地图/闭环稳定数秒。此时 B 仍运行。在检查终端记录：

```bash
source ~/.config/jackandros/env.sh
ros2 run tf2_ros tf2_echo map base_link
```

记录稳定输出中的 Translation x/y 与 **RPY yaw 弧度**作为任务 start_pose 的候选，并在地面标记车体原点和朝向；不要把四元数 z 当 yaw。记录后 Ctrl+C 结束 tf2_echo，不要停止 B，接着保存：

```bash
cd "$JAR_REPO"
bash scripts/save_map.sh "$JAR_MAP/game" false "$JAR_MAP/game.self_filter.yaml"
sha256sum "$JAR_MAP/game.self_filter.yaml"
```

第二个参数 `false` 表示实车墙钟，不是“不要保存”。保存时必须仍有 `/map` 发布；脚本检查地图文件并保留同名 `.self_filter.yaml`，但**不会自动验收手动巡视覆盖率，也不会自动对齐场地坐标**。

保存的地图默认阈值也要核对。Nav2 的未知灰度通常为 205；不适当的 free_thresh 会在重载时误判为自由。本项目用以下检查/设定使未知区域保持未知（不更改地图像素）：

```bash
python3 - <<'PY'
import os,pathlib,yaml
p=pathlib.Path(os.environ['JAR_MAP'])
meta=p/'game.yaml';d=yaml.safe_load(meta.read_text())
assert (p/d['image']).is_file(), d['image']
assert d.get('mode','trinary')=='trinary' and not d.get('negate',0),d
d.update(free_thresh=0.196,occupied_thresh=0.65)
meta.write_text(yaml.safe_dump(d,sort_keys=False))
assert (p/'game.self_filter.yaml').is_file()
print('saved:',d)
PY
```

确认 map_saver 使用本项目默认 trinary 模式，地图分辨率和尺度正常；不要用此阈值处理来自其他编码模式的地图。至少保留 `game.yaml`、其 image 指向的 PGM/图像文件、`game.self_filter.yaml`、`slam_params.yaml` 和测量记录。若还想以后恢复 SLAM 图优化状态，单纯 PGM/YAML 不含位姿图，应另按 slam_toolbox 的序列化接口保存；本节保存的是给 AMCL 搬运任务使用的静态图。

现在停止 B（SLAM），确认 `ros2 node list` 没有 `/slam_toolbox` 或 `/self_filter_calibrator`，再停止 A。不要同时让 SLAM 和 AMCL 发布 map→odom。

#### 7.2.8 在这张手动地图上核对全部任务点

准备独立任务文件，保留原自动/场地配置：

```bash
cp "$JAR_CONFIG/mission.yaml" "$JAR_MAP/mission_manual.yaml"
nano "$JAR_MAP/mission_manual.yaml"
```

**默认不是沿用原数值就能跑。**自动输出地图按场地轴重采样，手动 map_saver 输出是当前 SLAM 坐标。地图 YAML 的 `origin` 是栅格图像左下角在 map 中的位置，不是车的 start_pose，也不一定是场地墙角。

在新任务文件内核对并填写：

| 项目 | 在手动地图中如何确认 |
| --- | --- |
| `start_pose` | 第 7.2.7 步停车时的 map→base_link x/y/yaw，后续用同一真实地面标记复位 |
| `rack_x/y/yaw` | 每个货架**中心**及入架方向，不是二维码面的位置；结合地面标记和尺量 |
| `rack_codes` | 本组实际完整码；A/B/C/D 与位置数组一一对应 |
| `drop_x/y/yaw` | 四个实际卸货中心与车身朝向，确认载货轮廓、已放货架和退出通道均不碰墙/重叠 |
| `end_view_pose` | 最后看到 END 的车体位姿，而非 END 二维码本体位置 |
| `end_pose`、墙参数 | 存在的世界坐标项也一致更新；未实测墙面时保持 `use_drop_wall_localization=false` |
| 相机、升降、反馈参数 | 沿用已经完成的实车标定，不能被复制的仿真值覆盖；sim_mode/use_sim_time 保持 false |

可先用 RViz 的 **Publish Point** 工具（没有时通过工具栏 `+` 添加）点击地图，另一个终端 `ros2 topic echo /clicked_point` 读取 map 坐标，标记对应的真实墙角/地面点。它只提供粗读数，不自动识别货架中心，也不能替代厘米级实测。方向可由两个地图点计算 `yaw=atan2(y2-y1,x2-x1)`，角度单位弧度。

若手动地图墙与轴已平行，量出**同一个**场地参考角在 map 中的 `(cx,cy)`，且场地 +X/+Y 与 map +X/+Y 同向，则场地尺量点可平移为 `(cx+x_field, cy+y_field)`，方向不变；用第二个独立角/标记验证。若存在转角，需要完整的旋转和平移变换，不能只加 origin，也不能只改 PGM 的 origin 伪装为对齐。当前指南的默认卸货布局按场地轴配置；明显不对齐时优先修正建图基准重建，或完成一致的坐标转换及布局复核后再跑。

新地图核对时，先按下一节 A、B、C 加载底盘/扫码/导航，**不启动任务 D、不下导航目标**。把车放回记录的真实起点，用下面一次性初始位姿发布把 AMCL 初始化到该已知位置（不是在任意位置捏造定位）：

```bash
source ~/.config/jackandros/env.sh
python3 - <<'PY'
import os,math,time,pathlib,yaml,rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
d=yaml.safe_load((pathlib.Path(os.environ['JAR_MAP'])/'mission_manual.yaml').read_text())
x,y,a=d['mission_control']['ros__parameters']['start_pose']
rclpy.init();n=rclpy.create_node('manual_map_initial_pose')
p=n.create_publisher(PoseWithCovarianceStamped,'/initialpose',10)
deadline=time.monotonic()+5
while p.get_subscription_count()==0 and time.monotonic()<deadline:
    rclpy.spin_once(n,timeout_sec=.1)
assert p.get_subscription_count()>0,'AMCL 尚未订阅 /initialpose'
m=PoseWithCovarianceStamped();m.header.frame_id='map';m.header.stamp=n.get_clock().now().to_msg()
m.pose.pose.position.x=float(x);m.pose.pose.position.y=float(y)
m.pose.pose.orientation.z=math.sin(a/2);m.pose.pose.orientation.w=math.cos(a/2)
m.pose.covariance[0]=.0004;m.pose.covariance[7]=.0004;m.pose.covariance[35]=.0025
p.publish(m)
for _ in range(10):rclpy.spin_once(n,timeout_sec=.1)
n.destroy_node();rclpy.shutdown()
PY
```

在 RViz 检查扫描贴合保存的墙线，`tf2_echo map base_link` 与实物起点相符，AMCL/controller 为 active。需要检查其它测量点时，可由现场人员低速 teleop 移动车体原点到已标记的位置，比较定位读数与配置；不是拿二维码观察位冒充货架中心。返回起点，再次核对并停车。发现整体偏移/转角，修正坐标或地图基准，而不是放宽卸货精度门槛。

#### 7.2.9 用这份手动地图启动搬运

所有终端 source 后确认 `echo "$JAR_MAP"` 都指向同一个 `manual_01`。完全结束核对阶段的旧进程后，按下面 A～D 重新启动；不再启动 SLAM、遮挡学习器或自动建图。

**A：任务底盘/传感器，强制加载手动学习的遮挡文件。**

```bash
source ~/.config/jackandros/env.sh
ros2 launch jar_bringup bringup.launch.py \
  base_transport:="$JAR_BASE_TRANSPORT" serial_dev:="$JAR_ESP32" \
  lidar_dev:="$JAR_MS200" lidar_baud:=230400 \
  camera_params_file:="$JAR_CONFIG/camera.yaml" qr_scanner:=false \
  lidar_mode:=full allow_lateral_motion:=true \
  self_filter_profile:="$JAR_MAP/game.self_filter.yaml" self_filter_required:=true \
  laser_x:="$JAR_LASER_X" laser_y:="$JAR_LASER_Y" \
  laser_z:="$JAR_LASER_Z" laser_yaw:="$JAR_LASER_YAW"
```

**B：本组二维码参数。**

```bash
source ~/.config/jackandros/env.sh
ros2 launch jar_qr_scanner qr_scanner.launch.py \
  params_file:="$JAR_CONFIG/qr.yaml" camera_topic:=/camera/image_raw use_sim_time:=false
```

**C：明确加载手动地图和全向控制。**

```bash
source ~/.config/jackandros/env.sh
ros2 launch jar_navigation navigation.launch.py \
  map:="$JAR_MAP/game.yaml" lidar_mode:=full controller_mode:=omni \
  allow_lateral_motion:=true use_sim_time:=false rviz:=false
```

**D：使用手动地图坐标复核过的任务文件，而不是旧 mission.yaml。**

```bash
source ~/.config/jackandros/env.sh
ros2 launch jar_mission_control mission.launch.py \
  params_file:="$JAR_MAP/mission_manual.yaml" \
  use_sim_time:=false sim_mode:=false lidar_mode:=full allow_lateral_motion:=true
```

四件货架放在已测定位置，车放回新 start_pose 的真实标记；初始化期间遮住 START、不要遮雷达。按第 8 节核对唯一发布者、profile SHA、定位和反馈，出现 WAIT_START 且扫描贴图后揭开 START。成功仍要求四件搬运、正确扫码、最后一次 END、无拖地/碰墙和时间限制；保存静态地图成功不等于这张图已通过搬运验收。

手动图的 `mission_manual.yaml` 应与地图/profile 一起备份。后续第 8 节通用命令中的 `params_file:="$JAR_CONFIG/mission.yaml"` 必须改成这个经过复核的文件；若换图或换起点，不直接重用上一张图的坐标。

## 8. 每次开机：加载地图、启动导航与完整搬运

把四件货架摆回 `mission.yaml` 的实测位置，小车空载放在配置起点，升降收起。**启动准备期间先遮住 START，不遮住激光雷达。**等任务出现 WAIT_START 才揭开 START，避免初始化时间消耗正式计时。必须停止第 7 步的 SLAM，任务阶段不启动遮挡学习器。

依次开 **四个终端**，每个都 source 同一环境。这样自定义 qr.yaml 会实际加载，不会被 bringup 的默认扫码配置代替。

### 终端 A：底盘、雷达、相机、唯一运动保护

```bash
source ~/.config/jackandros/env.sh
ros2 launch jar_bringup bringup.launch.py \
  base_transport:="$JAR_BASE_TRANSPORT" serial_dev:="$JAR_ESP32" \
  lidar_dev:="$JAR_MS200" lidar_baud:=230400 \
  camera_params_file:="$JAR_CONFIG/camera.yaml" qr_scanner:=false \
  lidar_mode:=full allow_lateral_motion:=true \
  self_filter_profile:="$JAR_MAP/game.self_filter.yaml" self_filter_required:=true \
  laser_x:="$JAR_LASER_X" laser_y:="$JAR_LASER_Y" \
  laser_z:="$JAR_LASER_Z" laser_yaw:="$JAR_LASER_YAW"
```

### 终端 B：自定义二维码节点

```bash
source ~/.config/jackandros/env.sh
ros2 launch jar_qr_scanner qr_scanner.launch.py \
  params_file:="$JAR_CONFIG/qr.yaml" camera_topic:=/camera/image_raw use_sim_time:=false
```

### 终端 C：地图、AMCL、全向导航

```bash
source ~/.config/jackandros/env.sh
ros2 launch jar_navigation navigation.launch.py \
  map:="$JAR_MAP/game.yaml" lidar_mode:=full controller_mode:=omni \
  allow_lateral_motion:=true use_sim_time:=false rviz:=false
```

`full` 指保留原生可用射线，**不代表无自车遮挡**。MPPI 同时比较前进/后退/横移，后退与横移限速默认 0.18 m/s；扫描和地图安全检查仍保留。需要回退原跟踪器时只在终端 C 使用 `controller_mode:=forward`，不是改成 front120。

### 启动任务前的检查（额外终端或先使用终端 D）

```bash
source ~/.config/jackandros/env.sh
ros2 topic echo /self_filter_status --once --qos-durability transient_local
ros2 topic info /cmd_vel --verbose
ros2 topic info /odom --verbose
ros2 topic echo /camera/camera_info --once
ros2 lifecycle get /amcl
ros2 lifecycle get /controller_server
ros2 param get /controller_server FollowPath.motion_model
ros2 run tf2_ros tf2_echo odom base_link
```

**成功检查点：**遮挡状态 `loaded=true`、`error` 为空、SHA256 与第 7 步保存文件一致；`/cmd_vel` 只有 motion_supervisor 一个发布者，`/odom` 只有实际底盘一个发布者；K 非零；AMCL 为 active；已加载的 motion_model 为 Omni；odom→base_link 连续。tf2_echo 用 Ctrl+C 结束。controller/costmap 若因等待初始 map→odom 尚未激活，可在确认小车已放在配置起点后启动下面的 D，由任务初始化发布起点，再复查 controller 为 active；这与驱动加载失败不同。**不要在任意位置强行发布假的起点。**

### 终端 D：任务

```bash
source ~/.config/jackandros/env.sh
ros2 launch jar_mission_control mission.launch.py \
  params_file:="$JAR_CONFIG/mission.yaml" \
  use_sim_time:=false sim_mode:=false lidar_mode:=full allow_lateral_motion:=true
```

看到日志 `WAIT_START` 后揭开 START。机器人自动：START → 导航至货架准备位 → 扫描正确货架码并视觉对准 → 驶入顶升 → 依据地图/AMCL 到卸货位 → 放下驶出 → 重复四件 → 最后到 END 观察位扫描一次。

首次实车在揭开 START 前，再用检查终端执行 `ros2 lifecycle get /controller_server` 和 `ros2 run tf2_ros tf2_echo map base_link`；确认 active、地图位姿与实车已测起点相符，再揭开。此时任务初始化已完成全部生命周期等待，不能跳过定位检查。

**成功检查点：**日志最终是 `DONE`，`~/mission_result.json` 的 `success=true` 且 delivered 四件；同时人工检查真实四件卸货位置、运输期间脚离地、无碰墙、无误取。Pi 上不会有 Gazebo 的 `physical_result.json`，控制器报告不能代替物理结果检查。二维码截图/日志在 qr.yaml 配置的目录，默认 `~/qr_captures`。

```bash
python3 - <<'PY'
import json,pathlib
d=json.loads((pathlib.Path.home()/'mission_result.json').read_text())
print(d['success'],d['delivered'],d.get('reason'))
assert d['success'] and len(d['delivered'])==4
PY
```

### 记录、停车与下次启动

需要实车数据记录时，在揭开 START 前另开终端：

```bash
source ~/.config/jackandros/env.sh
ros2 bag record -o "$HOME/jar_runs/mission_$(date +%Y%m%d_%H%M%S)" \
  /scan /scan_filtered /odom /tf /tf_static /amcl_pose /map /cmd_vel \
  /camera/image_raw /camera/camera_info /qr_observation /mission_state \
  /self_filter_status /lifter_state
```

rosbag 保存原始话题，**不是 MP4**；图像占空间，按储存容量选择是否记录。结束时对记录进程 Ctrl+C 完成封装；用 `ros2 bag info 路径` 检查。建图时也可用同样方式记录实际存在的话题。不要在实车控制 ROS domain 内回放含控制话题的 bag。

正常停车先结束任务 D，确认车停，再结束 C、B、A。需要立即软件停车：

```bash
ros2 topic pub --once /emergency_stop std_msgs/msg/Bool '{data: true}'
ros2 topic pub --once /motion_source std_msgs/msg/String '{data: stop}'
```

软件停车不是物理断电。载货中断时任务会保留升起状态，先稳定并处理货架，不在通道中直接断电让机构失去支撑。排除故障、任务退出后才用 `{data: false}` 解除软件急停。下一次任务前归位、空载、检查货架位置与地图；**不要运行到一半直接重启 mission 让它重新声明 start_pose**。

## 9. 常见报错速查

| 现象/报错 | 排查与处理 |
| --- | --- |
| `Package ... not found` | 每个终端 source env.sh；按驱动所在工作空间重新构建；确认没有从另一个旧仓库 overlay |
| agent 连上但 ROS 看不到底盘 | 固件默认 domain 0；统一本机终端 domain=0，关闭旧 ROS daemon（`ros2 daemon stop`）后重查并复位板子 |
| 已烧录但电机/升降不动 | 核对 HARDWARE_CALIBRATED 和最后一次实际烧录的版本；再看 motion_status，不通过安全检查就不会输出 |
| 雷达无数据、方向反了 | 分清 ESP32/MS200 串口，核对 230400、供电、frame_id=laser 和实测 yaw；不要重复启动驱动 |
| `profile_missing/profile_invalid` | 使用成功建图同目录的 profile；核对激光安装/frame 和内容；变更安装后重新建图，不能简单设 required=false 跑正式任务 |
| `rotation_map_unavailable` | 地图/costmap 未更新；检查 map 路径、Nav2 lifecycle、TF 和实车 use_sim_time=false；不绕过地图检查强行后退 |
| `rotation_map_obstacle` / `obstacle` | 检查真实障碍、载货轮廓、已放货架位置、坐标及雷达自回波；未知格也会停车 |
| `travel_direction_unobserved` | 侧/后方向保留射线不足；检查实际遮挡、传感器安装与标定；不将 NaN 改成无穷远来“清空”盲区 |
| 有图但没有 `/qr_observation` | 查 K 是否非零、camera_info_url、图像时间戳、require_camera_info、码格式/大小和清晰度；END 提前不识别属于门控 |
| `Required QR not observed` | 实际 rack_codes 与印刷码一致；准备位、相机 pitch、码高和照明正确；不删除确认环节来继续举升 |
| `Lift feedback` 超时 | 检查 GPIO8、逻辑角度、使能及 `/lifter_state`；未装限位却开 verified 门槛会失败；先完成空载端点验证 |
| 卸货定位质量不足/墙校正失败 | 检查地图质量、轮式里程计、AMCL age/covariance 与实测任务坐标；未测量墙面不要启用 wall fallback |
| `Nav2/localization did not become ready` | A/C 是否已启动、生命周期 active、odom/scan 新鲜、时间同步；实车没有 `/clock`，所有节点 use_sim_time=false |
| MPPI 经常 missed control rate | 检查 Pi CPU/温度及实际频率；先减后台负载；需调参时复制硬件 `nav2_omni.yaml`，实测 batch_size/控制频率，model_dt 与控制周期匹配，再通过 params_file 加载重验；不能照抄服务器实时性结论 |

运行日志需要共享时保留：当前 `git rev-parse HEAD`、实测配置、固件参数版本、地图/遮挡完整目录、任务报告、二维码截图和 rosbag；不要只发一个终端错误截图。

## 10. 可选：在已配置服务器复现仿真

这一节只在现有 Jazzy chroot 服务器中执行，不用于实车烧录/接线验证：

```bash
/root/autodl-tmp/jar-jazzy/enter
cd /workspace/JackandRos_Slam
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
# 输出必须为新目录；自动建图并用生成的地图/遮挡配置跑搬运，分别录制视频。
bash scripts/validate_cad_pipeline.sh /workspace/evidence/TEAM_NEW_PIPELINE
```

结果在 `mapping/mapping.mp4` 与 `transport/mission.mp4`。只想复现已验证地图的全向搬运：

```bash
python3 scripts/validate_sim.py --mode native --controller-mode omni --record \
  --map /workspace/evidence/cad_mapping05/game.yaml \
  --self-filter-profile /workspace/evidence/cad_mapping05/game.self_filter.yaml \
  --output /workspace/evidence/TEAM_NEW_TRANSPORT
```

仿真用域隔离及 ROS 仿真时间，脚本会配置；软件渲染实际等待时间可长于视频时长。云端测试不证明实车已经标定或 Pi 能达到相同控制频率。
