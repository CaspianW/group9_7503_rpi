# Camera Module 3：本车最终标定方案

日期：2026-11-19。状态：方案已确定，当前无真机、无棋盘采集图，**尚未生成本相机的实测 K/D**。

## 型号结论

照片上有 Raspberry Pi Camera Module 3 和 `TNBA1392`。该标识在供应商目录中对应普通镜头，现场可用 `rpicam-hello --list-cameras` 的型号和启动日志再确认。Raspberry Pi 官方资料给出 Sony IMX708、4608×2592、1.4 μm 像元和自动对焦。普通镜头的标称焦距为 4.74 mm，水平视角 66°。广角为 2.75 mm、102°。[供应商料号](https://www.mantech.co.za/ProductInfo.aspx?Item=ME108897) · [Raspberry Pi 官方规格](https://www.raspberrypi.com/documentation/accessories/camera.html)

## 公开内参和模式差异

用标称物理焦距和像元尺寸推算 1280×720 的焦距初值。下表假设输出完整使用对应的 sensor mode 裁剪窗口，无额外数字变焦。主点可以用 `(639.5, 359.5)` 初始化。厂家资料中未找到本机可直接使用的 ROS `K/D`。[IMX708 驱动裁剪定义](https://github.com/raspberrypi/linux/blob/rpi-6.18.y/drivers/media/i2c/imx708.c)

| 驱动实际 sensor mode | 有效原始成像区 | 普通镜头 `fx≈fy` | 广角镜头 `fx≈fy` |
|---|---:|---:|---:|
| 2304×1296，全视场 | 4608×2592 | 940 px | 546 px |
| 1536×864，中央裁剪 | 3072×1728 | 1411 px | 818 px |

Micro-Clean-NexGen 公布了一台普通视角 Camera Module 3 NoIR 在 1280×720 下的棋盘实测，`fx≈1415.7`、`fy≈1415.1`、`cx≈629.3`、`cy≈366.4`，`plumb_bob D≈[0.0038, 0.217, 0, 0, 0]`。其焦距与普通镜头的中央裁剪估算接近。公开记录没有给出足以确认本车实际焦点和裁剪状态的信息，它适合用于台架静态量距对照。准备改用视觉精确对接时，先固定本车的成像模式和焦点，再用实际货架二维码做离线尺量验收。[项目原始标定记录](https://github.com/Micro-Clean-NexGen/Hardware/blob/main/Electrical/sensors/camera.md#intrinsic-calibration-done-2026-06-19)

## 固定方案：锁焦、固定成像模式、一次标定并复用

继续使用工程现有 **1280×720、10 Hz** 图像。保持相同传感器模式、裁剪、方向和镜头焦点，重新启动也必须一致；自动对焦移动镜片后原内参可能不再适合精确对接。

1. 将真实货架二维码放在主要对接距离，先调清楚；检查近端和远端均可解码。建议从约 0.4–0.5 m 对焦开始，最终以本车实际对接范围为准。
2. 切换手动焦点并固定 `LensPosition`。2.0 屈光度只对应约 0.5 m 的起点，不是所有模组通用的最终值。官方也说明同型号镜头存在个体差异。[官方焦点控制说明](https://www.raspberrypi.com/documentation/accessories/camera-software.html#lens-position)
3. 在驱动日志中记录实际 sensor mode，固定该模式及所有裁剪/方向参数。输出分辨率相同也可能来自不同裁剪；不允许只凭 1280×720 就复用 K。[camera_ros 参数与裁剪说明](https://github.com/christianrauch/camera_ros#sensor-modes-and-cropping)

现场先读取安装版本支持的参数，避免反复尝试不存在的参数：

```bash
ros2 param describe /camera AfMode
ros2 param describe /camera LensPosition
ros2 param describe /camera sensor_mode
ros2 param dump /camera > camera_before_calibration.yaml
```

按 `describe` 返回的类型和枚举设置手动模式，并将确认后的值写入 `jar_bringup/config/camera.yaml`。如当前版本暴露整数 AfMode 且描述确认 Manual=0，可用 `ros2 param set /camera AfMode 0`；LensPosition 必须使用实际清晰的值。不能同时运行 rpicam 和 camera_ros 抢占同一相机。型号/焦点确认限时 3 分钟，缺少控制接口就记录驱动版本和错误，停止该步骤。

## 采集与求解：约 10–15 分钟一轮

准备平整硬板：**9×7 个黑白方格，8×6 个内角点，方格实测 25 mm**。打印 100%，不选择适应纸张；用尺复核多个相邻方格总长。该图案本体 225×175 mm，可放在横向 A4 上并留白边。

在有显示桌面的 ROS 电脑运行，确认已发现 `/camera/image_raw`、`/camera/camera_info`、`/camera/set_camera_info`：

```bash
sudo apt install ros-jazzy-camera-calibration
ros2 run camera_calibration cameracalibrator --size 8x6 --square 0.025 \
  image:=/camera/image_raw camera:=/camera
```

这里的 square 必须改为实际测得的米制边长。服务/图像名称以现场 `ros2 topic list` 和 `ros2 service list` 为准。使用原始图，不使用已经去畸变的图像。

在 5–8 分钟内取得约 30–50 个有效姿态：覆盖中心、四角、四边，含近远距离、左右上下约 20–40° 倾斜；每个姿态静止片刻。距离可从 0.25–0.8 m 内选择，以棋盘完整入镜且角点清楚为准。不可只在中心平移，也不可用连续模糊帧凑数量。X/Y/Size/Skew 覆盖充分后 CALIBRATE，再保存采样与结果，确认后 COMMIT。

ROS 官方教程定义的是内角点数量，并说明图像覆盖和提交流程：[Jazzy 单目标定教程](https://github.com/ros-perception/image_pipeline/blob/jazzy/camera_calibration/doc/tutorial_mono.rst)。若 60 秒完全没有角点，立即排查角点数、曝光、平整度与图像话题；不继续空等。求解超过 3 分钟且无进度，保存日志，结束本轮。

## 固化和可观察验收

将标定工具导出的 YAML 放到固定路径，例如 `/home/ubuntu/calibration/imx708_1280x720.yaml`，在 camera.yaml 中设置对应 `camera_info_url: file:///home/ubuntu/calibration/imx708_1280x720.yaml`。用户名按现场实际值修改。YAML 应包含实测 camera_matrix、distortion_coefficients、rectification_matrix、projection_matrix 和正确宽高，不手填估计 K。

另外保存一份元数据：相机标识/镜头版本、输出宽高、sensor mode、裁剪、方向、AfMode、LensPosition、方格实测边长、日期、驱动版本及误差报告。重新启动驱动，检查 `/camera/camera_info` 与图像尺寸一致，fx/fy 正值，且 K/D 与文件相符。

以下是本项目建议验收门槛，并非厂家精度承诺：

| 检查 | 通过条件 |
|---|---|
| 拟合 | 总重投影 RMS ≤0.5 px；保留约 10 张未参加拟合的图，逐图 RMS ≤1 px |
| 画面 | 去畸变后的直边无明显弯曲，中心和四周都检查 |
| 实际二维码 | 在 0.30/0.45/0.60 m 与左右偏移位置分别采样；与尺量对比，目标纵向误差 ≤15 mm、横向 ≤10 mm |
| 重启复现 | 相同固定焦点、模式、宽高；CameraInfo 一致；二维码误差仍满足要求 |

实际任务还受二维码尺寸定义、安装外参、俯仰、机械间隙影响。现代码按二维码黑色编码区域与含静区总尺寸的 21/29 比例计算，现场标签若不是该版式，必须按实际标签修正，不能将误差都归因于相机内参。量距基准必须和算法相同，不能用车头距离替代相机距离。

项目 QR 节点直接对原始图解码后校正角点；不要再把已经去畸变的图与原始 K/D 同时送入，避免二次校正。广角也先使用本节点支持的 plumb_bob；若边缘误差仍超限，报告模型不适配并单独改造，不能直接加载节点不支持的 equidistant。

## 现场停止条件与并行任务

最多两轮；失败时交付采样、配置、误差和明确原因，状态保持 `CAMERA_CALIBRATION_REQUIRED` 或具体错误。不得宣布“标定完成”却无文件、无误差、无重启复验。

当前在线搬运模式由相机识别 START、货架和 END，激光拟合架腿并给出对接距离。此模式可在未标定相机的情况下运行。压力测试中的纵向超差出现在随后依靠里程计的末段，修正方向是根据可观测的近场架腿回波在抬升前闭环复核。切换 `rack_docking_source:=camera` 做视觉测距时，需使用本机标定和实际二维码尺量验收。
