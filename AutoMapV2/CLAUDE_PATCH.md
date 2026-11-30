# Claude 补丁说明（AutoMap V2，2026-11-30）

只修了两处"拿到车上一定会出问题"的地方，其他逻辑和参数都没有动。

## 1. 升降角度可配置（2026-11-30 更新：默认 160° 抬升、20° 下降）

- 原 V2 用 160° 抬升、20° 下降。
- 车上现有代码约定的是 **20° 抬升、160° 下降**，下面四处都一致：`prepare_online.sh` 的强制检查、BlueRoute 取货 `set_lift(20)` 放货 `set_lift(160)`、遥控 `r` 发 20 升 `f` 发 160 降、HANDOFF 里的"上位20°、下位160°"。
- 原 V2 的 160/20 很可能抄自笔记本上旧的 `JackandRos_点位复标` 配置。
- 现在两个角度统一放在 `auto_v2/feedback.py` 的 `LIFT_UP` 和 `LIFT_DOWN` 里，默认 20/160。
- 如果遥控实测是按 `r` 平台下降，就在启动前设置：`JAR_V2_LIFT_UP=160 JAR_V2_LIFT_DOWN=20`。
- `run_ros_v2.sh` 启动时会打印当前用的约定。

## 2. 升降回执和车上的 V8 桥对不上

- 原 V2 要求 `/v8_status` 里有 `lift_command_seq`、`lift_session_id`、`lift_completed_seq`、`lift_pending` 这几个字段。车上的 V8 桥没有发布这些字段，所以第一次升降就会报错：`V8 bridge lacks correlated lift receipts`。
- 改法：桥有序号字段时，照旧用序号回执；没有时，改用桥已有的 `/lifter_state` 稳定角回执。这种回执要同时满足：
  - 发出指令 0.3 秒以后，才收到目标角；
  - `lift_state` 处于稳定状态（1、3、5）；
  - `drive_ready` 为真；
  - 没有 inhibited，没有升降或电机故障；
  - 实际角度和目标角相差不超过 3°。
- 每次升降都会记一条 `LIFT_COMMAND` 事件，写明这次用的是哪种回执。

## 验证

- 39 个测试全部通过（原来 37 个，新加 2 个）。
- 名义模拟成功，用时 406 秒，和原版一样。
- 没在实车上运行过。

## 改动的文件

`auto_v2/feedback.py`、`auto_v2/mission.py`、`auto_v2/ros.py`、`auto_v2/simulation.py`、`auto_v2/render.py`、`run_ros_v2.sh`、`tests/test_core.py`、`tests/test_startup.py`

## 更新（2026-11-30 下午）

现场实测：车上遥控 `r` 发 160°，升降台上升；`f` 发 20°，下降。所以默认值改成 `LIFT_UP=160`、`LIFT_DOWN=20`，和原版 V2 一致。上面第 1 节"车上代码是 20 抬升"的判断，依据的是早上的旧代码，已经过时。备用回执和环境变量覆盖都保留。

## 再次更新（2026-11-30 复核）

现场再次测试：遥控 `f`（发 20°）时升降台上升，`r`（发 160°）时下降，遥控上的文字标反了。这和固件 `config.h`（RAISED=20、LOWERED=160）、烧录清单 `lift_up=20` 一致。默认值已恢复为 `LIFT_UP=20`、`LIFT_DOWN=160`，上一条"160 抬升"的更新作废。
