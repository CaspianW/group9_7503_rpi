# claude-patches 分支说明

这个分支**不是**树莓派上的实时代码，是在下面这些来源的基础上加了补丁：

- **平台代码**：来自 2026-11-30 07:50 的交接包快照，即当时的 `~/JackandRos`。之后车上的改动不在这个分支里。
- **`AutoMapV2/`**：AutoMapV2_20261130 加上升降方向修正和 `/lifter_state` 备用回执。说明见 `AutoMapV2/CLAUDE_PATCH.md`。
- **`ros2_ws/src/jar_bringup/jar_bringup/v8_serial_bridge.py`**：升降角度限制在固件的 20..160，并加上升降序号回执。说明见 `BRIDGE_PATCH.md`。
- **`field_tools/`**：场外检查、运行汇总和备注工具。

树莓派推送真实代码到 `main` 以后，用下面的命令只拿补丁文件，不要整个分支合并：

    git checkout origin/claude-patches -- AutoMapV2 field_tools ros2_ws/src/jar_bringup/jar_bringup/v8_serial_bridge.py tests/test_v8_serial_bridge.py
