# Jazzy overhead lift deployment

The current v8 hardware convention is **25 up, 200 down**. Use the [current deployment entry](DEPLOYMENT_AUDIT_20261123.md) and [SIL findings](DEPLOYMENT_SIL_20261124.md); the historical micro-ROS and simulated 0/90 endpoints are separate protocols.

For step-by-step team operation in Chinese (installation, ESP32-S3 flashing, hardware calibration, automatic mapping and native Omni task startup), use [the team deployment guide](TEAM_DEPLOYMENT_ZH.md). The reference notes below do not replace its hardware checkpoints.

This repair is based on branch `fix/sim-gazebo-bugs`. The physical sources are the course PDFs, user images, and the subsequently approved SolidWorks STEP assembly. Validation results are recorded separately; a source change or successful build is not a successful physical mission.

## Geometry and task

- Approved STEP envelope: approximately 0.28529 x 0.25053 m; lower/upper overall heights 0.17689/0.25351 m. The kinematic top platform uses a 0.10006 m stroke and fitted scissor-part joints. See [CAD geometry and approximations](CAD_MODEL.md).
- Course field drawing: 3.020 x 2.000 m; wall height 0.500 m. Rack top 0.2325 m. Simulation rack plate is 8 mm thick, leaving 0.2245 m underside clearance. Plate thickness and leg width are simulation assumptions requiring measurement on the real rack.
- Coordinate convention retained from the original simulation: start west, destination east, x along the field, y across it. `jar_gazebo/config/field_config.yaml` contains editable scenario rack locations; confirm actual rack A-D coordinates after mapping. Do not use drawing pixels as a substitute for surveyed coordinates.
- START begins the 180-second ROS-clock deadline. Rack QR must match `rack_codes` exactly when configured; otherwise the validated `RACK[A-D]_` prefix is used. Replace sample suffixes with the team's actual codes. END decoding is disabled until all four racks have been delivered and the robot has exited the last rack. The robot then visits the final END view and confirms END exactly once.
- Four separate destination slots avoid stacking racks. Loaded footprint is the convex hull of the chassis and overhead rack, including 25 mm fore/aft and 18 mm lateral docking tolerance. Forward exit reduces reliance on rear visibility.

## Server

Server host OS is Ubuntu 22.04. The production entry uses native `chroot` (the host permits CAP_SYS_CHROOT), with private /dev nodes and shared-memory directory; the earlier PRoot bootstrap is retained for diagnostics. No host distribution upgrade is needed. A separate Ubuntu 24.04 root filesystem and Jazzy installation are under `/root/autodl-tmp/jar-jazzy`; host OS and unrelated workspaces are retained.

```bash
/root/autodl-tmp/jar-jazzy/enter
cd /workspace/JackandRos_Slam
source /opt/ros/jazzy/setup.bash
cd ros2_ws && colcon build --symlink-install
source install/setup.bash
cd ..
bash scripts/run_sim.sh native map:=/workspace/evidence/cad_mapping05/game.yaml self_filter_profile:=/workspace/evidence/cad_mapping05/game.self_filter.yaml self_filter_required:=true
```

`/cmd_vel` has exactly one producer, `motion_supervisor`. Nav2 -> `/cmd_vel_nav` -> smoother -> `/cmd_vel_smoothed`; mission docking -> `/cmd_vel_dock`. `/motion_source` selects nav/dock/teleop/stop. `/emergency_stop` is a latched-in-memory Boolean stop input. Sensor and command watchdogs stop output when input expires. Use ROS domain 73 for the server test to avoid unrelated applications.

The current task uses native scanning with real body self-occlusion, without an artificial 120-degree crop. `native` in the run/validation scripts maps to the historical internal `full` name. Lift-column and support returns are filtered to NaN, so those directions remain unknown rather than free space. Autonomous lateral/backward motion and in-place rotation check the available scan and the complete footprint sweep against the map. Operator-driven native mapping teleop has no Nav2 costmap yet. A new obstacle appearing in a self-shadow cannot be detected by this scanner alone. The legacy front120 files remain only for reproducing historical trials.

## Pre-mapping

For a complete prior-guided automatic survey, use `bash scripts/auto_map.sh --mode sim --output /absolute/new/map_run` (or `--mode pi` with surveyed configuration and device paths). See [one-command mapping](AUTO_MAPPING.md) for startup, independent mapping command protection, coverage gates, aligned measured-map export and hardware assumptions. The complete Jazzy/Gazebo survey and measured-map delivery have passed; see [current evidence](VALIDATION.md). Real hardware still requires the measurements and acceptance checks in the team guide. The manual workflow below remains available.

Map with the lift down and the native raw scan angle range before the game. Keep movable racks out of the static map where possible; retained rack obstacles become ghosts after pickup. The committed simulation map is generated from known walls and fixed QR pillars, not claimed to be a measured SLAM map.

The self-return learner runs **only in SLAM/mapping launches**, with a full raw scan and no payload. In a clear area, rotate through a full turn, translate at least 0.15 m and rotate again. At least 40 distinct pose cells and 18 different 15-degree heading bins are required. Only close returns inside the body envelope that persist in at least 85% of samples become masks. Each mask includes a narrow range interval; it does not discard all obstacles at that angle. The fixed geometric body filter is active while learning, so support returns are already removed from SLAM input. After saving, the supervisor reloads the learned profile for subsequent scans.

```bash
# Simulation mapping. Choose an absolute persistent profile path.
ros2 launch jar_gazebo sim_slam.launch.py gui:=false rviz:=false self_filter_profile:=/workspace/maps/game.self_filter.yaml
ros2 topic pub --once /motion_source std_msgs/msg/String '{data: teleop}'
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/cmd_vel_teleop
# Inspect the latched status; wait for state SAVED before saving the bundle.
ros2 topic echo /self_filter_calibration --qos-durability transient_local --once
bash scripts/save_map.sh /workspace/maps/game true /workspace/maps/game.self_filter.yaml
# Stop SLAM before AMCL. Navigation uses the saved map, while the supervisor
# in bringup/sim_field uses the accompanying self_filter file.
```

The saved bundle contains `game.yaml`, `game.pgm`, and `game.self_filter.yaml`. Tasks only read the profile; there is no task-stage adaptive learner. The native task reuses the saved profile without an artificial angular crop. `self_filter_required:=true` stops motion if the file is absent, corrupt, incompatible with the scan frame, or from a different lidar mount. `/self_filter_status` reports SHA256 and the number of actual masked returns. Moving the lidar or changing supports requires a new mapping-stage calibration. Do not copy a simulated profile to the physical robot.

On Pi, start `jar_bringup bringup.launch.py` with `lidar_mode:=full self_filter_required:=false self_filter_profile:=/absolute/path/game.self_filter.yaml`, then start `jar_navigation slam.launch.py` with that same profile path. Set the **same measured** `laser_x`, `laser_y`, `laser_z`, and `laser_yaw` in both launches. Save with `false` for wall-clock hardware. Stop mapping and restart bringup for the task with `self_filter_required:=true`. To reuse a verified profile for a later map without overwriting it, pass `learn_self_filter:=false` to the SLAM launch.

The learner's `range_tolerance` (default 0.006 m) and `range_padding` (0.008 m) are configurable in the SLAM launch, each capped at 0.020 m. Tune them from actual MS200 range noise and inspect the learned gates. The simulation stress case extends four thin support collisions through the laser plane; actual support positions and optical visibility must be measured. Calibration requires open space: an external object that remains mechanically fixed relative to the robot can be indistinguishable from a body return.

Set the measured `start_pose` and ALL rack, END and drop coordinates in the saved map frame. A new SLAM map generally has a different origin/orientation from the generated simulation world; do not reuse the default scenario coordinates unchanged. The small initial covariance assumes placement within about 2 cm of the configured start pose. Mission initialization is only valid with the robot actually placed at that pose; it must not reset localization at an arbitrary position.

## Raspberry Pi 5

Use Ubuntu 24.04 arm64 and ROS 2 Jazzy. Run `scripts/setup_pi.sh` to install pySerial and build the robot packages without Gazebo. Hardware bringup defaults to `base_transport:=v8`, with the ESP32 on the CP2102 persistent device path at 921600 baud. Close other ESP32 serial clients before starting bringup. See the [v8 bench procedure](../README.md#树莓派连接-v8-固件) before enabling navigation. Install and verify the external drivers separately:

- MS200: <https://github.com/Alliance-Algorithm/oradar_ros2_driver>, ROS 2 package `oradar_lidar`, `/scan` in `laser` frame. Run `bash scripts/install_ms200.sh ~/jar_drivers_ws`; the pinned source includes the SDK and applies the C++17 selection required by Jazzy. Source `~/jar_drivers_ws/install/setup.bash`. Bringup starts `oradar_scan` directly to avoid duplicate vendor static TF publishers. Set `lidar_dev:=/dev/serial/by-id/YOUR_MS200` separately from the ESP32 port.
- Camera Module 3: <https://github.com/christianrauch/camera_ros>, with libcamera matching the Pi OS. Course materials require building libcamera and camera_ros from source. Ensure `/camera/image_raw` is live and calibrated.
- Legacy micro-ROS only (`base_transport:=microros`): install the [Jazzy micro-ROS agent](https://github.com/micro-ROS/micro_ros_setup) and use the board-compatible micro-ROS client.

Use the [team guide, steps 4–8](TEAM_DEPLOYMENT_ZH.md), for the complete four-terminal hardware commands, measured mounting parameters, custom camera/QR/mission files and map/profile reuse. All hardware terminals use `ROS_DOMAIN_ID=0` to match the current firmware's default `rclc_support_init`; simulation domain 73 is not a hardware setting. The guide also keeps the scanner separate from bringup so the team's custom QR parameters are actually loaded.

Verify exactly one `/odom` publisher, one `odom -> base_link` TF source, and one `/cmd_vel` publisher. QR geometry requires valid CameraInfo on Pi (`require_camera_info=true`), the measured printed label size including its quiet border (`tag_size_m`), and `camera_pitch_up`; simulation uses its known FOV. The supported payload strings fit QR version 1, 21 data modules plus a four-module border on each edge. Keep this label format when printing. The supervisor publishes odometry TF on Pi; Gazebo publishes its own in simulation. Measure lidar mounting translation/rotation, camera FOV and orientation, wheel center spacing, encoder signs, rack coordinates and servo endpoints. The approved CAD simulation uses lidar (+0.10819, -0.0049, 0.094) and camera (+0.1476, -0.005, 0.1219), with camera pitch -0.12 rad. The translations follow the CAD arrangement; optical-plane height and viewing pitch still need physical verification. Set the same measured laser mount in bringup and SLAM, and set camera_x/camera_y in the mission parameters. Firmware axle spacing is now 165 mm (HALF_WHEELBASE=0.0825); verify actual wheel radius, separation and encoder signs before enabling hardware motion.

## Legacy micro-ROS ESP32-S3 firmware

`board_config.h` now uses the course PDF p.14 pin assignment: M1 A/B 4/5, encoders 6/7; M2 15/16, 47/48; M3 9/10, 11/12; M4 13/14, 1/2; S1 servo 8; battery 3. Motor connectors are mapped M1-M4 to FL/FR/RL/RR as an explicit wiring assumption. Set motor and encoder signs with wheels raised. The H bridge uses two PWM inputs per motor. MCPWM drives the servo without exhausting or sharing the eight S3 LEDC motor channels.

The pinned PlatformIO environment (`espressif32@6.9.0`, ESP32-S3, Jazzy micro_ros_platformio at commit cfee17faffaa532363b7151dd13af6a85c69d3c1) cross-compiles the micro-ROS library for the actual S3 toolchain. Build with `cd esp32_microros && pio run -e esp32s3`; flash only after selecting the actual serial device and calibration. This avoids using an ESP32-only precompiled Arduino library on an S3. Firmware targets Arduino-ESP32 **2.0.17** APIs, not Arduino core 3.x LEDC APIs. Use the committed PlatformIO environment; do not substitute a generic ESP32 precompiled Arduino library or Arduino core 3.x. `HARDWARE_CALIBRATED=false` disables motion by default; enable after calibration. Firmware now has PI wheel-speed control, a 300 ms command watchdog, disconnect stop/restart, epoch time synchronization, persistent executor timer storage and allocated ROS strings.

MG996 is an open-loop hobby servo. Without optional endpoint switches, `/lifter_state` is a timed command acknowledgement only; `/lifter_feedback_verified` stays false. With `USE_LIFT_LIMIT_SWITCHES=true`, GPIO35/36 active-low switches confirm down/up endpoints. The course hardware profile uses `require_verified_lift=false` and accepts the bounded firmware acknowledgement because the supplied MG996 has no measured-position output. This does not verify physical support. If endpoint switches are installed, set `require_verified_lift=true`; then a timed acknowledgement alone is insufficient. Neither option measures rack weight or proves successful mechanical support. Gazebo feedback is measured joint position. Test unloaded lift travel and rack clearance on hardware; do not claim the cloud simulation validates real lifting or motor wiring.

## Evidence

Use `python3 scripts/validate_sim.py --mode native --record --self-filter-profile /workspace/maps/sim_body.self_filter.yaml --output /workspace/evidence/NEW_NAME` for an isolated complete trial with actual camera video. Install `ffmpeg` first; it is already installed in the server Jazzy environment. `mission.mp4` is H.264, 1280x720, 10 fps at 1x ROS simulation time. The recorder starts before the simulator and retains the ending after the independent result. `recording.json` reports frame timestamps, gaps and START/DONE coverage. Missing camera intervals repeat the last received frame without shortening the simulation timeline. Overall validation fails if recording coverage or encoding fails.

`~/mission_result.json` is the controller's event trace. `~/physical_result.json` independently checks final rack corner coordinates, detached/floor state, all QR confirmations (including exactly one END after all deliveries), wall-envelope crossings, transport ground clearance and elapsed simulation time. Captured camera QR images and logs are in `~/qr_captures`. A pass requires all four racks delivered, no wall contact/floor dragging, required QR confirmations and <=180 seconds. Server unit/regression tests are `python3 -m pytest -q tests`.

Hardware acceptance additionally needs actual camera frames, wheel/lift calibration, mapping, and the native self-occluded scan on the physical field. No claim of zero bugs or completed hardware acceptance is made from unit tests.

## Source material and configuration boundaries

Task facts were extracted from the four local course PDFs: project brief (180 s, four QR-confirmed deliveries, no floor dragging), game-field drawing (3.020 x 2.000 m and 232.5 mm rack height), hardware materials (ESP32-S3 motor/encoder GPIO table, p.14), and sample QR appendix. The subsequently approved STEP assembly supersedes earlier illustrative lift-mechanism assumptions. Rack plate thickness, load mass, camera and lidar transforms are configurable simulation assumptions, not measured CAD or motor/servo performance claims.

For mapping and testing, command `/cmd_vel_teleop`, never publish directly to `/cmd_vel`. Lateral motion is enabled by default. `allow_lateral_motion:=false` on bringup and mission disables it if needed; use matching values on both launches. Native mode retains body blind spots and therefore uses map sweeps for autonomous lateral/backward motion and in-place turns.

The mission uses `navigate_position.xml` for coarse navigation and closes final heading with odometry. Standalone Nav2 uses `navigate_safe.xml` and the normal pose goal checker. Camera observations used for docking must be newer than the completed stop/settle interval.

START is configured on the upper-left pillar of the starting area at (0.57, 1.37) m, facing the robot at (0.26, 1.06) m. Its face yaw is -135 degrees in the retained field coordinate frame, i.e. about 45 degrees toward the lower-right robot in the course drawing. These are editable placement assumptions, not surveyed coordinates. START and END label sizes have separate scanner parameters (`start_tag_size_m`, `end_tag_size_m`); rack labels use `tag_size_m`.

![Configured START geometry, shown with world +x upward and +y leftward](validation/corrected_layout.png)

The figure shows the configured test scenario; existing rack coordinates are editable test positions, not a survey of the course sketch. The simulation overview video rotates this field orientation by 90 degrees for its landscape layout.

The pickup scheduler considers all remaining rack orders, rejecting approach/docking corridors occupied by another rack before comparing empty travel distance. It replans after each delivery using the current localized pose. This avoids the former nearest-rack trap where rack D blocks the approach to B. Nav2 still plans the intervening collision-free route; geometric scheduling does not replace navigation.

With `direct_drop_navigation=true` (default), native missions navigate directly to each drop slot using the prebuilt map and AMCL. The old common END staging waypoint is not visited on a healthy delivery. Before transport to the slot and again before release, the mission requires live TF/odometry/laser data and checks AMCL age (`drop_max_amcl_age_s=1.0`), largest positional standard deviation including x/y correlation (`drop_max_xy_sigma_m=0.03`), and heading standard deviation (`drop_max_yaw_sigma_rad=0.08`). A stale stationary estimate requests a fresh laser update through AMCL's `request_nomotion_update` service; missing fresh data stops the mission. Covariance is an estimated uncertainty, not a measured-error guarantee or proof against confidently wrong localization.

When uncertainty exceeds the thresholds and `use_drop_wall_localization=true`, the robot visits the surveyed wall waypoint, corrects localization, and resumes the slot goal. Recovery is bounded to once per delivery and release requires the confidence gate to pass again; unresolved uncertainty stops the mission with the load held. The supplied simulation enables this fallback. A robust front-lidar line fit supplies wall-normal distance and heading, while AMCL supplies position along the wall. The surveyed plane is `n·p=drop_wall_offset`, with `n=(cos(end_wall_normal_yaw), sin(end_wall_normal_yaw))`. It rejects a position correction over 0.25 m or a heading discrepancy over 0.35 rad. On hardware the wall fallback defaults off until the wall and map frame have been surveyed. Adjust confidence thresholds to measured drop clearances and real localization errors. Setting `direct_drop_navigation=false` reproduces the historical staging workflow; the retired front120 mode also retains it. Camera rack alignment still acts just before entering each rack; camera intrinsics/distortion calibration supplies its bearing and distance scale.

`python3 scripts/validate_mapping.py --output /absolute/new/mapping` checks full rotations and 0.18 m translation, automatic self-return calibration, map/profile bundle saving, and lifecycle map reload. This is a pipeline smoke test, not a complete field survey. Move around the entire empty field before using a real SLAM map for the mission.

Camera bringup uses the upstream executable `camera_node`. Copy `jar_bringup/config/camera.yaml`, set `camera_info_url` to the measured calibration file URL, and pass `camera_params_file:=/absolute/path/camera.yaml`. Build the Raspberry Pi fork of libcamera plus camera_ros together, following [upstream instructions](https://github.com/christianrauch/camera_ros#build-instructions); Module 3 support needs that fork. The hardware driver needs a Pi with the actual camera connected; cloud compilation does not test it.

The END viewing / wall-recovery waypoint is set back at x=2.50 m in the supplied scenario. Native direct delivery uses Nav2's occupied-rack layer and loaded footprint to plan around already placed racks, with the supervisor's full swept-footprint map check retained. The common waypoint is only used for uncertain-localization recovery and the single final END scan. The legacy front120 workflow retains its explicit center-aisle waypoints.


The supplied two-row END placement layout assumes field edges aligned with the map x/y axes. Align the saved map frame to the rectangular field before surveying its coordinates; arbitrary rotated drop layouts require corresponding waypoint geometry.

The final two configured drop slots are now `(2.37, 1.45, pi)` followed by `(2.37, 0.55, pi)`, placing C and B on their nearby sides in the supplied scenario. The first two outer slots remain unchanged. Pickup scheduling evaluates both empty travel to the rack approach and loaded travel from the rack to its assigned slot, including estimated initial/final heading changes. `schedule_turn_cost_m_per_rad=0.35` converts angular travel into equivalent metres using the native 0.28 m/s / 0.8 rad/s speed ratio; tune it for different vehicle speeds. Costs are geometric scheduling estimates, not guaranteed shortest Nav2 paths or actual travel times. The scheduler continues to reject orders whose docking corridors intersect uncollected or delivered racks and replans from the current AMCL pose and heading after each delivery.

QR metric geometry uses CameraInfo K and D: detected corners are undistorted before bearing/range estimation, while saved evidence remains the original camera image with annotations. The supported calibrated distortion models are `plumb_bob` and `rational_polynomial`; unsupported nonzero models stop metric observations instead of silently producing wrong distances. The sparse correction follows [OpenCV undistortPoints](https://docs.opencv.org/4.x/d9/d0c/group__calib3d.html).

If a required rack QR cannot be confirmed while stationary, native view performs a bounded search at -0.03 then +0.03 rad relative to the rack heading, using `qr_search_timeout_s` for each view. After a visual alignment move, reacquisition also uses this short timeout before searching. The small dither remains inside the existing 0.05-rad docking heading gate; the retired front120 branch retains its wider +/-0.25-rad search. Search never accepts a missing/stale QR, a wrong rack code, or an out-of-bounds metric pose. `QR_SEARCH` events identify retries in the mission report.

For physical startup, keep START outside the camera view until mission initialization reaches `WAIT_START`, then present the START code. This keeps setup time separate from the actual first game-code observation. The simulation launches scanner and mission together and counts the first fresh START observation, including remaining startup time.

The current approved-STEP `cad_mapping05` calibration learned 11 one-degree range gates (79–82, 159–160, 198 and 279–282 degrees), specific to that simulated optical mount and body geometry. Earlier run-02 masks belonged to the previous model and must not be copied into current hardware. Filtering returns cannot reconstruct space behind an occluder. Relearn on the actual chassis; if remaining visibility is inadequate, revise the sensor installation or sensing coverage.
