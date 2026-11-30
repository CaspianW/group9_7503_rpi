# Maps

## Course prior (prepare_online.sh)

`course_prior.yaml` / `course_prior.pgm` is the existing deterministic course
geometry map copied from `jar_gazebo/maps/sim_field.pgm`: 3.02 x 2.00 m walls
and fixed QR stands, 0.02 m cells, origin (-0.2, -0.2). It is a drawing-based
prior, not a measured SLAM result. Unknown pixels remain unknown with the
0.196 free threshold. Movable racks are managed by the mission rack layer.

`prepare_online.sh` now starts this map with AMCL, without SLAM or exploration.
Hardware, motion supervisor and QR scanner must already be running. Keep the
robot at the configured `mission.yaml` start pose and heading; the field and
task coordinates must match. Local mission settings are preserved.
Wait for PREPARED, then run `bash begin_online.sh` in another terminal.
The existing fresh START QR requirement and 180-second timer remain intact.

After updating the source on the Pi, rebuild the installed resources:

```bash
cd ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-select jar_navigation jar_mission_control --symlink-install
```

This source change has not established real-Pi startup time or mission success.
The commands below describe the separate measured-map workflow.

Store the game-field map here (e.g. `game_field.yaml` + `game_field.pgm`).

The game field is about 300 cm x 200 cm with walls. The field contains a start
zone, a destination (END) zone and four fixed cargo-rack points, each marked
with a QR code.

## How to create the map

1. Start the robot base (ESP32 + micro-ROS agent):
   ```bash
   ros2 run micro_ros_agent micro_ros_agent serial --dev /dev/ttyUSB0 -b 115200
   ```
2. Start the MS200 lidar driver and SLAM:
   ```bash
   ros2 launch jar_navigation slam.launch.py
   ```
3. Drive the robot around the field manually (teleop or a joystick) until the
   map covers the whole field and the walls close into loops.
4. Save the map:
   ```bash
   ros2 run nav2_map_server map_saver_cli -f ~/ros2_ws/src/jar_navigation/maps/game_field
   ```

## Navigation

```bash
ros2 launch jar_navigation navigation.launch.py map:=maps/game_field.yaml
```

Set the initial pose in RViz with "2D Pose Estimate", then update the
`start_pose` / `end_pose` / rack coordinates in
`jar_mission_control/config/mission_params.yaml` using the map coordinates
(right-click in RViz shows them).
