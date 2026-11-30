# Simulation map (maps/sim_field.yaml + sim_field.pgm)

This directory holds the map of the simulated game field, used by
`sim_navigation.launch.py` and `sim_mission.launch.py` (map_server/AMCL).
`generate_field` creates a deterministic wall-only map so navigation works
out of the box; movable racks remain live lidar obstacles.

To validate SLAM or replace the deterministic map with a mapped version:

```bash
ros2 launch jar_gazebo sim_slam.launch.py
# in another terminal: drive the robot around the whole field
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/cmd_vel
# wait until the map looks complete in RViz, then save it here:
ros2 run nav2_map_server map_saver_cli -f <ros2_ws>/src/jar_gazebo/maps/sim_field --ros-args -p use_sim_time:=true
```

This overwrites `sim_field.yaml` and `sim_field.pgm`. Check that the map shows
the four walls before using it for navigation.

Tip: `map_saver_cli` subscribes to the map in the "map" frame. If it does
not terminate, keep the robot still and make sure slam_toolbox is running
with `mode: mapping` (the default in `slam_toolbox_params_sim.yaml`).
