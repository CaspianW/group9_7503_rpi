#!/usr/bin/env bash
set -eo pipefail
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=${JAR_BLUE_ROS_DOMAIN_ID:-87}
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
exec ros2 service call /auto_v2/enter std_srvs/srv/Trigger '{}'
