#!/bin/bash
# Starts the linorobot2 navigation stack for a run on Brio: what
# `ros2 launch linorobot2_navigation slam.launch.py sim:=true` runs beside Gazebo,
# minus Gazebo, its bridge and the EKF (Brio publishes /clock, /odom, /scan and
# odom -> base_footprint). Processes start one after another, Nav2 composed in
# one container, as Brio's setup guide asks.
source /opt/ros/${ROS_DISTRO:-jazzy}/setup.bash
source ${WORKSPACE:-/home/ros/linorobot2_ws}/install/setup.bash
export LINOROBOT2_BASE=${LINOROBOT2_BASE:-2wd}
HERE="$(cd "$(dirname "$0")" && pwd)"
NAV_SHARE=$(ros2 pkg prefix linorobot2_navigation)/share/linorobot2_navigation

# Nav2 parameters: linorobot2's own layers + brio/nav2_brio.yaml
PARAMS=/tmp/nav2_merged.yaml
python3 - "$NAV_SHARE/config" "$HERE/nav2_brio.yaml" "$PARAMS" <<'PY'
import os, sys, yaml
from linorobot2_navigation.nav2_params import nav2_param_files, merge_nav2_params
files = nav2_param_files(sys.argv[1], distro=os.environ.get('ROS_DISTRO', 'jazzy'), robot_params=sys.argv[2])
yaml.safe_dump(merge_nav2_params(files), open(sys.argv[3], 'w'), sort_keys=False)
print('nav2 params merged from', files, flush=True)
PY
# slam_toolbox: linorobot2's slam.yaml, the map published every second (a new map per test)
SLAM=/tmp/slam_brio.yaml
sed -e 's/map_update_interval: .*/map_update_interval: 1.0/' -e 's/debug_logging: true/debug_logging: false/' \
  "$NAV_SHARE/config/slam.yaml" > "$SLAM"

echo "[brio/start.sh] robot_state_publisher"
ros2 launch linorobot2_description description.launch.py use_sim_time:=true publish_joints:=false &
sleep 3
ros2 run joint_state_publisher joint_state_publisher --ros-args -p use_sim_time:=true &
sleep 2
echo "[brio/start.sh] nav2 container"
ros2 run rclcpp_components component_container_isolated --ros-args -r __node:=nav2_container \
  --params-file "$PARAMS" -p use_sim_time:=true -p autostart:=true &
sleep 4
echo "[brio/start.sh] slam_toolbox"
( while true; do
    ros2 launch slam_toolbox online_async_launch.py use_sim_time:=true slam_params_file:="$SLAM"
    echo "[brio/start.sh] slam_toolbox ended, starting it again"; sleep 0.5
  done ) &
sleep 4
echo "[brio/start.sh] nav2"
ros2 launch nav2_bringup navigation_launch.py use_sim_time:=true params_file:="$PARAMS" \
  use_composition:=True container_name:=nav2_container &
sleep 3
echo "[brio/start.sh] goal relay"
while true; do
  python3 "$HERE/goal_relay.py"
  echo "[brio/start.sh] goal relay ended, starting it again"; sleep 1
done
