#!/bin/bash
# Record one evaluation run inside the krit-simdata container.
# usage: run_record.sh <scenario> <route_yaml> <max_record_s> <out_bag_dir>
# Starts the simulator (rendering on the RTX 4060 through PRIME offload, see
# tracks/sim-data.md), the controller, then the recorder, then the route; stops the
# recorder when the route reports completion or after <max_record_s>.
# (no set -u: ROS setup scripts read unset variables)
SCN=$1; ROUTE=$2; MAXS=$3; OUT=$4
LOG=${OUT}_logs
mkdir -p $LOG
# Start clean: a controller left from an earlier run keeps publishing thrust and fights
# the new one (the 01:16 run circled at its start point because of that).
pkill -9 -f "/opt/ros/humble/bin/|/opt/ros/humble/lib/|/install/lib/|ros2cli.daemon"   # ROS nodes only, not other docker exec sessions
source /opt/ros/humble/setup.bash
source /workspace/install/setup.bash
source /workspace/.wt/sim-data/install/setup.bash
export LD_LIBRARY_PATH=/out/stonefish_core_install/lib:/opt/stonefish/lib:$LD_LIBRARY_PATH
echo "ROS_DOMAIN_ID=$ROS_DOMAIN_ID PRIME=$__NV_PRIME_RENDER_OFFLOAD/$__NV_PRIME_RENDER_OFFLOAD_PROVIDER" > $LOG/env.txt

setsid ros2 launch stonefish_ros2 vehicle.launch.py scenario:=$SCN enable_base_link_frd:=true window_res_y:=600 > $LOG/sim.log 2>&1 &
for i in $(seq 90); do
  ros2 topic list --no-daemon 2>/dev/null | grep -q /bluerov2/stereo/right/camera_info && break; sleep 1
done
echo "$(date +%T) sim topics up after ${i}s" | tee -a $LOG/steps.txt
TOPICS="/bluerov2/stereo/left/image_color /bluerov2/stereo/left/camera_info
 /bluerov2/stereo/right/image_color /bluerov2/stereo/right/camera_info
 /bluerov2/fls/image /bluerov2/fls/segmentation
 /bluerov2/imu /bluerov2/dvl /bluerov2/altitude /bluerov2/pressure /bluerov2/INS
 /bluerov2/odometry /tf /tf_static /bluerov2/cmd_pose /bluerov2/control_mode"
setsid ros2 bag record -s sqlite3 -o $OUT $TOPICS > $LOG/record.log 2>&1 &
T0=$(date +%s)
echo "$(date +%T) recorder started" | tee -a $LOG/steps.txt
sleep 2
# controller and route together: without a route the controller does not hold depth and
# the vehicle drifts up (smoke run 01:11); the route's first point is the spawn point.
setsid ros2 launch stonefish_control control.launch.py vehicle_name:=bluerov2 use_sim_time:=false > $LOG/control.log 2>&1 &
sleep 1
setsid ros2 launch stonefish_trajectory_manager path.launch.py waypoint_file:=$ROUTE vehicle_name:=bluerov2 use_sim_time:=false rviz:=false > $LOG/path.log 2>&1 &
echo "$(date +%T) route started: $ROUTE" | tee -a $LOG/steps.txt
while true; do
  if grep -q "Path complete" $LOG/path.log; then echo "$(date +%T) route complete" | tee -a $LOG/steps.txt; sleep 4; break; fi
  if [ $(( $(date +%s) - T0 )) -ge $MAXS ]; then echo "$(date +%T) time limit ${MAXS}s reached" | tee -a $LOG/steps.txt; break; fi
  sleep 2
done
pkill -INT -f "ros2 bag record"
for i in $(seq 60); do pgrep -f "ros2 bag record" > /dev/null || break; sleep 1; done
echo "$(date +%T) recorder stopped (waited ${i}s), recorded $(( $(date +%s) - T0 ))s" | tee -a $LOG/steps.txt
pkill -INT -f "ros2 launch stonefish_trajectory_manager"; pkill -INT -f "ros2 launch stonefish_control"; pkill -INT -f "ros2 launch stonefish_ros2"
sleep 8
# every node of this run, including the children the launch files spawned
pkill -9 -f "/opt/ros/humble/bin/|/opt/ros/humble/lib/|/install/lib/|ros2cli.daemon"   # ROS nodes only, not other docker exec sessions
sleep 1
echo "left: $(ps -eo stat=,pid= | grep -v -E '^Z' | wc -l) processes (incl. pid 1 and this script)" | tee -a $LOG/steps.txt
chown -R 1000:1000 $OUT $LOG
