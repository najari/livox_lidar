#!/usr/bin/env bash
# Run FAST-LIO (Mid-360 config) on an MCAP bag recorded by the viewer.
# Usage: run_fastlio.sh BAG.mcap [sim]   -> odometry CSV, summary and the saved map in $S/
#   sim: for the viewer's simulated lidar, whose IMU sits at the lidar origin. Uses a copy of
#        mid360.yaml with extrinsic_T = 0 and online extrinsic estimation off; with it on, a
#        still or gently moving sensor lets the IMU position wander while the lidar stays put.
S="$(cd "$(dirname "$0")" && pwd)"
BAG="$1"
CFG_ARGS="config_file:=mid360.yaml"
if [ "$2" = "sim" ]; then
  mkdir -p /tmp/fastlio_cfg
  sed -e 's/extrinsic_est_en:.*/extrinsic_est_en:  false/' \
      -e 's/extrinsic_T:.*/extrinsic_T: [ 0.0, 0.0, 0.0 ]/' \
      ~/livox_ws/install/fast_lio/share/fast_lio/config/mid360.yaml > /tmp/fastlio_cfg/mid360_sim.yaml
  grep -E "extrinsic_(est_en|T)" /tmp/fastlio_cfg/mid360_sim.yaml
  CFG_ARGS="config_path:=/tmp/fastlio_cfg config_file:=mid360_sim.yaml"
fi
source /opt/ros/humble/setup.bash
source ~/livox_ws/install/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
pkill -f _ros2_daemon 2>/dev/null
grep -n "DeclareLaunchArgument" -A1 ~/livox_ws/install/fast_lio/share/fast_lio/launch/mapping.launch.py | grep -oE "'[a-z_]+'" | tr '\n' ' '; echo
mkdir -p ~/livox_ws/src/FAST_LIO/PCD
rm -f ~/livox_ws/src/FAST_LIO/PCD/scans.pcd

cd /tmp && rm -f /tmp/test.pcd
ros2 launch fast_lio mapping.launch.py $CFG_ARGS rviz:=false > /tmp/fastlio.log 2>&1 &
LAUNCH=$!
sleep 5
python3 "$S/odom_log.py" "$S/fastlio_odom.csv" 6 > /tmp/odom_summary.txt 2>&1 &
ODOM=$!
sleep 1
echo "== play $BAG"
ros2 bag play -s mcap "$BAG" 2>&1 | grep -viE "press|keyboard" | tail -3
wait $ODOM
cat /tmp/odom_summary.txt
echo "== map_save"; timeout 20 ros2 service call /map_save std_srvs/srv/Trigger 2>&1 | tail -1
kill -INT $LAUNCH; sleep 8; pkill -INT -f fastlio_mapping; sleep 2
echo "== fast_lio log (last lines)"
grep -viE "^\s*$" /tmp/fastlio.log | tail -8
echo "== map"
ls -la /tmp/test.pcd ~/livox_ws/src/FAST_LIO/PCD/ 2>&1 | tail -4
cp -f /tmp/test.pcd "$S/fastlio_map.pcd" && head -c 400 /tmp/test.pcd | grep -aE "FIELDS|POINTS"
