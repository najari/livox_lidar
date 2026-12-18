#!/usr/bin/env bash
# Build Livox-SDK2, livox_ros_driver2 and FAST-LIO (ROS2 branch) in /home/nvidia/livox_ws.
# Run as root: the SDK is installed to /usr/local; the rest is built as user nvidia.
set -eo pipefail
U=nvidia
WS=/home/$U/livox_ws
as_user() { runuser -u "$U" -- bash -c "$1"; }

echo "== clone"
as_user "mkdir -p $WS/src && cd $WS
  [ -d Livox-SDK2 ] || git clone --depth 1 https://github.com/Livox-SDK/Livox-SDK2.git
  cd src
  [ -d livox_ros_driver2 ] || git clone --depth 1 https://github.com/Livox-SDK/livox_ros_driver2.git
  [ -d FAST_LIO ] || git clone --depth 1 --recursive -b ROS2 https://github.com/hku-mars/FAST_LIO.git
  cd FAST_LIO && git log -1 --format='FAST_LIO %h %cd' && cd ../livox_ros_driver2 && git log -1 --format='driver %h %cd'"

echo "== Livox-SDK2"
as_user "cd $WS/Livox-SDK2 && mkdir -p build && cd build && cmake .. -DCMAKE_BUILD_TYPE=Release > /dev/null && make -j8 2>&1 | tail -2"
(cd $WS/Livox-SDK2/build && make install 2>&1 | tail -1 && ldconfig)

echo "== rosdep"
[ -f /etc/ros/rosdep/sources.list.d/20-default.list ] || rosdep init
rosdep update --rosdistro humble 2>&1 | tail -1   # root runs the install below, so root needs the cache
# livox_ros_driver2 keeps a ROS 2 package.xml beside the ROS 1 one; its build.sh copies it in place.
as_user "cd $WS/src/livox_ros_driver2 && cp -f package_ROS2.xml package.xml && cp -rf launch_ROS2/ launch/"
source /opt/ros/humble/setup.bash
DEBIAN_FRONTEND=noninteractive rosdep install --from-paths $WS/src --ignore-src -y --rosdistro humble \
  --skip-keys "livox_ros_driver2" 2>&1 | tail -3

echo "== colcon build"
as_user "source /opt/ros/humble/setup.bash && cd $WS && \
  colcon build --paths src/* --cmake-args -DCMAKE_BUILD_TYPE=Release -DROS_EDITION=ROS2 -DDISTRO_ROS=humble \
    --event-handlers console_cohesion+ 2>&1 | grep -E 'Starting|Finished|Failed|error|Summary|packages' | head -40"
echo "done"
