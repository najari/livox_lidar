#!/usr/bin/env bash
# ROS 2 Humble (ros-base) on Ubuntu 22.04, following docs.ros.org "Ubuntu (deb packages)".
set -euo pipefail
export DEBIAN_FRONTEND=noninteractive

echo "== locale"
apt-get update -q
apt-get install -y -q locales software-properties-common curl gnupg lsb-release
locale-gen en_US en_US.UTF-8
update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8

echo "== ROS 2 apt source"
add-apt-repository -y universe
curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o /usr/share/keyrings/ros-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu $(. /etc/os-release && echo "$UBUNTU_CODENAME") main" \
  > /etc/apt/sources.list.d/ros2.list
apt-get update -q

echo "== packages"
apt-get install -y -q ros-humble-ros-base ros-humble-rosbag2-storage-mcap ros-humble-pcl-ros ros-dev-tools

echo "== rosdep"
[ -f /etc/ros/rosdep/sources.list.d/20-default.list ] || rosdep init
echo "done"
