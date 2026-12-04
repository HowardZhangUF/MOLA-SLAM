#!/bin/bash
# Build MOLA-SLAM on a Jetson (JetPack 6 / Ubuntu 22.04 / ROS 2 Humble, 8 GB RAM).
# Run:  bash ~/MOLA-SLAM/jetson_build.sh
set -e

echo "== 1. Missing apt packages (the rest of the README list is already installed)"
# Deliberately NOT installing libopencv-dev: JetPack ships NVIDIA's OpenCV 4.8
# as libopencv-dev, and the Ubuntu package would replace it.
sudo apt update
sudo apt install -y \
  libwxgtk3.0-gtk3-dev libwxgtk-media3.0-gtk3-dev libsuitesparse-dev \
  liboctomap-dev libpcap-dev libglfw3-dev libfreenect-dev libcli11-dev \
  ffmpeg freeglut3-dev

echo "== 2. Make sure no ros-humble-mrpt*/mola* apt packages clash with the source build"
dpkg -l | grep -E "ros-humble-(mrpt|mola|mp2p)" && {
  echo "Remove the packages above first (README: do not mix apt MRPT with source MRPT)"; exit 1; } || true

echo "== 3. Build (about 1.5-3 h on Orin; limited to 1 package x 3 jobs so 8 GB RAM doesn't run out)"
free -h
source /opt/ros/humble/setup.bash
cd ~/MOLA-SLAM/mola_ws
export MAKEFLAGS="-j3"
colcon build --symlink-install --parallel-workers 1 \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DGTSAM_USE_SYSTEM_EIGEN=ON \
               -DGTSAM_BUILD_TESTS=OFF -DGTSAM_BUILD_EXAMPLES_ALWAYS=OFF \
               -DBUILD_TESTING=OFF

echo "== Done. In every terminal:  source ~/MOLA-SLAM/tb4_jetson_env.sh"
