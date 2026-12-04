# Source this in EVERY Jetson terminal that runs ROS 2 for the TurtleBot 4:
#   source ~/MOLA-SLAM/tb4_jetson_env.sh
# Every Jetson node (Livox driver, MOLA, navigation) must share this setup,
# or the nodes will not discover each other.

source /opt/ros/humble/setup.bash
[ -f "$HOME/livox/ws/install/setup.bash" ] && source "$HOME/livox/ws/install/setup.bash"
export LD_LIBRARY_PATH="$HOME/livox/sdk_install/lib:$LD_LIBRARY_PATH"   # Livox SDK2 shared lib
[ -f "$HOME/MOLA-SLAM/mola_ws/install/setup.bash" ] && source "$HOME/MOLA-SLAM/mola_ws/install/setup.bash"

# Must match /etc/turtlebot4/setup.bash on the Pi
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export ROS_DOMAIN_ID=0
unset ROS_LOCALHOST_ONLY
unset FASTRTPS_DEFAULT_PROFILES_FILE

# The Pi runs the Fast DDS discovery server (id 1, port 11811).
# The leading ';' puts it in slot 1, which must match the server's "-i 1".
export ROS_DISCOVERY_SERVER=";192.168.185.3:11811;"

# Lets `ros2 topic list` etc. on the Jetson see the whole graph.
# (Nodes work either way; this only affects CLI/rviz introspection.)
export ROS_SUPER_CLIENT=True

alias tb4_restart_daemon='ros2 daemon stop; ros2 daemon start'
