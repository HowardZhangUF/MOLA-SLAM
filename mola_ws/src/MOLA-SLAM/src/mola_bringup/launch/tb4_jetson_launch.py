#!/usr/bin/env python3
"""
TurtleBot 4 + Jetson bringup: all computing runs on the Jetson, and only
cmd_vel (plus the TF it needs) crosses the Ethernet cable to the Raspberry Pi.

  Livox MID-360 --eno1--> Jetson: livox driver -> filterpass -> MOLA (map->odom)
                                                                   |
                          mrpt_reactivenav2d (goal: /goal_pose) ---+--> /raph/cmd_vel
                                                                          | eth 192.168.185.x
                                                                          v
                                                       Pi (create3_repub) -> Create 3 base

TF: the TurtleBot publishes odom->base_link / odom->base_footprint and its
URDF on /raph/tf and /raph/tf_static. Every Jetson node here is remapped onto
those topics, so the whole system shares one TF tree. MOLA adds map->odom.

Before running:  source ~/MOLA-SLAM/tb4_jetson_env.sh
Mapping:         ros2 launch mola_bringup tb4_jetson_launch.py mode:=slam
Localization:    ros2 launch mola_bringup tb4_jetson_launch.py mode:=localize \
                   mm_map:=/home/aprilab/MOLA-SLAM/mola_ws/map/lab.mm \
                   sm_map:=/home/aprilab/MOLA-SLAM/mola_ws/map/lab.simplemap
Goal:            RViz "2D Goal Pose" (topic /goal_pose, fixed frame 'map')
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, GroupAction,
                            IncludeLaunchDescription, SetEnvironmentVariable)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node, SetRemap

NS = 'raph'  # TurtleBot 4 ROBOT_NAMESPACE (see /etc/turtlebot4/setup.bash on the Pi)


def tf_remaps():
    return [SetRemap('/tf', f'/{NS}/tf'),
            SetRemap('/tf_static', f'/{NS}/tf_static')]


def generate_launch_description():
    mode = LaunchConfiguration('mode')
    is_slam = PythonExpression(["'", mode, "' == 'slam'"])
    is_loc = PythonExpression(["'", mode, "' == 'localize'"])

    args = [
        DeclareLaunchArgument('mode', default_value='localize',
                              description="'slam' (build a map) or 'localize'"),
        DeclareLaunchArgument('mm_map', default_value='""'),
        DeclareLaunchArgument('sm_map', default_value='""'),
        DeclareLaunchArgument('start_livox', default_value='true'),
        DeclareLaunchArgument('use_nav', default_value='true'),
        DeclareLaunchArgument('use_pose_gui', default_value='true',
                              description='Repo GUI for initial pose / trajectory'),
        DeclareLaunchArgument('use_rviz', default_value='false'),
        DeclareLaunchArgument('use_mola_gui', default_value='false'),
        # The GTSAM smoother (true) overloads the 8 GB Orin: scans pile up, then it
        # crashes with 'IndeterminantLinearSystem'. The simple estimator is enough here.
        DeclareLaunchArgument('use_state_estimator', default_value='false'),
        # Livox mount on the robot: base_link -> livox_frame. MEASURE THESE.
        DeclareLaunchArgument('lidar_x', default_value='0.0'),
        DeclareLaunchArgument('lidar_y', default_value='0.0'),
        DeclareLaunchArgument('lidar_z', default_value='0.30'),
        DeclareLaunchArgument('lidar_yaw', default_value='0.0'),
    ]

    # 1) Livox MID-360 driver. It must publish PointCloud2 (xfer_format 0),
    #    because the msg_MID360 launch publishes the custom format, which MOLA can't read.
    livox_cfg = os.path.join(get_package_share_directory('livox_ros_driver2'),
                             'config', 'MID360_config.json')
    livox = Node(
        package='livox_ros_driver2', executable='livox_ros_driver2_node',
        name='livox_lidar_publisher', output='screen',
        condition=IfCondition(LaunchConfiguration('start_livox')),
        parameters=[{'xfer_format': 0, 'multi_topic': 0, 'data_src': 0,
                     'publish_freq': 10.0, 'output_data_type': 0,
                     'frame_id': 'livox_frame', 'user_config_path': livox_cfg,
                     'cmdline_input_bd_code': 'livox0000000001'}])

    # 2) base_link -> livox_frame, on the robot's /raph/tf_static
    lidar_tf = Node(
        package='tf2_ros', executable='static_transform_publisher',
        name='livox_static_tf',
        arguments=['--x', LaunchConfiguration('lidar_x'),
                   '--y', LaunchConfiguration('lidar_y'),
                   '--z', LaunchConfiguration('lidar_z'),
                   '--yaw', LaunchConfiguration('lidar_yaw'),
                   '--frame-id', 'base_link', '--child-frame-id', 'livox_frame'],
        remappings=[('/tf', f'/{NS}/tf'), ('/tf_static', f'/{NS}/tf_static')])

    # 3) Point cloud pre-filter from the repo (/livox/lidar -> /livox/lidar_filtered)
    filterpass = Node(package='mola_bringup', executable='filterpass.py',
                      name='filterpass', output='screen')

    # 4) MOLA
    mola_dir = os.path.join(get_package_share_directory('mola_lidar_odometry'),
                            'ros2-launchs')
    common = {
        'lidar_topic_name': '/livox/lidar_filtered',
        'imu_topic_name': '/livox/imu',       # the repo's bringup uses '/imu', which is wrong for Livox
        'use_rviz': LaunchConfiguration('use_rviz'),
        'use_mola_gui': LaunchConfiguration('use_mola_gui'),
        'forward_ros_tf_odom_to_mola': 'true',             # fuse Create 3 wheel odometry
        'publish_localization_following_rep105': 'true',   # MOLA publishes map->odom only
        'enforce_planar_motion': 'true',
        'use_state_estimator': LaunchConfiguration('use_state_estimator'),
    }
    mola = GroupAction(tf_remaps() + [
        # The TurtleBot already owns base_footprint (odom->base_footprint), so MOLA's
        # static base_link->footprint TF gets an unused leaf name. (An empty value
        # would disable it, but MOLA's YAML parser crashes on empty scalars.)
        SetEnvironmentVariable('MOLA_TF_FOOTPRINT_LINK', 'mola_base_footprint'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(mola_dir, 'ros2-lidar-odometry-katana.launch.py')),
            condition=IfCondition(is_slam),
            launch_arguments={**common,
                              'start_mapping_enabled': 'true',
                              'start_active': 'true',
                              'generate_simplemap': 'true'}.items()),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(mola_dir, 'ros2-lidar-odometry-localize-katana.launch.py')),
            condition=IfCondition(is_loc),
            # NB: the repo's own launch passes 'enable_mapping', which this file
            # doesn't declare, so mapping stayed ON. The real argument is below.
            launch_arguments={**common,
                              'start_mapping_enabled': 'false',
                              'start_active': 'false',   # activated by the pose GUI
                              'mola_initial_map_mm_file': LaunchConfiguration('mm_map'),
                              'mola_initial_map_sm_file': LaunchConfiguration('sm_map'),
                              }.items()),
    ])

    pose_gui = Node(package='mola_bringup', executable='plot_lidar_trajectory.py',
                    name='plot_lidar_trajectory', output='screen',
                    condition=IfCondition(LaunchConfiguration('use_pose_gui')))

    # 5) Reactive navigator: Jetson computes, cmd_vel goes to the Pi.
    rnav = GroupAction(
        condition=IfCondition(LaunchConfiguration('use_nav')),
        actions=tf_remaps() + [
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(
                    get_package_share_directory('mrpt_reactivenav2d'),
                    'launch', 'rnav.launch.py')),
                launch_arguments={
                    'rnav_cfg_file': os.path.join(
                        get_package_share_directory('mola_bringup'),
                        'config', 'reactive2d_turtlebot4.ini'),
                    'topic_obstacles': '/livox/lidar_filtered',
                    'topic_reactive_nav_goal': '/goal_pose',
                    'frameid_reference': 'map',
                    'frameid_robot': 'base_link',
                    'topic_cmd_vel': f'/{NS}/cmd_vel',
                }.items()),
        ])

    return LaunchDescription(args + [livox, lidar_tf, filterpass, mola,
                                     pose_gui, rnav])
