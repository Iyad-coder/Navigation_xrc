"""Whole Nav2 demo in one command. Run it from the repository root:

    ros2 launch launch/nav2.launch.py

Starts, in order of the data flow:
  Gazebo and the ROS-Gazebo bridge
  covariance_relay.py + the robot_localization EKF   -> odometry, my_robot/odom -> my_robot/chassis
  slam_toolbox                                       -> /map, map -> my_robot/odom
  Nav2 (planner, controller, behaviours, bt_navigator)
  panel_goal.py                                      -> finds the panel, sends Nav2 the goal

Arguments:
  headless:=false   open the Gazebo window (default: server only)
  rviz:=true        open RViz with the Nav2 view
  scan_frame:=...   frame_id of the /scan messages, if Gazebo names it differently.
                    Check with:  ros2 topic echo /scan --field header.frame_id --once
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, GroupAction,
                            IncludeLaunchDescription)
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetParameter

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
WORLD = os.path.join(ROOT, 'worlds', 'target_world.sdf')
EKF_PARAMS = os.path.join(ROOT, 'config', 'ekf.yaml')
NAV2_PARAMS = os.path.join(ROOT, 'config', 'nav2_params.yaml')
SLAM_PARAMS = os.path.join(ROOT, 'config', 'slam_toolbox.yaml')

CMD_VEL = '/model/my_robot/cmd_vel'
NAV2_NODES = ['controller_server', 'planner_server', 'behavior_server', 'bt_navigator']


def script(name):
    """One of the repository's Python nodes, on the simulation clock."""
    return ExecuteProcess(
        cmd=['python3', os.path.join(ROOT, name), '--ros-args', '-p', 'use_sim_time:=true'],
        cwd=ROOT, output='screen')


def generate_launch_description():
    headless = LaunchConfiguration('headless')
    scan_frame = LaunchConfiguration('scan_frame')

    gazebo_server = ExecuteProcess(cmd=['gz', 'sim', '-s', '-r', WORLD], output='screen',
                                   condition=IfCondition(headless))
    gazebo_window = ExecuteProcess(cmd=['gz', 'sim', '-r', WORLD], output='screen',
                                   condition=UnlessCondition(headless))

    bridge = Node(
        package='ros_gz_bridge', executable='parameter_bridge', output='screen',
        arguments=[
            '/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
            '/imu@sensor_msgs/msg/Imu[gz.msgs.IMU',
            '/camera/image@sensor_msgs/msg/Image[gz.msgs.Image',
            CMD_VEL + '@geometry_msgs/msg/Twist]gz.msgs.Twist',
            '/model/my_robot/odometry@nav_msgs/msg/Odometry[gz.msgs.Odometry',
        ])

    # The LiDAR sits 7 cm above the chassis centre. Nav2 and slam_toolbox need this
    # transform to place the scan points; the EKF only publishes odom -> chassis.
    lidar_tf = Node(
        package='tf2_ros', executable='static_transform_publisher', output='screen',
        arguments=['--x', '0', '--y', '0', '--z', '0.07',
                   '--frame-id', 'my_robot/chassis', '--child-frame-id', scan_frame])

    ekf = Node(package='robot_localization', executable='ekf_node', name='ekf_filter_node',
               output='screen', parameters=[EKF_PARAMS])

    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('slam_toolbox'), 'launch', 'online_async_launch.py')),
        launch_arguments={'slam_params_file': SLAM_PARAMS, 'use_sim_time': 'true'}.items())

    nav2 = [
        Node(package='nav2_controller', executable='controller_server', output='screen',
             parameters=[NAV2_PARAMS],
             remappings=[('cmd_vel', CMD_VEL), ('odom', '/odometry/filtered')]),
        Node(package='nav2_planner', executable='planner_server', name='planner_server',
             output='screen', parameters=[NAV2_PARAMS]),
        Node(package='nav2_behaviors', executable='behavior_server', name='behavior_server',
             output='screen', parameters=[NAV2_PARAMS], remappings=[('cmd_vel', CMD_VEL)]),
        Node(package='nav2_bt_navigator', executable='bt_navigator', name='bt_navigator',
             output='screen', parameters=[NAV2_PARAMS]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_navigation', output='screen',
             parameters=[{'autostart': True, 'node_names': NAV2_NODES}]),
    ]

    rviz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('nav2_bringup'), 'launch', 'rviz_launch.py')),
        launch_arguments={'use_sim_time': 'true'}.items(),
        condition=IfCondition(LaunchConfiguration('rviz')))

    return LaunchDescription([
        DeclareLaunchArgument('headless', default_value='true',
                              description='Run Gazebo without its window'),
        DeclareLaunchArgument('rviz', default_value='false', description='Open RViz'),
        DeclareLaunchArgument('scan_frame', default_value='my_robot/lidar_link/lidar',
                              description='frame_id of the /scan messages'),
        gazebo_server,
        gazebo_window,
        GroupAction([
            SetParameter(name='use_sim_time', value=True),
            bridge, lidar_tf, ekf, slam, *nav2, rviz,
        ]),
        script('covariance_relay.py'),
        script('panel_goal.py'),
    ])
