#!/usr/bin/env python3

import os
import launch
from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
from webots_ros2_driver.webots_launcher import WebotsLauncher
from webots_ros2_driver.webots_controller import WebotsController


def generate_launch_description():
    package_dir = get_package_share_directory('amphi_plain_sim')
    robot_description_path = os.path.join(package_dir, 'resource', 'robot.urdf')
    slam_config_file = os.path.join(package_dir, 'config', 'mapper_params.yaml')

    webots = WebotsLauncher(
        world=os.path.join(package_dir, 'worlds', 'plain_world.wbt')
    )

    my_robot_driver = WebotsController(
        robot_name='screw_vehicle',
        parameters=[
            {'robot_description': robot_description_path},
        ]
    )

    robot_state_publisher = Node(
	package='robot_state_publisher',
	executable='robot_state_publisher',
	output='screen',
	parameters=[{'robot_description': open(robot_description_path, 'r').read()}]
    )

    slam_toolbox_node = Node(
        package='slam_toolbox',
        executable='async_slam_toolbox_node',
        name='slam_toolbox',
        output='screen',
        parameters=[slam_config_file],
        remappings=[
            ('/scan', '/robot/lidar')  # Remaps Webots lidar to standard SLAM input
        ]
    )

    return LaunchDescription([
        webots,
        my_robot_driver,
	robot_state_publisher,
	slam_toolbox_node,
        launch.actions.RegisterEventHandler(
            event_handler=launch.event_handlers.OnProcessExit(
                target_action=webots,
                on_exit=[launch.actions.EmitEvent(event=launch.events.Shutdown())],
            )
        )
    ])
