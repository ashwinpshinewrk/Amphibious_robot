#!/usr/bin/env python3

import os

import launch
import lifecycle_msgs.msg
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import EmitEvent, RegisterEventHandler
from launch.events import matches_action
from launch_ros.actions import LifecycleNode, Node
from launch_ros.event_handlers import OnStateTransition
from launch_ros.events.lifecycle import ChangeState
from webots_ros2_driver.webots_controller import WebotsController
from webots_ros2_driver.webots_launcher import WebotsLauncher


def generate_launch_description():
    package_dir = get_package_share_directory('amphi_plain_sim')
    robot_description_path = os.path.join(package_dir, 'resource', 'robot.urdf')
    slam_config_file = os.path.join(package_dir, 'config', 'mapper_params.yaml')
    sim_time = {'use_sim_time': True}

    # ros2_supervisor=True spawns the Ros2Supervisor, which is what publishes /clock.
    # Without it, every node with use_sim_time:=true sits at time 0.
    webots = WebotsLauncher(
        world=os.path.join(package_dir, 'worlds', 'plain_world.wbt'),
        ros2_supervisor=True,
    )

    my_robot_driver = WebotsController(
        robot_name='screw_vehicle',
        parameters=[
            {'robot_description': robot_description_path},
            sim_time,
        ]
    )

    with open(robot_description_path, 'r') as f:
        robot_description = f.read()

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_description}, sim_time],
    )

    # slam_toolbox is a lifecycle node in Jazzy: it must be configured then activated.
    slam_toolbox_node = LifecycleNode(
        package='slam_toolbox',
        executable='async_slam_toolbox_node',
        name='slam_toolbox',
        namespace='',
        output='screen',
        parameters=[slam_config_file, sim_time],
    )

    configure_slam = EmitEvent(event=ChangeState(
        lifecycle_node_matcher=matches_action(slam_toolbox_node),
        transition_id=lifecycle_msgs.msg.Transition.TRANSITION_CONFIGURE,
    ))
    activate_slam = RegisterEventHandler(OnStateTransition(
        target_lifecycle_node=slam_toolbox_node,
        start_state='configuring',
        goal_state='inactive',
        entities=[EmitEvent(event=ChangeState(
            lifecycle_node_matcher=matches_action(slam_toolbox_node),
            transition_id=lifecycle_msgs.msg.Transition.TRANSITION_ACTIVATE,
        ))],
    ))

    return LaunchDescription([
        webots,
        webots._supervisor,
        my_robot_driver,
        robot_state_publisher,
        slam_toolbox_node,
        activate_slam,
        configure_slam,
        launch.actions.RegisterEventHandler(
            event_handler=launch.event_handlers.OnProcessExit(
                target_action=webots,
                on_exit=[launch.actions.EmitEvent(event=launch.events.Shutdown())],
            )
        ),
    ])
