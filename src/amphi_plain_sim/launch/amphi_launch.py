#!/usr/bin/env python3
"""Webots sim + slam_toolbox (live mapping) + Nav2 + RViz for the amphibious screw robot.

ros2 launch amphi_plain_sim amphi_launch.py            # everything
ros2 launch amphi_plain_sim amphi_launch.py rviz:=false  # if you run your own RViz
ros2 launch amphi_plain_sim amphi_launch.py nav:=false   # mapping only (teleop)
"""

import os

import launch
import lifecycle_msgs.msg
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, GroupAction,
                            RegisterEventHandler, TimerAction)
from launch.conditions import IfCondition
from launch.events import matches_action
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import LifecycleNode, Node, SetParameter
from launch_ros.event_handlers import OnStateTransition
from launch_ros.events.lifecycle import ChangeState
from webots_ros2_driver.webots_controller import WebotsController
from webots_ros2_driver.webots_launcher import WebotsLauncher


def generate_launch_description():
    package_dir = get_package_share_directory('amphi_plain_sim')
    robot_description_path = os.path.join(package_dir, 'resource', 'robot.urdf')
    slam_config_file = os.path.join(package_dir, 'config', 'mapper_params.yaml')
    nav_params_file = os.path.join(package_dir, 'config', 'nav2_params.yaml')
    rviz_config_file = os.path.join(package_dir, 'rviz', 'amphi_nav.rviz')
    sim_time = {'use_sim_time': True}

    use_rviz = LaunchConfiguration('rviz')
    use_nav = LaunchConfiguration('nav')

    # ---------------- Simulation ----------------
    # ros2_supervisor=True spawns the Ros2Supervisor, which publishes /clock.
    webots = WebotsLauncher(
        world=os.path.join(package_dir, 'worlds', 'plain_world.wbt'),
        ros2_supervisor=True,
    )

    my_robot_driver = WebotsController(
        robot_name='screw_vehicle',
        parameters=[{'robot_description': robot_description_path}, sim_time],
    )

    with open(robot_description_path, 'r') as f:
        robot_description = f.read()

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_description}, sim_time],
    )

    # ---------------- SLAM (lifecycle node in Jazzy) ----------------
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

    # ---------------- Nav2 ----------------
    # Command chain:  controller/behaviors -> /cmd_vel_nav -> velocity_smoother -> /cmd_vel -> Webots driver
    def nav2_node(package, executable, name, remappings=None):
        return Node(
            package=package,
            executable=executable,
            name=name,
            output='screen',
            parameters=[nav_params_file, sim_time],
            remappings=remappings or [],
        )

    nav2_nodes = [
        'controller_server',
        'smoother_server',
        'planner_server',
        'behavior_server',
        'velocity_smoother',
        'bt_navigator',
        'waypoint_follower',
    ]

    nav2_group = GroupAction(
        condition=IfCondition(use_nav),
        actions=[
            SetParameter('use_sim_time', True),
            nav2_node('nav2_controller', 'controller_server', 'controller_server',
                      [('cmd_vel', 'cmd_vel_nav')]),
            nav2_node('nav2_smoother', 'smoother_server', 'smoother_server'),
            nav2_node('nav2_planner', 'planner_server', 'planner_server'),
            nav2_node('nav2_behaviors', 'behavior_server', 'behavior_server',
                      [('cmd_vel', 'cmd_vel_nav')]),
            nav2_node('nav2_velocity_smoother', 'velocity_smoother', 'velocity_smoother',
                      [('cmd_vel', 'cmd_vel_nav'), ('cmd_vel_smoothed', 'cmd_vel')]),
            nav2_node('nav2_bt_navigator', 'bt_navigator', 'bt_navigator'),
            nav2_node('nav2_waypoint_follower', 'waypoint_follower', 'waypoint_follower'),
            Node(
                package='nav2_lifecycle_manager',
                executable='lifecycle_manager',
                name='lifecycle_manager_navigation',
                output='screen',
                parameters=[{'autostart': True, 'node_names': nav2_nodes}, sim_time],
            ),
        ],
    )

    # Give Webots, /clock and SLAM a few seconds before Nav2 starts waiting on TF and the map.
    delayed_nav2 = TimerAction(period=8.0, actions=[nav2_group])

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', rviz_config_file],
        parameters=[sim_time],
        output='log',
        condition=IfCondition(use_rviz),
    )

    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='true', description='Start RViz with the nav config'),
        DeclareLaunchArgument('nav', default_value='true', description='Start Nav2'),
        webots,
        webots._supervisor,
        my_robot_driver,
        robot_state_publisher,
        slam_toolbox_node,
        activate_slam,
        configure_slam,
        delayed_nav2,
        rviz,
        launch.actions.RegisterEventHandler(
            event_handler=launch.event_handlers.OnProcessExit(
                target_action=webots,
                on_exit=[launch.actions.EmitEvent(event=launch.events.Shutdown())],
            )
        ),
    ])
