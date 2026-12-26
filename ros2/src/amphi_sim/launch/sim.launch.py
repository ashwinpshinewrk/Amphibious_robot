import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
import xacro


def generate_launch_description():
    pkg_desc = get_package_share_directory('amphi_description')
    pkg_sim = get_package_share_directory('amphi_sim')
    pkg_ros_gz_sim = get_package_share_directory('ros_gz_sim')

    # Let Gazebo resolve package://amphibot_description/...
    gz_resource_path = SetEnvironmentVariable(
        name='GZ_SIM_RESOURCE_PATH',
        value=os.path.dirname(pkg_desc)
    )

    # Parse Xacro -> URDF
    xacro_file = os.path.join(pkg_desc, 'urdf', 'amphi.urdf.xacro')
    robot_desc = xacro.process_file(xacro_file).toxml()
    bridge_config = os.path.join(pkg_sim,'config', 'bridge.yaml')
    # 1. Start Gazebo Jetty with your arena world
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_ros_gz_sim, 'launch', 'gz_sim.launch.py')
        ),
        launch_arguments={
            'gz_args': f"-r {os.path.join(pkg_sim, 'worlds', 'amphi_world.sdf')}"
        }.items(),
    )

    # 2. Publish TF tree
    rsp = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_desc, 'use_sim_time': True}],
    )

    # 3. Spawn AmphiBot into Gazebo
    spawn = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-name', 'amphibot',
            '-topic', 'robot_description',
            '-x', '0.0', '-y', '0.0', '-z', '0.08',
        ],
        output='screen',
    )
    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        output='screen',
        parameters=[{'config_file': bridge_config, 'use_sim_time' : True}],
    )

    return LaunchDescription([gz_resource_path, gazebo, rsp, spawn,bridge])
