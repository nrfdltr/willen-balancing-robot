import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import xacro


def launch_setup(context):
    pkg_path = get_package_share_directory('willen_description')
    gz_pkg = get_package_share_directory('ros_gz_sim')
    xacro_file = os.path.join(pkg_path, 'urdf', 'willen.urdf.xacro')
    world_file = os.path.join(pkg_path, 'worlds', 'sensor_world.sdf')
    bridge_cfg = os.path.join(pkg_path, 'config', 'sensor_bridge.yaml')

    robot_description = xacro.process_file(
        xacro_file,
        mappings={
            'use_camera': LaunchConfiguration('use_camera').perform(context),
            'use_lidar':  LaunchConfiguration('use_lidar').perform(context),
            'use_depth':  LaunchConfiguration('use_depth').perform(context),
        },
    ).toxml()

    return [
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            parameters=[{'robot_description': robot_description, 'use_sim_time': True}],
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(gz_pkg, 'launch', 'gz_sim.launch.py')),
            launch_arguments={'gz_args': f'-r {world_file}'}.items(),
        ),
        Node(
            package='ros_gz_sim',
            executable='create',
            arguments=['-topic', 'robot_description', '-name', 'willen', '-z', '0.01'],
            output='screen',
        ),
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            parameters=[{'config_file': bridge_cfg}],
            output='screen',
        ),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('use_camera', default_value='true'),
        DeclareLaunchArgument('use_lidar',  default_value='false'),
        DeclareLaunchArgument('use_depth',  default_value='false'),
        OpaqueFunction(function=launch_setup),
    ])
