import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import ExecuteProcess, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
import xacro


ROBOTS = [
    ('willen_jump',  '1.5'),
    ('willen_half',  '0.0'),
    ('willen_bump', '-1.5'),
]


def generate_launch_description():
    pkg_path = get_package_share_directory('willen_description')
    gz_pkg = get_package_share_directory('ros_gz_sim')
    xacro_file = os.path.join(pkg_path, 'urdf', 'willen.urdf.xacro')
    world_file = os.path.join(pkg_path, 'worlds', 'obstacle_world.sdf')
    bridge_cfg = os.path.join(pkg_path, 'config', 'multi_bridge.yaml')
    ctrl_script = os.path.join(
        os.path.expanduser('~'),
        'willen_ws', 'src', 'willen_description', 'scripts', 'balance_node.py'
    )

    actions = [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(gz_pkg, 'launch', 'gz_sim.launch.py')),
            launch_arguments={'gz_args': f'-r {world_file}'}.items(),
        ),
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            parameters=[{'config_file': bridge_cfg}],
            output='screen',
        ),
    ]

    for name, y_pos in ENTRIES if False else ROBOTS:
        robot_xml = xacro.process_file(
            xacro_file, mappings={'topic_prefix': f'{name}/'}
        ).toxml()

        # Publish each robot's description inside its own namespace
        actions.append(Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            namespace=name,
            parameters=[{'robot_description': robot_xml, 'use_sim_time': True}],
        ))

        # Start controller FIRST with remapped per-robot topics (all listen to shared /cmd_vel!)
        actions.append(ExecuteProcess(
            cmd=[
                'python3', ctrl_script, '--ros-args',
                '-r', f'__node:={name}_ctrl',
                '-r', f'/imu:=/{name}/imu',
                '-r', f'/joint_states:=/{name}/joint_states',
                '-r', f'/left_wheel/cmd_torque:=/{name}/left_wheel/cmd_torque',
                '-r', f'/right_wheel/cmd_torque:=/{name}/right_wheel/cmd_torque',
                '-r', f'/willen/pitch_deg:=/{name}/pitch_deg',
                '-r', f'/willen/target_pitch_deg:=/{name}/target_pitch_deg',
                '-r', f'/willen/torque_avg:=/{name}/torque_avg',
            ],
            output='screen',
        ))

        # Spawn robot in its lane
        actions.append(Node(
            package='ros_gz_sim',
            executable='create',
            arguments=[
                '-topic', f'/{name}/robot_description',
                '-name', name,
                '-x', '0.0', '-y', y_pos, '-z', '0.01',
            ],
            output='screen',
        ))

    return LaunchDescription(actions)
