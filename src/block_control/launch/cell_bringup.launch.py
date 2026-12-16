"""ROS 2 Native Cell Bringup Launch File.

Enforces localhost-only DDS discovery and launches:
  - m0609_arbiter_node (--no-auto-activate)
  - station_tf_node
  - block_fsm_node (--no-auto-activate)
  - cell_lifecycle_manager
  - m0609_monitor (--web --enable-control --use-ros2-arbiter)
  - client_web_node (optional, controlled by enable_client_web)
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _build_arbiter_node(context):
    mock_val = LaunchConfiguration('mock').perform(context).strip().lower()
    ns_val = LaunchConfiguration('ns').perform(context).strip()
    args = ['--no-auto-activate', '--ns', ns_val]
    if mock_val in ('true', '1', 'yes', 'on'):
        args.append('--mock')
    return [
        Node(
            package='robot_gateway',
            executable='m0609_arbiter_node',
            name='m0609_arbiter_node',
            output='screen',
            arguments=args,
        )
    ]


def generate_launch_description() -> LaunchDescription:
    mock_arg = DeclareLaunchArgument(
        'mock',
        default_value='false',
        description='Run m0609_arbiter_node with mock robot backend',
    )
    ns_arg = DeclareLaunchArgument(
        'ns',
        default_value='dsr01',
        description='Robot namespace',
    )
    enable_client_web_arg = DeclareLaunchArgument(
        'enable_client_web',
        default_value='true',
        description='Launch client_web_node when true',
    )
    hmi_host_arg = DeclareLaunchArgument(
        'hmi_host',
        default_value='0.0.0.0',
        description='Bind host for m0609_monitor web HMI',
    )
    hmi_port_arg = DeclareLaunchArgument(
        'hmi_port',
        default_value='8609',
        description='Bind port for m0609_monitor web HMI',
    )
    client_port_arg = DeclareLaunchArgument(
        'client_port',
        default_value='8610',
        description='Bind port for client_web_node',
    )

    enforce_localhost = SetEnvironmentVariable(
        'ROS_AUTOMATIC_DISCOVERY_RANGE',
        'LOCALHOST',
    )

    station_tf_node = Node(
        package='block_control',
        executable='station_tf_node',
        name='station_tf_node',
        output='screen',
    )

    block_fsm_node = Node(
        package='block_control',
        executable='block_fsm_node',
        name='block_fsm_node',
        output='screen',
        arguments=['--no-auto-activate'],
    )

    cell_lifecycle_manager = Node(
        package='block_control',
        executable='cell_lifecycle_manager',
        name='cell_lifecycle_manager',
        output='screen',
    )

    m0609_monitor = Node(
        package='m0609_monitor',
        executable='monitor',
        name='m0609_monitor',
        output='screen',
        arguments=[
            '--web',
            '--enable-control',
            '--use-ros2-arbiter',
            '--host',
            LaunchConfiguration('hmi_host'),
            '--port',
            LaunchConfiguration('hmi_port'),
            '--ns',
            LaunchConfiguration('ns'),
        ],
    )

    client_web_node = Node(
        package='block_control',
        executable='client_web_node',
        name='client_web_node',
        output='screen',
        condition=IfCondition(LaunchConfiguration('enable_client_web')),
        arguments=[
            '--port',
            LaunchConfiguration('client_port'),
        ],
    )

    return LaunchDescription([
        mock_arg,
        ns_arg,
        enable_client_web_arg,
        hmi_host_arg,
        hmi_port_arg,
        client_port_arg,
        enforce_localhost,
        OpaqueFunction(function=_build_arbiter_node),
        station_tf_node,
        block_fsm_node,
        cell_lifecycle_manager,
        m0609_monitor,
        client_web_node,
    ])
