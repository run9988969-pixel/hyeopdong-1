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
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def _build_arbiter_node(context):
    mock_val = LaunchConfiguration('mock').perform(context).strip().lower()
    physics_val = LaunchConfiguration('physics_mock').perform(context).strip().lower()
    ns_val = LaunchConfiguration('ns').perform(context).strip()
    args = ['--no-auto-activate', '--ns', ns_val]
    if mock_val in ('true', '1', 'yes', 'on'):
        args.append('--mock')
        # mock 일 때만 물리 프로필 선택: physics_mock → 상황인지 힘 주입(목업/SIL).
        if physics_val in ('true', '1', 'yes', 'on'):
            args.append('--physics-mock')
    return [
        Node(
            package='robot_gateway',
            executable='arbiter_node',
            name='m0609_arbiter_node',
            output='screen',
            arguments=args,
        )
    ]


def _build_monitor_node(context):
    args = [
        '--web',
        '--enable-control',
        '--use-ros2-arbiter',
        '--host',
        LaunchConfiguration('hmi_host').perform(context).strip(),
        '--port',
        LaunchConfiguration('hmi_port').perform(context).strip(),
        '--ns',
        LaunchConfiguration('ns').perform(context).strip(),
        '--control-timeout',
        LaunchConfiguration('control_timeout').perform(context).strip(),
    ]
    for opt, arg_name in (
        ('--pin', 'pin'),
        ('--admin-pin', 'admin_pin'),
        ('--dev-pin', 'dev_pin'),
    ):
        val = LaunchConfiguration(arg_name).perform(context).strip()
        if val:
            args.extend([opt, val])
    return [
        Node(
            package='m0609_monitor',
            executable='monitor',
            name='m0609_monitor',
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
    physics_mock_arg = DeclareLaunchArgument(
        'physics_mock',
        default_value='false',
        description='When mock:=true, use PhysicsMockBackend (situation-aware physics force injection) instead of FaultInjectableMockBackend',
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
    client_host_arg = DeclareLaunchArgument(
        'client_host',
        default_value='0.0.0.0',
        description='Bind host for client_web_node',
    )
    client_port_arg = DeclareLaunchArgument(
        'client_port',
        default_value='8610',
        description='Bind port for client_web_node',
    )
    pin_arg = DeclareLaunchArgument(
        'pin',
        default_value='',
        description='Fixed operator PIN for web HMI (empty = auto-generate 4-digit PIN)',
    )
    admin_pin_arg = DeclareLaunchArgument(
        'admin_pin',
        default_value='',
        description='Fixed admin emergency-preempt PIN (empty = 9 + operator PIN)',
    )
    dev_pin_arg = DeclareLaunchArgument(
        'dev_pin',
        default_value='',
        description='Fixed DEV lease PIN for remote skill testing (empty = share operator PIN)',
    )
    control_timeout_arg = DeclareLaunchArgument(
        'control_timeout',
        default_value='300.0',
        description='HMI_MANUAL idle timeout in seconds after disconnect (0 = unlimited, explicit release/admin preempt only)',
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

    skills_arg = DeclareLaunchArgument(
        'skills',
        default_value='gateway',
        description='gateway: GatewaySkills(아비터 경유) / script: block_world_game build_with_roof.py 로 주문 조립',
    )
    script_dry_arg = DeclareLaunchArgument(
        'script_dry',
        default_value='false',
        description='skills:=script 일 때 로봇 없이 build_with_roof --dry 로 진행 (시험용)',
    )

    def _fsm_node(context, *args, **kwargs):
        fsm_args = ['--no-auto-activate', '--skills', LaunchConfiguration('skills').perform(context)]
        mock = LaunchConfiguration('mock').perform(context).lower() in ('1', 'true', 'yes')
        # mock 아비터인데 스크립트가 실제 DSR 을 부르면 안 됨 → mock 이면 스크립트도 드라이런
        if mock or LaunchConfiguration('script_dry').perform(context).lower() in ('1', 'true', 'yes'):
            fsm_args.append('--script-dry')
        return [Node(
            package='block_control',
            executable='block_fsm_node',
            name='block_fsm_node',
            output='screen',
            arguments=fsm_args,
        )]

    block_fsm_node = OpaqueFunction(function=_fsm_node)

    cell_lifecycle_manager = Node(
        package='block_control',
        executable='cell_lifecycle_manager',
        name='cell_lifecycle_manager',
        output='screen',
    )

    client_web_node = Node(
        package='client_web',
        executable='client_web_node',
        name='client_web_node',
        output='screen',
        condition=IfCondition(LaunchConfiguration('enable_client_web')),
        arguments=[
            '--host',
            LaunchConfiguration('client_host'),
            '--port',
            LaunchConfiguration('client_port'),
            '--planner',
            PythonExpression(["'script' if '", LaunchConfiguration('skills'), "' == 'script' else 'team'"]),
        ],
    )

    return LaunchDescription([
        skills_arg,
        script_dry_arg,
        mock_arg,
        physics_mock_arg,
        ns_arg,
        enable_client_web_arg,
        hmi_host_arg,
        hmi_port_arg,
        client_host_arg,
        client_port_arg,
        pin_arg,
        admin_pin_arg,
        dev_pin_arg,
        control_timeout_arg,
        enforce_localhost,
        OpaqueFunction(function=_build_arbiter_node),
        station_tf_node,
        block_fsm_node,
        cell_lifecycle_manager,
        OpaqueFunction(function=_build_monitor_node),
        client_web_node,
    ])
