"""설정 파일(monitor.yaml)을 읽는다."""
import os
import yaml

DEFAULTS = {
    'namespace': 'dsr01', 'controller': 'dsr_controller2',
    'warn_force_n': 30.0, 'warn_margin_mm': 100.0, 'floor_z_mm': 0.0,
    'stale_sec': 1.5, 'lost_sec': 1.0,
    'log_dir': '~/m0609_logs',
    'node_scan_sec': 2.0,
    # 화면의 'ROS 노드' 칸에서 프로그램으로 보지 않을 노드 (기록에는 모두 남는다)
    'system_nodes': ['*/controller_manager', '*/robot_state_publisher', '*/joint_state_publisher',
                     '*/spawner_*', '*/dsr_*', '*/gripper_*', '*/onrobot*', '*/rviz*', '*/m0609_monitor*',
                     '*/ros2_control*', '*/joint_state_broadcaster*'],
    'poll_hz': {'state': 2.0, 'force': 10.0, 'posx': 5.0, 'info': 0.2},
}


def _config_dir():
    try:
        from ament_index_python.packages import get_package_share_directory
        return os.path.join(get_package_share_directory('m0609_monitor'), 'config')
    except Exception:
        return os.path.join(os.path.dirname(__file__), '..', '..', 'config')


def _read(path):
    if not os.path.exists(path):
        return {}
    with open(path, encoding='utf-8') as f:
        return yaml.safe_load(f) or {}


def load(path=None):
    cfg = {**DEFAULTS, 'poll_hz': dict(DEFAULTS['poll_hz'])}
    user = _read(path or os.path.join(_config_dir(), 'monitor.yaml'))
    cfg['poll_hz'].update(user.pop('poll_hz', None) or {})
    cfg.update(user)
    cfg['alarm_codes'] = _read(os.path.join(_config_dir(), 'alarm_codes.yaml'))
    return cfg
