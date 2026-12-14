"""작업장 티칭 좌표 설정(station.yaml) 로드·저장·검증 모듈.

판 기준점(3점/4점)과 가변 개수 공급대 레인(lanes)을 YAML 파일로 관리한다.
UI(PyQt)와 무관한 순수 데이터 모듈로, 향후 공정 제어 패키지에서도 그대로 재사용한다.
"""
import copy
import os
import time

import yaml

BOARD_KEYS = ('p00', 'p_x', 'p_y', 'p_xy')
BOARD_LABELS = {
    'p00': 'p00 (원점 ③)',
    'p_x': 'p_x (+X ①)',
    'p_y': 'p_y (+Y ④)',
    'p_xy': 'p_xy (4점 대각)',
}
DEFAULT_TOP_Z_RANGE = [5.0, 25.0]


def default_station_path(cfg=None):
    """기본 station.yaml 경로를 결정한다."""
    if cfg and cfg.get('station_config'):
        return os.path.expanduser(cfg['station_config'])
    # 현재 작업 디렉터리가 워크스페이스 루트(src/ 포함)라면 ./config/station.yaml 사용
    cwd = os.getcwd()
    if os.path.isdir(os.path.join(cwd, 'src')) or os.path.isdir(os.path.join(cwd, 'config')):
        return os.path.join(cwd, 'config', 'station.yaml')
    return os.path.expanduser('~/m0609_station.yaml')


def default_station():
    """초기 station.yaml 기본 구조."""
    return {
        'version': 1,
        'meta': {
            'updated_at': '',
            'tcp_name': '',
        },
        'board': {
            'calib_method': '3point',
            'points': {
                'p00': None,
                'p_x': None,
                'p_y': None,
                'p_xy': None,
            },
        },
        'lanes': [
            {
                'id': 'lane_1',
                'block_type': '2x2',
                'color': 'red',
                'pick_pose': None,
                'top_z_range': list(DEFAULT_TOP_Z_RANGE),
            },
        ],
    }


def round_pose(pose, ndigits=3):
    """6축 좌표 [x, y, z, a, b, c]를 지정 소수점으로 정리한다."""
    if pose is None:
        return None
    vals = list(pose)
    if len(vals) != 6:
        raise ValueError(f'좌표는 6개 값(X,Y,Z,A,B,C)이어야 합니다: {len(vals)}개')
    return [round(float(v), ndigits) + 0.0 for v in vals]


def format_pose(pose):
    """UI 표시용 6축 좌표 문자열."""
    if not pose or len(pose) != 6:
        return '미설정'
    return (f'X {pose[0]:.1f}  Y {pose[1]:.1f}  Z {pose[2]:.1f}  '
            f'({pose[3]:.1f}, {pose[4]:.1f}, {pose[5]:.1f}°)')


def normalize_station(raw):
    """불러온 dict를 누락 없이 표준 스키마로 정규화한다."""
    data = default_station()
    if not isinstance(raw, dict):
        return data

    data['version'] = int(raw.get('version', 1))

    meta = raw.get('meta') or {}
    if isinstance(meta, dict):
        data['meta']['updated_at'] = str(meta.get('updated_at', ''))
        data['meta']['tcp_name'] = str(meta.get('tcp_name', ''))

    board = raw.get('board') or {}
    if isinstance(board, dict):
        method = str(board.get('calib_method', '3point'))
        data['board']['calib_method'] = method if method in ('3point', '4point') else '3point'
        pts = board.get('points') or {}
        if isinstance(pts, dict):
            for k in BOARD_KEYS:
                v = pts.get(k)
                data['board']['points'][k] = round_pose(v) if v is not None else None

    if 'lanes' in raw and isinstance(raw['lanes'], list):
        lanes = []
        for idx, item in enumerate(raw['lanes'], start=1):
            if not isinstance(item, dict):
                continue
            pose = item.get('pick_pose')
            z_range = item.get('top_z_range')
            if isinstance(z_range, (list, tuple)) and len(z_range) == 2:
                z_range = [round(float(z_range[0]), 2), round(float(z_range[1]), 2)]
            else:
                z_range = list(DEFAULT_TOP_Z_RANGE)
            lanes.append({
                'id': str(item.get('id') or f'lane_{idx}'),
                'block_type': str(item.get('block_type') or '2x2'),
                'color': str(item.get('color') or 'red'),
                'pick_pose': round_pose(pose) if pose is not None else None,
                'top_z_range': z_range,
            })
        data['lanes'] = lanes
    return data


def load_station(path):
    """station.yaml을 읽는다. 파일이 없으면 기본 구조를 반환한다."""
    path = os.path.expanduser(path)
    if not os.path.exists(path):
        return default_station()
    with open(path, encoding='utf-8') as f:
        raw = yaml.safe_load(f)
    return normalize_station(raw)


def save_station(path, data, tcp_name=None):
    """station.yaml을 안전하게 저장한다."""
    path = os.path.expanduser(path)
    out = normalize_station(copy.deepcopy(data))
    out['meta']['updated_at'] = time.strftime('%Y-%m-%d %H:%M:%S')
    if tcp_name is not None:
        out['meta']['tcp_name'] = str(tcp_name)

    parent = os.path.dirname(os.path.abspath(path))
    if parent:
        os.makedirs(parent, exist_ok=True)
    tmp = path + '.tmp'
    with open(tmp, 'w', encoding='utf-8') as f:
        yaml.safe_dump(out, f, allow_unicode=True, sort_keys=False, default_flow_style=None)
    os.replace(tmp, path)
    return path
