"""작업장 티칭 좌표 설정(station.yaml v2) 로드·저장·검증 모듈.

일반화된 Point 레코드(`id / group / pose / coord_ref / meta / note`)와
적응형 보드 좌표계 설정(`board_frame.mode`: `software_mapper` | `controller_user`)을 관리한다.
기존 v1 스키마(`board` + `lanes`) 및 PyQt TeachPanel과 양방향 완전 호환된다.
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
BOARD_ROLES = {
    'p00': {'role': 'origin', 'cell_x': 0, 'cell_y': 0},
    'p_x': {'role': 'axis_x', 'cell_x': 23, 'cell_y': 0},
    'p_y': {'role': 'axis_y', 'cell_x': 0, 'cell_y': 23},
    'p_xy': {'role': 'diag', 'cell_x': 23, 'cell_y': 23},
}
FRAME_MODES = ('software_mapper', 'controller_user')
POINT_GROUPS = ('board_ref', 'feeder', 'safe', 'custom')
DEFAULT_TOP_Z_RANGE = [5.0, 25.0]


def default_station_path(cfg=None):
    """기본 station.yaml 경로를 결정한다."""
    if cfg and cfg.get('station_config'):
        return os.path.expanduser(cfg['station_config'])
    cwd = os.getcwd()
    if os.path.isdir(os.path.join(cwd, 'src')) or os.path.isdir(os.path.join(cwd, 'config')):
        return os.path.join(cwd, 'config', 'station.yaml')
    return os.path.expanduser('~/m0609_station.yaml')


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


def _default_points():
    return [
        {
            'id': 'p00', 'group': 'board_ref', 'pose': None, 'coord_ref': 'base',
            'meta': dict(BOARD_ROLES['p00']), 'note': '판 원점 기준점', 'updated_at': '',
        },
        {
            'id': 'p_x', 'group': 'board_ref', 'pose': None, 'coord_ref': 'base',
            'meta': dict(BOARD_ROLES['p_x']), 'note': '+X 방향 기준점', 'updated_at': '',
        },
        {
            'id': 'p_y', 'group': 'board_ref', 'pose': None, 'coord_ref': 'base',
            'meta': dict(BOARD_ROLES['p_y']), 'note': '+Y 방향 기준점', 'updated_at': '',
        },
        {
            'id': 'lane_1', 'group': 'feeder', 'pose': None, 'coord_ref': 'base',
            'meta': {'block_type': '2x2', 'color': 'red', 'top_z_range': list(DEFAULT_TOP_Z_RANGE)},
            'note': '공급대 1번 레인', 'updated_at': '',
        },
    ]


def _normalize_z_range(val):
    if isinstance(val, (list, tuple)) and len(val) == 2:
        return [round(float(val[0]), 2), round(float(val[1]), 2)]
    return list(DEFAULT_TOP_Z_RANGE)


def _normalize_point(item, idx=1):
    pid = str(item.get('id') or f'pt_{idx}').strip()
    grp = str(item.get('group') or 'custom').strip() or 'custom'
    pose = item.get('pose')
    ref = str(item.get('coord_ref') or 'base').strip().lower()
    if ref not in ('base', 'tool'):
        ref = 'base'
    meta = item.get('meta')
    clean_meta = copy.deepcopy(meta) if isinstance(meta, dict) else {}
    if grp == 'feeder':
        clean_meta['block_type'] = str(clean_meta.get('block_type') or '2x2')
        clean_meta['color'] = str(clean_meta.get('color') or 'red')
        clean_meta['top_z_range'] = _normalize_z_range(clean_meta.get('top_z_range'))
    return {
        'id': pid,
        'group': grp,
        'pose': round_pose(pose) if pose is not None else None,
        'coord_ref': ref,
        'meta': clean_meta,
        'note': str(item.get('note') or ''),
        'updated_at': str(item.get('updated_at') or ''),
    }


def _derive_legacy_views(points, calib_method='3point'):
    """일반화 points[]에서 기존 PyQt TeachPanel / v1 호환 board·lanes 뷰를 생성한다."""
    bpts = {k: None for k in BOARD_KEYS}
    lanes = []
    for pt in points:
        if pt['group'] == 'board_ref' and pt['id'] in bpts:
            bpts[pt['id']] = copy.deepcopy(pt['pose'])
        elif pt['group'] == 'feeder':
            m = pt.get('meta') or {}
            lanes.append({
                'id': pt['id'],
                'block_type': str(m.get('block_type') or '2x2'),
                'color': str(m.get('color') or 'red'),
                'pick_pose': copy.deepcopy(pt['pose']),
                'top_z_range': _normalize_z_range(m.get('top_z_range')),
            })
    board = {
        'calib_method': calib_method if calib_method in ('3point', '4point') else '3point',
        'points': bpts,
    }
    return board, lanes


def _points_from_legacy(board, lanes, extra_points=None):
    """v1 board/lanes에서 일반화 points[]를 생성한다 (기존 비-보드/비-레인 점 보존)."""
    out = []
    bpts = (board or {}).get('points') or {}
    method = str((board or {}).get('calib_method', '3point'))
    keys = BOARD_KEYS if (method == '4point' or bpts.get('p_xy') is not None) else ('p00', 'p_x', 'p_y')
    for k in keys:
        v = bpts.get(k)
        out.append({
            'id': k,
            'group': 'board_ref',
            'pose': round_pose(v) if v is not None else None,
            'coord_ref': 'base',
            'meta': dict(BOARD_ROLES.get(k, {})),
            'note': BOARD_LABELS.get(k, k),
            'updated_at': '',
        })
    for idx, item in enumerate(lanes or [], start=1):
        if not isinstance(item, dict):
            continue
        pose = item.get('pick_pose')
        out.append({
            'id': str(item.get('id') or f'lane_{idx}'),
            'group': 'feeder',
            'pose': round_pose(pose) if pose is not None else None,
            'coord_ref': 'base',
            'meta': {
                'block_type': str(item.get('block_type') or '2x2'),
                'color': str(item.get('color') or 'red'),
                'top_z_range': _normalize_z_range(item.get('top_z_range')),
            },
            'note': f'공급대 {item.get("id") or f"lane_{idx}"}',
            'updated_at': '',
        })
    for pt in (extra_points or []):
        if pt['group'] not in ('board_ref', 'feeder') or (pt['group'] == 'board_ref' and pt['id'] not in BOARD_KEYS):
            out.append(pt)
    return out


def default_station():
    """초기 station.yaml v2 기본 구조 (v1 호환 뷰 포함)."""
    pts = _default_points()
    board, lanes = _derive_legacy_views(pts, '3point')
    return {
        'version': 2,
        'meta': {
            'updated_at': '',
            'tcp_name': '',
        },
        'board_frame': {
            'mode': 'software_mapper',   # 'software_mapper' | 'controller_user'
            'user_coord_id': 101,
            'calib_method': '3point',
        },
        'points': pts,
        'board': board,
        'lanes': lanes,
    }


def normalize_station(raw):
    """불러온 dict(v1 또는 v2)를 누락 없이 v2 표준 스키마(+v1 호환 뷰)로 정규화한다."""
    data = default_station()
    if not isinstance(raw, dict):
        return data

    meta = raw.get('meta') or {}
    if isinstance(meta, dict):
        data['meta']['updated_at'] = str(meta.get('updated_at', ''))
        data['meta']['tcp_name'] = str(meta.get('tcp_name', ''))

    bf = raw.get('board_frame') or {}
    if isinstance(bf, dict):
        mode = str(bf.get('mode') or 'software_mapper').strip().lower()
        data['board_frame']['mode'] = mode if mode in FRAME_MODES else 'software_mapper'
        try:
            ucid = int(bf.get('user_coord_id', 101))
        except (TypeError, ValueError):
            ucid = 101
        data['board_frame']['user_coord_id'] = max(101, min(200, ucid))
        cm = str(bf.get('calib_method') or '').strip()
        if cm in ('3point', '4point'):
            data['board_frame']['calib_method'] = cm

    has_points = isinstance(raw.get('points'), list)
    has_legacy = isinstance(raw.get('board'), dict) or isinstance(raw.get('lanes'), list)

    if has_points:
        pts = [_normalize_point(p, i) for i, p in enumerate(raw['points'], start=1) if isinstance(p, dict)]
        if has_legacy:
            # 호출자가 default_station()을 받아 legacy board/lanes만 수정한 경우를 감지해 병합
            proj_board, proj_lanes = _derive_legacy_views(pts, data['board_frame']['calib_method'])
            raw_board = raw.get('board') if isinstance(raw.get('board'), dict) else proj_board
            raw_lanes = raw.get('lanes') if isinstance(raw.get('lanes'), list) else proj_lanes
            cm_raw = str(raw_board.get('calib_method', data['board_frame']['calib_method']))
            if cm_raw in ('3point', '4point'):
                data['board_frame']['calib_method'] = cm_raw
            legacy_norm_board = {
                'calib_method': data['board_frame']['calib_method'],
                'points': {
                    k: (round_pose((raw_board.get('points') or {}).get(k))
                        if (raw_board.get('points') or {}).get(k) is not None else None)
                    for k in BOARD_KEYS
                },
            }
            if legacy_norm_board != proj_board or raw_lanes != proj_lanes:
                pts = _points_from_legacy(legacy_norm_board, raw_lanes, extra_points=pts)
        data['points'] = pts
    elif has_legacy:
        raw_board = raw.get('board') if isinstance(raw.get('board'), dict) else {}
        cm = str(raw_board.get('calib_method', '3point'))
        data['board_frame']['calib_method'] = cm if cm in ('3point', '4point') else '3point'
        raw_lanes = raw.get('lanes') if isinstance(raw.get('lanes'), list) else []
        data['points'] = _points_from_legacy(raw_board, raw_lanes)

    # p_xy가 실제로 존재하면 calib_method 4point 반영
    if any(p['group'] == 'board_ref' and p['id'] == 'p_xy' and p['pose'] is not None for p in data['points']):
        data['board_frame']['calib_method'] = '4point'

    data['version'] = 2
    data['board'], data['lanes'] = _derive_legacy_views(data['points'], data['board_frame']['calib_method'])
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
    """station.yaml을 깔끔한 v2 포맷으로 안전하게 저장한다."""
    path = os.path.expanduser(path)
    norm = normalize_station(copy.deepcopy(data))
    norm['meta']['updated_at'] = time.strftime('%Y-%m-%d %H:%M:%S')
    if tcp_name is not None:
        norm['meta']['tcp_name'] = str(tcp_name)

    # 디스크에는 중복 뷰(board/lanes) 없이 깔끔한 v2 스키마만 기록
    disk_doc = {
        'version': 2,
        'meta': norm['meta'],
        'board_frame': norm['board_frame'],
        'points': norm['points'],
    }
    parent = os.path.dirname(os.path.abspath(path))
    if parent:
        os.makedirs(parent, exist_ok=True)
    tmp = path + '.tmp'
    with open(tmp, 'w', encoding='utf-8') as f:
        yaml.safe_dump(disk_doc, f, allow_unicode=True, sort_keys=False, default_flow_style=None)
    os.replace(tmp, path)
    return path
