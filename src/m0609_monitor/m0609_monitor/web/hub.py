"""웹 HMI 상태 허브(Hub): 스냅샷 JSON 직렬화 · SSE 팬아웃 · 기록 · station.yaml 관리."""
import json
import math
import os
import re
import struct
import threading
import time

import numpy as np

from ..core.cell_state import derive_cell_state
from ..core.control_gate import ControlGate
from ..core.recorder import Recorder, stamp
from ..core.robot import ARM
from ..core.state import STATES
from ..core.station_config import default_station_path, load_station, save_station
from .fsm_bridge import offline_process_status

STATIC = os.path.join(os.path.dirname(os.path.dirname(__file__)), 'web_static')
TYPES = {'.html': 'text/html; charset=utf-8', '.js': 'text/javascript; charset=utf-8', '.css': 'text/css; charset=utf-8'}


def num(v, nd=3):
    return round(float(v), nd) if v is not None and math.isfinite(v) else None


def nums(vs, nd=3):
    return None if vs is None else [num(v, nd) for v in vs]


def event(e):
    return {'clock': e.clock, 'level': e.level, 'text': e.text}


def snapshot_dict(s, links, unix):
    """Snapshot을 브라우저로 보낼 dict로 바꾼다."""
    st = STATES.get(s.state, (f'코드 {s.state}', '알 수 없는 상태', 'warn'))
    d = {
        'clock': stamp(unix)[:-2], 't': num(s.now), 'connected': s.connected, 'demo': s.demo, 'system': s.system,
        'grade': s.grade, 'state': s.state, 'state_name': st[0], 'state_ko': st[1],
        'state_fresh': s.state_fresh, 'state_age': num(s.state_age, 1), 'moving': s.moving, 'speed': num(s.speed, 1),
        'q': [num(math.degrees(s.q[n]), 2) if n in s.q else None for n in ARM],
        'gripper_rad': num(s.gripper_rad, 4),
        'gripper_fresh': bool(s.gripper_fresh),
        'fk': {n: nums(s.fk[n].T.ravel(), 5) for n in links if n in s.fk} if s.q else None,
        'tcp': None if s.tcp is None else nums(s.tcp.T.ravel(), 5), 'abc': nums(s.abc, 2),
        'tcp_calibrated': s.tcp_calibrated,
        'posx': nums(s.posx, 3), 'posx_fresh': s.posx_fresh,
        'force': nums(s.force), 'force_mag': num(s.force_mag), 'force_fresh': s.force_fresh,
        'force_age': num(s.force_age, 3),
        'ext_torque': nums(s.ext_torque), 'ext_torque_fresh': s.ext_torque_fresh,
        'ext_torque_age': num(s.ext_torque_age, 1),
        'info': s.info, 'events': [event(e) for e in s.events[:25]],
        'nodes': len(s.nodes), 'programs': s.programs, 'node_events': [event(e) for e in s.node_events[:6]],
        'last_alarm': event(s.last_alarm) if s.last_alarm else None,
        'last_stop': None, 'reach': None,
        'comm': s.comm,
    }
    if s.last_stop:
        p = s.last_stop
        d['last_stop'] = {'clock': p.clock, 'name': p.name, 'force': num(p.force, 1), 'tcp': nums(p.tcp, 0)}
    if s.reach is not None:
        r = s.reach
        d['reach'] = {'ratio': num(r.ratio), 'distance': num(r.distance), 'center': nums(r.center, 4),
                      'margins': {k: [num(m), bool(f)] for k, (m, f) in r.margins.items()}}
    return d


def build_model(robot):
    """→ (모양 목록, 메쉬 바이너리). 메쉬: 점 수, 삼각형 수, 점, 법선, 삼각형 번호 (little-endian)."""
    import vtk
    from vtk.util.numpy_support import vtk_to_numpy
    from ..scene.primitives import load_mesh
    meshes, ids, visuals = [], {}, []
    for link, origin, path, scale in robot.visuals:
        name = os.path.basename(path)
        if (path, scale) not in ids:
            tri = vtk.vtkTriangleFilter()
            tri.SetInputData(load_mesh(path, scale))
            tri.Update()
            poly = tri.GetOutput()
            pos = vtk_to_numpy(poly.GetPoints().GetData()).astype('<f4')
            nor = vtk_to_numpy(poly.GetPointData().GetNormals()).astype('<f4')
            idx = vtk_to_numpy(poly.GetPolys().GetData()).reshape(-1, 4)[:, 1:].astype('<u4')
            ids[path, scale] = len(meshes)
            meshes.append(struct.pack('<II', len(pos), len(idx)) + pos.tobytes() + nor.tobytes() + idx.tobytes())
        color = '#c9cdd0' if '_2_0' in name or '_2_2' in name else '#e9ebec'
        if link.startswith('rg2'):
            color = '#3c4247' if 'finger' in link else '#aeb5ba'
        visuals.append({'link': link, 'mesh': ids[path, scale], 'origin': nums(np.asarray(origin).T.ravel(), 6), 'color': color})
    return visuals, meshes


class Hub:
    """상태를 모아 접속한 브라우저들에 나눠 주고 기록·설정을 관리한다."""

    def __init__(self, cfg, robot, store, cmd=None, gate=None, fsm_bridge=None):
        self.cfg, self.robot, self.store = cfg, robot, store
        self.cmd = cmd
        self.fsm_bridge = fsm_bridge
        self.gate = gate or ControlGate(enabled=False)
        if self.cmd is not None and hasattr(self.cmd, 'gateway') and hasattr(self.gate, 'bind_lease_manager'):
            self.gate.bind_lease_manager(self.cmd.gateway.leases)
        self.station_path = default_station_path(cfg)
        self.station = load_station(self.station_path)
        self.rec = Recorder(cfg['log_dir'])
        self.note, self.error = '', False
        self.visuals, self.meshes = build_model(robot)
        self.links = sorted({v['link'] for v in self.visuals})
        self.cond = threading.Condition()
        self.lock = threading.Lock()
        self.seq, self.data, self.last_dict, self.streams = 0, b'{}', {}, 0
        self.closed, self.last = False, None
        self._last_busy = False
        self.files = {}
        self._static_paths = {}
        for base, _, names in os.walk(STATIC):
            for n in names:
                ext = os.path.splitext(n)[1]
                if ext in TYPES:
                    full = os.path.join(base, n)
                    rel = '/' + os.path.relpath(full, STATIC).replace(os.sep, '/')
                    self._static_paths[rel] = (TYPES[ext], full)
                    with open(full, 'rb') as f:
                        self.files[rel] = (TYPES[ext], f.read())
        self._static_paths['/'] = self._static_paths['/index.html']
        self.files['/'] = self.files['/index.html']
        self.files['/api/model'] = ('application/json', json.dumps({
            'visuals': self.visuals, 'r_max': robot.r_max, 'limits': [num(abs(hi), 0) for _, hi in robot.limits_deg],
            'ns': cfg['namespace'], 'warn_force': cfg['warn_force_n'], 'warn_margin': cfg['warn_margin_mm'],
            'floor': cfg['floor_z_mm'] / 1000}).encode())
        for i, m in enumerate(self.meshes):
            self.files[f'/mesh/{i}'] = ('application/octet-stream', m)

    def tick(self, send):
        if self.cmd is not None and hasattr(self.cmd, 'tick_watchdog'):
            self.cmd.tick_watchdog()
        s = self.last = self.store.snapshot()
        with self.lock:
            try:
                self.rec.write(s)
            except OSError as e:
                self.note, self.error = f'기록 중단: {e.strerror}', True
            rec = {'on': self.rec.on, 'sec': int(self.rec.elapsed), 'note': self.note, 'error': self.error}
        if not send:
            return
        d = snapshot_dict(s, self.links, time.time())
        d['rec'] = rec
        d['control'] = self.gate.status()
        d['audit'] = self.cmd.audit_log(20) if self.cmd is not None else []
        d['operation'] = (
            self.cmd.operation_status() if self.cmd is not None else {
                'speed_pct': None, 'estop_latched': False, 'estop_reason': None,
                'op_mode': 'manual', 'auto_owner': None, 'busy': False,
                'packml_state': 'IDLE', 'safe_home_ok': True,
            }
        )
        op_busy = bool(d['operation'].get('busy', False))
        if op_busy != self._last_busy:
            self._last_busy = op_busy
            src = getattr(self.cmd, 'source', None) if self.cmd is not None else None
            fn = getattr(src, 'set_poll_throttle', None)
            if callable(fn):
                try:
                    fn(op_busy)
                except Exception:
                    pass
        d['process'] = (
            self.fsm_bridge.process_status()
            if self.fsm_bridge is not None
            else offline_process_status()
        )
        # v3 §3: 단일 상태 해석기 projection — 프론트는 이 출력만 소비한다 (구 status_model.js 대체).
        d['cell_state'] = derive_cell_state(d, d['operation'], d['process'], d['control'])
        data = json.dumps(d, ensure_ascii=False, allow_nan=False).encode()
        with self.cond:
            self.seq, self.data, self.last_dict = self.seq + 1, data, d
            self.cond.notify_all()

    def record(self, on, memo=''):
        with self.lock:
            if on and not self.rec.on and self.last is not None:
                try:
                    self.rec.start(self.last, memo)
                    self.note, self.error = f'기록 중: {self._short()}', False
                except OSError as e:
                    self.note, self.error = f'기록을 시작할 수 없음: {e.strerror}', True
            elif not on and self.rec.on:
                self.rec.stop()
                self.note, self.error = f'저장됨: {self._short()}', False

    def memo(self, memo):
        with self.lock:
            try:
                if self.rec.add_memo(memo):
                    self.note, self.error = f'메모 추가됨: {memo.strip()[:100]}', False
            except OSError as e:
                self.note, self.error = f'기록 중단: {e.strerror}', True

    def _short(self):
        home = os.path.expanduser('~') + os.sep
        return '~/' + self.rec.path[len(home):] if self.rec.path.startswith(home) else self.rec.path

    def _station_dir(self):
        return os.path.dirname(os.path.abspath(self.station_path))

    def _resolve_station_file(self, filename=None):
        """안전한 station YAML 경로를 반환한다 (디렉터리 이탈 차단)."""
        if not filename:
            return self.station_path
        name = str(filename).strip()
        if not name:
            return self.station_path
        if '/' in name or '\\' in name or '..' in name:
            raise ValueError('파일 이름에는 경로 구분자(/, ..)를 포함할 수 없습니다')
        if not re.fullmatch(r'[A-Za-z0-9._-]+', name):
            raise ValueError('파일 이름은 영문, 숫자, ., _, -만 사용할 수 있습니다')
        if not (name.endswith('.yaml') or name.endswith('.yml')):
            name += '.yaml'
        return os.path.join(self._station_dir(), name)

    def _list_station_files(self):
        d = self._station_dir()
        cur = os.path.basename(self.station_path)
        files = {cur}
        if os.path.isdir(d):
            for n in os.listdir(d):
                if n.endswith(('.yaml', '.yml')) and not n.endswith('.tmp'):
                    files.add(n)
        return sorted(files)

    def get_station(self, filename=None):
        with self.lock:
            if filename:
                target = self._resolve_station_file(filename)
                self.station_path = target
                self.station = load_station(target)
            return {
                'path': self._short_path(self.station_path),
                'filename': os.path.basename(self.station_path),
                'files': self._list_station_files(),
                'data': self.station,
            }

    def reload_station(self, filename=None):
        with self.lock:
            target = self._resolve_station_file(filename)
            self.station_path = target
            self.station = load_station(self.station_path)
            return {
                'path': self._short_path(self.station_path),
                'filename': os.path.basename(self.station_path),
                'files': self._list_station_files(),
                'data': self.station,
            }

    def get_static_file(self, path):
        """화이트리스트된 정적 파일은 디스크에서 최신 내용을 읽어 반환한다 (F5 즉시 반영)."""
        entry = self._static_paths.get(path)
        if entry is not None:
            mime, full = entry
            try:
                with open(full, 'rb') as f:
                    return mime, f.read()
            except OSError:
                pass
        return self.files.get(path)

    def save_station_data(self, data, filename=None):
        with self.lock:
            target = self._resolve_station_file(filename)
            self.station_path = target
            tcp_name = self.last.info.get('tcp_name') if self.last is not None else None
            save_station(self.station_path, data, tcp_name=tcp_name)
            self.station = load_station(self.station_path)
            short_p = self._short_path(self.station_path)
            cnt = len(self.station.get('points') or [])
            if hasattr(self.store, '_log'):
                with self.store._lock:
                    self.store._log('info', f'티칭 파일 저장(서버): {short_p} ({cnt}개 점)')
            if self.fsm_bridge is not None:
                try:
                    self.fsm_bridge.notify_station_calibration(
                        os.path.basename(self.station_path), self.station
                    )
                except Exception:
                    pass
            return {
                'path': short_p,
                'abs_path': os.path.abspath(self.station_path),
                'filename': os.path.basename(self.station_path),
                'files': self._list_station_files(),
                'data': self.station,
            }

    @staticmethod
    def _short_path(path):
        cwd = os.getcwd()
        if path.startswith(cwd + os.sep):
            return os.path.relpath(path, cwd)
        home = os.path.expanduser('~') + os.sep
        return '~/' + path[len(home):] if path.startswith(home) else path

    def close(self):
        with self.lock:
            self.rec.stop()
        with self.cond:
            self.closed = True
            self.cond.notify_all()
