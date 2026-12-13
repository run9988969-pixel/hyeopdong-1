"""좌표 티칭 및 station.yaml 저장 패널 (플러그인 자동 로드).

현재 로봇 TCP(Snapshot.posx)를 클릭으로 캡처해 판 기준점(3점/4점)과
가변 개수 공급대 레인 좌표를 config/station.yaml에 저장·불러오기 한다.
"""
import os

from PyQt5.QtCore import Qt
from PyQt5.QtWidgets import (QComboBox, QDoubleSpinBox, QFileDialog, QGridLayout,
                             QHBoxLayout, QLineEdit, QPushButton, QTabWidget,
                             QVBoxLayout, QWidget)

from .. import theme
from ..core.plugin import Panel
from ..core.station_config import (BOARD_KEYS, BOARD_LABELS, DEFAULT_TOP_Z_RANGE,
                                   default_station_path, format_pose, load_station,
                                   round_pose, save_station)
from ..widgets import label, set_color

BLOCK_TYPES = ('2x2', '3x2', '2x3', '1x2', '2x4')
COLORS = ('red', 'blue', 'yellow', 'green', 'white', 'black')


class TeachPanel(Panel):
    title, area, order, stretch = '좌표 티칭 (station.yaml)', 'right', 40, 1

    def build(self):
        self._snap = None
        self._dirty = False
        self._syncing = False
        self.path = default_station_path(self.cfg)
        self.data = load_station(self.path)

        # 파일 경로 + 불러오기/저장 줄
        top = QHBoxLayout()
        top.setSpacing(6)
        self.path_label = label('', 'note')
        top.addWidget(self.path_label, 1)
        for text, fn in (('불러오기', self._on_load), ('저장', self._on_save), ('다른 이름', self._on_save_as)):
            btn = QPushButton(text)
            btn.setFocusPolicy(Qt.TabFocus)
            btn.clicked.connect(fn)
            top.addWidget(btn)
        self.body.addLayout(top)

        # 탭: 판 기준점 / 공급대 레인
        self.tabs = QTabWidget()
        self.tabs.addTab(self._build_board_tab(), '판 기준점')
        self.tabs.addTab(self._build_lanes_tab(), '공급대 레인')
        self.body.addWidget(self.tabs, 1)

        self.status = label('현재 TCP를 캡처해 저장하세요.', 'note')
        self.body.addWidget(self.status)

        self._refresh_path_label()
        self._sync_board_ui()
        self._sync_lanes_ui()

    def _build_board_tab(self):
        w = QWidget()
        col = QVBoxLayout(w)
        col.setContentsMargins(6, 6, 6, 6)
        col.setSpacing(6)

        mode_row = QHBoxLayout()
        mode_row.addWidget(label('보정 방식', 'sub'))
        self.calib_combo = QComboBox()
        self.calib_combo.addItems(['3point', '4point'])
        self.calib_combo.currentTextChanged.connect(self._on_calib_changed)
        mode_row.addWidget(self.calib_combo)
        mode_row.addStretch(1)
        col.addLayout(mode_row)

        grid = QGridLayout()
        grid.setHorizontalSpacing(6)
        grid.setVerticalSpacing(4)
        grid.setColumnStretch(1, 1)
        self.board_rows = {}
        for r, key in enumerate(BOARD_KEYS):
            name_lbl = label(BOARD_LABELS[key], 'sub')
            pose_lbl = label('미설정', 'note')
            cap_btn = QPushButton('캡처')
            cap_btn.setFixedWidth(60)
            cap_btn.setFocusPolicy(Qt.TabFocus)
            cap_btn.clicked.connect(lambda _, k=key: self._capture_board(k))
            clr_btn = QPushButton('×')
            clr_btn.setFixedWidth(32)
            clr_btn.setFocusPolicy(Qt.TabFocus)
            clr_btn.clicked.connect(lambda _, k=key: self._clear_board(k))
            grid.addWidget(name_lbl, r, 0)
            grid.addWidget(pose_lbl, r, 1)
            grid.addWidget(cap_btn, r, 2)
            grid.addWidget(clr_btn, r, 3)
            self.board_rows[key] = (name_lbl, pose_lbl, cap_btn, clr_btn)
        col.addLayout(grid)
        col.addStretch(1)
        return w

    def _build_lanes_tab(self):
        w = QWidget()
        col = QVBoxLayout(w)
        col.setContentsMargins(6, 6, 6, 6)
        col.setSpacing(6)

        bar = QHBoxLayout()
        bar.setSpacing(6)
        bar.addWidget(label('레인', 'sub'))
        self.lane_combo = QComboBox()
        self.lane_combo.currentIndexChanged.connect(self._on_lane_selected)
        bar.addWidget(self.lane_combo, 1)
        add_btn = QPushButton('+ 추가')
        add_btn.setFocusPolicy(Qt.TabFocus)
        add_btn.clicked.connect(self._add_lane)
        del_btn = QPushButton('- 삭제')
        del_btn.setFocusPolicy(Qt.TabFocus)
        del_btn.clicked.connect(self._delete_lane)
        bar.addWidget(add_btn)
        bar.addWidget(del_btn)
        col.addLayout(bar)

        grid = QGridLayout()
        grid.setHorizontalSpacing(6)
        grid.setVerticalSpacing(4)

        self.lane_id_edit = QLineEdit()
        self.lane_id_edit.editingFinished.connect(self._on_lane_meta_changed)

        self.lane_type_combo = QComboBox()
        self.lane_type_combo.setEditable(True)
        self.lane_type_combo.addItems(BLOCK_TYPES)
        self.lane_type_combo.currentTextChanged.connect(self._on_lane_meta_changed)

        self.lane_color_combo = QComboBox()
        self.lane_color_combo.setEditable(True)
        self.lane_color_combo.addItems(COLORS)
        self.lane_color_combo.currentTextChanged.connect(self._on_lane_meta_changed)

        self.z_min_spin = QDoubleSpinBox()
        self.z_min_spin.setRange(-200.0, 500.0)
        self.z_min_spin.setDecimals(1)
        self.z_min_spin.setSuffix(' mm')
        self.z_min_spin.valueChanged.connect(self._on_lane_meta_changed)

        self.z_max_spin = QDoubleSpinBox()
        self.z_max_spin.setRange(-200.0, 500.0)
        self.z_max_spin.setDecimals(1)
        self.z_max_spin.setSuffix(' mm')
        self.z_max_spin.valueChanged.connect(self._on_lane_meta_changed)

        grid.addWidget(label('ID', 'sub'), 0, 0)
        grid.addWidget(self.lane_id_edit, 0, 1)
        grid.addWidget(label('블록', 'sub'), 0, 2)
        grid.addWidget(self.lane_type_combo, 0, 3)
        grid.addWidget(label('색상', 'sub'), 0, 4)
        grid.addWidget(self.lane_color_combo, 0, 5)

        grid.addWidget(label('top_z', 'sub'), 1, 0)
        grid.addWidget(self.z_min_spin, 1, 1, 1, 2)
        grid.addWidget(label('~', 'sub', align=Qt.AlignCenter), 1, 3)
        grid.addWidget(self.z_max_spin, 1, 4, 1, 2)
        col.addLayout(grid)

        pose_row = QHBoxLayout()
        pose_row.setSpacing(6)
        self.lane_pose_lbl = label('미설정', 'note')
        self.lane_cap_btn = QPushButton('현재 TCP 캡처')
        self.lane_cap_btn.setFocusPolicy(Qt.TabFocus)
        self.lane_cap_btn.clicked.connect(self._capture_lane)
        self.lane_clr_btn = QPushButton('×')
        self.lane_clr_btn.setFixedWidth(32)
        self.lane_clr_btn.setFocusPolicy(Qt.TabFocus)
        self.lane_clr_btn.clicked.connect(self._clear_lane_pose)
        pose_row.addWidget(self.lane_pose_lbl, 1)
        pose_row.addWidget(self.lane_cap_btn)
        pose_row.addWidget(self.lane_clr_btn)
        col.addLayout(pose_row)
        col.addStretch(1)
        return w

    # ---- 주기 갱신 ---------------------------------------------------------
    def refresh(self, s):
        self._snap = s
        if s.posx is None:
            self.note.setText('좌표 없음 (연결 대기)')
            set_color(self.note, theme.DIM)
        elif s.moving:
            self.note.setText('로봇 이동 중 (정지 후 캡처 권장)')
            set_color(self.note, theme.WARN)
        elif s.posx_fresh and s.tcp_calibrated:
            self.note.setText('정지 · 제어기 실측 TCP')
            set_color(self.note, theme.OK)
        elif s.demo:
            self.note.setText('예시 데이터 모드')
            set_color(self.note, theme.INFO)
        else:
            self.note.setText('정지 · FK 추정값')
            set_color(self.note, theme.WARN)

    # ---- 내부 유틸 ---------------------------------------------------------
    def _set_status(self, text, color=theme.SUB):
        self.status.setText(text)
        set_color(self.status, color)

    def _refresh_path_label(self):
        rel = os.path.relpath(self.path, os.getcwd()) if self.path.startswith(os.getcwd() + os.sep) else self.path
        mark = ' *' if self._dirty else ''
        self.path_label.setText(f'{rel}{mark}')
        self.path_label.setToolTip(self.path)

    def _current_pose(self):
        s = self._snap
        if s is None or s.posx is None:
            self._set_status('캡처 실패: 수신된 로봇 TCP 좌표가 없습니다.', theme.STOP)
            return None, ''
        pose = round_pose(s.posx, 3)
        warn = ' (주의: 로봇 이동 중)' if s.moving else ''
        src = '제어기 실측' if (s.posx_fresh and s.tcp_calibrated) else ('예시 데이터' if s.demo else 'FK 추정')
        return pose, f'{src}{warn}'

    def _sync_board_ui(self):
        self._syncing = True
        method = self.data['board'].get('calib_method', '3point')
        self.calib_combo.setCurrentText(method)
        pts = self.data['board']['points']
        for key in BOARD_KEYS:
            name_lbl, pose_lbl, cap_btn, clr_btn = self.board_rows[key]
            active = (key != 'p_xy') or (method == '4point')
            for w in (name_lbl, pose_lbl, cap_btn, clr_btn):
                w.setVisible(active)
            pose_lbl.setText(format_pose(pts.get(key)))
        self._syncing = False

    def _lane_label(self, lane):
        tag = '✓' if lane.get('pick_pose') else '·'
        return f"{tag} {lane['id']} ({lane['block_type']} / {lane['color']})"

    def _sync_lanes_ui(self, select_idx=None):
        self._syncing = True
        lanes = self.data['lanes']
        cur = self.lane_combo.currentIndex() if select_idx is None else select_idx
        self.lane_combo.clear()
        for lane in lanes:
            self.lane_combo.addItem(self._lane_label(lane))
        has = len(lanes) > 0
        for w in (self.lane_id_edit, self.lane_type_combo, self.lane_color_combo,
                  self.z_min_spin, self.z_max_spin, self.lane_cap_btn, self.lane_clr_btn):
            w.setEnabled(has)
        if has:
            idx = max(0, min(cur if cur >= 0 else 0, len(lanes) - 1))
            self.lane_combo.setCurrentIndex(idx)
            lane = lanes[idx]
            self.lane_id_edit.setText(lane['id'])
            self.lane_type_combo.setCurrentText(lane['block_type'])
            self.lane_color_combo.setCurrentText(lane['color'])
            zr = lane.get('top_z_range') or DEFAULT_TOP_Z_RANGE
            self.z_min_spin.setValue(float(zr[0]))
            self.z_max_spin.setValue(float(zr[1]))
            self.lane_pose_lbl.setText(format_pose(lane.get('pick_pose')))
        else:
            self.lane_id_edit.setText('')
            self.lane_pose_lbl.setText('레인 없음 (+ 추가를 눌러 생성)')
        self._syncing = False

    # ---- 이벤트 핸들러 -----------------------------------------------------
    def _on_calib_changed(self, method):
        if self._syncing:
            return
        self.data['board']['calib_method'] = method
        self._dirty = True
        self._refresh_path_label()
        self._sync_board_ui()

    def _capture_board(self, key):
        pose, src = self._current_pose()
        if pose is None:
            return
        self.data['board']['points'][key] = pose
        self._dirty = True
        self._refresh_path_label()
        self._sync_board_ui()
        self._set_status(f'{key} 캡처 완료 ({src})', theme.OK if '주의' not in src else theme.WARN)

    def _clear_board(self, key):
        self.data['board']['points'][key] = None
        self._dirty = True
        self._refresh_path_label()
        self._sync_board_ui()
        self._set_status(f'{key} 초기화됨')

    def _on_lane_selected(self, idx):
        if self._syncing or idx < 0 or idx >= len(self.data['lanes']):
            return
        self._sync_lanes_ui(select_idx=idx)

    def _on_lane_meta_changed(self):
        if self._syncing:
            return
        idx = self.lane_combo.currentIndex()
        if idx < 0 or idx >= len(self.data['lanes']):
            return
        lane = self.data['lanes'][idx]
        lane['id'] = self.lane_id_edit.text().strip() or f'lane_{idx + 1}'
        lane['block_type'] = self.lane_type_combo.currentText().strip() or '2x2'
        lane['color'] = self.lane_color_combo.currentText().strip() or 'red'
        lane['top_z_range'] = [round(self.z_min_spin.value(), 2), round(self.z_max_spin.value(), 2)]
        self.lane_combo.setItemText(idx, self._lane_label(lane))
        self._dirty = True
        self._refresh_path_label()

    def _add_lane(self):
        existing = {l['id'] for l in self.data['lanes']}
        n = len(self.data['lanes']) + 1
        while f'lane_{n}' in existing:
            n += 1
        self.data['lanes'].append({
            'id': f'lane_{n}',
            'block_type': '2x2',
            'color': 'red',
            'pick_pose': None,
            'top_z_range': list(DEFAULT_TOP_Z_RANGE),
        })
        self._dirty = True
        self._refresh_path_label()
        self._sync_lanes_ui(select_idx=len(self.data['lanes']) - 1)
        self._set_status(f'lane_{n} 추가됨 (총 {len(self.data["lanes"])}개 레인)')

    def _delete_lane(self):
        idx = self.lane_combo.currentIndex()
        if idx < 0 or idx >= len(self.data['lanes']):
            return
        removed = self.data['lanes'].pop(idx)
        self._dirty = True
        self._refresh_path_label()
        self._sync_lanes_ui(select_idx=max(0, idx - 1))
        self._set_status(f"{removed['id']} 삭제됨")

    def _capture_lane(self):
        idx = self.lane_combo.currentIndex()
        if idx < 0 or idx >= len(self.data['lanes']):
            return
        pose, src = self._current_pose()
        if pose is None:
            return
        lane = self.data['lanes'][idx]
        lane['pick_pose'] = pose
        self._dirty = True
        self._refresh_path_label()
        self._sync_lanes_ui(select_idx=idx)
        self._set_status(f"{lane['id']} 캡처 완료 ({src})", theme.OK if '주의' not in src else theme.WARN)

    def _clear_lane_pose(self):
        idx = self.lane_combo.currentIndex()
        if idx < 0 or idx >= len(self.data['lanes']):
            return
        lane = self.data['lanes'][idx]
        lane['pick_pose'] = None
        self._dirty = True
        self._refresh_path_label()
        self._sync_lanes_ui(select_idx=idx)
        self._set_status(f"{lane['id']} 좌표 초기화됨")

    def _on_load(self):
        path, _ = QFileDialog.getOpenFileName(
            self, 'station.yaml 불러오기', os.path.dirname(os.path.abspath(self.path)),
            'YAML Files (*.yaml *.yml);;All Files (*)')
        if not path:
            return
        try:
            self.data = load_station(path)
            self.path = path
            self._dirty = False
            self._refresh_path_label()
            self._sync_board_ui()
            self._sync_lanes_ui(select_idx=0)
            self._set_status(f'불러옴: {os.path.basename(path)} (레인 {len(self.data["lanes"])}개)', theme.INFO)
        except Exception as e:
            self._set_status(f'불러오기 실패: {e}', theme.STOP)

    def _on_save(self):
        self._save_to(self.path)

    def _on_save_as(self):
        path, _ = QFileDialog.getSaveFileName(
            self, 'station.yaml 저장', self.path,
            'YAML Files (*.yaml *.yml);;All Files (*)')
        if path:
            self._save_to(path)

    def _save_to(self, path):
        try:
            tcp_name = self._snap.info.get('tcp_name') if self._snap else None
            saved = save_station(path, self.data, tcp_name=tcp_name)
            self.path = saved
            self._dirty = False
            self._refresh_path_label()
            self._set_status(f'저장 완료: {saved}', theme.OK)
        except Exception as e:
            self._set_status(f'저장 실패: {e}', theme.STOP)
