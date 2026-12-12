"""M0609 + RG2 모니터 실행 파일

  ros2 run m0609_monitor monitor           로봇(또는 에뮬레이터)에 연결
  ros2 run m0609_monitor monitor --demo    로봇 없이 예시 데이터로 화면 확인
  ros2 run m0609_monitor monitor --web     브라우저로 보기 (http://localhost:8609)
"""
import argparse
import os
import signal
import sys
import traceback
from datetime import datetime

os.environ.setdefault('QT_QPA_PLATFORM', 'xcb')     # VTK는 Wayland에서 직접 그릴 수 없다

from PyQt5.QtCore import Qt, QTimer  # noqa: E402
from PyQt5.QtGui import QColor, QIcon, QPainter, QPixmap  # noqa: E402
from PyQt5.QtWidgets import (QAction, QApplication, QButtonGroup, QHBoxLayout, QLabel, QLineEdit,  # noqa: E402
                             QMainWindow, QMenu, QPushButton, QVBoxLayout, QWidget)

from . import layers, panels, theme  # noqa: E402
from .core import config  # noqa: E402
from .core.plugin import Layer, Panel, discover  # noqa: E402
from .core.recorder import Recorder  # noqa: E402
from .core.robot import Robot  # noqa: E402
from .core.state import STATES, Store  # noqa: E402
from .scene.view import VIEWS, Scene  # noqa: E402
from .widgets import label, set_color  # noqa: E402

TARGET = {'real': '실제 로봇', 'virtual': '시뮬레이션', None: '확인 안 됨'}


def dot(color):
    px = QPixmap(20, 20)
    px.fill(Qt.transparent)
    p = QPainter(px)
    p.setRenderHint(QPainter.Antialiasing)
    p.setPen(Qt.NoPen)
    p.setBrush(QColor(color))
    p.drawEllipse(3, 3, 14, 14)
    p.end()
    return QIcon(px)


class Window(QMainWindow):
    UI_MS = 50

    def __init__(self, cfg, robot, store, source):
        super().__init__()
        self.cfg, self.store, self.source = cfg, store, source
        self.broken = set()
        self.rec = Recorder(cfg['log_dir'])
        self.setWindowTitle('M0609 + RG2 모니터')
        root = QWidget(objectName='root')
        self.setCentralWidget(root)
        outer = QVBoxLayout(root)
        outer.setContentsMargins(0, 0, 0, 0)
        outer.setSpacing(0)

        self.scene = Scene(root)
        self.scene.robot = robot
        self.layers, self.panels = [], []
        outer.addWidget(self._header())
        body = QVBoxLayout()
        body.setContentsMargins(14, 10, 14, 12)
        body.setSpacing(10)
        outer.addLayout(body, 1)
        top, right, strip = QHBoxLayout(), QVBoxLayout(), QWidget()
        bottom = QHBoxLayout(strip)
        bottom.setContentsMargins(0, 0, 0, 0)
        strip.setFixedHeight(246)
        top.setSpacing(14)
        top.addWidget(self._view_area(), 3)
        top.addLayout(right, 2)
        for lay in (right, bottom):
            lay.setSpacing(10)
        body.addLayout(top, 1)
        body.addWidget(strip)

        areas = {'right': right, 'bottom': bottom}
        for cls in discover(panels, Panel):
            p = self._try(cls.__name__, lambda: cls(cfg))
            if p is None:
                continue
            self._try(cls.__name__, lambda: p.setup(source))
            self.panels.append(p)
            areas[p.area].addWidget(p, p.stretch)
            act = QAction(p.title, self.menu, checkable=True, checked=True)
            act.toggled.connect(p.setVisible)
            self.menu.addAction(act)

        self.timer = QTimer(self)
        self.timer.timeout.connect(self.tick)

    # ---- 화면 구성 ---------------------------------------------------------
    def _header(self):
        w = QWidget(objectName='header')
        w.setAttribute(Qt.WA_StyledBackground)
        row = QHBoxLayout(w)
        row.setContentsMargins(20, 8, 14, 8)
        row.setSpacing(24)
        title = label('M0609 + RG2 모니터')
        title.setStyleSheet('font-size: 18px; font-weight: 700;')
        row.addWidget(title)
        self.head = {}
        for key, text in (('ns', '네임스페이스'), ('link', '연결'), ('target', '대상'), ('mode', '모드'), ('speed', '운전 속도')):
            box = QHBoxLayout()
            box.setSpacing(6)
            self.head[key] = label('–')
            box.addWidget(label(text, 'sub'))
            box.addWidget(self.head[key])
            row.addLayout(box)
        self.head['ns'].setText('/' + self.cfg['namespace'])
        row.addStretch(1)
        # 영상과 로그의 시각을 맞추기 위한 시계
        self.clock = label(align=Qt.AlignRight | Qt.AlignVCenter)
        self.clock.setStyleSheet('font-size: 20px; font-weight: 700;')
        self.clock.setFixedWidth(240)
        row.addWidget(self.clock)
        # 실행한 프로그램 이름 등. 시작할 때 저장되고, 기록 중에 Enter를 누르면 메모가 추가된다
        self.memo = QLineEdit()
        self.memo.setPlaceholderText('실행한 프로그램 · 메모')
        self.memo.setMaxLength(100)
        self.memo.setFixedWidth(230)
        self.memo.setToolTip('기록을 시작할 때 함께 저장됩니다. 기록 중에는 Enter를 누르면 메모가 추가됩니다.')
        self.memo.returnPressed.connect(self._add_memo)
        row.addWidget(self.memo)
        self.rec_button = QPushButton()
        self.rec_button.setObjectName('rec')
        self.rec_button.setFixedWidth(150)
        self.rec_button.setFocusPolicy(Qt.TabFocus)
        self.rec_button.clicked.connect(self._toggle_rec)
        self._show_rec()
        row.addWidget(self.rec_button)
        button = QPushButton('패널 표시 ▾')
        self.menu = QMenu(button)
        button.setMenu(self.menu)
        row.addWidget(button)
        return w

    def _view_area(self):
        w = QWidget()
        col, bar = QVBoxLayout(w), QHBoxLayout()
        col.setContentsMargins(0, 0, 0, 0)
        col.setSpacing(6)
        bar.setSpacing(6)
        for cls in discover(layers, Layer):
            layer = cls(self.cfg)
            if self._try(cls.__name__, lambda: layer.build(self.scene) or True) is None:
                continue
            self.layers.append(layer)
            if layer.toggle:
                b = QPushButton(dot(layer.color), layer.title, checkable=True, checked=True)
                b.setProperty('toggle', True)
                b.setFocusPolicy(Qt.TabFocus)
                b.toggled.connect(layer.set_visible)
                bar.addWidget(b)
        bar.addStretch(1)
        group = QButtonGroup(self)
        for i, name in enumerate(VIEWS):
            b = QPushButton(name, checkable=False)
            b.setFocusPolicy(Qt.TabFocus)
            b.clicked.connect(lambda _, n=name: self.scene.set_view(n))
            group.addButton(b)
            bar.addWidget(b)
        col.addLayout(bar)
        self.banner = QLabel()
        self.banner.setFixedHeight(28)
        self.rec_note = label(align=Qt.AlignRight | Qt.AlignVCenter)
        line = QHBoxLayout()
        line.addWidget(self.banner, 1)
        line.addWidget(self.rec_note)
        col.addLayout(line)
        col.addWidget(self.scene, 1)
        w.setMinimumSize(560, 360)
        return w

    # ---- 갱신 -------------------------------------------------------------
    def _try(self, name, fn):
        """모듈 하나가 고장나도 나머지는 계속 동작하게 한다"""
        try:
            return fn()
        except Exception:
            if name not in self.broken:
                self.broken.add(name)
                print(f'[모듈 오류] {name}')
                traceback.print_exc()
            return None

    def _toggle_rec(self):
        if self.rec.on:
            self.rec.stop()
            self._note(f'저장됨: {self._short(self.rec.path)}')
        else:
            try:
                self.rec.start(self.store.snapshot(), self.memo.text())
                self._note(f'기록 중: {self._short(self.rec.path)}')
            except OSError as e:
                self._note(f'기록을 시작할 수 없음: {e.strerror}', theme.STOP)
        self._show_rec()

    def _add_memo(self):
        if not self.rec.on:
            return
        try:
            if self.rec.add_memo(self.memo.text()):
                self._note(f'메모 추가됨: {self.memo.text().strip()}')
        except OSError as e:
            self._note(f'기록 중단: {e.strerror}', theme.STOP)
            self._show_rec()

    @staticmethod
    def _short(path):
        home = os.path.expanduser('~')
        return '~' + path[len(home):] if path.startswith(home + '/') else path

    def _note(self, text, color=theme.SUB):
        self.rec_note.setText(text)
        set_color(self.rec_note, color)

    def _show_rec(self):
        sec = int(self.rec.elapsed)
        text = f'■ 기록 정지 {sec // 60:02d}:{sec % 60:02d}' if self.rec.on else '● 기록 시작'
        if self.rec_button.text() != text:
            self.rec_button.setText(text)
        if self.rec_button.property('on') != self.rec.on:
            self.rec_button.setProperty('on', self.rec.on)
            self.rec_button.style().unpolish(self.rec_button)
            self.rec_button.style().polish(self.rec_button)

    def _record(self, s):
        if not self.rec.on:
            return
        try:
            self.rec.write(s)
        except OSError as e:
            self._note(f'기록 중단: {e.strerror}', theme.STOP)
        self._show_rec()

    def tick(self):
        s = self.store.snapshot()
        self._try('record', lambda: self._record(s))
        now = datetime.now()
        self.clock.setText(now.strftime('%Y-%m-%d %H:%M:%S.') + str(now.microsecond // 100000))
        self._try('header', lambda: self._refresh_header(s))
        for layer in self.layers:
            self._try(type(layer).__name__, lambda: layer.refresh(s))
        for p in self.panels:
            if not p.isVisible():
                continue
            try:
                p.refresh(s)
            except Exception as e:
                p.fail(e)
                name = type(p).__name__
                if name not in self.broken:
                    self.broken.add(name)
                    traceback.print_exc()
        self.scene.draw()

    def _refresh_header(self, s):
        self.head['link'].setText('정상' if s.connected else '끊김')
        set_color(self.head['link'], theme.TEXT if s.connected else theme.STOP)
        target = '예시 데이터' if s.demo else TARGET[s.system] if s.connected else '없음'
        self.head['target'].setText(target)
        color = {'실제 로봇': theme.REAL, '시뮬레이션': theme.INFO, '확인 안 됨': theme.WARN}.get(target, theme.TEXT)
        set_color(self.head['target'], color)
        self.head['mode'].setText({0: '수동', 1: '자동'}.get(s.info.get('mode'), '–'))
        self.head['speed'].setText({0: '일반', 1: '감속'}.get(s.info.get('speed_mode'), '–'))
        text = ''
        if s.grade == 'stop':
            text = f'■ {STATES[s.state][1]}'
            if s.last_stop:
                text += f' ({s.last_stop.clock})'
        elif s.grade == 'lost':
            text = '○ 로봇과 연결되지 않음'
        self.banner.setText(text)
        if s.grade == 'lost' and s.tcp is not None:
            self.banner.setText(text + ', 화면은 마지막으로 받은 값')
        c = theme.STOP if s.grade == 'stop' else theme.WARN
        if self.banner.property('_c') != c:
            self.banner.setProperty('_c', c)
            self.banner.setStyleSheet(f'color: {c}; font-size: 18px; font-weight: 700;')

    def closeEvent(self, e):
        self.timer.stop()
        self.rec.stop()
        self.source.stop()
        self.scene.Finalize()
        super().closeEvent(e)


def main():
    if '--web' in sys.argv[1:]:
        from .web_server import main as web_main
        return web_main()
    ap = argparse.ArgumentParser(description='M0609 + RG2 모니터')
    ap.add_argument('--demo', action='store_true', help='로봇 없이 예시 데이터로 실행')
    ap.add_argument('--ns', help='로봇 네임스페이스 (기본: 설정 파일)')
    ap.add_argument('--config', help='설정 파일 경로')
    args, _ = ap.parse_known_args()
    cfg = config.load(args.config)
    if args.ns:
        cfg['namespace'] = args.ns.strip('/')

    app = QApplication(sys.argv[:1])
    app.setStyleSheet(theme.QSS)
    robot = Robot()
    store = Store(robot, cfg, demo=args.demo)
    if args.demo:
        from .core.demo_source import DemoSource as Source
    else:
        from .core.ros_source import RosSource as Source
    source = Source(store, cfg)
    win = Window(cfg, robot, store, source)
    source.start()
    signal.signal(signal.SIGINT, lambda *_: win.close())
    win.showMaximized()
    win.scene.Initialize()
    win.timer.start(win.UI_MS)
    sys.exit(app.exec_())


if __name__ == '__main__':
    main()
