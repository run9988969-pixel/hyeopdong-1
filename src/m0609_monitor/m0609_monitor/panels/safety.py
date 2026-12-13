from PyQt5.QtCore import Qt
from PyQt5.QtWidgets import QGridLayout, QHBoxLayout, QVBoxLayout

from .. import theme
from ..core.plugin import Panel
from ..core.state import STATES
from ..widgets import label, rule

ICON = {'ok': '●', 'warn': '▲', 'stop': '■', 'unknown': '▲', 'lost': '○'}
LOG = {'info': ('●', '#7d888f'), 'warn': ('▲', theme.WARN), 'err': ('■', theme.STOP)}
TARGET = {'real': ('실제 로봇', '실물이 움직입니다', theme.REAL), 'virtual': ('시뮬레이션', '실물은 움직이지 않습니다', theme.INFO),
          None: ('확인 안 됨', '실제 로봇일 수 있습니다', theme.WARN)}


class SafetyPanel(Panel):
    title, area, order, stretch = '안전 상태', 'right', 10, 1
    LOG_ROWS = 3

    def build(self):
        self.note.setText('상태 표시')
        row = QHBoxLayout()
        head = label('연결 대상', 'sub')
        head.setFixedWidth(116)
        self.target, self.target_note = label(), label('', 'note')
        self.target.setStyleSheet('font-size: 18px;')
        row.addWidget(head)
        row.addWidget(self.target)
        row.addWidget(self.target_note, 1)
        self.body.addLayout(row)
        self.body.addWidget(rule())

        row = QHBoxLayout()
        self.icon, self.name, self.code = label(), label(), label('', 'sub')
        self.code.setWordWrap(True)
        col = QVBoxLayout()
        col.setSpacing(0)
        col.addWidget(self.name)
        col.addWidget(self.code)
        row.addWidget(self.icon)
        row.addSpacing(8)
        row.addLayout(col, 1)
        self.body.addLayout(row)

        grid = QGridLayout()
        grid.setVerticalSpacing(0)
        grid.setColumnMinimumWidth(0, 110)
        grid.setColumnStretch(1, 1)
        self.rows = []
        for i in range(3):
            k, v = label('', 'sub'), label()
            grid.addWidget(k, i, 0)
            grid.addWidget(v, i, 1)
            self.rows.append((k, v))
        self.body.addLayout(grid)
        self.body.addWidget(rule())
        self.logs = []
        for _ in range(self.LOG_ROWS):
            w = label()
            w.setTextFormat(Qt.RichText)
            self.logs.append(w)
            self.body.addWidget(w)
        self.body.addStretch(1)
        self._style = None

    def refresh(self, s):
        name, note, color = TARGET[s.system if s.connected else None]
        if s.demo:
            name, note, color = '예시 데이터', '로봇과 연결되지 않은 화면입니다', theme.INFO
        elif not s.connected:
            name, note, color = '없음', '로봇 값이 들어오지 않습니다', theme.DIM
        self.target.setText(name)
        self.target_note.setText(note)

        g, st = s.grade, STATES.get(s.state, (f'코드 {s.state}', '알 수 없는 상태', 'warn'))
        if g == 'lost':
            text, code = '연결 안 됨', f"/{self.cfg['namespace']}/joint_states 값을 기다리는 중"
        elif g == 'unknown':
            text = '움직이는 중' if s.moving else '상태 확인 중'
            code = '드라이버 응답을 기다리는 중' if s.state is None else f'드라이버 응답 대기, 마지막 상태 {s.state_age:.0f}초 전: {st[1]}'
        else:
            text, code = st[1], f'{st[0]} ({s.state})'
            if not s.state_fresh:
                code += f', {s.state_age:.0f}초 전 확인'
        self.icon.setText(ICON[g])
        self.name.setText(text)
        self.code.setText(code)

        stop = s.last_stop
        alarm = f'{s.last_alarm.clock}  {s.last_alarm.text}' if s.last_alarm else '없음'
        if g == 'stop' and stop:
            force = f'{stop.force:.1f} N' if stop.force is not None else '측정값 없음'
            pos = 'X {:.0f} / Y {:.0f} / Z {:.0f} mm'.format(*stop.tcp) if stop.tcp else '측정값 없음'
            data = (('멈춘 순간 외력', force), ('멈춘 위치', pos), ('알람', alarm))
        else:
            data = (('마지막 멈춤', f'{stop.clock}  {stop.name}' if stop else '없음'), ('알람', alarm), ('', ''))
        for (k, v), (kt, vt) in zip(self.rows, data):
            k.setText(kt)
            v.setText(vt)
            v.setToolTip(vt)
            k.setVisible(bool(kt))
            v.setVisible(bool(kt))

        for i, w in enumerate(self.logs):
            if i < len(s.events):
                e = s.events[i]
                icon, c = LOG[e.level]
                w.setText(f'<span style="color:{theme.DIM}">{e.clock}</span>&nbsp;&nbsp;'
                          f'<span style="color:{c}">{icon}</span>&nbsp;&nbsp;{e.text}')
            else:
                w.setText('')

        if self._style != (g, color):
            self._style = (g, color)
            self.icon.setStyleSheet(f'color: {theme.GRADE[g]}; font-size: 24px;')
            self.name.setStyleSheet(f'color: {theme.GRADE[g]}; font-size: 23px; font-weight: 700;')
            self.target.setStyleSheet(f'color: {color}; font-size: 18px; font-weight: 700;')
            self.setProperty('alert', g == 'stop')
            self.style().unpolish(self)
            self.style().polish(self)
