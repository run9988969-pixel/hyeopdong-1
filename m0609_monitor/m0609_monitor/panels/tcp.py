from PyQt5.QtCore import Qt
from PyQt5.QtWidgets import QGridLayout

from .. import theme
from ..core.plugin import Panel
from ..widgets import label, value


class TcpPanel(Panel):
    title, area, order, stretch = 'TCP 위치와 자세', 'right', 20, 0

    def build(self):
        grid = QGridLayout()
        grid.setVerticalSpacing(0)
        self.cells = []
        for col, (names, unit) in enumerate((('XYZ', 'mm'), ('ABC', '°'))):
            for row, n in enumerate(names):
                color = (theme.AX_X, theme.AX_Y, theme.AX_Z)[row] if col == 0 else 'transparent'
                c = col * 5
                grid.addWidget(label('●', color=color), row, c)
                grid.addWidget(label(n), row, c + 1)
                v = value(width=110)
                v.setStyleSheet('font-size: 19px;')
                grid.addWidget(v, row, c + 2)
                grid.addWidget(label(unit, 'note'), row, c + 3)
                self.cells.append(v)
            grid.setColumnStretch(col * 5 + 4, 1)
        self.body.addLayout(grid)
        self.where = label('', 'note')
        self.body.addWidget(self.where)

    def refresh(self, s):
        self.note.setText(f'베이스 좌표계, 속도 {s.speed:.0f} mm/s')
        vals = [None] * 6 if s.tcp is None else [*(s.tcp[:3, 3] * 1000), *s.abc]
        for w, v in zip(self.cells, vals):
            w.setText('–' if v is None else f'{round(float(v), 1) + 0.0:.1f}')
        name = s.info.get('tcp_name')
        if not s.connected:
            text = '마지막으로 받은 값' if s.tcp is not None else ''
        elif name:
            text = f'TCP 설정: {name}'
        elif name == '':
            text = 'TCP 설정 없음: 플랜지(손목 끝) 기준'
        else:
            text = 'TCP 설정 확인 중' + ('' if s.tcp_calibrated else ': 지금은 플랜지(손목 끝) 기준')
        self.where.setText(text)
