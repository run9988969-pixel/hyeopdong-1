from PyQt5.QtWidgets import QGridLayout, QHBoxLayout, QVBoxLayout

from .. import theme
from ..core.plugin import Panel
from ..widgets import Bar, TimeChart, label, set_color, value


class ForcePanel(Panel):
    title, area, order, stretch = '외력', 'bottom', 10, 2
    AXES = (('Fx', 'N', 50), ('Fy', 'N', 50), ('Fz', 'N', 50), ('Mx', 'Nm', 10), ('My', 'Nm', 10), ('Mz', 'Nm', 10))

    def build(self):
        self.note.setText('TCP 기준, 베이스 좌표계')
        self.mag, self.status = label('–', 'big'), label('', 'sub')
        head = QHBoxLayout()
        head.addWidget(self.mag)
        head.addSpacing(8)
        head.addWidget(self.status, 1)
        limit = self.cfg['warn_force_n']
        self.chart = TimeChart(theme.PINK, limit=limit, limit_text=f'경고 기준 {limit:.0f} N')
        head.setContentsMargins(0, 0, 0, 0)
        left, grid, row = QVBoxLayout(), QGridLayout(), QHBoxLayout()
        left.addLayout(head)
        left.addWidget(self.chart, 1)
        grid.setVerticalSpacing(0)
        left.setSpacing(2)
        self.rows = []
        for i, (n, _, _) in enumerate(self.AXES):
            bar, val = Bar(theme.PINK, centered=True), value(width=80)
            grid.addWidget(label(n), i, 0)
            grid.addWidget(bar, i, 1)
            grid.addWidget(val, i, 2)
            self.rows.append((bar, val))
        row.setSpacing(28)
        row.addLayout(left, 3)
        row.addLayout(grid, 2)
        self.body.addLayout(row, 1)

    def refresh(self, s):
        self.chart.set(s.force_history, s.now)
        fresh = s.connected and s.force_fresh
        dim = theme.TEXT if fresh else theme.DIM
        set_color(self.mag, dim)
        self.mag.setText('–' if s.force is None else f'{s.force_mag:.1f} N')
        if not s.connected:
            text, color = '연결 안 됨', theme.DIM
        elif s.force is None:
            text, color = '측정값을 기다리는 중', theme.SUB
        elif not fresh:
            text, color = f'▲ {s.force_age:.0f}초 전 값 (드라이버 응답 대기)', theme.WARN
        elif s.system == 'virtual' and not s.demo:
            text, color = '시뮬레이션 값이라 실제 외력이 아님', theme.INFO
        elif s.force_mag > self.cfg['warn_force_n']:
            text, color = '합력 ▲ 경고 기준 초과', theme.STOP
        else:
            text, color = '합력, 경고 기준 이내', theme.SUB
        self.status.setText(text)
        set_color(self.status, color)
        for (bar, val), (_, unit, full), v in zip(self.rows, self.AXES, s.force or [None] * 6):
            bar.set((v or 0) / full, theme.PINK if fresh else '#6b747b')
            val.setText('–' if v is None else f'{round(v, 1) + 0.0:+.1f} {unit}')
            set_color(val, dim)
