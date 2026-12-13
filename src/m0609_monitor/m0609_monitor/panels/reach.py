from PyQt5.QtWidgets import QGridLayout, QHBoxLayout, QVBoxLayout

from .. import theme
from ..core.plugin import Panel
from ..core.robot import Reach
from ..widgets import Bar, label, value


class ReachPanel(Panel):
    title, area, order, stretch = '구동 한계 거리', 'right', 30, 0
    SCALE = 0.6     # 막대 끝 = 600 mm

    def build(self):
        self.note.setText('현재 자세를 유지하고 이동할 때 남은 거리')
        row, left, grid = QHBoxLayout(), QVBoxLayout(), QGridLayout()
        row.setSpacing(24)
        self.pct, self.bar, self.dist = label('–', 'big'), Bar(), label('', 'note')
        left.setSpacing(4)
        for w in (self.pct, label('팔을 편 정도'), self.bar, self.dist):
            left.addWidget(w)
        left.addStretch(1)
        grid.setVerticalSpacing(0)
        self.rows = {}
        for i, n in enumerate(Reach.DIRS):
            bar, val = Bar(), value(width=120)
            grid.addWidget(label(n), i, 0)
            grid.addWidget(bar, i, 1)
            grid.addWidget(val, i, 2)
            self.rows[n] = (bar, val)
        row.addLayout(left, 2)
        row.addLayout(grid, 5)
        self.body.addLayout(row)

    def refresh(self, s):
        if s.reach is None:
            return
        r, warn = s.reach, self.cfg['warn_margin_mm']
        self.pct.setText(f'{r.ratio * 100:.0f}%')
        self.bar.set(r.ratio, theme.WARN if r.ratio > 0.95 else theme.BLUE)
        self.dist.setText(f'어깨–손목 {r.distance * 1000:.0f} / {r.r_max * 1000:.0f} mm')
        for n, (bar, val) in self.rows.items():
            m, floor = r.margins[n]
            mm, low = m * 1000, m * 1000 < warn
            text = '600 mm 이상' if mm > 600 else f'{mm:.0f} mm' + (' 바닥' if floor else '')
            val.setText(('▲ ' if low else '') + text)
            bar.set(m / self.SCALE, '#d28e05' if low else theme.BLUE)
