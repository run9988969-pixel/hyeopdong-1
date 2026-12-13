import numpy as np
from PyQt5.QtWidgets import QGridLayout

from .. import theme
from ..core.plugin import Panel
from ..core.robot import ARM
from ..widgets import Bar, label, value


class JointsPanel(Panel):
    title, area, order, stretch = '관절 한계', 'bottom', 20, 1
    LIMITS = (360, 360, 150, 360, 360, 360)     # M0609 (도), URDF와 같음
    WARN_DEG = 10

    def build(self):
        grid = QGridLayout()
        grid.setVerticalSpacing(5)
        self.rows = []
        for i, lim in enumerate(self.LIMITS):
            bar, val = Bar(centered=True), value(width=64)
            for c, w in enumerate((label(f'J{i + 1}'), bar, val, label(f'±{lim}°', 'note'))):
                grid.addWidget(w, i, c)
            self.rows.append((bar, val))
        self.body.addLayout(grid)
        self.body.addStretch(1)

    def refresh(self, s):
        if not all(n in s.q for n in ARM):
            return
        deg = [float(np.degrees(s.q[n])) for n in ARM]
        left = [lim - abs(d) for d, lim in zip(deg, self.LIMITS)]
        for (bar, val), d, lim, rest in zip(self.rows, deg, self.LIMITS, left):
            low = rest < self.WARN_DEG
            bar.set(d / lim, '#d28e05' if low else theme.BLUE)
            val.setText(('▲' if low else '') + f'{round(d, 1) + 0.0:.1f}°')
        i = int(np.argmin(left))
        self.note.setText(f'가장 가까운 한계: J{i + 1}, {left[i]:.0f}° 남음')
