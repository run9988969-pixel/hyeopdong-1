from PyQt5.QtWidgets import QGridLayout

from .. import theme
from ..core.plugin import Panel
from ..widgets import Bar, label, set_color, value


class JointTorquePanel(Panel):
    title, area, order, stretch = '관절 외력', 'bottom', 25, 1
    FULL_NM = 30.0      # 막대가 끝까지 차는 값. 로봇의 허용 한계가 아니다

    def build(self):
        grid = QGridLayout()
        grid.setVerticalSpacing(5)
        self.rows = []
        for i in range(6):
            bar, val = Bar(theme.PINK, centered=True), value('–', width=80)
            for c, w in enumerate((label(f'J{i + 1}'), bar, val)):
                grid.addWidget(w, i, c)
            self.rows.append((bar, val))
        self.body.addLayout(grid)
        self.body.addStretch(1)

    def refresh(self, s):
        for i, (bar, val) in enumerate(self.rows):
            t = None if s.ext_torque is None else s.ext_torque[i]
            bar.set(0 if t is None else t / self.FULL_NM, theme.PINK if s.ext_torque_fresh else theme.DIM)
            val.setText('–' if t is None else f'{round(t, 1) + 0.0:.1f} Nm')
            set_color(val, theme.TEXT if s.ext_torque_fresh else theme.DIM)
        if s.ext_torque is None:
            self.note.setText('값 없음')
        else:
            self.note.setText(f'막대 ±{self.FULL_NM:.0f} Nm' if s.ext_torque_fresh else f'{s.ext_torque_age:.0f}초 전 값')
