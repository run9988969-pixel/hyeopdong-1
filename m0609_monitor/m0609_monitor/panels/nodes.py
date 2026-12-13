from PyQt5.QtCore import Qt
from PyQt5.QtWidgets import QHBoxLayout

from .. import theme
from ..core.plugin import Panel
from ..widgets import label, set_color


class NodesPanel(Panel):
    """디스커버리 서버로 보이는 ROS 노드. 다른 PC에서 실행한 프로그램도 보인다."""
    title, area, order, stretch = 'ROS 노드', 'right', 40, 0
    ROWS = 3

    def build(self):
        row = QHBoxLayout()
        head = label('실행 중 프로그램', 'sub')
        head.setFixedWidth(116)
        head.setAlignment(Qt.AlignTop)
        self.progs = label('–')
        self.progs.setWordWrap(True)
        row.addWidget(head)
        row.addWidget(self.progs, 1)
        self.body.addLayout(row)
        self.rows = []
        for _ in range(self.ROWS):
            w = label('', 'note')
            w.setWordWrap(True)
            self.body.addWidget(w)
            self.rows.append(w)

    def refresh(self, s):
        self.progs.setText(', '.join(s.programs) if s.programs else '없음')
        set_color(self.progs, theme.TEXT if s.programs else theme.DIM)
        self.note.setText(f'노드 {len(s.nodes)}개' if s.nodes else '찾는 중')
        for w, e in zip(self.rows, s.node_events + [None] * self.ROWS):
            w.setText('' if e is None else f'{e.clock}  {e.text}')
            w.setVisible(e is not None)
