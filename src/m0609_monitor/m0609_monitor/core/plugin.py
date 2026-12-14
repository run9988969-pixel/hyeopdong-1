"""패널과 3D 레이어의 기본 틀, 그리고 폴더에서 자동으로 찾아 오는 기능"""
import importlib
import pkgutil
import traceback

from PyQt5.QtCore import Qt
from PyQt5.QtWidgets import QFrame, QHBoxLayout, QSizePolicy, QVBoxLayout

from ..widgets import label


class Panel(QFrame):
    """화면 패널 하나. panels/ 폴더에 이 클래스를 상속한 파일을 넣으면 자동으로 나타난다.

    title   패널 제목
    area    놓을 자리: 'right'(오른쪽) 또는 'bottom'(아래)
    order   자리 안에서의 순서 (작을수록 앞)
    stretch 남는 공간을 나눠 갖는 비율
    """
    title, area, order, stretch = '제목', 'bottom', 100, 1

    def __init__(self, cfg):
        super().__init__()
        self.cfg = cfg
        self.setObjectName('panel')
        self.body = QVBoxLayout(self)
        self.body.setContentsMargins(16, 8, 16, 10)
        self.body.setSpacing(4)
        head = QHBoxLayout()
        self.note = label('', 'note', align=Qt.AlignRight | Qt.AlignVCenter)
        title = label(self.title, 'title')
        for w in (title, self.note):
            w.setSizePolicy(w.sizePolicy().horizontalPolicy(), QSizePolicy.Fixed)
        head.addWidget(title)
        head.addWidget(self.note, 1)
        self.body.addLayout(head)
        self.build()

    def build(self):
        """화면 구성. self.body에 위젯을 추가한다."""

    def setup(self, source):
        """추가 토픽이나 서비스가 필요하면 source.subscribe() / source.poll()을 부른다."""

    def setup_command(self, cmd):
        """제어 명령이 필요한 패널만 구현한다. --enable-control이 꺼져 있으면 cmd는 None."""

    def refresh(self, s):
        """주기적으로 불린다. s는 core.state.Snapshot."""

    def fail(self, error):
        self.note.setText(f'오류: {error}')


class Layer:
    """3D 화면의 표시 요소 하나. layers/ 폴더에 넣으면 켜고 끄는 버튼과 함께 나타난다."""
    title, color, order, visible = '이름', '#ffffff', 100, True
    toggle = True       # False면 버튼 없이 항상 표시

    def __init__(self, cfg):
        self.cfg, self.actors = cfg, []

    def build(self, scene):
        """scene에 물체를 추가하고 self.actors에 넣는다."""

    def refresh(self, s):
        """주기적으로 불린다."""

    def set_visible(self, on):
        self.visible = on
        for a in self.actors:
            a.SetVisibility(on)


def discover(package, base):
    """package 안의 모든 파일에서 base를 상속한 클래스를 찾는다. 오류가 있는 파일은 건너뛴다."""
    found = []
    for m in pkgutil.iter_modules(package.__path__):
        if m.name.startswith('_'):
            continue
        try:
            mod = importlib.import_module(f'{package.__name__}.{m.name}')
        except Exception:
            print(f'[모듈 오류] {m.name}을(를) 불러오지 못했습니다.')
            traceback.print_exc()
            continue
        found += [c for c in vars(mod).values() if isinstance(c, type) and issubclass(c, base)
                  and c is not base and c.__module__ == mod.__name__]
    return sorted(found, key=lambda c: (c.order, c.__name__))
