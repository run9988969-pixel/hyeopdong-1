"""새 패널 견본. 이 파일을 panels/ 안에 다른 이름으로 복사하고 고치면 화면에 나타난다.
(이름이 _로 시작하는 파일은 불러오지 않는다)
"""
from ..core.plugin import Panel
from ..widgets import label


class MyPanel(Panel):
    title, area, order, stretch = '새 패널', 'bottom', 50, 1

    def build(self):
        self.text = label('–', 'big')
        self.body.addWidget(self.text)
        self.body.addStretch(1)

    def setup(self, source):
        # 다른 토픽이 필요할 때만: 최신 메시지가 s.extra['my_key']에 들어온다
        # from std_msgs.msg import Float64
        # source.subscribe(Float64, '/my_topic', 'my_key')
        pass

    def refresh(self, s):
        grip = s.q.get('rg2_finger_joint')
        self.text.setText('–' if grip is None else f'{grip:.2f} rad')
