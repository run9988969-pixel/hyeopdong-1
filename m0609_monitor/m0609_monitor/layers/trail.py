import time
from collections import deque

import numpy as np

from .. import theme
from ..core.plugin import Layer
from ..scene.primitives import Polyline


class Trail(Layer):
    title, color, order = '이동 궤적', theme.YELLOW, 30
    KEEP_SEC = 20.0

    def build(self, scene):
        self.pts, self.calibrated = deque(), None
        self.line = scene.add(self, Polyline(theme.YELLOW, 3))

    def refresh(self, s):
        now = time.monotonic()
        if not s.connected or s.tcp is None or s.tcp_calibrated != self.calibrated:
            self.pts.clear()        # TCP 기준이 바뀌면 이전 궤적과 잇지 않는다
            self.calibrated = s.tcp_calibrated
        if s.connected and s.tcp is not None:
            p = s.tcp[:3, 3]
            if not self.pts or np.linalg.norm(p - self.pts[-1][1]) > 0.002:
                self.pts.append((now, p.copy()))
        while self.pts and now - self.pts[0][0] > self.KEEP_SEC:
            self.pts.popleft()
        self.line.actor.SetVisibility(self.visible and len(self.pts) > 1)
        if len(self.pts) > 1:
            self.line.set(np.array([x for _, x in self.pts]))
