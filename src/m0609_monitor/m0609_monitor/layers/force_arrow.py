import numpy as np

from .. import theme
from ..core.plugin import Layer
from ..scene.primitives import Arrow, Text


class ForceArrow(Layer):
    """TCP에 작용하는 외력의 방향과 크기. 값이 오래됐으면 숨긴다."""
    title, color, order = '외력', theme.PINK, 50
    MIN_N = 1.0

    def build(self, scene):
        self.arrow = scene.add(self, Arrow(theme.PINK, 0.035, 0.095, 0.26))
        self.text = scene.add(self, Text('', '#ffffff', 15, box=True), overlay=True)

    def refresh(self, s):
        on = self.visible and s.connected and s.tcp is not None and s.force_fresh and s.force_mag >= self.MIN_N
        for a in self.actors:
            a.SetVisibility(on)
        if not on:
            return
        f, p = np.array(s.force[:3]), s.tcp[:3, 3]
        length = min(0.45, 0.12 + s.force_mag / 50 * 0.24)
        d = f / s.force_mag
        self.arrow.set(p, d, length)
        self.text.set(p + d * length + (0, 0, 0.03), f' 외력 {s.force_mag:.1f} N ')
