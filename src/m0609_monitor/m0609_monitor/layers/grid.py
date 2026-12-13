import numpy as np

from ..core.plugin import Layer
from ..scene.primitives import Polyline


class Grid(Layer):
    title, color, order = '바닥 격자', '#6b747b', 90

    def build(self, scene):
        z = self.cfg['floor_z_mm'] / 1000
        for major, color in ((False, '#2f3438'), (True, '#4a5157')):
            pts = []
            for i in range(-10, 11):
                if (i % 5 == 0) != major:
                    continue
                k = i / 10
                pts += [(k, -1, z), (k, 1, z), (-1, k, z), (1, k, z)]
            scene.add(self, Polyline(color, 1.2, segments=True).set(np.array(pts)))
