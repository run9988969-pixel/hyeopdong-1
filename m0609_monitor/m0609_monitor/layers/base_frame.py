import numpy as np

from .. import theme
from ..core.plugin import Layer
from ..scene.primitives import Arrow, Text


class BaseFrame(Layer):
    title, color, order = '베이스 좌표계', '#aab3b9', 20

    def build(self, scene):
        for d, color, name, text in ((np.eye(3)[0], theme.AX_X, 'X', '#ff8a8b'), (np.eye(3)[1], theme.AX_Y, 'Y', '#63dd78'),
                                     (np.eye(3)[2], theme.AX_Z, 'Z', '#86b2ff')):
            scene.add(self, Arrow(color, 0.026, 0.075).set((0, 0, 0), d, 0.19), overlay=True)
            scene.add(self, Text(name, text, 15).set(d * 0.215), overlay=True)
