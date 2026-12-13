import numpy as np
import vtk

from .. import theme
from ..core.plugin import Layer
from ..scene.primitives import Arrow, Polyline, Text, actor


class TcpAxes(Layer):
    title, color, order = 'TCP 축', '#ffffff', 10

    def build(self, scene):
        self.arrows = [Arrow(c) for c in (theme.AX_X, theme.AX_Y, theme.AX_Z)]
        src = vtk.vtkSphereSource()
        src.SetRadius(0.010)
        src.SetThetaResolution(24)
        src.SetPhiResolution(24)
        src.Update()
        self.dot = actor(src.GetOutput(), '#ffffff', ambient=0.8)
        self.drop = Polyline('#9aa4ab', 2, segments=True)
        self.ring = Polyline('#9aa4ab', 2)
        self.text = Text(size=15, box=True)
        scene.add(self, *self.arrows, self.drop, self.ring)
        scene.add(self, self.dot, self.text, overlay=True)

    def refresh(self, s):
        for a in self.actors:
            a.SetVisibility(self.visible and s.tcp is not None)
        if s.tcp is None:
            return
        p, floor = s.tcp[:3, 3], self.cfg['floor_z_mm'] / 1000
        for i, arrow in enumerate(self.arrows):
            arrow.set(p, s.tcp[:3, i], 0.15)
        self.dot.SetPosition(*p)
        z = np.linspace(p[2], floor, 28)
        self.drop.set([(p[0], p[1], v) for v in z])
        t = np.linspace(0, 2 * np.pi, 40)
        self.ring.set(np.c_[p[0] + 0.03 * np.cos(t), p[1] + 0.03 * np.sin(t), np.full(40, floor + 0.002)])
        x, y, zz = p * 1000
        self.text.set(p + s.tcp[:3, 2] * 0.18, f'  TCP  {x:.0f}, {y:.0f}, {zz:.0f} ')
