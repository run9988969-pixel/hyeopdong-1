import numpy as np
import vtk

from .. import theme
from ..core.plugin import Layer
from ..scene.primitives import Polyline, Text, actor


class ReachDome(Layer):
    """현재 자세를 유지할 때 TCP가 갈 수 있는 한계"""
    title, color, order = '도달 한계', theme.BLUE, 40

    def build(self, scene):
        self.floor = self.cfg['floor_z_mm'] / 1000
        r, t = scene.robot.r_max, np.linspace(0, 2 * np.pi, 121)
        src = vtk.vtkSphereSource()
        src.SetRadius(r)
        src.SetThetaResolution(72)
        src.SetPhiResolution(48)
        src.Update()
        dome = actor(src.GetOutput(), theme.BLUE, 0.09, ambient=0.9)
        dome.GetProperty().FrontfaceCullingOn()     # 안쪽 면만 그려 로봇을 가리지 않게
        self.moving, pts = [dome], []
        for k in range(12):
            a = k * np.pi / 12
            c = np.c_[np.cos(t) * np.cos(a), np.cos(t) * np.sin(a), np.sin(t)] * r
            pts.append(np.stack([c[:-1], c[1:]], 1).reshape(-1, 3))
        wire = Polyline(theme.BLUE, 1, 0.16, segments=True).set(np.concatenate(pts))
        self.moving.append(wire.actor)
        plane = vtk.vtkPlane()
        plane.SetOrigin(0, 0, self.floor)
        plane.SetNormal(0, 0, 1)
        for a in self.moving:
            a.GetMapper().AddClippingPlane(plane)
        unit = np.c_[np.cos(t), np.sin(t), 0 * t]
        self.level, self.foot = Polyline(theme.BLUE, 3).set(unit), Polyline(theme.BLUE, 2, 0.6).set(unit)
        self.text = Text('도달 한계', '#9cc7ff', 14)
        scene.add(self, *self.moving, self.level, self.foot)
        scene.add(self, self.text, overlay=True)

    def _ring(self, line, reach, z):
        rr = reach.r_max ** 2 - (z - reach.center[2]) ** 2
        line.actor.SetVisibility(self.visible and rr > 0)
        if rr > 0:
            line.actor.SetPosition(reach.center[0], reach.center[1], z)
            line.actor.SetScale(rr ** 0.5, rr ** 0.5, 1)
        return rr ** 0.5 if rr > 0 else None

    def refresh(self, s):
        for a in self.actors:
            a.SetVisibility(self.visible and s.reach is not None)
        if s.reach is None:
            return
        for a in self.moving:
            a.SetPosition(*s.reach.center)
        z = s.tcp[2, 3]
        r = self._ring(self.level, s.reach, z)
        self._ring(self.foot, s.reach, self.floor + 0.001)
        self.text.actor.SetVisibility(self.visible and r is not None)
        if r:
            self.text.set((s.reach.center[0] + r * 0.98, s.reach.center[1] + r * 0.2, z + 0.03))
