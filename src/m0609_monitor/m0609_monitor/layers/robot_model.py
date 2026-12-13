import os

from ..core.plugin import Layer
from ..scene.primitives import actor, load_mesh, set_matrix


class RobotModel(Layer):
    title, order, toggle = '로봇', 0, False

    def build(self, scene):
        self.parts, cache = [], {}
        for link, origin, path, scale in scene.robot.visuals:
            if path not in cache:
                cache[path] = load_mesh(path, scale)
            name = os.path.basename(path)
            color = '#e9ebec'
            if '_2_0' in name or '_2_2' in name:
                color = '#c9cdd0'
            if link.startswith('rg2'):
                color = '#3c4247' if 'finger' in link else '#aeb5ba'
            a = scene.add(self, actor(cache[path], color))
            self.parts.append((a, link, origin))

    def refresh(self, s):
        for a, link, origin in self.parts:
            set_matrix(a, s.fk[link] @ origin)
            a.SetVisibility(bool(s.q))
            a.GetProperty().SetOpacity(1.0 if s.connected else 0.35)
