"""3D 화면"""
import vtk
import vtkmodules.qt
vtkmodules.qt.PyQtImpl = 'PyQt5'
from vtkmodules.qt.QVTKRenderWindowInteractor import QVTKRenderWindowInteractor  # noqa: E402

from .. import theme  # noqa: E402
from .primitives import rgb  # noqa: E402

VIEWS = {     # 이름: (카메라 위치, 보는 곳, 위쪽 방향)
    '입체': ((2.35, -2.4, 1.45), (0.12, 0.0, 0.33), (0, 0, 1)),
    '위': ((0.1, 0, 3.6), (0.1, 0, 0.3), (1, 0, 0)),
    '앞': ((3.5, 0, 0.45), (0, 0, 0.45), (0, 0, 1)),
    '옆': ((0.15, -3.5, 0.45), (0.15, 0, 0.45), (0, 0, 1)),
}


class Scene(QVTKRenderWindowInteractor):
    def __init__(self, parent=None):
        super().__init__(parent)
        self.ren, self.overlay = vtk.vtkRenderer(), vtk.vtkRenderer()
        self.ren.SetBackground(*rgb(theme.BG))
        win = self.GetRenderWindow()
        win.SetMultiSamples(4)
        win.SetNumberOfLayers(2)
        self.overlay.SetLayer(1)            # 로봇에 가리지 않는 층
        self.overlay.InteractiveOff()
        self.overlay.SetActiveCamera(self.ren.GetActiveCamera())
        win.AddRenderer(self.ren)
        win.AddRenderer(self.overlay)
        for ren in (self.ren, self.overlay):
            ren.AutomaticLightCreationOff()
            for pos, power in (((2, -1.5, 3), 0.75), ((-2, -2, 1.5), 0.3), ((0, 3, 2), 0.3)):
                light = vtk.vtkLight()
                light.SetPosition(*pos)
                light.SetFocalPoint(0.2, 0, 0.4)
                light.SetIntensity(power)
                ren.AddLight(light)
        self.SetInteractorStyle(vtk.vtkInteractorStyleTerrain())
        self.ren.GetActiveCamera().SetViewAngle(23)
        self.set_view('입체')

    def add(self, layer, *items, overlay=False):
        """도형을 화면에 넣고 레이어에 등록한다. items는 actor 또는 .actor를 가진 도형."""
        for it in items:
            a = getattr(it, 'actor', it)
            (self.overlay if overlay else self.ren).AddActor(a)
            layer.actors.append(a)
        return items[0] if len(items) == 1 else items

    def set_view(self, name):
        pos, focal, up = VIEWS[name]
        cam = self.ren.GetActiveCamera()
        cam.SetPosition(*pos)
        cam.SetFocalPoint(*focal)
        cam.SetViewUp(*up)

    def draw(self):
        self.ren.ResetCameraClippingRange()
        self.GetRenderWindow().Render()

    # VTK 기본 단축키(q 종료, w 와이어프레임 등)가 눌리지 않게 막는다
    def keyPressEvent(self, e):
        e.ignore()

    def keyReleaseEvent(self, e):
        e.ignore()
