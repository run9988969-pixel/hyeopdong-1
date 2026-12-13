"""VTK 도형 도우미"""
import os
import subprocess
import xml.etree.ElementTree as ET

import numpy as np
import vtk
from vtk.util.numpy_support import numpy_to_vtk, numpy_to_vtkIdTypeArray


def rgb(hexcode):
    return tuple(int(hexcode[i:i + 2], 16) / 255 for i in (1, 3, 5))


def set_matrix(actor, M):
    m = actor.GetUserMatrix()
    if m is None:
        m = vtk.vtkMatrix4x4()
        actor.SetUserMatrix(m)
    m.DeepCopy(np.asarray(M, float).ravel())


def actor(poly, color, opacity=1.0, lit=True, ambient=0.25):
    mapper = vtk.vtkPolyDataMapper()
    mapper.ScalarVisibilityOff()
    mapper.SetInputData(poly)
    a = vtk.vtkActor()
    a.SetMapper(mapper)
    p = a.GetProperty()
    p.SetColor(*rgb(color))
    p.SetOpacity(opacity)
    p.SetAmbient(ambient)
    p.SetDiffuse(0.8)
    p.SetSpecular(0.15)
    p.SetSpecularPower(20)
    p.SetLighting(lit)
    return a


class Polyline:
    """점 목록을 바꿀 수 있는 선. segments=True면 점 두 개씩 따로 이은 선분."""

    def __init__(self, color, width=2.0, opacity=1.0, segments=False):
        self.poly, self.segments = vtk.vtkPolyData(), segments
        self.actor = actor(self.poly, color, opacity, lit=False)
        self.actor.GetProperty().SetLineWidth(width)

    def set(self, points):
        pts = np.asarray(points, float).reshape(-1, 3)
        vp = vtk.vtkPoints()
        vp.SetData(numpy_to_vtk(pts, deep=1))
        n, cells = len(pts), vtk.vtkCellArray()
        idx = np.arange(n)
        if self.segments:
            idx = idx[:n // 2 * 2].reshape(-1, 2)
            data, count = np.c_[np.full(len(idx), 2), idx].ravel(), len(idx)
        else:
            data, count = np.r_[n, idx], 1 if n > 1 else 0
        if count:
            cells.SetCells(count, numpy_to_vtkIdTypeArray(data.astype(np.int64), deep=1))
        self.poly.SetPoints(vp)
        self.poly.SetLines(cells)
        self.poly.Modified()
        return self


class Arrow:
    """set(시작점, 방향, 길이)로 움직이는 화살표"""

    def __init__(self, color, shaft=0.03, tip=0.075, tip_len=0.24):
        src = vtk.vtkArrowSource()
        src.SetShaftRadius(shaft)
        src.SetTipRadius(tip)
        src.SetTipLength(tip_len)
        src.SetShaftResolution(24)
        src.SetTipResolution(24)
        src.Update()
        self.actor = actor(src.GetOutput(), color, ambient=0.5)

    def set(self, start, direction, length):
        x = np.asarray(direction, float)
        x = x / np.linalg.norm(x)
        side = np.cross(x, (0, 0, 1))
        if np.linalg.norm(side) < 1e-3:
            side = np.array([1.0, 0, 0])
        y = side / np.linalg.norm(side)
        M = np.eye(4)
        M[:3, 0], M[:3, 1], M[:3, 2], M[:3, 3] = x * length, y * length, np.cross(x, y) * length, start
        set_matrix(self.actor, M)
        return self


def _korean_font():
    try:
        path = subprocess.run(['fc-match', '-f', '%{file}', 'Noto Sans CJK KR:bold'],
                              capture_output=True, text=True, timeout=3).stdout
        return path if os.path.exists(path) else None
    except Exception:
        return None


_FONT = _korean_font()


class Text:
    """3D 위치를 따라다니는 글자"""

    def __init__(self, text='', color='#ffffff', size=15, dx=0, dy=0, box=False):
        self.actor = vtk.vtkTextActor()
        self.actor.GetPositionCoordinate().SetCoordinateSystemToWorld()
        p = self.actor.GetTextProperty()
        if _FONT:
            p.SetFontFamily(vtk.VTK_FONT_FILE)
            p.SetFontFile(_FONT)
        p.SetFontSize(size)
        p.SetColor(*rgb(color))
        p.SetJustificationToLeft()
        p.SetVerticalJustificationToCentered()
        p.SetLineOffset(-dy)
        self.dx = dx
        if box:
            p.SetBackgroundColor(*rgb('#17191b'))
            p.SetBackgroundOpacity(0.8)
        self.set(text=text)

    def set(self, pos=None, text=None):
        if pos is not None:
            self.actor.SetPosition(0, 0)
            self.actor.GetPositionCoordinate().SetValue(*pos)
        if text is not None and text != self.actor.GetInput():
            self.actor.SetInput(text or ' ')
        return self


def load_mesh(path, scale=1.0):
    """STL 또는 DAE를 읽어 매끄러운 법선을 붙인다"""
    if path.lower().endswith('.stl'):
        r = vtk.vtkSTLReader()
        r.SetFileName(path)
        r.Update()
        poly = r.GetOutput()
        if scale != 1.0:
            t = vtk.vtkTransform()
            t.Scale(scale, scale, scale)
            f = vtk.vtkTransformPolyDataFilter()
            f.SetInputData(poly)
            f.SetTransform(t)
            f.Update()
            poly = f.GetOutput()
    else:
        poly = _load_dae(path, scale)
    clean = vtk.vtkCleanPolyData()
    clean.SetInputData(poly)
    normals = vtk.vtkPolyDataNormals()
    normals.SetInputConnection(clean.GetOutputPort())
    normals.SetFeatureAngle(35)
    normals.Update()
    return normals.GetOutput()


def _load_dae(path, scale):
    ns = {'c': 'http://www.collada.org/2005/11/COLLADASchema'}
    root, out = ET.parse(path).getroot(), vtk.vtkAppendPolyData()
    for node in root.iterfind('.//c:visual_scene//c:node', ns):
        inst = node.find('c:instance_geometry', ns)
        if inst is None:
            continue
        m = node.find('c:matrix', ns)
        M = np.array(m.text.split(), float).reshape(4, 4) if m is not None else np.eye(4)
        geo = root.find(f".//c:geometry[@id='{inst.get('url')[1:]}']", ns)
        src = next(s for s in geo.iterfind('.//c:source', ns) if 'position' in s.get('id'))
        P = np.array(src.find('c:float_array', ns).text.split(), float).reshape(-1, 3)
        P = (P @ M[:3, :3].T + M[:3, 3]) * scale
        for tri in geo.iterfind('.//c:triangles', ns):
            inputs = tri.findall('c:input', ns)
            stride = max(int(i.get('offset')) for i in inputs) + 1
            off = next(int(i.get('offset')) for i in inputs if i.get('semantic') == 'VERTEX')
            idx = np.array(tri.find('c:p', ns).text.split(), np.int64).reshape(-1, stride)[:, off].reshape(-1, 3)
            poly, pts, cells = vtk.vtkPolyData(), vtk.vtkPoints(), vtk.vtkCellArray()
            pts.SetData(numpy_to_vtk(P, deep=1))
            cells.SetCells(len(idx), numpy_to_vtkIdTypeArray(
                np.c_[np.full(len(idx), 3), idx].ravel().astype(np.int64), deep=1))
            poly.SetPoints(pts)
            poly.SetPolys(cells)
            out.AddInputData(poly)
    out.Update()
    return out.GetOutput()
