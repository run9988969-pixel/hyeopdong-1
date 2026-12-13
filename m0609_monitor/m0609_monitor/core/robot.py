"""M0609+RG2 URDF를 읽어 순기구학과 구동 한계를 계산한다. (ROS 통신, 화면과 무관)"""
import os
import xml.etree.ElementTree as ET

import numpy as np
from ament_index_python.packages import get_package_share_directory
from scipy.spatial.transform import Rotation

ARM = [f'joint_{i}' for i in range(1, 7)]
FLANGE, WRIST, SHOULDER = 'link_6', 'link_5', 'link_2'


def _floats(text):
    return np.array([float(v) for v in text.split()])


def _origin(elem):
    M = np.eye(4)
    if elem is not None:
        M[:3, 3] = _floats(elem.get('xyz', '0 0 0'))
        M[:3, :3] = Rotation.from_euler('xyz', _floats(elem.get('rpy', '0 0 0'))).as_matrix()
    return M


def _rot(axis, angle):
    M = np.eye(4)
    M[:3, :3] = Rotation.from_rotvec(axis * angle).as_matrix()
    return M


class Joint:
    def __init__(self, e):
        self.name, self.type = e.get('name'), e.get('type')
        self.parent, self.child = e.find('parent').get('link'), e.find('child').get('link')
        self.origin = _origin(e.find('origin'))
        axis, mimic, limit = e.find('axis'), e.find('mimic'), e.find('limit')
        self.axis = _floats(axis.get('xyz')) if axis is not None else None
        self.mimic = None if mimic is None else (
            mimic.get('joint'), float(mimic.get('multiplier', 1)), float(mimic.get('offset', 0)))
        self.limit = None if limit is None else (float(limit.get('lower')), float(limit.get('upper')))


class Robot:
    def __init__(self, urdf_xml=None):
        if urdf_xml is None:
            import xacro
            path = os.path.join(get_package_share_directory('m0609_rg2_bringup'), 'xacro', 'my_m0609_rg2.urdf.xacro')
            urdf_xml = xacro.process_file(path).toxml()
        root = ET.fromstring(urdf_xml)
        joints = [Joint(j) for j in root.findall('joint')]
        children = {j.child for j in joints}
        self.roots = {j.parent for j in joints} - children
        # 부모 → 자식 순서로 정렬
        self.joints, known, rest = [], set(self.roots), joints
        while rest:
            ready = [j for j in rest if j.parent in known]
            if not ready:
                break
            self.joints += ready
            known |= {j.child for j in ready}
            rest = [j for j in rest if j not in ready]
        self.limits_deg = [tuple(np.degrees(next(j for j in joints if j.name == n).limit)) for n in ARM]

        self.visuals = []       # (link, 원점 4x4, 메쉬 경로, 배율)
        for link in root.findall('link'):
            for v in link.findall('visual'):
                mesh = v.find('geometry/mesh')
                if mesh is None:
                    continue
                pkg, rel = mesh.get('filename')[len('package://'):].split('/', 1)
                scale = float(mesh.get('scale', '1').split()[0])
                self.visuals.append((link.get('name'), _origin(v.find('origin')),
                                     os.path.join(get_package_share_directory(pkg), rel), scale))

        # 어깨-손목 최대/최소 거리: J3를 편 경우와 끝까지 접은 경우
        self.r_max = self._wrist_distance(0.0)
        self.r_min = min(self._wrist_distance(v) for v in np.radians(self.limits_deg[2]))

    def _wrist_distance(self, j3):
        fk = self.fk({'joint_3': j3})
        return float(np.linalg.norm(fk[WRIST][:3, 3] - fk[SHOULDER][:3, 3]))

    def fk(self, q):
        """관절각(rad) dict → {링크 이름: 4x4}"""
        out = {name: np.eye(4) for name in self.roots}
        for j in self.joints:
            M = out[j.parent] @ j.origin
            if j.type in ('revolute', 'continuous'):
                if j.mimic:
                    src, mul, off = j.mimic
                    angle = q.get(src, 0.0) * mul + off
                else:
                    angle = q.get(j.name, 0.0)
                M = M @ _rot(j.axis, angle)
            out[j.child] = M
        return out


class Reach:
    """현재 TCP 자세를 유지한 채 직선으로 이동할 때의 한계.

    어깨-손목 거리가 [r_min, r_max] 안이어야 하므로, TCP가 갈 수 있는 곳은
    '어깨 + (TCP - 손목)'을 중심으로 한 구 껍질이 된다.
    자체 충돌, J3 외 관절 한계, 주변 장애물은 계산하지 않는다.
    """
    DIRS = {'+X': (1, 0, 0), '-X': (-1, 0, 0), '+Y': (0, 1, 0),
            '-Y': (0, -1, 0), '+Z': (0, 0, 1), '-Z': (0, 0, -1)}

    def __init__(self, robot, fk, tcp, floor_z):
        p, wrist, shoulder = tcp[:3, 3], fk[WRIST][:3, 3], fk[SHOULDER][:3, 3]
        self.r_max, self.r_min = robot.r_max, robot.r_min
        self.center = shoulder + (p - wrist)
        self.distance = float(np.linalg.norm(wrist - shoulder))
        self.ratio = self.distance / self.r_max
        self.margins = {}       # 방향 → (남은 거리 m, 바닥이 먼저인지)
        for name, d in self.DIRS.items():
            m, floor = self._margin(p - self.center, np.array(d, float)), False
            if name == '-Z' and p[2] - floor_z < m:
                m, floor = max(0.0, p[2] - floor_z), True
            self.margins[name] = (m, floor)

    def _margin(self, o, d):
        b, oo = o @ d, o @ o
        disc = b * b - (oo - self.r_max ** 2)
        far = max(0.0, -b + np.sqrt(disc)) if disc >= 0 else 0.0
        inner = b * b - (oo - self.r_min ** 2)
        if inner > 0:
            t = -b - np.sqrt(inner)
            if t >= 0:
                return min(far, t)
        return far


def zyz_deg(R):
    """회전행렬 → 두산 posx의 A, B, C (Z-Y-Z, 도)"""
    b = np.arccos(np.clip(R[2, 2], -1, 1))
    if np.sin(b) < 2e-3:        # 특이 자세: C=0으로 고정
        s = 1.0 if R[2, 2] > 0 else -1.0
        return tuple(np.degrees([np.arctan2(R[1, 0] * s, R[0, 0] * s), b, 0.0]))
    return tuple(np.degrees([np.arctan2(R[1, 2], R[0, 2]), b, np.arctan2(R[2, 1], -R[2, 0])]))


def posx_matrix(posx):
    """posx(mm, 도) → 4x4 (m)"""
    M = np.eye(4)
    M[:3, 3] = np.array(posx[:3]) / 1000.0
    M[:3, :3] = Rotation.from_euler('ZYZ', posx[3:6], degrees=True).as_matrix()
    return M
