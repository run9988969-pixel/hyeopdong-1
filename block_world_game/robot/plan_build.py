#!/usr/bin/env python3
"""블록 월드 조립 경로 계획기 (드라이런: 계획·충돌 검사만, 로봇을 움직이지 않음)

convert_to_robot.py 가 만든 작업 목록을 받아, 블록마다
  0) 집기 (레인 좌표가 있으면): 레인 위 → 손가락 모아 윗면 살짝 누르기 → 2~3 mm 올라가 열기
     → 잡는 높이로 내려가기 → 잡고 들어 올리기 ... 수직 직선 구간, 충돌 검사
  0') 바로 놓기가 실패하면: 3x2 는 손목 180°, 3x2·지붕은 방향 바꾸기 자리에서 내려놓고 손목 180° 돌려 다시 잡기
  1) 운반: 집은 뒤 출발점 → 놓을 자리 위(접근 높이)  ... MoveIt 2 RRTConnect 로 경로 계획
  2) 내리기: 접근 높이 → 놓기 직전(+6 mm)          ... 직선 구간을 잘게 나눠 충돌 검사
  3) 물러나기: 놓기 높이 → 접근 높이 (블록 놓은 뒤)  ... 그리퍼만으로 충돌 검사
를 하고, 이미 놓인 블록·판·그리퍼·잡은 블록이 부딪히는지 본다.

move_group 을 이 스크립트가 따로 띄운다 (자기 이름공간, 컨트롤러 없음, 실행 기능 끔).
로봇 bringup 과 연결하지 않으므로 로봇이 움직이지 않는다. 실행(--execute)은 아직 막아 둠.

사용 (ROS 2 Jazzy, 워크스페이스 source 후):
  python3 tools/convert_to_robot.py examples/sample-house.json -o house_tasks.json
  bash robot/run_plan.sh house_tasks.json            # 결과: house_tasks.plan.json
  bash robot/run_plan.sh house_tasks.json --upto 8   # 앞 8개만

가정 (실기 확인 필요): 그리퍼 몸통·손가락 크기, 손가락 끝 위치, 지붕 높이, 판 두께.
"""
import argparse
import json
import subprocess
import sys
import tempfile
import time
from pathlib import Path
from xml.etree import ElementTree as ET

import numpy as np
import yaml
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation as R

ROOT = Path(__file__).resolve().parent.parent
NAMES = ['joint_' + str(i) for i in range(1, 7)]

# ---------- 그리퍼 근사 형상 (플랜지 link_6 기준, mm) · 가정 ----------
# 몸통: 플랜지에서 TCP 쪽으로 0~185 mm, 폭 160 mm (손가락 위 하우징까지)
GRIPPER_BODY = [((0, 0, 92.5), (160, 160, 185))]
FINGER_T, FINGER_W = 6.0, 18.0        # 손가락 두께(잡는 방향), 폭 (게임 그림과 같은 가정)
FINGER_TOP = 185.0                    # 손가락 시작 (플랜지 기준)
FINGER_TIP_BELOW_TCP = 3.0            # 손가락 끝이 TCP 보다 이만큼 아래 (가정)
OPEN_HALF = 20.0                      # 벌렸을 때 손가락 안쪽 면까지 (40 mm 개방)
SHRINK = 0.5                          # 블록끼리 맞닿는 면은 0.5 mm 씩 줄여 '닿음'을 충돌로 보지 않음
STUD_H = 4.5
ENGAGE_ABOVE = 6.0                    # 내리기 검사는 놓기 높이 + 이만큼까지 (그 아래는 힘 제어로 끼움)
DESCENT_STEPS = 8
MAX_JOINT_JUMP_DEG = 15.0             # 내리기 구간 IK 가 갑자기 다른 자세로 바뀌면 경고
# 레인 집기 (가정, 실기 확인 필요): 누른 뒤 올라가는 높이, 레인 위 대기·들어 올리는 높이
PRESS_LIFT = 2.5                      # 누른 뒤 손가락 열기 전 올라가는 높이
PRESS_ENGAGE = 1.0                    # 누르기 검사는 손가락 끝이 윗면 + 이만큼까지 (그 아래는 힘 제어로 누름)
LANE_ABOVE = 40.0                     # 레인 블록 윗면 위 대기 높이 (레인 벽 높이 미정)
LANE_LIFT = 50.0                      # 잡은 뒤 들어 올리는 높이 (잡는 높이 기준)


def T(x, r=np.eye(3)):
    a = np.eye(4)
    a[:3, 3] = x
    a[:3, :3] = r
    return a


class Kin:
    """M0609 정기구학(URDF 관절 원점) + TCP, 판(사용자 좌표계) 변환"""

    def __init__(self, cfg, urdf_root):
        tp = cfg['teach_points_base']
        O = np.array(tp['P3'])
        X = (np.array(tp['P1']) - O); X /= np.linalg.norm(X)
        Z = np.cross(X, np.array(tp['P4']) - O); Z /= np.linalg.norm(Z)
        self.Bm = np.column_stack((X, np.cross(Z, X), Z))
        self.O = O
        self.board = T(O / 1000, self.Bm)
        tc = cfg['tcp_flange']
        self.tcp = T(np.array(tc['xyz_mm']) / 1000, R.from_euler('z', tc['rz_deg'], degrees=True).as_matrix())
        self.origins = []
        for n in NAMES:
            j = urdf_root.find(f"joint[@name='{n}']/origin")
            self.origins.append(T(np.fromstring(j.get('xyz'), sep=' '),
                                  R.from_euler('xyz', np.fromstring(j.get('rpy'), sep=' ')).as_matrix()))

    def flange(self, q):
        a = np.eye(4)
        for j, t in zip(self.origins, q):
            a = a @ j @ T([0, 0, 0], R.from_rotvec([0, 0, t]).as_matrix())
        return a

    def fk(self, q):
        return self.flange(q) @ self.tcp

    def user_pose(self, x, y, z, c):
        """사용자 좌표계 (x,y,z mm, 툴 자세 A=0 B=180 C) → 베이스 기준 TCP 변환"""
        return self.board @ T(np.array([x, y, z]) / 1000, R.from_euler('ZYZ', [0, 180, c], degrees=True).as_matrix())

    def ik(self, goal, seed):
        lim = np.array([6.28, 6.28, 2.617, 6.28, 6.28, 6.28])

        def err(q):
            d = np.linalg.inv(goal) @ self.fk(q)
            return np.r_[d[:3, 3], R.from_matrix(d[:3, :3]).as_rotvec()]
        r = least_squares(err, seed, bounds=(-lim, lim))
        if np.linalg.norm(r.fun) > 1e-5:
            return None
        return r.x

    @staticmethod
    def lane_pose(posx, dz=0.0, yaw_off=0.0):
        """레인 교시 자세 posx(DR_BASE, mm/deg) → 수직으로 세운 베이스 기준 TCP 변환 (손가락 방향만 유지), m 단위.
        교시할 때 2~4° 기운 것은 버리고, 누르기를 위해 툴 z 를 정확히 아래로 둔다."""
        m = R.from_euler('ZYZ', posx[3:6], degrees=True).as_matrix()
        yaw = np.arctan2(m[1, 0], m[0, 0]) + np.deg2rad(yaw_off)
        x = np.array([np.cos(yaw), np.sin(yaw), 0.0])
        z = np.array([0.0, 0.0, -1.0])
        return T((np.array(posx[:3]) + [0, 0, dz]) / 1000, np.column_stack((x, np.cross(z, x), z)))

    def user_box_pose(self, center_mm):
        """사용자 좌표계 상자 중심 → 베이스 기준 Pose (판 방향으로 회전)"""
        from geometry_msgs.msg import Pose
        p = Pose()
        p.position.x, p.position.y, p.position.z = map(float, (self.O + self.Bm @ np.asarray(center_mm)) / 1000)
        p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w = map(float, R.from_matrix(self.Bm).as_quat())
        return p


def model(cfg):
    from ament_index_python.packages import get_package_share_directory as share
    cfgdir = Path(share('dsr_moveit_config_m0609')) / 'config'
    root = ET.parse(Path(share('dsr_description2')) / 'urdf/m0609.urdf').getroot()
    sr = ET.fromstring(subprocess.check_output(['xacro', str(cfgdir / 'dsr.srdf.xacro')]))
    sr.set('name', root.get('name'))
    link6 = root.find("link[@name='link_6']")
    for (cx, cy, cz), (sx, sy, sz) in GRIPPER_BODY:
        link6.append(ET.fromstring(
            f'<collision><origin xyz="{cx/1000} {cy/1000} {cz/1000}"/><geometry><box size="{sx/1000} {sy/1000} {sz/1000}"/></geometry></collision>'))
    ompl = yaml.safe_load((cfgdir / 'ompl_planning.yaml').read_text())
    ompl['manipulator']['longest_valid_segment_fraction'] = 0.0005
    ompl['response_adapters'] = ['default_planning_response_adapters/ValidateSolution']
    params = dict(robot_description=ET.tostring(root, encoding='unicode'),
                  robot_description_semantic=ET.tostring(sr, encoding='unicode'),
                  planning_pipelines=['ompl'], default_planning_pipeline='ompl', ompl=ompl,
                  allow_trajectory_execution=False, publish_robot_description_semantic=False,
                  disable_capabilities='move_group/MoveGroupExecuteTrajectoryAction move_group/MoveGroupMoveAction')
    return Kin(cfg, root), params


class Planner:
    def __init__(self, node, ns, kin, cfg):
        self.node, self.ns, self.kin, self.cfg = node, ns, kin, cfg
        self.clients = {}

    def call(self, srv, name, req, timeout=20.0):
        import rclpy
        if name not in self.clients:
            self.clients[name] = self.node.create_client(srv, '/' + self.ns + '/' + name)
        cl = self.clients[name]
        if not cl.wait_for_service(timeout_sec=15):
            raise RuntimeError(name + ' 서비스 없음')
        fut = cl.call_async(req)
        rclpy.spin_until_future_complete(self.node, fut, timeout_sec=timeout)
        if not fut.done():
            raise RuntimeError(name + ' 응답 없음')
        return fut.result()

    # ---------- 장면 ----------
    def box(self, oid, center, size):
        from moveit_msgs.msg import CollisionObject
        from shape_msgs.msg import SolidPrimitive
        o = CollisionObject()
        o.id, o.header.frame_id, o.operation = oid, 'base_link', CollisionObject.ADD
        o.pose.orientation.w = 1.0
        o.primitives = [SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[float(s) / 1000 for s in size])]
        o.primitive_poses = [self.kin.user_box_pose(center)]
        return o

    def block_box(self, t, oid):
        P = self.cfg['pitch_mm']
        w, d = t['size_cells']
        top = t['block_top_z']
        bot = top - t['height_mm']
        hi = top + (STUD_H if t['type'] != 'slope' else 0.0)
        X, Y = t['place'][0], t['place'][1]
        return self.box(oid, [X, Y, (bot + hi) / 2], [w * P - 2 * SHRINK, d * P - 2 * SHRINK, hi - bot - SHRINK])

    def apply(self, objs=(), attached=None, detach=False):
        from moveit_msgs.srv import ApplyPlanningScene
        from moveit_msgs.msg import AttachedCollisionObject, CollisionObject
        req = ApplyPlanningScene.Request()
        req.scene.is_diff = True
        req.scene.robot_state.is_diff = True
        req.scene.world.collision_objects = list(objs)
        if attached is not None or detach:
            a = AttachedCollisionObject()
            a.link_name = 'link_6'
            a.object.id = 'held'
            if detach:
                a.object.operation = CollisionObject.REMOVE
            else:
                a.object = attached
                a.touch_links = ['link_6']
            req.scene.robot_state.attached_collision_objects = [a]
        if not self.call(ApplyPlanningScene, 'apply_planning_scene', req).success:
            raise RuntimeError('장면 적용 실패')

    def held_object(self, t, with_block, closed=False):
        """잡은 블록 + 손가락 (link_6 기준). 놓기 자세에서 계산하면 플랜지에 고정된 형상이 됨.
        with_block=False: 벌린 손가락, closed=True: 완전히 모은 손가락 (누르기)"""
        from moveit_msgs.msg import CollisionObject
        from shape_msgs.msg import SolidPrimitive
        from geometry_msgs.msg import Pose
        P, k = self.cfg['pitch_mm'], self.kin
        X, Y, Z, _, _, C = t['place']
        tcp_u = T(np.array([X, Y, Z]), R.from_euler('ZYZ', [0, 180, C], degrees=True).as_matrix())  # 사용자 좌표계 mm
        flange_from_tcp = T(k.tcp[:3, 3] * 1000, k.tcp[:3, :3])
        w, d = t['size_cells']
        top, h = t['block_top_z'], t['height_mm']
        parts = []
        if with_block:
            parts.append(([X, Y, top - h / 2], [w * P - 2 * SHRINK, d * P - 2 * SHRINK, h - SHRINK]))
        # 손가락: 잡는 축(grip) 양쪽 면 바깥, 블록 윗면 위 FINGER 시작 ~ TCP 아래 끝
        ft = self.cfg.get('finger_thickness_mm', FINGER_T)
        fw = self.cfg.get('finger_width_mm', FINGER_W)
        half = (w if t['grip'] == 'x' else d) * P / 2
        if closed:
            half = 0.0
        elif not with_block:
            half = max(half, OPEN_HALF)
        f_top = Z + (flange_from_tcp[2, 3] - FINGER_TOP)            # 플랜지 기준 → 사용자 z (툴 z 가 아래 방향)
        f_bot = Z - self.cfg.get('finger_tip_below_tcp_mm', FINGER_TIP_BELOW_TCP)
        span = (d if t['grip'] == 'x' else w) * P
        for s in (-1, 1):
            off = s * (half + ft / 2)
            cx, cy = (X + off, Y) if t['grip'] == 'x' else (X, Y + off)
            size = [ft, min(fw, span)] if t['grip'] == 'x' else [min(fw, span), ft]
            parts.append(([cx, cy, (f_top + f_bot) / 2], [*size, f_top - f_bot]))
        o = CollisionObject()
        o.id, o.header.frame_id, o.operation = 'held', 'link_6', CollisionObject.ADD
        o.pose.orientation.w = 1.0
        flange_from_user = flange_from_tcp @ np.linalg.inv(tcp_u)
        for c, size in parts:
            m = flange_from_user @ T(np.array(c))
            p = Pose()
            p.position.x, p.position.y, p.position.z = map(float, m[:3, 3] / 1000)
            p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w = map(float, R.from_matrix(m[:3, :3]).as_quat())
            o.primitives.append(SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[float(s) / 1000 for s in size]))
            o.primitive_poses.append(p)
        return o

    def lane_block(self, t, pick_tcp, oid='lane_blk'):
        """레인 끝 블록: 잡는 자세(pick_tcp, 베이스 m)에서 손 안 블록과 같은 상대 위치에 있다고 보고 장면에 둔다"""
        from moveit_msgs.msg import CollisionObject
        from shape_msgs.msg import SolidPrimitive
        from geometry_msgs.msg import Pose
        P = self.cfg['pitch_mm']
        X, Y, Z, _, _, C = t['place']
        tcp_u = T(np.array([X, Y, Z]), R.from_euler('ZYZ', [0, 180, C], degrees=True).as_matrix())
        w, d = t['size_cells']
        top, h = t['block_top_z'], t['height_mm']
        hi = top + (STUD_H if t['type'] != 'slope' else 0.0)
        m = np.linalg.inv(tcp_u) @ T(np.array([X, Y, (top - h + hi) / 2]))
        m[:3, 3] /= 1000
        m = pick_tcp @ m
        o = CollisionObject()
        o.id, o.header.frame_id, o.operation = oid, 'base_link', CollisionObject.ADD
        o.pose.orientation.w = 1.0
        p = Pose()
        p.position.x, p.position.y, p.position.z = map(float, m[:3, 3])
        p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w = map(float, R.from_matrix(m[:3, :3]).as_quat())
        o.primitives = [SolidPrimitive(type=SolidPrimitive.BOX,
                                       dimensions=[(w * P - 2 * SHRINK) / 1000, (d * P - 2 * SHRINK) / 1000, (hi - top + h - SHRINK) / 1000])]
        o.primitive_poses = [p]
        return o

    def remove(self, oid):
        from moveit_msgs.msg import CollisionObject
        o = CollisionObject()
        o.id, o.header.frame_id, o.operation = oid, 'base_link', CollisionObject.REMOVE
        self.apply([o])

    def line_base(self, posx, dz_from, dz_to, seed, label, yaw_off=0.0):
        """레인 수직 구간 (베이스 기준, 잡는 높이로부터 dz mm) IK + 충돌 검사"""
        qs, q = [], seed
        for dz in np.linspace(dz_from, dz_to, DESCENT_STEPS + 1):
            q2 = self.kin.ik(self.kin.lane_pose(posx, dz, yaw_off), q)
            if q2 is None:
                return None, f'{label}: 잡는 높이{dz:+.1f} mm 역기구학 실패'
            if qs and np.rad2deg(np.max(np.abs(q2 - q))) > MAX_JOINT_JUMP_DEG:
                return None, f'{label}: 잡는 높이{dz:+.1f} mm 관절이 갑자기 크게 바뀜 (자세 전환)'
            ok, pairs = self.valid(q2)
            if not ok:
                return None, f'{label}: 잡는 높이{dz:+.1f} mm 충돌 {pairs[:3]}'
            qs.append(q2)
            q = q2
        return qs, None

    def pick_lane(self, t, seed):
        """레인에서 집기: 대기 → (모은 손가락) 누르기 → 올라가 열기 → 잡는 높이 → 잡고 들어 올리기.
        반환: 구간별 관절값, 마지막(들어 올린) 자세"""
        posx = t['pick']
        g = self.cfg['grasp_from_top_mm']
        tip = self.cfg.get('finger_tip_below_tcp_mm', FINGER_TIP_BELOW_TCP)
        stud = STUD_H if t['type'] != 'slope' else 0.0                # 2x2·3x2 는 돌기 윗면을 누름
        above, press = g + stud + LANE_ABOVE, g + stud + tip + PRESS_ENGAGE   # 잡는 높이 기준 dz
        q0 = self.kin.ik(self.kin.lane_pose(posx, above), seed)
        if q0 is None:
            raise RuntimeError('레인 대기점 역기구학 실패 (도달 범위 밖?)')
        self.apply([self.lane_block(t, self.kin.lane_pose(posx))], attached=self.held_object(t, False, closed=True))
        seg = {}
        seg['press'], err = self.line_base(posx, above, press, q0, '누르기')
        if err:
            raise RuntimeError(err)
        self.apply(attached=self.held_object(t, False))          # 올라가서 손가락 벌림
        seg['open_descend'], err = self.line_base(posx, press + PRESS_LIFT, 0.0, seg['press'][-1], '열고 내려가기')
        if err:
            raise RuntimeError(err)
        self.remove('lane_blk')
        self.apply(attached=self.held_object(t, True))           # 잡음
        seg['lift'], err = self.line_base(posx, 0.0, LANE_LIFT, seg['open_descend'][-1], '들어 올리기')
        if err:
            raise RuntimeError(err)
        return seg, seg['lift'][-1]

    def regrasp(self, t, q_from):
        """방향 바꾸기 자리 (3x2·지붕): 내려놓기 → 손가락만 물러나기 → 손목 180° 돌려 같은 두 면을 다시 잡기 → 들어 올리기.
        이후 놓을 때 툴 C 가 180° 바뀐 자세(다른 손목 자세)로 같은 방향에 놓게 된다."""
        st = self.cfg['regrasp_station']['pose']
        g = self.cfg['grasp_from_top_mm']
        stud = STUD_H if t['type'] != 'slope' else 0.0
        above = g + stud + LANE_ABOVE
        seg = {}
        q_a = None
        for sd in (q_from, np.r_[q_from[:5], q_from[5] + np.pi], np.r_[q_from[:5], q_from[5] - np.pi],
                   np.array([0, 0.3, 1.3, 0, 1.5, 0])):           # 국소 IK 라 시작값 몇 개를 시도
            if abs(sd[5]) < 6.28:
                q_a = self.kin.ik(self.kin.lane_pose(st, above), np.asarray(sd, dtype=float))
                if q_a is not None:
                    break
        if q_a is None:
            raise RuntimeError('방향 바꾸기 자리 위 역기구학 실패')
        self.apply(attached=self.held_object(t, True))
        ok, pairs = self.valid(q_a)
        if not ok:
            raise RuntimeError(f'방향 바꾸기 자리 위 충돌 {pairs[:3]}')
        seg['to_station'], err = self.rrt(q_from, q_a)
        if err:
            raise RuntimeError('방향 바꾸기 자리로 운반: ' + err)
        seg['station_down'], err = self.line_base(st, above, ENGAGE_ABOVE, q_a, '방향 바꾸기 자리 내려놓기')
        if err:
            raise RuntimeError(err)
        self.apply([self.lane_block(t, self.kin.lane_pose(st), 'station_blk')], attached=self.held_object(t, False))
        seg['station_up'], err = self.line_base(st, 0.0, above, seg['station_down'][-1], '내려놓고 물러나기')
        if err:
            raise RuntimeError(err)
        q_b = None
        for dj6 in (np.pi, -np.pi):                              # 손목(J6)만 반 바퀴 돌린 값에서 IK 시작
            sd = np.array(seg['station_up'][-1], dtype=float)
            sd[5] += dj6
            if abs(sd[5]) < 6.28:
                q_b = self.kin.ik(self.kin.lane_pose(st, above, 180.0), sd)
                if q_b is not None:
                    break
        if q_b is None:
            raise RuntimeError('손목 180° 돌린 자세 역기구학 실패')
        seg['turn'], err = self.rrt(seg['station_up'][-1], q_b)
        if err:
            raise RuntimeError('손목 돌리기: ' + err)
        seg['regrip_down'], err = self.line_base(st, above, 0.0, q_b, '다시 잡으러 내려가기', 180.0)
        if err:
            raise RuntimeError(err)
        self.remove('station_blk')
        self.apply(attached=self.held_object(t, True))
        seg['regrip_lift'], err = self.line_base(st, 0.0, LANE_LIFT, seg['regrip_down'][-1], '다시 잡고 들어 올리기', 180.0)
        if err:
            raise RuntimeError(err)
        return seg, seg['regrip_lift'][-1]

    def clean(self, *oids):
        """재시도 전에 장면 정리 (없는 물체는 무시)"""
        for oid in oids:
            try:
                self.remove(oid)
            except RuntimeError:
                pass
        try:
            self.apply(detach=True)
        except RuntimeError:
            pass

    # ---------- 검사 ----------
    def valid(self, q):
        from moveit_msgs.srv import GetStateValidity
        from moveit_msgs.msg import RobotState
        from sensor_msgs.msg import JointState
        rs = RobotState(joint_state=JointState(name=NAMES, position=[float(v) for v in q]), is_diff=True)
        ans = self.call(GetStateValidity, 'check_state_validity',
                        GetStateValidity.Request(robot_state=rs, group_name='manipulator'))
        pairs = sorted({tuple(sorted((c.contact_body_1, c.contact_body_2))) for c in ans.contacts})
        return ans.valid, pairs

    def line(self, t, z_from, z_to, seed, label):
        """사용자 좌표계 수직 구간을 잘게 나눠 IK + 충돌 검사"""
        X, Y, _, _, _, C = t['place']
        qs, q = [], seed
        for z in np.linspace(z_from, z_to, DESCENT_STEPS + 1):
            q2 = self.kin.ik(self.kin.user_pose(X, Y, z, C), q)
            if q2 is None:
                return None, f'{label}: z={z:.1f} 역기구학 실패'
            if qs and np.rad2deg(np.max(np.abs(q2 - q))) > MAX_JOINT_JUMP_DEG:
                return None, f'{label}: z={z:.1f} 관절이 갑자기 크게 바뀜 (자세 전환)'
            ok, pairs = self.valid(q2)
            if not ok:
                return None, f'{label}: z={z:.1f} 충돌 {pairs[:3]}'
            qs.append(q2)
            q = q2
        return qs, None

    def rrt(self, q_start, q_goal, tries=3):
        from moveit_msgs.srv import GetMotionPlan
        from moveit_msgs.msg import RobotState, Constraints, JointConstraint
        from sensor_msgs.msg import JointState
        req = GetMotionPlan.Request()
        r = req.motion_plan_request
        r.start_state = RobotState(joint_state=JointState(name=NAMES, position=[float(v) for v in q_start]), is_diff=True)
        r.group_name, r.pipeline_id, r.planner_id = 'manipulator', 'ompl', 'RRTConnect'
        r.num_planning_attempts, r.allowed_planning_time = 1, 5.0
        r.max_velocity_scaling_factor = r.max_acceleration_scaling_factor = 0.2
        r.goal_constraints = [Constraints(joint_constraints=[
            JointConstraint(joint_name=n, position=float(v), tolerance_above=1e-4, tolerance_below=1e-4, weight=1.0)
            for n, v in zip(NAMES, q_goal)])]
        last = None
        for _ in range(tries):
            res = self.call(GetMotionPlan, 'plan_kinematic_path', req, timeout=30).motion_plan_response
            tr = res.trajectory.joint_trajectory
            if res.error_code.val == 1 and tr.points:
                idx = [tr.joint_names.index(n) for n in NAMES]
                return [[p.positions[i] for i in idx] for p in tr.points], None
            last = res.error_code.val
        return None, f'RRTConnect 실패 (MoveIt 오류 코드 {last})'


def tcp_path_mm(kin, qs):
    pts = [(np.linalg.inv(kin.board) @ kin.fk(q))[:3, 3] * 1000 for q in qs]
    return float(sum(np.linalg.norm(b - a) for a, b in zip(pts, pts[1:]))), float(max(p[2] for p in pts))


def wrap180(a):
    return (a + 180.0) % 360.0 - 180.0


def attempt(cfg, kin, pl, t, seed, via_station):
    """블록 하나: (레인 집기) → (방향 바꾸기 자리) → 운반 → 내리기 → 물러나기. 실패하면 RuntimeError"""
    X, Y, Z, _, _, C = t['place']
    pick = cfg['dry_run_pick']['xyz']
    rec, picked, rg = {}, None, None
    if t.get('pick'):
        # 레인 좌표 = DR_BASE posx (사용자 좌표계 아님)
        picked, q_start = pl.pick_lane(t, seed)
        if via_station:
            rg, q_start = pl.regrasp(t, q_start)
    else:
        q_start = kin.ik(kin.user_pose(pick[0], pick[1], max(pick[2], t['travel_z_min']), C), seed)
    q_goal = kin.ik(kin.user_pose(X, Y, t['approach_z'], C), q_start if q_start is not None else seed)
    if q_start is None or q_goal is None:
        raise RuntimeError('출발점 또는 접근점 역기구학 실패 (도달 범위 밖?)')
    pl.apply(attached=pl.held_object(t, with_block=True))
    for lab, q in (('출발점', q_start), ('접근점', q_goal)):
        ok, pairs = pl.valid(q)
        if not ok:
            raise RuntimeError(f'{lab} 충돌 {pairs[:3]}')
    path, err = pl.rrt(q_start, q_goal)
    if err:
        raise RuntimeError('운반: ' + err)
    down, err = pl.line(t, t['approach_z'], Z + ENGAGE_ABOVE, q_goal, '내리기')
    if err:
        raise RuntimeError(err)
    # 놓은 뒤: 블록을 장면에 추가, 손가락만 달고 물러나기 검사
    pl.apply([pl.block_box(t, f"blk_{t['order']}")], attached=pl.held_object(t, with_block=False))
    up, err = pl.line(t, Z, t['approach_z'], down[-1], '물러나기')
    if err:
        raise RuntimeError(err)
    pl.apply(detach=True)
    J = lambda qs: [[round(float(v), 5) for v in q] for q in qs]
    if picked:
        rec['pick'] = {k: J(qs) for k, qs in picked.items()}
    if rg:
        rec['regrasp'] = {k: J(qs) for k, qs in rg.items()}
    length, zmax = tcp_path_mm(kin, path)
    rec.update(ok=True, place_c=C, rrt_states=len(path), tcp_path_mm=round(length, 1), max_tcp_z=round(zmax, 1),
               transport=J(path), descent=J(down), retreat=J(up))
    return rec, q_goal, f"운반 {len(path)}점 · TCP 경로 {length:.0f} mm · 최고 z {zmax:.0f}"


def run(args, cfg, data, kin, pl):
    tasks = data['tasks'][:args.upto] if args.upto else data['tasks']
    pl.apply([pl.box('plate', [175.45, 175.45, cfg['plate_top_z'] - 5], [24 * cfg['pitch_mm'], 24 * cfg['pitch_mm'], 10])])
    seed = np.array([0, 0.3, 1.3, 0, 1.5, 0])
    station = cfg.get('regrasp_station')
    results, fails = [], 0
    for t in tasks:
        t0 = time.time()
        X, Y, Z, _, _, C = t['place']
        rec = {'order': t['order'], 'id': t['id'], 'type': t['type']}
        # 시도 순서: 바로 놓기 → (3x2) 손목 180° → (3x2·지붕) 방향 바꾸기 자리에서 다시 잡고 손목 180°
        # 지붕은 높은 쪽이 바뀌므로 그냥 손목 180°는 안 되고, 다시 잡아야 같은 방향으로 놓인다
        modes = [('바로', C, False)]
        if t['type'] == '3x2':
            modes.append(('손목 180°', wrap180(C + 180), False))
        if station and t.get('pick') and t['type'] in station.get('for', []):
            modes.append(('방향 바꾸기 자리', wrap180(C + 180), True))
        if args.force_regrasp:
            modes = [m for m in modes if m[2]] or modes
        errs = []
        for name, c, via in modes:
            tt = dict(t, place=[X, Y, Z, 0.0, 180.0, c])
            try:
                r, q_goal, info = attempt(cfg, kin, pl, tt, seed, via)
                rec.update(r, mode=name, tried=errs)
                seed = q_goal
                pre = 'OK  ' + ('레인 집기 · ' if t.get('pick') else '') + ('' if name == '바로' else f'[{name}] ')
                msg = pre + info
                break
            except RuntimeError as e:
                errs.append(f'{name}: {e}')
                pl.clean('lane_blk', 'station_blk', f"blk_{t['order']}")
        else:
            fails += 1
            rec.update(ok=False, error=' / '.join(errs))
            msg = '실패 ' + ' / '.join(errs)
            # 실패해도 다음 블록 검사를 위해 이 블록은 놓인 것으로 장면에 추가
            try:
                pl.apply([pl.block_box(t, f"blk_{t['order']}")], detach=True)
            except RuntimeError:
                pass
        print(f"{t['order']:>3} {t['type']:6} ({X:7.2f},{Y:7.2f},{Z:6.2f}) C{C:6.1f}  {msg}  [{time.time()-t0:.1f}s]", flush=True)
        results.append(rec)
    return results, fails


def main():
    ap = argparse.ArgumentParser(description='조립 경로 계획 (RRTConnect, 계획만)')
    ap.add_argument('tasks')
    ap.add_argument('-c', '--config', default=str(ROOT / 'tools/robot_config.json'))
    ap.add_argument('--upto', type=int, help='앞에서 N개만')
    ap.add_argument('-o', '--output')
    ap.add_argument('--force-regrasp', action='store_true', help='3x2·지붕은 방향 바꾸기 자리를 반드시 거쳐 검사 (시험용)')
    ap.add_argument('--execute', action='store_true', help='실제 로봇 실행 (아직 사용 안 함)')
    args = ap.parse_args()
    if args.execute:
        sys.exit('실행 모드는 아직 없습니다. 계획 결과를 확인하고 사용자 허락을 받은 뒤 만들 예정입니다.')
    cfg = json.loads(Path(args.config).read_text(encoding='utf-8'))
    data = json.loads(Path(args.tasks).read_text(encoding='utf-8'))

    import rclpy
    kin, params = model(cfg)
    with tempfile.TemporaryDirectory() as tmp:
        ns = 'plan_' + Path(tmp).name.replace('-', '_')
        pf = Path(tmp) / 'plan.yaml'
        pf.write_text(yaml.safe_dump({'/**': {'ros__parameters': params}}))
        proc = subprocess.Popen(['/opt/ros/jazzy/lib/moveit_ros_move_group/move_group',
                                 '--ros-args', '-r', '__ns:=/' + ns, '--params-file', str(pf)],
                                stdout=subprocess.DEVNULL, stderr=open(Path(tmp) / 'move_group.log', 'w'))
        try:
            rclpy.init()
            node = rclpy.create_node('plan_build', namespace=ns)
            try:
                print(f"계획만 함 (로봇 연결 없음) · RRTConnect · 블록 {len(data['tasks'][:args.upto] if args.upto else data['tasks'])}개", flush=True)
                results, fails = run(args, cfg, data, kin, Planner(node, ns, kin, cfg))
            finally:
                node.destroy_node()
                rclpy.shutdown()
        finally:
            if proc.poll() is None:
                proc.kill()           # 하드웨어·컨트롤러 없는 계획 전용 프로세스 (Jazzy move_group 종료 크래시 회피)
            proc.wait(timeout=5)
    out = args.output or str(Path(args.tasks).with_suffix('.plan.json'))
    Path(out).write_text(json.dumps({'planner': 'RRTConnect', 'plan_only': True, 'joint_names': NAMES,
                                     'results': results}, ensure_ascii=False) + '\n', encoding='utf-8')
    print(f"\n계획 {len(results)}개: 성공 {len(results) - fails}, 실패 {fails} · 저장 {out}")
    sys.exit(1 if fails else 0)


if __name__ == '__main__':
    main()
