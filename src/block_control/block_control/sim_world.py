"""가상 로봇(두산 에뮬레이터) 단위테스트용 블록 세계 + 운동학 스킬 (임시).

- BlockWorld : 레인 좌표에 블록을 '스폰'해 두고 RViz MarkerArray 로 보여준다.
               집으면 그리퍼(TCP)에 붙어 따라다니고, 놓으면 그 자리에 남는다 (물리 없음, 운동학만).
- KinematicSkills : 모든 동작을 robot_gateway 로만 보낸다.
    pick      : (MoveIt) 놓인 블록을 피해 레인 위로 → 직선으로 내려가 잡기 → 들어 올리기
    transport : (MoveIt) 놓인 블록을 피해 놓을 자리 위로
    place     : 직선으로 내려가 놓기(힘 제어 없음) → 열기 → 올라오기
    press_and_verify : 시뮬레이션에서는 생략 (힘 제어·접촉 없음)
  ※ 힘 제어 없이 그냥 내려가 놓으므로 실로봇에서는 쓰면 안 된다 → BLOCK_SIM=1 이고 도메인이 140 이 아닐 때만 동작.

RViz: src/block_control/sim/sim.rviz (Fixed frame base_link, 토픽 /block_world/markers)
"""
import os
import threading
from pathlib import Path
from xml.etree import ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation as R

from .skills import ABORT, AssemblySkills, DoosanSkills, SkillResult

NAMES = ['joint_' + str(i) for i in range(1, 7)]
STUD_H = 4.5
LANE_ABOVE = 60.0        # 레인 위 대기 높이 (잡는 높이 + mm)
COLORS = {'red': (0.85, 0.15, 0.15), 'blue': (0.15, 0.35, 0.9), 'yellow': (0.95, 0.8, 0.1),
          'green': (0.2, 0.7, 0.3), 'white': (0.9, 0.9, 0.9)}
REAL_DOMAIN = '140'


def sim_guard():
    """실로봇 도메인에서 운동학(힘 제어 없는) 스킬을 쓰지 못하게 막는다. 문제 있으면 이유 문자열."""
    if os.environ.get('BLOCK_SIM') != '1':
        return 'BLOCK_SIM=1 이 아님 (src/block_control/sim/env.sh 를 source 해야 함)'
    if os.environ.get('ROS_DOMAIN_ID', '0') == REAL_DOMAIN:
        return f'ROS_DOMAIN_ID={REAL_DOMAIN} 은 실로봇 도메인'
    return None


def T(xyz_m, rot=np.eye(3)):
    a = np.eye(4)
    a[:3, 3] = xyz_m
    a[:3, :3] = rot
    return a


def posx_from(m):
    """베이스 4x4 (m) → posx [mm, ZYZ deg]"""
    return [*(m[:3, 3] * 1000).tolist(), *R.from_matrix(m[:3, :3]).as_euler('ZYZ', degrees=True).tolist()]


def make_kin(cfg):
    import plan_build as pb      # block_world_game/robot
    from ament_index_python.packages import get_package_share_directory as share
    root = ET.parse(Path(share('dsr_description2')) / 'urdf/m0609.urdf').getroot()
    return pb.Kin(cfg, root)


class BlockWorld:
    """RViz 에 블록을 그린다. 판(사용자 좌표계) 위치는 Kin.board 로 베이스로 바꾼다."""

    def __init__(self, node, cfg, kin, joint_topic='/dsr01/joint_states', marker_topic='/block_world/markers'):
        from sensor_msgs.msg import JointState
        from visualization_msgs.msg import MarkerArray
        self.node, self.cfg, self.kin = node, cfg, kin
        self.P = cfg['pitch_mm']
        self.g = cfg['grasp_from_top_mm']
        self.q = None
        self.lock = threading.Lock()
        self.placed = []          # (4x4 m, size_mm, color)
        self.held = None          # (rel 4x4: TCP→블록 중심, size_mm, color)
        self.lanes = {}           # key → (4x4 m, size_mm, color)
        self.pub = node.create_publisher(MarkerArray, marker_topic, 10)
        node.create_subscription(JointState, joint_topic, self._on_joints, 10)
        for key, lane in cfg.get('lanes', {}).items():
            if lane.get('pick'):
                self.spawn_lane(key, lane['pick'])
        node.create_timer(0.1, self.publish)

    def _on_joints(self, msg):
        try:
            q = [msg.position[msg.name.index(n)] for n in NAMES]
        except ValueError:
            return
        with self.lock:
            self.q = np.array(q)

    def tcp(self):
        with self.lock:
            q = None if self.q is None else self.q.copy()
        return None if q is None else self.kin.fk(q)

    def size(self, btype):
        w, d = (3, 2) if btype == '3x2' else (2, 2)
        h = 28.5 if btype == 'slope' else 19.0
        return [w * self.P, d * self.P, h]

    def spawn_lane(self, key, posx):
        """레인 끝 블록: 잡는 자세(TCP) 에서 블록 중심은 툴 -z 로 (잡는 깊이 - 높이/2) 위."""
        btype, color = key.split('/')
        sz = self.size(btype)
        tcp = self.kin.lane_pose(posx)
        self.lanes[key] = (tcp @ T([0, 0, -(self.g - sz[2] / 2) / 1000]), sz, color)

    def block_at_place(self, task):
        """task 를 놓을 자리의 블록 중심 (베이스 4x4) 와, 놓는 TCP 기준 상대 변환."""
        X, Y, Z, _, _, C = task['place']
        top, h = task['block_top_z'], task['height_mm']
        center_u = T(np.array([X, Y, top - h / 2]) / 1000)
        center = self.kin.board @ center_u
        tcp = self.kin.user_pose(X, Y, Z, C)
        return center, np.linalg.inv(tcp) @ center

    def attach(self, task):
        _, rel = self.block_at_place(task)
        w, d = task['size_cells']
        with self.lock:
            self.held = (rel, [w * self.P, d * self.P, task['height_mm']], task['color'])

    def release(self):
        tcp = self.tcp()
        with self.lock:
            if self.held is not None and tcp is not None:
                rel, sz, color = self.held
                self.placed.append((tcp @ rel, sz, color))    # 실제로 놓인 자세 그대로 (어긋나면 어긋난 대로 보임)
            self.held = None

    def publish(self):
        from visualization_msgs.msg import Marker, MarkerArray
        arr = MarkerArray()
        clear = Marker()
        clear.action = Marker.DELETEALL
        arr.markers.append(clear)
        tcp = self.tcp()
        with self.lock:
            items = [('placed', m, s, c) for m, s, c in self.placed]
            items += [('lane', m, s, c) for m, s, c in self.lanes.values()]
            if self.held is not None and tcp is not None:
                rel, s, c = self.held
                items.append(('held', tcp @ rel, s, c))
        for i, (ns, m, s, c) in enumerate(items):
            mk = Marker()
            mk.header.frame_id = 'base_link'
            mk.header.stamp = self.node.get_clock().now().to_msg()
            mk.ns, mk.id, mk.type, mk.action = ns, i, Marker.CUBE, Marker.ADD
            mk.pose.position.x, mk.pose.position.y, mk.pose.position.z = map(float, m[:3, 3])
            qx, qy, qz, qw = R.from_matrix(m[:3, :3]).as_quat()
            mk.pose.orientation.x, mk.pose.orientation.y, mk.pose.orientation.z, mk.pose.orientation.w = map(float, (qx, qy, qz, qw))
            mk.scale.x, mk.scale.y, mk.scale.z = (float(v) / 1000 for v in s)
            r, g, b = COLORS.get(c, (0.6, 0.6, 0.6))
            mk.color.r, mk.color.g, mk.color.b = r, g, b
            mk.color.a = 0.55 if ns == 'lane' else 0.95
            arr.markers.append(mk)
        self.pub.publish(arr)


def vertical_abc(posx):
    """교시 자세의 손가락 방향만 남기고 툴을 정확히 아래로 (build_run.vertical_abc 와 같음)."""
    m = R.from_euler('ZYZ', posx[3:6], degrees=True).as_matrix()
    yaw = np.degrees(np.arctan2(m[1, 0], m[0, 0]))
    c = (180.0 - yaw + 180.0) % 360.0 - 180.0
    return [0.0, 180.0, round(c, 3)]


class KinematicSkills(AssemblySkills):
    """가상 로봇용. 모든 동작은 robot_gateway(move_line / gripper / follow_joint_path) 로만."""

    name = 'kinematic'

    def __init__(self, cfg, cfg_path, world, vel_line=80.0, vel_joint=30.0, margin=None):
        self.cfg, self.world, self.kin = cfg, world, world.kin
        self.vel_line, self.vel_joint = vel_line, vel_joint
        self.moveit = DoosanSkills(cfg_path, margin=margin, vel=vel_joint)   # 운반·돌아가기 계획
        self.placed = []
        self.holding = None

    def begin(self, gateway, owner):
        err = sim_guard()
        if err:
            raise RuntimeError(f'운동학 스킬은 시뮬레이션 전용: {err}')
        super().begin(gateway, owner)
        self.moveit.begin(gateway, owner)

    def end(self):
        self.moveit.end()

    def _line(self, pose):
        r = self.gw.move_line(owner=self.owner, pose=pose, vel=self.vel_line, acc=self.vel_line * 2)
        return None if r.ok else SkillResult.fail(ABORT, r.message)

    def _grip(self, action):
        r = self.gw.gripper(owner=self.owner, action=action)
        return None if r.ok else SkillResult.fail(ABORT, r.message)

    def _joint_plan(self, task, placed, held, goal_lane=None):
        q0 = self.gw.backend.current_joints()
        if q0 is None:
            return SkillResult.fail(ABORT, '현재 관절각을 읽을 수 없음')
        ans = self.moveit._planner().plan(q0, task, placed, held=held, goal_lane=goal_lane)
        if not ans.get('ok'):
            return SkillResult.fail(ABORT, f"경로 계획 실패: {ans.get('error')}")
        r = self.gw.follow_joint_path(owner=self.owner, path_deg=ans['path_deg'], vel=self.vel_joint,
                                      acc=self.vel_joint * 2)
        return None if r.ok else SkillResult.fail(ABORT, r.message)

    def pick(self, task):
        posx = task.get('pick')
        if not posx:
            return SkillResult.fail(ABORT, f"레인 좌표 없음: {task['type']}/{task['color']}")
        abc, gz = vertical_abc(posx), posx[2]
        err = (self._joint_plan(task, self.placed, held=False, goal_lane={'posx': posx, 'dz': LANE_ABOVE})
               or self._grip('open')
               or self._line([posx[0], posx[1], gz, *abc])
               or self._grip('close'))
        if err:
            return err
        self.world.attach(task)
        self.world.spawn_lane(f"{task['type']}/{task['color']}", posx)     # 레인에 다음 블록 (재고 무한)
        self.holding = {'type': task['type'], 'color': task['color']}
        err = self._line([posx[0], posx[1], gz + LANE_ABOVE, *abc])
        return err or SkillResult.success(f"레인 {task.get('lane')} 에서 집기 (가상)")

    def transport(self, task, placed):
        self.placed = list(placed)
        err = self._joint_plan(task, placed, held=True)
        return err or SkillResult.success(f'놓을 자리 위로 운반 (가상, 피할 블록 {len(placed)}개)')

    def place(self, task):
        X, Y, Z, _, _, C = task['place']
        down = posx_from(self.kin.user_pose(X, Y, Z, C))
        up = posx_from(self.kin.user_pose(X, Y, task['approach_z'], C))
        err = self._line(down) or self._grip('open')
        if err:
            return err
        self.world.release()
        self.holding = None
        self.placed.append(task)
        err = self._line(up)
        return err or SkillResult.success('내려놓기 (가상, 힘 제어 없음)')

    def press_and_verify(self, task):
        return SkillResult.success('누르기·확인 생략 (가상: 접촉·힘 없음)')


def setup_sim_tcp(node, cfg, controller='dsr_controller2', name='GripperDA_v2', timeout=5.0):
    """에뮬레이터에 펜던트와 같은 TCP 를 만들고 켠다 (실로봇은 펜던트에서 이미 설정돼 있음 → 시뮬레이션 전용)."""
    import time
    from dsr_msgs2.srv import ConfigCreateTcp, SetCurrentTcp
    err = sim_guard()
    if err:
        raise RuntimeError(f'TCP 설정은 시뮬레이션 전용: {err}')
    tc = cfg['tcp_flange']
    out = []
    for srv, path, req in (
            (ConfigCreateTcp, 'tcp/config_create_tcp', ConfigCreateTcp.Request(
                name=name, pos=[float(v) for v in tc['xyz_mm']] + [0.0, 0.0, float(tc['rz_deg'])])),
            (SetCurrentTcp, 'tcp/set_current_tcp', SetCurrentTcp.Request(name=name))):
        cli = node.create_client(srv, f'{controller}/{path}')
        if not cli.wait_for_service(timeout_sec=timeout):
            raise RuntimeError(f'{path} 서비스 없음 (가상 bringup 확인)')
        fut = cli.call_async(req)
        t0 = time.time()
        while not fut.done() and time.time() - t0 < timeout:
            time.sleep(0.05)
        out.append(bool(fut.done() and fut.result() and fut.result().success))
    return all(out)
