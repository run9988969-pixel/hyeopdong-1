#!/usr/bin/env python3
"""놓인 블록을 피하는 운반 경로 계획 (MoveIt 2 RRTConnect).

robot/avoid_run.py 가 이 파일을 '계획 전용 하위 프로세스'로 띄운다.
  - 로봇 bringup 과 섞이지 않게 별도 ROS 도메인(187)·localhost 로만 move_group 을 띄움 (run_plan.sh 와 같은 방식)
  - 표준입력으로 JSON 한 줄 요청 → 표준출력으로 JSON 한 줄 응답

요청 {"q_start_deg": [6], "task": 놓을 블록, "placed": [이미 놓인 블록...], "held": true, "goal_lane": null}
  goal_lane = {"posx": 레인 posx, "dz": mm} 이면 레인 위로 (돌아가는 길) 계획
응답 {"ok": true, "path_deg": [[6]...], "info": {...}}  /  {"ok": false, "error": "..."}

장면: 판 + 이미 놓인 블록(사방·위로 margin mm 부풀림) + 손에 든 블록과 손가락(link_6 에 붙임).
출발점(현재 관절각) → 놓을 자리 위 접근점까지 계획하고, 실행하기 좋게 경유점을 줄인다.
줄일 때는 남는 경유점 사이 직선(관절 공간)을 1° 간격으로 다시 충돌 검사한다.
"""
import json
import os
import subprocess
import sys
import tempfile
from pathlib import Path

import numpy as np
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parent))
import plan_build as pb  # noqa: E402  (팀원 계획기의 기구학·장면 도구를 그대로 씀)

MARGIN_MM = 10.0          # 놓인 블록을 이만큼 부풀려 피함 (교시·놓기 오차 + 스플라인이 경유점 사이에서 벗어나는 양)
SIMPLIFY_STEP_DEG = 10.0  # 줄인 경로의 이웃 경유점 사이 최대 관절 변화 (게이트웨이 한계 20° 의 절반)
CHECK_RES_DEG = 1.0       # 줄일 때 직선 구간 충돌 검사 간격
RRT_TRIES = 5             # 막혔을 때 RRT 를 몇 번 돌려 가장 짧은 경로를 고를지
MAX_TCP_Z_USER = 400.0    # 이보다 높이 올라가는 경로는 거부 (판 위 400 mm, 작업 공간 밖으로 크게 도는 경로)
MAX_POINTS = 60           # 게이트웨이 한계 100 보다 여유 있게
ISOLATED_ENV = {'ROS_DOMAIN_ID': '187', 'ROS_AUTOMATIC_DISCOVERY_RANGE': 'LOCALHOST'}


# =========================================================
#  계획 서버 (하위 프로세스 안)
# =========================================================
class AvoidServer:
    def __init__(self, cfg, margin):
        import rclpy
        self.cfg, self.margin = cfg, margin
        self.kin, params = pb.model(cfg)
        self.tmp = tempfile.TemporaryDirectory()
        self.ns = 'avoid_' + Path(self.tmp.name).name.replace('-', '_')
        pf = Path(self.tmp.name) / 'plan.yaml'
        pf.write_text(yaml.safe_dump({'/**': {'ros__parameters': params}}))
        self.proc = subprocess.Popen(['/opt/ros/jazzy/lib/moveit_ros_move_group/move_group',
                                      '--ros-args', '-r', '__ns:=/' + self.ns, '--params-file', str(pf)],
                                     stdout=subprocess.DEVNULL, stderr=open(Path(self.tmp.name) / 'move_group.log', 'w'))
        rclpy.init()
        self.node = rclpy.create_node('avoid_path', namespace=self.ns)
        self.pl = pb.Planner(self.node, self.ns, self.kin, cfg)
        P = cfg['pitch_mm']
        self.pl.apply([self.pl.box('plate', [11 * P, 11 * P, cfg['plate_top_z'] - 5], [24 * P, 24 * P, 10])])
        self.ids = []

    def close(self):
        import rclpy
        try:
            self.node.destroy_node()
            rclpy.shutdown()
        finally:
            if self.proc.poll() is None:
                self.proc.kill()          # Jazzy move_group 종료 크래시 회피 (plan_build 와 같음)
            self.proc.wait(timeout=5)
            self.tmp.cleanup()

    # ---------- 장면 ----------
    def placed_box(self, t, oid):
        """놓인 블록 (돌기 포함) 을 사방·위로 margin 만큼 부풀린 상자. 아래는 판/아래층이라 부풀리지 않음."""
        P, m = self.cfg['pitch_mm'], self.margin
        w, d = t['size_cells']
        top = t['block_top_z']
        bot = top - t['height_mm']
        hi = top + (pb.STUD_H if t['type'] != 'slope' else 0.0) + m
        X, Y = t['place'][0], t['place'][1]
        return self.pl.box(oid, [X, Y, (bot + hi) / 2], [w * P + 2 * m, d * P + 2 * m, hi - bot - pb.SHRINK])

    def set_scene(self, placed, task, held):
        from moveit_msgs.msg import CollisionObject
        objs = []
        for oid in self.ids:
            o = CollisionObject()
            o.id, o.header.frame_id, o.operation = oid, 'base_link', CollisionObject.REMOVE
            objs.append(o)
        self.ids = [f"placed_{t['order']}" for t in placed]
        objs += [self.placed_box(t, oid) for t, oid in zip(placed, self.ids)]
        self.pl.apply(objs, attached=self.pl.held_object(task, with_block=held))

    # ---------- 경로 줄이기 ----------
    def segment_ok(self, a, b):
        n = max(1, int(np.ceil(np.rad2deg(np.max(np.abs(b - a))) / CHECK_RES_DEG)))
        for s in np.linspace(0, 1, n + 1)[1:-1]:
            if not self.pl.valid(a + (b - a) * s)[0]:
                return False
        return True

    def simplify(self, path):
        """앞에서부터 가능한 먼 경유점으로 건너뛰되, 관절 변화 ≤ SIMPLIFY_STEP_DEG 이고 그 사이 직선이 충돌 없을 때만."""
        path = [np.asarray(q, float) for q in path]
        out, i = [path[0]], 0
        while i < len(path) - 1:
            j = len(path) - 1
            while j > i + 1:
                if (np.rad2deg(np.max(np.abs(path[j] - path[i]))) <= SIMPLIFY_STEP_DEG
                        and self.segment_ok(path[i], path[j])):
                    break
                j -= 1
            # 계획기 점 사이도 촘촘히 나눠 둠 (RRT 결과 이웃 점이 SIMPLIFY_STEP 보다 멀 수 있음)
            gap = np.rad2deg(np.max(np.abs(path[j] - path[i])))
            k = max(1, int(np.ceil(gap / SIMPLIFY_STEP_DEG)))
            for s in np.linspace(0, 1, k + 1)[1:]:
                out.append(path[i] + (path[j] - path[i]) * s)
            i = j
        return out

    # ---------- 요청 처리 ----------
    def plan(self, req):
        t = req['task']
        X, Y, _, _, _, C = t['place']
        q0 = np.deg2rad(np.asarray(req['q_start_deg'], float))
        self.set_scene(req.get('placed', []), t, bool(req.get('held', True)))
        ok, pairs = self.pl.valid(q0)
        if not ok:
            return {'ok': False, 'error': f'출발 자세가 장면과 충돌 {pairs[:3]} (놓인 블록에 너무 가깝거나 장면이 실제와 다름)'}
        gl = req.get('goal_lane')
        if gl:      # 레인 위로 돌아가기 (베이스 posx 를 수직으로 세운 자세 + dz)
            goal = self.kin.lane_pose(gl['posx'], gl.get('dz', 0.0))
        else:       # 놓을 자리 위 접근점 (사용자 좌표계)
            goal = self.kin.user_pose(X, Y, t['approach_z'], C)
        q_goal = self.kin.ik(goal, q0)
        if q_goal is None:
            return {'ok': False, 'error': '목표 자세 역기구학 실패 (도달 범위 밖?)'}
        ok, pairs = self.pl.valid(q_goal)
        if not ok:
            return {'ok': False, 'error': f'접근점이 충돌 {pairs[:3]} (margin {self.margin} mm 로는 들어갈 자리가 없음)'}
        if self.segment_ok(q0, q_goal):
            raw, how = [q0, q_goal], '직선 (관절 공간)'   # 막힌 게 없으면 가장 짧고 예측 쉬운 경로
        else:
            best = None
            for _ in range(RRT_TRIES):                    # RRT 는 무작위라 가끔 크게 돌아감 → 여러 번 중 가장 짧은 것
                raw, err = self.pl.rrt(q0, q_goal, tries=1)
                if err:
                    continue
                raw[0] = q0                  # 계획기가 시작점을 조금 다르게 돌려줘도 정확히 현재 자세에서 출발
                cand = self.simplify(raw)
                length, zmax = pb.tcp_path_mm(self.kin, cand)
                if best is None or length < best[0]:
                    best = (length, raw, cand)
            if best is None:
                return {'ok': False, 'error': f'RRTConnect {RRT_TRIES}회 모두 실패'}
            _, raw, path = best
            how = f'RRTConnect {RRT_TRIES}회 중 최단'
        if how.startswith('직선'):
            path = self.simplify(raw)
        if len(path) > MAX_POINTS:
            return {'ok': False, 'error': f'경유점 {len(path)}개 > {MAX_POINTS} (경로가 너무 김)'}
        length, zmax = pb.tcp_path_mm(self.kin, path)
        if zmax > MAX_TCP_Z_USER:
            return {'ok': False, 'error': f'경로 최고 높이 사용자 z {zmax:.0f} mm > {MAX_TCP_Z_USER:.0f} (너무 크게 돌아감, 다시 시도)'}
        return {'ok': True,
                'path_deg': [[round(float(v), 4) for v in np.rad2deg(q)] for q in path],
                'info': {'how': how, 'raw_points': len(raw), 'points': len(path), 'tcp_path_mm': round(length, 1),
                         'max_tcp_z_user': round(zmax, 1), 'placed': len(req.get('placed', [])),
                         'margin_mm': self.margin}}


def serve(cfg_path, margin):
    cfg = json.loads(Path(cfg_path).read_text(encoding='utf-8'))
    srv = AvoidServer(cfg, margin)
    try:
        print(json.dumps({'ready': True}), flush=True)
        for line in sys.stdin:
            if not line.strip():
                continue
            try:
                ans = srv.plan(json.loads(line))
            except Exception as e:          # 한 요청이 실패해도 서버는 계속
                ans = {'ok': False, 'error': f'계획 오류: {e}'}
            print(json.dumps(ans, ensure_ascii=False), flush=True)
    finally:
        srv.close()


# =========================================================
#  클라이언트 (avoid_run.py 쪽에서 사용)
# =========================================================
class AvoidPlannerProcess:
    """계획 서버를 격리된 ROS 환경의 하위 프로세스로 띄우고 JSON 으로 주고받는다."""

    def __init__(self, cfg_path, margin=MARGIN_MM, timeout=60.0):
        env = dict(os.environ, **ISOLATED_ENV)
        for k in ('ROS_LOCALHOST_ONLY', 'ROS_DISCOVERY_SERVER', 'ROS_SUPER_CLIENT'):
            env.pop(k, None)
        env['ROS_LOG_DIR'] = tempfile.mkdtemp(prefix='avoid_ros_log_')
        self.p = subprocess.Popen([sys.executable, __file__, '--serve', '-c', str(cfg_path), '--margin', str(margin)],
                                  stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True, env=env)
        first = self._read(timeout)
        if not first.get('ready'):
            raise RuntimeError(f'계획 서버 시작 실패: {first}')

    def _read(self, timeout):
        import select
        r, _, _ = select.select([self.p.stdout], [], [], timeout)
        if not r:
            raise RuntimeError('계획 서버 응답 없음')
        line = self.p.stdout.readline()
        if not line:
            raise RuntimeError('계획 서버가 종료됨')
        return json.loads(line)

    def plan(self, q_start_deg, task, placed, held=True, timeout=90.0, goal_lane=None):
        """goal_lane={'posx': 레인 posx, 'dz': mm} 이면 접근점 대신 레인 위로 계획."""
        self.p.stdin.write(json.dumps({'q_start_deg': list(q_start_deg), 'task': task, 'placed': placed,
                                       'held': held, 'goal_lane': goal_lane}) + '\n')
        self.p.stdin.flush()
        return self._read(timeout)

    def close(self):
        try:
            self.p.stdin.close()
            self.p.wait(timeout=10)
        except Exception:
            self.p.kill()


if __name__ == '__main__':
    import argparse
    ap = argparse.ArgumentParser(description='놓인 블록을 피하는 운반 경로 계획 서버 (avoid_run.py 가 띄움)')
    ap.add_argument('--serve', action='store_true')
    ap.add_argument('-c', '--config', default=str(pb.ROOT / 'tools/robot_config.json'))
    ap.add_argument('--margin', type=float, default=MARGIN_MM)
    a = ap.parse_args()
    if not a.serve:
        sys.exit('직접 실행하지 말고 robot/avoid_run.py 를 쓰세요')
    serve(a.config, a.margin)
