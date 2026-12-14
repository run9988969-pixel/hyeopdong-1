#!/usr/bin/env python3
"""놓인 블록을 피해 놓을 자리 위로 운반 (MoveIt 계획 → robot_gateway 로 실행).

지금 자세(보통 레인에서 블록을 집어 들어 올린 뒤)에서 게임 JSON 의 N번 블록을 놓을 자리 위(접근점)까지,
조립 순서상 먼저 놓인 블록(1 ~ N-1, --start 로 바꿀 수 있음)을 피해 가는 관절 경로를 계획하고 실행한다.
놓기·끼우기는 하지 않는다 (build_run.py 의 place 가 접근점부터 이어서 함).

모든 로봇 쓰기 명령은 robot_gateway(RobotGateway + DoosanBackend) 의 follow_joint_path 하나로만 나간다.
게이트웨이가 경유점 개수·관절 범위·이웃 간 변화·출발점(현재 관절각)을 다시 검사한다.

실행:
  # 1) 로봇 없이 (가짜 출발 자세, Mock 백엔드) - 계획만 확인
  python3 robot/avoid_run.py examples/sample-house.json --order 6 --sim
  # 2) 실로봇: 계획만 하고 움직이지 않음 (현재 관절각은 로봇에서 읽음)
  python3 robot/avoid_run.py 작품.json --order 6
  # 3) 실로봇 실행: 경로 요약을 보고 'start' 입력해야 움직임
  python3 robot/avoid_run.py 작품.json --order 6 --execute --empty

  --empty : 손에 블록이 없을 때 (처음 시험은 이것으로: 블록 없이 경로만 따라가 봄)
  --start : 이 순서부터 놓인 것으로 봄 (기본 1 → 1 ~ N-1 이 놓여 있다고 봄)
"""
import argparse
import json
import sys
import threading
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(ROOT / 'tools'))
sys.path.insert(0, str(ROOT.parent / 'src' / 'robot_gateway'))   # colcon 빌드 안 해도 저장소의 게이트웨이를 씀

from convert_to_robot import convert, validate  # noqa: E402
from avoid_path import MARGIN_MM, AvoidPlannerProcess  # noqa: E402

ROBOT_ID, CONTROLLER = 'dsr01', 'dsr_controller2'
VEL_DEG_S, ACC_DEG_S2 = 15.0, 30.0        # 처음에는 느리게 (게이트웨이 상한 60 / 120)
SIM_START_DEG = [-30.0, 10.0, 100.0, 0.0, 70.0, 0.0]   # --sim 출발 자세: 판 -Y 쪽 위 (팔이 판 밖)


def load_tasks(game_json, cfg):
    data = json.loads(Path(game_json).read_text(encoding='utf-8'))
    errs = validate(data)
    if errs:
        sys.exit('게임 JSON 문제:\n  ' + '\n  '.join(errs))
    tasks, _, _ = convert(data, cfg)
    return tasks


class RealRobot:
    """실로봇: 노드를 백그라운드에서 돌리고 게이트웨이(Doosan 백엔드) 를 만든다."""

    def __init__(self):
        import rclpy
        from rclpy.executors import MultiThreadedExecutor
        from robot_gateway import RobotGateway
        from robot_gateway.backends.doosan_backend import DoosanBackend
        rclpy.init()
        self.rclpy = rclpy
        self.node = rclpy.create_node('avoid_run', namespace=ROBOT_ID)
        self.ex = MultiThreadedExecutor()
        self.ex.add_node(self.node)
        threading.Thread(target=self.ex.spin, daemon=True).start()
        self.backend = DoosanBackend(self.node, controller=CONTROLLER)
        self.gw = RobotGateway(self.backend, on_event=lambda lv, m: print(f'  [{lv}] {m}'))
        import time
        for _ in range(50):                      # 서비스 발견 대기 (최대 5초)
            if self.backend.current_joints() is not None:
                break
            time.sleep(0.1)

    def close(self):
        try:
            self.ex.shutdown()
            self.node.destroy_node()
            self.rclpy.shutdown()
        except Exception:
            pass


class SimRobot:
    def __init__(self, start):
        from robot_gateway import RobotGateway
        from robot_gateway.backends.mock_backend import MockBackend
        self.backend = MockBackend()
        self.backend.joints = list(start)
        self.gw = RobotGateway(self.backend, on_event=lambda lv, m: print(f'  [{lv}] {m}'))

    def close(self):
        pass


def main():
    ap = argparse.ArgumentParser(description='놓인 블록을 피해 놓을 자리 위로 운반 (MoveIt → robot_gateway)')
    ap.add_argument('game_json')
    ap.add_argument('--order', type=int, required=True, help='운반할 블록 순서 번호')
    ap.add_argument('--start', type=int, default=1, help='이 순서부터 놓인 것으로 봄 (기본 1)')
    ap.add_argument('-c', '--config', default=str(ROOT / 'tools/robot_config.json'))
    ap.add_argument('--margin', type=float, default=MARGIN_MM, help=f'놓인 블록 부풀림 mm (기본 {MARGIN_MM})')
    ap.add_argument('--empty', action='store_true', help='손에 블록 없음 (손가락만 붙여 계획)')
    ap.add_argument('--vel', type=float, default=VEL_DEG_S, help=f'관절 속도 deg/s (기본 {VEL_DEG_S})')
    ap.add_argument('--sim', action='store_true', help='로봇 없이 Mock 게이트웨이로 (출발 자세는 --q-start 또는 기본값)')
    ap.add_argument('--q-start', type=float, nargs=6, metavar='J', help='--sim 출발 관절각 (deg)')
    ap.add_argument('--execute', action='store_true', help='실제로 움직임 (없으면 계획만)')
    ap.add_argument('-o', '--output', help='계획 결과 JSON 저장')
    a = ap.parse_args()

    cfg = json.loads(Path(a.config).read_text(encoding='utf-8'))
    tasks = load_tasks(a.game_json, cfg)
    by = {t['order']: t for t in tasks}
    if a.order not in by:
        sys.exit(f'순서 {a.order} 블록이 없음 (1 ~ {len(tasks)})')
    task = by[a.order]
    placed = [t for t in tasks if a.start <= t['order'] < a.order]
    X, Y, Z, _, _, C = task['place']
    print(f"순서 {a.order}: {task['type']} {task['color']} → 놓을 자리 위 (사용자 {X:.2f}, {Y:.2f}, z {task['approach_z']:.2f}) C {C:.1f}")
    print(f"피할 블록 {len(placed)}개 (순서 {a.start}~{a.order - 1}) · 부풀림 {a.margin} mm · 손에 {'없음' if a.empty else '블록'}")

    rb = SimRobot(a.q_start or SIM_START_DEG) if a.sim else RealRobot()
    planner = None
    try:
        q0 = rb.backend.current_joints()
        if q0 is None:
            sys.exit('현재 관절각을 읽을 수 없음 (bringup / Discovery / 서비스 확인)')
        print('현재 관절각 (deg): ' + ', '.join(f'{v:.2f}' for v in q0))
        print('경로 계획 중 (MoveIt, 로봇과 분리된 도메인)...', flush=True)
        planner = AvoidPlannerProcess(a.config, margin=a.margin)
        ans = planner.plan(q0, task, placed, held=not a.empty)
        if not ans.get('ok'):
            sys.exit(f"계획 실패: {ans.get('error')}")
        info, path = ans['info'], ans['path_deg']
        print(f"계획 성공 ({info['how']}): 경유점 {info['points']}개 (원래 {info['raw_points']}) · TCP 경로 {info['tcp_path_mm']:.0f} mm · "
              f"최고 사용자 z {info['max_tcp_z_user']:.0f} mm")
        jumps = [max(abs(x - y) for x, y in zip(p, q)) for p, q in zip(path, path[1:])]
        print(f"  이웃 경유점 최대 관절 변화 {max(jumps):.1f}° · 관절 전체 변화 "
              + ', '.join(f'J{i + 1} {path[-1][i] - path[0][i]:+.1f}' for i in range(6)))
        if a.output:
            Path(a.output).write_text(json.dumps({'order': a.order, 'placed': [t['order'] for t in placed],
                                                  'info': info, 'path_deg': path}, ensure_ascii=False) + '\n')
            print(f'  저장 {a.output}')
        if not (a.execute or a.sim):
            print('계획만 함 (움직이려면 --execute)')
            return
        if a.execute and not a.sim:
            print('\n실제 로봇이 움직입니다. 판 위 블록이 도면대로 놓여 있는지, 비상정지 버튼을 확인하세요.')
            if input("시작하려면 'start' 입력: ").strip() != 'start':
                sys.exit('취소')
        res = rb.gw.follow_joint_path(owner='avoid_run', path_deg=path, vel=a.vel, acc=a.vel * 2)
        print(('완료: ' if res.ok else '실패: ') + res.message)
        if res.ok:
            end = rb.backend.current_joints()
            if end is not None:
                d = max(abs(x - y) for x, y in zip(end, path[-1]))
                print(f'  도착 확인: 계획 끝과 {d:.2f}° 차이')
        sys.exit(0 if res.ok else 1)
    except KeyboardInterrupt:
        print('Ctrl+C → 정지 명령')
        if not a.sim:
            print(rb.gw.estop(owner='avoid_run').message)
        sys.exit(1)
    finally:
        if planner is not None:
            planner.close()
        rb.close()


if __name__ == '__main__':
    main()
