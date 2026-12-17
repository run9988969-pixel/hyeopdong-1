"""단위테스트 실행 진입점 (임시, docs/unit_test_guide.md 2절의 run_plan / test_skill).

  # 미니 도면 전체 (로봇 없이)
  python3 src/block_control/block_control/cli.py run_plan --plan src/block_control/examples/one_block.json --mock
  # 실패를 넣어 재개 흐름 확인 (3번 레인 빔 → PAUSED_REFILL)
  python3 src/block_control/block_control/cli.py run_plan --plan block_world_game/examples/sample-house.json --mock --mock-fail pick:3:refill
  # 운반만 실제 MoveIt 계획 (로봇 없이)
  python3 src/block_control/block_control/cli.py run_plan --plan block_world_game/examples/sample-house.json --sim --upto 6
  # 가상 로봇 (두산 에뮬레이터 + RViz 블록): 터미널 1) bash src/block_control/sim/start_virtual.sh
  #   터미널 2) source src/block_control/sim/env.sh && python3 src/block_control/block_control/cli.py run_plan --plan ... --virtual
  # 단일 스킬 (실로봇: 운반만 구현됨, 'start' 입력해야 움직임)
  python3 src/block_control/block_control/cli.py test_skill --skill transport --plan 작품.json --order 6 --station config/station.yaml --empty

저장소 루트에서 실행 (ROS·워크스페이스 source 후). 진행 상태는 --progress 파일에 JSON 한 줄씩 쌓인다.
"""
import argparse
import json
import sys
import tempfile
from pathlib import Path

REPO = Path(__file__).resolve().parents[3]
ROBOT_DIR = REPO / 'block_world_game' / 'robot'
for p in (ROBOT_DIR, REPO / 'block_world_game' / 'tools', REPO / 'src' / 'robot_gateway', REPO / 'src' / 'm0609_monitor',
          REPO / 'src' / 'block_control'):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

from block_control.runner import SkillRunner  # noqa: E402
from block_control.skills import DoosanSkills, MockSkills, SimSkills  # noqa: E402

DEFAULT_CONFIG = REPO / 'block_world_game' / 'tools' / 'robot_config.json'


def load(args):
    """설정(+station.yaml) 과 작업 목록. 계획 서버가 같은 좌표를 쓰도록 합친 설정 파일 경로도 돌려준다."""
    import avoid_run
    cfg = json.loads(Path(args.config).read_text(encoding='utf-8'))
    cfg_path = str(args.config)
    if args.station:
        cfg = avoid_run.apply_station(cfg, args.station)
        tmp = tempfile.NamedTemporaryFile('w', suffix='.json', delete=False, encoding='utf-8')
        json.dump(cfg, tmp, ensure_ascii=False)
        tmp.close()
        cfg_path = tmp.name
    board = json.loads(Path(args.plan).read_text(encoding='utf-8')).get('board') or {}
    cfg['board_mm'] = board.get('cols', 24) * board.get('pitch_mm', cfg.get('pitch_mm', 15.95))
    return cfg, cfg_path, avoid_run.load_tasks(args.plan, cfg)


def parse_fail(items):
    fail = {}
    for it in items or []:
        step, order, kind = it.split(':')
        fail.setdefault(step, {})[int(order)] = kind
    return fail


def make_robot(args):
    """(gateway, backend, close) — --mock 이면 Mock 게이트웨이, 아니면 실로봇 Doosan 게이트웨이."""
    import avoid_run
    if args.mock:
        rb = avoid_run.SimRobot(avoid_run.SIM_START_DEG)
    else:
        rb = avoid_run.RealRobot()
    return rb


def printer(path):
    f = open(path, 'a', encoding='utf-8') if path else None

    def on_progress(p):
        a = p['active_block'] or {}
        tag = f"순서 {a.get('order')} {a.get('type')} {a.get('color')}" if a else ''
        print(f"[{p['time']}] {p['fsm_state']:14} {len(p['completed_ids'])}/{p['total_blocks']} {tag}"
              + (f"  ⚠ {p['alert']}" if p['alert'] else ''), flush=True)
        if f:
            f.write(json.dumps(p, ensure_ascii=False) + '\n')
            f.flush()
    return on_progress


def run_virtual(a, cfg, cfg_path, tasks):
    """가상 로봇에서 집기→운반→놓기 전체를 게이트웨이로 실행하고 RViz 에 블록을 보여준다."""
    import time
    import avoid_run
    from block_control.sim_world import BlockWorld, KinematicSkills, make_kin, setup_sim_tcp, sim_guard
    err = sim_guard()
    if err:
        sys.exit(f'--virtual 은 시뮬레이션 전용: {err}')
    rb = avoid_run.RealRobot()                       # 에뮬레이터의 dsr_controller2 (같은 DoosanBackend)
    try:
        if rb.backend.current_joints() is None:
            sys.exit('가상 로봇 응답 없음 → bash src/block_control/sim/start_virtual.sh 먼저')
        print('가상 TCP 설정:', 'OK' if setup_sim_tcp(rb.node, cfg) else '실패')
        print(rb.gw.move_home(owner='sim', vel_j=40).message)
        world = BlockWorld(rb.node, cfg, make_kin(cfg))
        time.sleep(0.5)
        skills = KinematicSkills(cfg, cfg_path, world, vel_joint=a.vel)
        if a.cmd == 'run_plan':
            runner = SkillRunner(rb.gw, skills, tasks, order_id=Path(a.plan).stem, on_progress=printer(a.progress))
            state = runner.run(start=a.start, upto=a.upto)
            print('블록 표시는 계속 보입니다. 끝내려면 Ctrl+C')
            while True:
                time.sleep(1)
        sys.exit('가상 모드는 run_plan 만 지원')
    except KeyboardInterrupt:
        pass
    finally:
        rb.close()


def main():
    ap = argparse.ArgumentParser(description='SkillRunner / Mini FSM 단위테스트 (임시)')
    sub = ap.add_subparsers(dest='cmd', required=True)
    for name in ('run_plan', 'test_skill'):
        s = sub.add_parser(name)
        s.add_argument('--plan', required=True, help='게임 JSON (도면)')
        s.add_argument('-c', '--config', default=str(DEFAULT_CONFIG))
        s.add_argument('--station', help='웹 HMI 티칭 좌표 config/station.yaml')
        s.add_argument('--mock', action='store_true', help='로봇 없이 (Mock 게이트웨이 + MockSkills)')
        s.add_argument('--sim', action='store_true', help='로봇 없이, 운반만 실제 MoveIt 계획 (Mock 게이트웨이)')
        s.add_argument('--virtual', action='store_true',
                       help='두산 에뮬레이터 가상 로봇 + RViz 블록 (sim/start_virtual.sh 먼저, sim/env.sh source)')
        s.add_argument('--dry', action='store_true',
                       help='로봇 없이 실로봇 스킬(DoosanSkills) 동작 목록·경로 검사 (Mock 게이트웨이 + DryRobot)')
        s.add_argument('--no-calib', action='store_true', help='판 높이 측정 건너뜀')
        s.add_argument('--moveit', action='store_true', help='운반을 MoveIt 회피 경로로 (보류 중, 기본은 안전 높이)')
        s.add_argument('--progress', help='AssemblyProgress JSON lines 저장 파일')
        s.add_argument('--empty', action='store_true', help='실로봇 운반 시 손에 블록 없음')
        s.add_argument('--vel', type=float, default=15.0, help='실로봇 운반 관절 속도 deg/s')
    rp = sub.choices['run_plan']
    rp.add_argument('--start', type=int, default=1, help='이 순서부터 (같은 블록부터 재개)')
    rp.add_argument('--upto', type=int)
    rp.add_argument('--mock-fail', nargs='*', metavar='단계:순서:종류',
                    help='Mock 실패 넣기 예) pick:3:refill press_and_verify:5:verify_fail')
    ts = sub.choices['test_skill']
    ts.add_argument('--skill', required=True, choices=('pick', 'transport', 'place', 'press'))
    ts.add_argument('--order', type=int, required=True)
    a = ap.parse_args()

    cfg, cfg_path, tasks = load(a)
    a.mock = a.mock or a.sim or a.dry
    if a.virtual:
        return run_virtual(a, cfg, cfg_path, tasks)
    if not a.mock and input("실제 로봇이 움직일 수 있습니다. 시작하려면 'start' 입력: ").strip() != 'start':
        sys.exit('취소')
    rb = make_robot(a)
    fail = parse_fail(getattr(a, 'mock_fail', None))
    if a.sim:
        import avoid_run
        skills = SimSkills(cfg_path, fail, pick_pose_deg=avoid_run.SIM_START_DEG)
    elif a.dry:
        import block_motions
        skills = DoosanSkills(cfg, cfg_path, tasks, robot=block_motions.DryRobot(cfg), calib=not a.no_calib,
                              board_w=cfg['board_mm'])
    elif a.mock:
        skills = MockSkills(fail)
    else:
        skills = DoosanSkills(cfg, cfg_path, tasks, calib=not a.no_calib, moveit=a.moveit, vel=a.vel,
                              board_w=cfg['board_mm'])
    try:
        if a.cmd == 'run_plan':
            runner = SkillRunner(rb.gw, skills, tasks, order_id=Path(a.plan).stem, on_progress=printer(a.progress))
            state = runner.run(start=a.start, upto=a.upto)
            if a.dry:
                skills.robot.report()
            sys.exit(0 if state == 'DONE' else 1)
        # test_skill: 한 블록의 한 단계만 (앞 순서는 놓였다고 봄)
        by = {t['order']: t for t in tasks}
        t = by.get(a.order) or sys.exit(f'순서 {a.order} 없음')
        placed = [x for x in tasks if x['order'] < a.order]
        lease = rb.gw.acquire_auto_lease(owner='block_skill_runner')
        if not lease.ok:
            sys.exit(lease.message)
        skills.begin(rb.gw, 'block_skill_runner')
        try:
            call = {'pick': lambda: skills.pick(t), 'transport': lambda: skills.transport(t, placed),
                    'place': lambda: skills.place(t), 'press': lambda: skills.press_and_verify(t)}[a.skill]
            r = call()
        finally:
            skills.end()
            rb.gw.release_auto_lease(owner='block_skill_runner')
        print(('OK  ' if r.ok else f'실패({r.kind}) ') + r.message)
        sys.exit(0 if r.ok else 1)
    except KeyboardInterrupt:
        print('Ctrl+C → 게이트웨이 E-STOP')
        print(rb.gw.estop(owner='block_skill_runner', reason='Ctrl+C').message)
        sys.exit(1)
    finally:
        rb.close()


if __name__ == '__main__':
    main()
