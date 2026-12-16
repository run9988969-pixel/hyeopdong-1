"""단위 스킬 시험 CLI (skill_test).

GatewayClient + dev_session() 또는 --mock (RobotGateway(MockBackend))으로
pick / regrasp / transport / place / verify / discard 단계를 개별 또는 순차 실행한다.
discard 는 기본 순서에 없음: --step discard 로 따로 준다 (끼움 실패 블록을 폐기 자리에 버리기).
"""
import argparse
import json
from pathlib import Path
import sys
from typing import Any, Dict, List, Optional

from .gateway_skills import GatewayAdapter, GatewaySkills
from .station_loader import StationLoader

VALID_STEPS = ('pick', 'regrasp', 'transport', 'place', 'verify', 'discard')


def _load_plan_blocks(plan_path: Optional[str]) -> List[Dict[str, Any]]:
    if not plan_path:
        return [{
            'order': 1,
            'id': 'test_blk_1',
            'type': '2x2',
            'color': 'red',
            'x': 2,
            'y': 18,
            'w': 2,
            'd': 2,
            'layer': 0,
            'grasp_axis': 'x',
            'needs_regrasp': False,
        }]

    raw = json.loads(Path(plan_path).read_text(encoding='utf-8'))
    if isinstance(raw, dict) and 'blocks' in raw and raw.get('version') == 1 and 'robot_ready' in raw:
        return list(raw['blocks'])
    if isinstance(raw, list):
        return raw
    if isinstance(raw, dict) and 'blocks' in raw:
        # MapDesign 포맷일 수 있으므로 AssemblyPlanner 시도 후 직접 블록 목록 사용
        try:
            from assembly_planner import AssemblyPlanner
            planned = AssemblyPlanner().plan(raw)
            if isinstance(planned, dict) and planned.get('blocks'):
                return list(planned['blocks'])
        except Exception:
            pass
        blocks = []
        for idx, b in enumerate(raw['blocks']):
            item = dict(b)
            item.setdefault('order', idx + 1)
            item.setdefault('id', f'blk_{idx + 1}')
            blocks.append(item)
        return blocks
    raise ValueError(f'지원하지 않는 플랜 JSON 형식입니다: {plan_path}')


def _run_steps(
    skills: GatewaySkills,
    task: Dict[str, Any],
    placed: List[Dict[str, Any]],
    steps: List[str],
) -> int:
    for st in steps:
        if st == 'pick':
            res = skills.pick(task)
        elif st == 'regrasp':
            res = skills.regrasp(task)
        elif st == 'transport':
            res = skills.transport(task, placed)
        elif st == 'place':
            res = skills.place(task)
        elif st == 'verify':
            res = skills.press_and_verify(task)
        elif st == 'discard':
            res = skills.discard(task, placed)
        else:
            print(f'[ERROR] 알 수 없는 단계: {st}', file=sys.stderr)
            return 2

        tag = 'OK' if res.ok else f'FAIL({res.kind})'
        print(f'[{tag}] {st}: {res.message}')
        if not res.ok:
            return 1
    return 0


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description='GatewaySkills 단위 동작 시험 CLI')
    ap.add_argument('--url', default='http://127.0.0.1:8609', help='웹 HMI/게이트웨이 URL (기본 http://127.0.0.1:8609)')
    ap.add_argument('--pin', default='', help='운영자/개발자 PIN')
    ap.add_argument('--plan', default=None, help='AssemblyPlan 또는 MapDesign JSON 경로')
    ap.add_argument('--order', type=int, default=1, help='실행할 블록 순서 번호 (기본 1)')
    ap.add_argument('--step', default='pick,regrasp,transport,place,verify',
                    help='실행할 단계 쉼표 구분 (pick,regrasp,transport,place,verify,discard). discard 는 따로 지정')
    ap.add_argument('--station', default=None, help='station.yaml 경로')
    ap.add_argument('--dry-run', action='store_true', help='실제 모션 명령을 보내지 않고 시뮬레이션 출력')
    ap.add_argument('--mock', action='store_true', help='로컬 RobotGateway(MockBackend)로 실행')
    ap.add_argument('--calibrate', action='store_true', help='첫 블록 전 판 스터드 force_down 높이 보정 수행')
    ap.add_argument('--simple-skills', action='store_true', help='힘 기반 pick/wiggle/slide 대신 단순 위치 기반 스킬 사용')
    args = ap.parse_args(argv)

    steps = [s.strip().lower() for s in str(args.step).split(',') if s.strip()]
    for s in steps:
        if s not in VALID_STEPS:
            print(f'[ERROR] 지원하지 않는 단계: {s} (허용: {", ".join(VALID_STEPS)})', file=sys.stderr)
            return 2

    blocks = sorted(_load_plan_blocks(args.plan), key=lambda b: int(b.get('order', 0)))
    target = next((b for b in blocks if int(b.get('order', 0)) == args.order), None)
    if target is None:
        print(f'[ERROR] order={args.order} 블록을 찾을 수 없습니다', file=sys.stderr)
        return 2
    placed = [b for b in blocks if int(b.get('order', 0)) < args.order]

    station = StationLoader(station_path=args.station) if args.station else StationLoader()

    if args.mock:
        from robot_gateway import RobotGateway
        from robot_gateway.backends.mock_backend import MockBackend
        gw = RobotGateway(MockBackend())
        adapter = GatewayAdapter(gw, owner='skill_test', caller='dev')
        skills = GatewaySkills(
            station,
            dry_run=args.dry_run,
            caller='dev',
            use_force_skills=not args.simple_skills,
            calibrate_first=bool(args.calibrate),
        )
        skills.begin(adapter, 'skill_test')
        try:
            return _run_steps(skills, target, placed, steps)
        finally:
            skills.end()

    from robot_gateway.http_client import GatewayClient
    cli = GatewayClient(base_url=args.url, pin=args.pin, operator='skill_test', role='operator')
    with cli.dev_session(task_name='skill_test', ttl_sec=15.0):
        adapter = GatewayAdapter(cli, owner='skill_test', caller='dev')
        skills = GatewaySkills(
            station,
            dry_run=args.dry_run,
            caller='dev',
            use_force_skills=not args.simple_skills,
            calibrate_first=bool(args.calibrate),
        )
        skills.begin(adapter, 'skill_test')
        try:
            return _run_steps(skills, target, placed, steps)
        finally:
            skills.end()


if __name__ == '__main__':
    sys.exit(main())
