"""스크립트 스킬 (12/16): FSM 주문을 실기 검증된 block_world_game/robot/build_with_roof.py 로 조립.

block_fsm_node --skills script 로 켬 (launch: skills:=script). 기본(gateway)은 그대로 GatewaySkills.

  - ScriptPlanner : 주문 접수 시 계획. 게임이 정한 순서·잡는 방향(grip, grip_face) 그대로 쓰고
                    convert_to_robot.validate(3×2 짧은 면 허용) + build_with_roof --dry 로 끝까지 돌려 봄.
                    '중단' 이 나오면 robot_ready=False 로 주문 거절 (로봇 안 움직임)
  - ScriptSkills  : 주문 시작 시 그 주문 도면으로 build_with_roof.py 를 한 번 띄우고(--start = 지금 단계),
                    로그로 FSM 단계를 맞춤.
                      pick            → '===== 순서 N/' 이 나올 때까지 (그 블록 시작)
                      regrasp·transport·place → 스크립트가 함 (바로 OK)
                      press_and_verify → '순서 N 완료' 가 나올 때까지
                    스크립트가 '중단:' 으로 끝나면: '비었음' → REFILL (작업자 보충 후 재개 = --start N 으로 다시 띄움),
                    그 밖 → ABORT. AUTO 권한·E-STOP 이 깨지면 스크립트에 Ctrl+C(SIGINT) → ABORT.

동작(지붕 손목 +180°, 앞뒤 다시 잡기·보정, 아래층 닿으면 깊이 28 + 누름판, 받침 4/4 지붕 누름판,
3×2 짧은 면 다시 잡기·보정, 잡은 채로 끝까지 누르기, 9점 지도·레인 보정)과 좌표·보정값은
build_with_roof.py / build_run.py / block_world_game/tools/robot_config.json 그대로.

주의: 스크립트는 아비터를 거치지 않고 DSR 을 직접 부름 (팀 기본은 아비터 경유 → 이 모드는 켤 때만).
아비터는 그동안 AUTO 권한(EXECUTE)을 잡고 있어 HMI 수동 조작이 막히고, E-STOP 은 감시 스레드가 스크립트를 멈춤.
"""
from __future__ import annotations

import json
import os
import re
import signal
import subprocess
import sys
import tempfile
import threading
import time
from collections import deque
from pathlib import Path
from typing import Any, Callable, Dict, List, Optional

from .skills import ABORT, REFILL, AssemblySkills, SkillResult
from .station_loader import REPO_ROOT

BWG = REPO_ROOT / 'block_world_game'
RUNNER = BWG / 'robot' / 'build_with_roof.py'
ORDER_DIR = Path.home() / '.local' / 'share' / 'hyeopdong1' / 'script_orders'

RE_START = re.compile(r'===== 순서 (\d+)/(\d+)')
RE_DONE = re.compile(r'순서 (\d+) 완료')
LOG_KEEP = 400
BOARD_CELLS = 24          # 게임 판 24×24 칸 (assembly_planner board cols/rows 와 같음)


def _blocks_of(design: Any) -> List[Dict[str, Any]]:
    if isinstance(design, list):
        return list(design)
    if isinstance(design, dict):
        return list(design.get('blocks') or [])
    return []


def _design_dict(design: Any) -> Dict[str, Any]:
    return design if isinstance(design, dict) else {'blocks': list(design or [])}


def _convert_module():
    tools = str(BWG / 'tools')
    if tools not in sys.path:
        sys.path.insert(0, tools)
    import convert_to_robot  # noqa: E402
    return convert_to_robot


def dry_run(design: Any, extra: Optional[List[str]] = None, timeout: float = 60.0,
            python: str = sys.executable) -> Dict[str, Any]:
    """build_with_roof.py --dry 로 끝까지 돌려 봄. {'ok', 'reason', 'log'}"""
    ORDER_DIR.mkdir(parents=True, exist_ok=True)
    with tempfile.NamedTemporaryFile('w', suffix='.json', dir=ORDER_DIR, delete=False, encoding='utf-8') as f:
        json.dump(_design_dict(design), f, ensure_ascii=False)
        path = f.name
    try:
        r = subprocess.run([python, str(RUNNER), path, '--dry'] + list(extra or []),
                           capture_output=True, text=True, timeout=timeout, cwd=str(BWG))
        out = (r.stdout or '') + (r.stderr or '')
        lines = out.strip().splitlines()
        last = lines[-1] if lines else ''
        ok = r.returncode == 0 and '조립 완료' in last
        reason = ''
        if not ok:
            bad = [ln for ln in lines if '중단' in ln or '실패' in ln or 'Error' in ln]
            reason = (bad[-1] if bad else last).strip()
        return {'ok': ok, 'reason': reason, 'log': out}
    except subprocess.TimeoutExpired:
        return {'ok': False, 'reason': f'드라이런 {timeout:g} s 초과', 'log': ''}
    finally:
        try:
            os.unlink(path)
        except OSError:
            pass


class ScriptPlanner:
    """게임 순서·잡는 방향 그대로 + 우리 검사(validate · --dry)로 robot_ready 판단."""

    def __init__(self, dry_check: bool = True, extra_args: Optional[List[str]] = None, python: str = sys.executable):
        self.dry_check = dry_check
        self.extra_args = list(extra_args or [])
        self.python = python

    def plan(self, design: Any) -> Dict[str, Any]:
        blocks = _blocks_of(design)
        cv = _convert_module()
        why: List[str] = []
        if not blocks:
            why.append('블록이 없습니다')
        else:
            why.extend(cv.validate(_design_dict(design), allow_short3x2=True))
            for b in blocks:     # 판 밖 칸 (게임은 안 내보내지만 HMI 파일 업로드 대비)
                try:
                    out = [c for c in cv.footprint(b) if not (0 <= c[0] < BOARD_CELLS and 0 <= c[1] < BOARD_CELLS)]
                except Exception:
                    out = []
                if out:
                    why.append(f"블록 id {b.get('id')}: 판 밖 칸 {out[:3]}")
        if not why and self.dry_check:
            d = dry_run(design, self.extra_args, python=self.python)
            if not d['ok']:
                why.append(f"드라이런 중단: {d['reason']}")
        planned = []
        for i, b in enumerate(sorted(blocks, key=lambda b: int(b.get('order', 0) or 0)), start=1):
            planned.append({
                'order': int(b.get('order', i) or i),
                'id': b.get('id', i),
                'type': b.get('type'),
                'color': b.get('color'),
                'x': b.get('x'),
                'y': b.get('y'),
                'layer': b.get('layer'),
                'base_mm': b.get('base_mm'),
                'rotation': b.get('rotation', 0),
                'grip': b.get('grip'),
                'grip_face': b.get('grip_face'),
                'regrasp': bool(b.get('type') == '3x2' and cv.short_3x2(b)),
                'placement_strategy': 'block_world_script',
                'press': b.get('press') or [],
            })
        return {
            'version': 1,
            'planner': 'block_world_script',
            'robot_ready': not why,
            'ungrippable': [],
            'violations': [{'id': 0, 'why': why}] if why else [],
            'board': {'cols': 24, 'rows': 24, 'pitch_mm': 15.95},
            'blocks': planned,
        }

    def check(self, design: Any) -> Dict[str, Any]:
        p = self.plan(design)
        return {'robot_ready': p['robot_ready'], 'ungrippable': [], 'violations': p['violations'],
                'board': p['board'], 'total_blocks': len(p['blocks']), 'plan': p}


class ScriptSkills(AssemblySkills):
    """FSM 단계를 build_with_roof.py 실행 로그에 맞춰 넘겨주는 스킬."""

    name = 'script'

    def __init__(self, order_provider: Callable[[], Optional[str]], state_db_provider: Callable[[], Any],
                 dry: bool = False, extra_args: Optional[List[str]] = None, python: str = sys.executable,
                 watch_period: float = 0.2, echo: Callable[[str], None] = print):
        self._order_provider = order_provider
        self._db_provider = state_db_provider
        self.dry = dry
        self.extra_args = list(extra_args or [])
        self.python = python
        self.watch_period = watch_period
        self.echo = echo
        self.gw = None
        self.owner = None
        self.proc: Optional[subprocess.Popen] = None
        self._reset()

    def _reset(self):
        self.started = 0
        self.done: set = set()
        self.error: Optional[str] = None
        self.finished = False
        self.lines: deque = deque(maxlen=LOG_KEEP)
        self._stop = threading.Event()

    # ---------- 공정 시작·끝 ----------
    def begin(self, gateway, owner):
        super().begin(gateway, owner)

    def end(self):
        self._stop.set()
        self._kill('공정 끝')

    # ---------- 스크립트 ----------
    def _alive(self) -> bool:
        return self.proc is not None and self.proc.poll() is None

    def _order_json(self) -> str:
        oid = self._order_provider()
        db = self._db_provider()
        order = db.get_order(oid) if (db is not None and oid) else None
        if not order:
            raise RuntimeError(f'주문을 찾을 수 없음: {oid}')
        design = order.get('map_design') or order.get('design')
        if isinstance(design, str):
            design = json.loads(design)
        ORDER_DIR.mkdir(parents=True, exist_ok=True)
        p = ORDER_DIR / f'{oid}.json'
        p.write_text(json.dumps(_design_dict(design), ensure_ascii=False, indent=1), encoding='utf-8')
        return str(p)

    def _launch(self, start: int):
        self._kill('다시 띄움')
        self._reset()
        path = self._order_json()
        cmd = [self.python, '-u', str(RUNNER), path, '--start', str(int(start))] + self.extra_args
        if self.dry:
            cmd.append('--dry')
        self.echo(f"[script] 실행: {' '.join(cmd)}")
        self.proc = subprocess.Popen(cmd, cwd=str(BWG), stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                     stderr=subprocess.STDOUT, text=True, bufsize=1,
                                     env=dict(os.environ, PYTHONUNBUFFERED='1'))
        if not self.dry:
            try:        # build_with_roof 의 "시작하려면 'start' 입력" (HMI 시작 버튼이 확인을 대신함)
                self.proc.stdin.write('start\n')
                self.proc.stdin.flush()
            except Exception:
                pass
        threading.Thread(target=self._reader, args=(self.proc,), name='script_reader', daemon=True).start()
        threading.Thread(target=self._watchdog, args=(self.proc,), name='script_watchdog', daemon=True).start()

    def _reader(self, proc):
        for raw in proc.stdout:
            line = raw.rstrip('\n')
            self.lines.append(line)
            self.echo(f'[script] {line}')
            m = RE_START.search(line)
            if m:
                self.started = max(self.started, int(m.group(1)))
            m = RE_DONE.search(line)
            if m:
                self.done.add(int(m.group(1)))
            if '중단:' in line:
                self.error = line.split('중단:', 1)[1].strip()
            elif 'Ctrl+C 중단' in line and not self.error:
                self.error = 'Ctrl+C 중단'
            if '조립 완료' in line:
                self.finished = True
        proc.wait()

    def _watchdog(self, proc):
        """AUTO 권한·E-STOP 감시 → 깨지면 스크립트에 SIGINT"""
        while proc.poll() is None and not self._stop.is_set():
            gw = self.gw
            if gw is not None and hasattr(gw, 'check_auto_ok'):
                try:
                    ok, reason = gw.check_auto_ok(self.owner)
                except Exception as e:      # 확인 실패는 다음 주기에 다시
                    ok, reason = True, str(e)
                if not ok:
                    self.error = f'AUTO 권한/E-STOP: {reason}'
                    self.echo(f'[script] {self.error} → 스크립트 멈춤 (SIGINT)')
                    self._kill(self.error)
                    return
            time.sleep(self.watch_period)

    def _kill(self, why: str):
        p = self.proc
        if p is None or p.poll() is not None:
            return
        try:
            p.send_signal(signal.SIGINT)
            p.wait(timeout=8.0)
        except Exception:
            try:
                p.terminate()
                p.wait(timeout=3.0)
            except Exception:
                p.kill()

    def _fail(self, step: str, task) -> SkillResult:
        msg = self.error or (f'스크립트 종료 (코드 {self.proc.returncode})' if self.proc else '스크립트 없음')
        if '비었음' in msg:
            return SkillResult.fail(REFILL, f"순서 {task['order']} {msg}")
        tail = ' / '.join(ln.strip() for ln in list(self.lines)[-3:])
        return SkillResult.fail(ABORT, f"{step} 순서 {task['order']}: {msg}" + (f' ({tail})' if tail and not self.error else ''))

    def _wait(self, step: str, task, cond) -> Optional[SkillResult]:
        while True:
            if cond():
                return None
            if not self._alive():
                time.sleep(0.3)         # 마지막 로그 줄 읽을 시간
                if cond():
                    return None
                return self._fail(step, task)
            time.sleep(0.05)

    # ---------- 단계 ----------
    def pick(self, task):
        n = int(task['order'])
        if not self._alive() and n not in self.done:
            try:
                self._launch(n)
            except Exception as e:
                return SkillResult.fail(ABORT, f'스크립트 시작 실패: {e}')
        r = self._wait('pick', task, lambda: self.started >= n or n in self.done)
        return r or SkillResult.success(f'순서 {n} 시작 (build_with_roof)')

    def regrasp(self, task):
        return SkillResult.success('스크립트가 다시 잡기 처리')

    def transport(self, task, placed):
        return SkillResult.success('스크립트가 운반 처리')

    def place(self, task):
        return SkillResult.success('스크립트가 놓기 처리')

    def press_and_verify(self, task):
        n = int(task['order'])
        if not self._alive() and n not in self.done and self.started < n:
            # 확인만 다시 하는 재개(VERIFY_RETRY): 스크립트는 확인 실패로 멈추지 않으므로 작업자 확인으로 넘김
            return SkillResult.success(f'순서 {n} 확인: 스크립트 모드는 작업자 확인')
        r = self._wait('press_and_verify', task, lambda: n in self.done)
        return r or SkillResult.success(f'순서 {n} 완료 (build_with_roof)')


def make_script_factory(fsm_getter: Callable[[], Any], dry: bool = False, extra_args: Optional[List[str]] = None,
                        echo: Callable[[str], None] = print):
    """BlockFSM skills_factory 용. fsm_getter() 는 BlockFSM (active_order_id, state_db)"""
    def factory(_station_loader, _state_provider):
        return ScriptSkills(lambda: fsm_getter().active_order_id, lambda: fsm_getter().state_db,
                            dry=dry, extra_args=extra_args, echo=echo)
    return factory
