"""SkillRunner / Mini FSM (임시, docs/unit_test_guide.md · architecture.md 기준).

게임 JSON(MapDesign + 순서) → 블록마다 PICKING → PLACING(운반·놓기) → VERIFYING → 다음 블록.
  - 시작할 때 robot_gateway AUTO 권한을 받고, 끝나면(정상·중단 모두) 반납한다.
  - 단계마다 게이트웨이 check_auto_ok 로 E-STOP 잠금·권한을 확인한다 (웹 HMI ■ E-STOP 이 다음 단계를 막음).
  - 레인 빔 → PAUSED_REFILL, 끼움 실패 → PAUSED_VERIFY 로 멈추고 '같은 블록부터' 재개할 수 있게 상태를 남긴다
    (--start N 으로 재개).
  - 진행 상태는 AssemblyProgress(architecture.md 3.2 ④) 형식으로 on_progress 콜백 / JSON lines 파일로 낸다.
"""
import copy
import time

from .skills import ABORT, REFILL, VERIFY_FAIL

IDLE, PLANNING, PICKING, PLACING, VERIFYING = 'IDLE', 'PLANNING', 'PICKING', 'PLACING', 'VERIFYING'
PAUSED_REFILL, PAUSED_VERIFY, DONE, ABORTED = 'PAUSED_REFILL', 'PAUSED_VERIFY', 'DONE', 'ABORTED'
OWNER = 'block_skill_runner'          # unit_test_guide 3절 노드 이름과 같게


class SkillRunner:
    def __init__(self, gateway, skills, tasks, order_id='TEST', on_progress=None, owner=OWNER):
        self.gw, self.skills, self.tasks = gateway, skills, sorted(tasks, key=lambda t: t['order'])
        self.order_id, self.on_progress, self.owner = order_id, on_progress, owner
        self.state = IDLE
        self.completed = []
        self.active = None
        self.alert = None
        self.log = []

    # ---------- 진행 상태 ----------
    def progress(self):
        a = self.active
        return {
            'order_id': self.order_id,
            'fsm_state': self.state,
            'total_blocks': len(self.tasks),
            'completed_ids': list(self.completed),
            'active_block': None if a is None else {k: a.get(k) for k in ('order', 'id', 'type', 'color', 'layer')},
            'holding_block': copy.deepcopy(getattr(self.skills, 'holding', None)),
            'alert': self.alert,
            'queue_count': 0,
            'time': time.strftime('%H:%M:%S'),
        }

    def _set(self, state, alert=None):
        self.state, self.alert = state, alert
        p = self.progress()
        self.log.append(p)
        if self.on_progress is not None:
            self.on_progress(p)

    def _check(self):
        ok, reason = self.gw.check_auto_ok(self.owner)
        return ok, reason

    # ---------- 실행 ----------
    def run(self, start=1, upto=None):
        """start 순서부터 (앞 블록은 놓였다고 봄). 끝난 상태(DONE/PAUSED_*/ABORTED) 를 돌려준다."""
        run = [t for t in self.tasks if t['order'] >= start and (upto is None or t['order'] <= upto)]
        self.completed = [t['id'] for t in self.tasks if t['order'] < start]
        placed = [t for t in self.tasks if t['order'] < start]
        self._set(PLANNING)
        lease = self.gw.acquire_auto_lease(owner=self.owner)
        if not lease.ok:
            self._set(ABORTED, f'자동 공정 권한 없음: {lease.message}')
            return self.state
        self.skills.begin(self.gw, self.owner)
        try:
            for t in run:
                self.active = t
                for state, call in ((PICKING, lambda: self.skills.pick(t)),
                                    (PLACING, lambda: self.skills.transport(t, placed)),
                                    (PLACING, lambda: self.skills.place(t)),
                                    (VERIFYING, lambda: self.skills.press_and_verify(t))):
                    ok, reason = self._check()
                    if not ok:
                        self._set(ABORTED, f"순서 {t['order']} 시작 전 중단: {reason}")
                        return self.state
                    self._set(state)
                    r = call()
                    self.log.append({'order': t['order'], 'state': state, 'ok': r.ok, 'message': r.message})
                    if r.ok:
                        continue
                    if r.kind == REFILL:
                        self._set(PAUSED_REFILL, f"순서 {t['order']} {t['type']} {t['color']} 레인 보충 필요 → 보충 후 --start {t['order']}")
                    elif r.kind == VERIFY_FAIL:
                        self._set(PAUSED_VERIFY, f"순서 {t['order']} 끼움 실패 → 확인 후 --start {t['order']}: {r.message}")
                    else:
                        self._set(ABORTED, f"순서 {t['order']} 중단: {r.message}")
                    return self.state
                placed.append(t)
                self.completed.append(t['id'])
            self.active = None
            self._set(DONE)
            return self.state
        finally:
            self.skills.end()
            self.gw.release_auto_lease(owner=self.owner)
