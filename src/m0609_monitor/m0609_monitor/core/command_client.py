"""HMI 쓰기 채널 (CommandClient) — 1차 버전: E-STOP 전용.

기본 실행(읽기 전용)에서는 생성하지 않으며, --enable-control 옵션일 때만 활성화된다.
3단계에서 범용 robot_gateway 패키지가 도입되면 이 클라이언트의 호출 대상만
robot_gateway 서비스로 전환하면 된다.
"""
DR_SSTOP = 1


class CommandClient:
    """로봇 제어 명령 전송 창구 (비동기 호출로 UI 블로킹 방지)."""

    def __init__(self, source, cfg, owner_id='hmi', backend=None):
        self.source = source
        self.cfg = cfg
        self.owner_id = owner_id
        self.store = getattr(source, 'store', None)
        self._backend = backend
        self._move_stop = None
        self._release_force = None
        self._release_comp = None

        node = getattr(source, 'node', None)
        if backend is None and node is not None:
            ctrl = cfg['controller']
            from dsr_msgs2.srv import MoveStop, ReleaseComplianceCtrl, ReleaseForce
            self._MoveStop = MoveStop
            self._ReleaseForce = ReleaseForce
            self._ReleaseComp = ReleaseComplianceCtrl
            self._move_stop = node.create_client(MoveStop, f'{ctrl}/motion/move_stop')
            self._release_force = node.create_client(ReleaseForce, f'{ctrl}/force/release_force')
            self._release_comp = node.create_client(ReleaseComplianceCtrl, f'{ctrl}/force/release_compliance_ctrl')

    @property
    def is_demo(self):
        return self._backend is None and self._move_stop is None

    def _log_event(self, level, text):
        if self.store is not None and hasattr(self.store, '_log'):
            with self.store._lock:
                self.store._log(level, text)

    def estop(self, on_done=None):
        """비상/안전 정지(DR_SSTOP) + 힘·순응제어 해제를 비동기로 요청한다."""
        if self._backend is not None:
            ok, msg = self._backend.estop()
            self._log_event('err' if ok else 'warn', f'[HMI] {msg}')
            if on_done:
                on_done(ok, msg)
            return ok, msg

        if self.is_demo:
            if hasattr(self.source, 'trigger_estop'):
                self.source.trigger_estop()
            msg = 'E-STOP 적용됨 (예시 데이터 정지)'
            self._log_event('err', f'[HMI] {msg}')
            if on_done:
                on_done(True, msg)
            return True, msg

        if not self._move_stop.service_is_ready():
            msg = 'E-STOP 실패: move_stop 서비스 준비 안 됨'
            self._log_event('err', f'[HMI] {msg}')
            if on_done:
                on_done(False, msg)
            return False, msg

        req = self._MoveStop.Request()
        req.stop_mode = DR_SSTOP
        fut = self._move_stop.call_async(req)

        # 힘제어·순응제어가 켜져 있을 수 있으므로 함께 해제 시도 (best-effort)
        for cli, srv_cls in ((self._release_force, self._ReleaseForce),
                             (self._release_comp, self._ReleaseComp)):
            if cli is not None and cli.service_is_ready():
                try:
                    cli.call_async(srv_cls.Request())
                except Exception:
                    pass

        self._log_event('err', '[HMI] E-STOP (DR_SSTOP) 전송됨')

        def _done(f):
            try:
                res = f.result()
                ok = bool(res is not None and getattr(res, 'success', True))
                msg = 'E-STOP 완료' if ok else 'E-STOP 거부됨'
            except Exception as e:
                ok, msg = False, f'E-STOP 오류: {e}'
            if on_done:
                on_done(ok, msg)

        fut.add_done_callback(_done)
        return True, 'E-STOP 전송됨'

    def reset_demo_estop(self):
        """데모 모드에서 E-STOP 정지를 해제한다."""
        if not self.is_demo or not hasattr(self.source, 'reset_estop'):
            return False, '데모 모드에서만 사용할 수 있습니다'
        self.source.reset_estop()
        msg = '데모 E-STOP 해제 (재개)'
        self._log_event('info', f'[HMI] {msg}')
        return True, msg
