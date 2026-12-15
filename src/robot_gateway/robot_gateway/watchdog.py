"""Hold-to-Run 연속 조그 250 ms Watchdog · 상태형 중복 호출 방지 · seq 역전 방어 모듈 (순수 Python)."""
import threading
import time
from typing import Optional, Tuple


class JogWatchdog:
    """연속 조그(Hold-to-Run) 패킷을 검증하고 무수신 타임아웃을 감시한다."""

    def __init__(self, timeout_sec: float = 0.25):
        self.timeout_sec: float = float(timeout_sec)
        self._lock = threading.Lock()
        self.active: bool = False
        self.last_rx: float = 0.0
        self.last_seq: int = -1
        self.last_cmd: Optional[Tuple[int, int, float]] = None
        self._session_key: Optional[str] = None

    def reset(self) -> None:
        with self._lock:
            self.active = False
            self.last_cmd = None
            self.last_rx = 0.0

    def on_packet(
        self,
        now: Optional[float],
        *,
        seq: int,
        axis: int,
        ref: int,
        speed_pct: float,
        deadman: bool,
        session_key: Optional[str] = None,
    ) -> Tuple[str, float]:
        """조그 하트비트 패킷을 처리해 수행할 동작을 반환한다.

        반환값: (action, clamped_speed)
          action in {'start_or_change', 'keepalive', 'stop', 'noop', 'drop_stale'}
        """
        t = time.monotonic() if now is None else float(now)
        seq_i = int(seq)
        clamped = max(-100.0, min(100.0, float(speed_pct)))

        with self._lock:
            if session_key is not None and session_key != self._session_key:
                self._session_key = session_key
                self.last_seq = -1

            if seq_i <= self.last_seq:
                return 'drop_stale', 0.0
            self.last_seq = seq_i

            if (not deadman) or clamped == 0.0:
                was_active = self.active
                self.active = False
                self.last_cmd = None
                return ('stop' if was_active else 'noop'), 0.0

            self.last_rx = t
            cmd = (int(axis), int(ref), round(clamped, 3))
            if self.active and self.last_cmd == cmd:
                return 'keepalive', clamped

            self.active = True
            self.last_cmd = cmd
            return 'start_or_change', clamped

    def check_timeout(self, now: Optional[float] = None) -> bool:
        """마지막 수신 이후 timeout_sec(250 ms)가 지났으면 True를 반환하고 비활성화한다."""
        t = time.monotonic() if now is None else float(now)
        with self._lock:
            if self.active and (t - self.last_rx) > self.timeout_sec:
                self.active = False
                self.last_cmd = None
                return True
            return False
