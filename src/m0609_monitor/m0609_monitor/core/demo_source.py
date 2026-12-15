"""로봇 없이 화면을 확인하기 위한 가짜 데이터. 30초마다 안전 정지 상황을 8초간 보여 준다.
예시 프로그램 노드(/dsr01/demo_pick)가 40초마다 20초간 켜진다."""
import threading
import time

import numpy as np

from .nodes import NodeWatcher
from .robot import ARM


class DemoSource:
    A = np.radians([-25, 5, 85, 0, 90, -41])
    B = np.radians([18.8, 16.3, 63.5, 0, 100.2, -41.3])

    def __init__(self, store, cfg):
        self.store, self._run = store, True
        self._estop = threading.Event()
        self._servo_off = threading.Event()

    def trigger_estop(self):
        self._estop.set()
        self.store.on_state(6)      # STATE_EMERGENCY_STOP

    def trigger_servo_off(self):
        self._estop.set()
        self._servo_off.set()
        self.store.on_state(3)      # STATE_SAFE_OFF

    def reset_estop(self):
        self._estop.clear()
        self._servo_off.clear()
        self.store.on_state(2)      # STATE_MOVING

    @property
    def estopped(self):
        return self._estop.is_set()

    def poll(self, *a, **k):
        pass

    subscribe = poll

    def start(self):
        self.thread = threading.Thread(target=self._loop, daemon=True)
        self.thread.start()

    def stop(self):
        self._run = False
        self.thread.join(timeout=1.0)

    def _loop(self):
        st, t0, phase, rng = self.store, time.monotonic(), 0.0, np.random.default_rng(1)
        st.on_system(1)
        st.on_info(tcp_name='GripperDA_v2 (예시)', mode=1, speed_mode=0)
        off = np.eye(4)
        off[2, 3] = 0.213
        st._tcp_offset = off
        watch, t_scan, t_metric = NodeWatcher('/dsr01/m0609_monitor', local=False), 0.0, 0.0
        base = ['/dsr01/controller_manager', '/dsr01/robot_state_publisher', '/dsr01/gripper_virtual_node']
        while self._run:
            now_m = time.monotonic()
            t = (now_m - t0) % 30
            if now_m - t_metric > 0.4:
                t_metric = now_m
                st.on_poll_metric(True, max(1.0, 6.5 + float(rng.normal(0, 1.4))))
            if now_m - t_scan > 1.0:     # 예시 프로그램 노드가 40초마다 20초간 켜진다
                t_scan = now_m
                demo = ['/dsr01/demo_pick'] if (t_scan - t0) % 40 < 20 else []
                st.on_nodes(*watch.update(base + demo))
            estopped = self._estop.is_set()
            stopped = estopped or t > 22
            if not stopped:
                phase += 0.02
            u = 0.5 - 0.5 * np.cos(phase * 0.9)
            q = self.A + (self.B - self.A) * u + np.array([0, -0.25, 0.1, 0, 0.15, 0]) * np.sin(np.pi * u)
            st.on_joints(ARM, q)
            st.on_joints(['rg2_finger_joint'], [0.15])
            if estopped:
                f = np.array([0.0, 0.0, 0.0]) + rng.normal(0, 0.05, 3)
            else:
                f = np.array([-6, -5, 4.5]) * (0.6 + 0.4 * np.sin(t)) + rng.normal(0, 0.5, 3)
                if t > 21.8:
                    f = np.array([-30.4, -28.6, 22.3]) * np.exp(-max(0, t - 23.5) / 2) + rng.normal(0, 0.3, 3)
            st.on_force([*f, f[1] * 0.1, f[0] * 0.08, 0.1])
            st.on_ext_torque(np.array([0.45, -0.6, -0.4, 0.05, 0.12, 0.02]) * f[0])
            st.on_state(3 if self._servo_off.is_set() else (6 if estopped else (5 if stopped else 2)))
            time.sleep(0.02)
