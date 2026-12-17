"""ROS 2 Cell Lifecycle Manager.

Coordinates deterministic startup and reverse shutdown of managed lifecycle nodes:
  Startup order:
    1) m0609_arbiter_node: CONFIGURE -> ACTIVATE
    2) Wait for /cell/station/config publisher ready
    3) block_fsm_node: CONFIGURE -> ACTIVATE
  Shutdown order:
    1) block_fsm_node: DEACTIVATE
    2) m0609_arbiter_node: DEACTIVATE
"""
from __future__ import annotations

import signal
import threading
import time
from typing import Any, Dict, List, Optional, Tuple

from lifecycle_msgs.msg import State, Transition
from lifecycle_msgs.srv import ChangeState, GetState
import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node


class CellLifecycleManager(Node):
    """Manages ordered lifecycle transitions for the robot cell."""

    def __init__(
        self,
        *,
        arbiter_node: str = 'm0609_arbiter_node',
        fsm_node: str = 'block_fsm_node',
        station_config_topic: str = '/cell/station/config',
        node_name: str = 'cell_lifecycle_manager',
        service_timeout_sec: float = 10.0,
        **kwargs: Any,
    ):
        super().__init__(node_name, **kwargs)
        self.arbiter_node = str(arbiter_node).strip('/')
        self.fsm_node = str(fsm_node).strip('/')
        self.station_config_topic = str(station_config_topic)
        self.service_timeout_sec = max(1.0, float(service_timeout_sec))
        self._cb_group = ReentrantCallbackGroup()
        self._lc_clients: Dict[str, Tuple[Any, Any]] = {}

    def _get_node_clients(self, target_node: str) -> Tuple[Any, Any]:
        name = target_node.strip('/')
        if name not in self._lc_clients:
            get_cli = self.create_client(
                GetState,
                f'/{name}/get_state',
                callback_group=self._cb_group,
            )
            chg_cli = self.create_client(
                ChangeState,
                f'/{name}/change_state',
                callback_group=self._cb_group,
            )
            self._lc_clients[name] = (get_cli, chg_cli)
        return self._lc_clients[name]

    def _call_service(
        self,
        client: Any,
        request: Any,
        timeout_sec: Optional[float] = None,
        *,
        retry_on_timeout: bool = False,
        attempt_timeout_sec: float = 2.0,
    ) -> Tuple[Any, str]:
        timeout = self.service_timeout_sec if timeout_sec is None else float(timeout_sec)
        deadline = time.monotonic() + max(0.2, timeout)

        remaining = deadline - time.monotonic()
        if not client.wait_for_service(timeout_sec=max(0.1, remaining)):
            return None, f'service {client.srv_name} unavailable after {timeout:.1f}s'

        attempts = 0
        while True:
            attempts += 1
            remaining = deadline - time.monotonic()
            if remaining <= 0.0:
                return None, f'service {client.srv_name} timed out after {timeout:.1f}s ({attempts - 1} attempts)'

            per_try = min(remaining, attempt_timeout_sec) if retry_on_timeout else remaining
            done_ev = threading.Event()
            holder: Dict[str, Any] = {'res': None, 'err': None}
            fut = client.call_async(request)

            def _on_done(f: Any) -> None:
                try:
                    holder['res'] = f.result()
                except Exception as exc:
                    holder['err'] = exc
                finally:
                    done_ev.set()

            fut.add_done_callback(_on_done)
            if done_ev.wait(timeout=max(0.1, per_try)):
                if holder['err'] is not None:
                    return None, f'service {client.srv_name} error: {holder["err"]}'
                return holder['res'], ''

            fut.cancel()
            if not retry_on_timeout or time.monotonic() >= deadline:
                return None, f'service {client.srv_name} timed out after {timeout:.1f}s'
            self.get_logger().warning(
                f'{client.srv_name} attempt {attempts} timed out ({per_try:.1f}s); retrying...'
            )
            time.sleep(0.15)

    def get_state(self, target_node: str, timeout_sec: Optional[float] = None) -> Optional[int]:
        get_cli, _ = self._get_node_clients(target_node)
        resp, err = self._call_service(
            get_cli,
            GetState.Request(),
            timeout_sec=timeout_sec,
            retry_on_timeout=True,
            attempt_timeout_sec=2.0,
        )
        if err or resp is None:
            self.get_logger().error(f'get_state({target_node}) failed: {err}')
            return None
        return int(resp.current_state.id)

    def change_state(
        self,
        target_node: str,
        transition_id: int,
        timeout_sec: Optional[float] = None,
    ) -> bool:
        _, chg_cli = self._get_node_clients(target_node)
        req = ChangeState.Request()
        req.transition.id = int(transition_id)
        resp, err = self._call_service(chg_cli, req, timeout_sec=timeout_sec)
        if err or resp is None:
            self.get_logger().error(
                f'change_state({target_node}, {transition_id}) failed: {err}'
            )
            return False
        if not resp.success:
            self.get_logger().error(
                f'change_state({target_node}, {transition_id}) rejected by node'
            )
            return False
        return True

    def configure_and_activate(
        self,
        target_node: str,
        timeout_sec: Optional[float] = None,
    ) -> bool:
        state_id = self.get_state(target_node, timeout_sec=timeout_sec)
        if state_id is None:
            return False

        if state_id == State.PRIMARY_STATE_ACTIVE:
            self.get_logger().info(f'{target_node} is already ACTIVE')
            return True

        if state_id == State.PRIMARY_STATE_UNCONFIGURED:
            self.get_logger().info(f'Configuring {target_node}...')
            if not self.change_state(
                target_node, Transition.TRANSITION_CONFIGURE, timeout_sec=timeout_sec
            ):
                return False
            state_id = State.PRIMARY_STATE_INACTIVE

        if state_id == State.PRIMARY_STATE_INACTIVE:
            self.get_logger().info(f'Activating {target_node}...')
            if not self.change_state(
                target_node, Transition.TRANSITION_ACTIVATE, timeout_sec=timeout_sec
            ):
                return False
            self.get_logger().info(f'{target_node} is now ACTIVE')
            return True

        self.get_logger().error(
            f'{target_node} in unexpected lifecycle state id={state_id}'
        )
        return False

    def deactivate_node(
        self,
        target_node: str,
        timeout_sec: Optional[float] = None,
    ) -> bool:
        state_id = self.get_state(target_node, timeout_sec=timeout_sec)
        if state_id is None:
            return False
        if state_id != State.PRIMARY_STATE_ACTIVE:
            self.get_logger().info(
                f'{target_node} not ACTIVE (state={state_id}); skipping deactivate'
            )
            return True
        self.get_logger().info(f'Deactivating {target_node}...')
        return self.change_state(
            target_node, Transition.TRANSITION_DEACTIVATE, timeout_sec=timeout_sec
        )

    def wait_for_station_config_publisher(self, timeout_sec: float = 15.0) -> bool:
        deadline = time.monotonic() + max(0.1, float(timeout_sec))
        while time.monotonic() < deadline:
            if self.count_publishers(self.station_config_topic) > 0:
                self.get_logger().info(
                    f'Publisher ready on {self.station_config_topic}'
                )
                return True
            time.sleep(0.05)
        self.get_logger().error(
            f'Timed out waiting for publisher on {self.station_config_topic}'
        )
        return False

    def startup_sequence(self, timeout_sec: float = 15.0) -> bool:
        """Execute strict startup order: arbiter -> station_config ready -> block_fsm."""
        if not self.configure_and_activate(self.arbiter_node, timeout_sec=timeout_sec):
            self.get_logger().error('Startup aborted: arbiter activation failed')
            return False

        if not self.wait_for_station_config_publisher(timeout_sec=timeout_sec):
            self.get_logger().error('Startup aborted: station config publisher not ready')
            return False

        if not self.configure_and_activate(self.fsm_node, timeout_sec=timeout_sec):
            self.get_logger().error('Startup aborted: block_fsm activation failed')
            return False

        self.get_logger().info('Cell lifecycle startup sequence complete')
        return True

    def shutdown_sequence(self, timeout_sec: float = 10.0) -> bool:
        """Deactivate nodes in reverse order: block_fsm -> arbiter."""
        ok_fsm = self.deactivate_node(self.fsm_node, timeout_sec=timeout_sec)
        ok_arb = self.deactivate_node(self.arbiter_node, timeout_sec=timeout_sec)
        self.get_logger().info(
            f'Cell lifecycle shutdown complete (fsm={ok_fsm}, arbiter={ok_arb})'
        )
        return ok_fsm and ok_arb


def main(args: Optional[List[str]] = None) -> None:
    rclpy.init(args=args)
    node = CellLifecycleManager()
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)

    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()

    stop_ev = threading.Event()

    def _on_sig(*_: Any) -> None:
        stop_ev.set()

    signal.signal(signal.SIGINT, _on_sig)
    signal.signal(signal.SIGTERM, _on_sig)

    try:
        if not node.startup_sequence():
            node.get_logger().error('Startup sequence failed; exiting')
            return
        while not stop_ev.is_set() and rclpy.ok():
            stop_ev.wait(timeout=0.5)
    finally:
        if rclpy.ok():
            try:
                node.shutdown_sequence(timeout_sec=1.5)
            except Exception as exc:
                node.get_logger().error(f'Error during shutdown_sequence: {exc}')
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        spin_thread.join(timeout=2.0)


if __name__ == '__main__':
    main()
