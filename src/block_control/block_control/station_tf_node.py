"""Station TF2 Static Broadcaster & StationConfig Publisher Node.

- Pure-Python Shepperd quaternion helpers (zero scipy / tf_transformations dependency).
- Publishes static TF frames (translations in meters: mm / 1000.0):
  * base_link -> board_frame
  * base_link -> lane_<type>_<color> (when configured)
  * base_link -> regrasp_frame (when configured)
- Publishes StationConfig on /cell/station/config (RELIABLE + TRANSIENT_LOCAL).
- 1 Hz reload timer detects file mtime changes, increments station_version, and republishes.
- Service /cell/station/save_calibration validates filename, atomically saves YAML/JSON,
  reloads StationLoader, increments station_version, and republishes TF + StationConfig.
"""
from __future__ import annotations

import json
import math
import os
from pathlib import Path
import tempfile
import threading
from typing import Any, Dict, List, Optional, Sequence, Tuple

try:
    import yaml
except ImportError:  # pragma: no cover
    yaml = None

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import TransformStamped
from tf2_ros import StaticTransformBroadcaster

from hyeopdong_interfaces.msg import StationConfig
from hyeopdong_interfaces.srv import SaveCalibration

from .station_loader import StationLoader


def rot3x3_to_quat(r: Sequence[Sequence[float]]) -> Tuple[float, float, float, float]:
    """Convert a 3x3 proper rotation matrix to unit quaternion (qx, qy, qz, qw) via Shepperd's method."""
    m00, m01, m02 = float(r[0][0]), float(r[0][1]), float(r[0][2])
    m10, m11, m12 = float(r[1][0]), float(r[1][1]), float(r[1][2])
    m20, m21, m22 = float(r[2][0]), float(r[2][1]), float(r[2][2])

    tr = m00 + m11 + m22
    if tr > 0.0:
        s = 2.0 * math.sqrt(tr + 1.0)
        qw = 0.25 * s
        qx = (m21 - m12) / s
        qy = (m02 - m20) / s
        qz = (m10 - m01) / s
    elif m00 > m11 and m00 > m22:
        s = 2.0 * math.sqrt(max(1e-12, 1.0 + m00 - m11 - m22))
        qw = (m21 - m12) / s
        qx = 0.25 * s
        qy = (m01 + m10) / s
        qz = (m02 + m20) / s
    elif m11 > m22:
        s = 2.0 * math.sqrt(max(1e-12, 1.0 + m11 - m00 - m22))
        qw = (m02 - m20) / s
        qx = (m01 + m10) / s
        qy = 0.25 * s
        qz = (m12 + m21) / s
    else:
        s = 2.0 * math.sqrt(max(1e-12, 1.0 + m22 - m00 - m11))
        qw = (m10 - m01) / s
        qx = (m02 + m20) / s
        qy = (m12 + m21) / s
        qz = 0.25 * s

    norm = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    if norm < 1e-12:
        return (0.0, 0.0, 0.0, 1.0)
    return (qx / norm, qy / norm, qz / norm, qw / norm)


def zyz_deg_to_quat(a: float, b: float, c: float) -> Tuple[float, float, float, float]:
    """Convert Doosan intrinsic Z-Y-Z Euler angles (degrees) to unit quaternion (qx, qy, qz, qw)."""
    ra = math.radians(float(a))
    rb = math.radians(float(b))
    rc = math.radians(float(c))

    ca, sa = math.cos(ra), math.sin(ra)
    cb, sb = math.cos(rb), math.sin(rb)
    cc, sc = math.cos(rc), math.sin(rc)

    r = (
        (ca * cb * cc - sa * sc, -ca * cb * sc - sa * cc, ca * sb),
        (sa * cb * cc + ca * sc, -sa * cb * sc + ca * cc, sa * sb),
        (-sb * cc, sb * sc, cb),
    )
    return rot3x3_to_quat(r)


def _sanitize_lane_frame(key: str) -> str:
    safe = ''.join(ch if (ch.isalnum() or ch == '_') else '_' for ch in str(key).strip())
    while '__' in safe:
        safe = safe.replace('__', '_')
    return f'lane_{safe.strip("_")}'


def _validate_filename(filename: str) -> Optional[str]:
    if not isinstance(filename, str) or not filename.strip():
        return 'filename must not be empty'
    if '\x00' in filename:
        return 'filename contains null byte'
    if '/' in filename or '\\' in filename or '..' in filename:
        return f'invalid path characters in filename: {filename!r}'
    if Path(filename).name != filename:
        return f'filename must be a plain basename: {filename!r}'
    return None


class StationTfNode(Node):
    """Publishes station static TF frames and latched StationConfig topic."""

    def __init__(
        self,
        *,
        station_loader: Optional[StationLoader] = None,
        config_dir: Optional[str | Path] = None,
        node_name: str = 'station_tf_node',
        base_frame: str = 'base_link',
        **kwargs: Any,
    ):
        super().__init__(node_name, **kwargs)
        self._lock = threading.RLock()
        self.station_loader = station_loader if station_loader is not None else StationLoader()
        self.config_dir = (
            Path(config_dir).resolve()
            if config_dir is not None
            else self.station_loader.station_path.parent.resolve()
        )
        self.base_frame = str(base_frame)
        self._station_version: int = 1

        self._tf_broadcaster = StaticTransformBroadcaster(self)

        qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self._config_pub = self.create_publisher(StationConfig, '/cell/station/config', qos)

        self._save_srv = self.create_service(
            SaveCalibration,
            '/cell/station/save_calibration',
            self._handle_save_calibration,
        )

        self.publish_all()
        self._reload_timer = self.create_timer(1.0, self._on_reload_timer)

    @property
    def station_version(self) -> int:
        with self._lock:
            return self._station_version

    def _build_transforms(self) -> List[TransformStamped]:
        stamp = self.get_clock().now().to_msg()
        transforms: List[TransformStamped] = []

        # 1) base_link -> board_frame
        bt = self.station_loader.board_transform
        if bt is not None:
            m4 = bt.matrix_4x4_mm()
            r3 = (m4[0][:3], m4[1][:3], m4[2][:3])
            qx, qy, qz, qw = rot3x3_to_quat(r3)
            tf_board = TransformStamped()
            tf_board.header.stamp = stamp
            tf_board.header.frame_id = self.base_frame
            tf_board.child_frame_id = 'board_frame'
            tf_board.transform.translation.x = float(bt.origin_mm[0]) / 1000.0
            tf_board.transform.translation.y = float(bt.origin_mm[1]) / 1000.0
            tf_board.transform.translation.z = float(bt.origin_mm[2]) / 1000.0
            tf_board.transform.rotation.x = qx
            tf_board.transform.rotation.y = qy
            tf_board.transform.rotation.z = qz
            tf_board.transform.rotation.w = qw
            transforms.append(tf_board)

        station = self.station_loader.station or {}

        # 2) base_link -> lane_<type>_<color>
        lanes = station.get('lanes') or {}
        if isinstance(lanes, dict):
            for key, entry in sorted(lanes.items()):
                if not isinstance(entry, dict):
                    continue
                pick = entry.get('pick')
                if not (isinstance(pick, (list, tuple)) and len(pick) >= 6):
                    continue
                qx, qy, qz, qw = zyz_deg_to_quat(pick[3], pick[4], pick[5])
                tf_lane = TransformStamped()
                tf_lane.header.stamp = stamp
                tf_lane.header.frame_id = self.base_frame
                tf_lane.child_frame_id = _sanitize_lane_frame(key)
                tf_lane.transform.translation.x = float(pick[0]) / 1000.0
                tf_lane.transform.translation.y = float(pick[1]) / 1000.0
                tf_lane.transform.translation.z = float(pick[2]) / 1000.0
                tf_lane.transform.rotation.x = qx
                tf_lane.transform.rotation.y = qy
                tf_lane.transform.rotation.z = qz
                tf_lane.transform.rotation.w = qw
                transforms.append(tf_lane)

        # 3) base_link -> regrasp_frame
        rs = station.get('regrasp_station') or {}
        if isinstance(rs, dict):
            pose = rs.get('pose')
            if isinstance(pose, (list, tuple)) and len(pose) >= 6:
                qx, qy, qz, qw = zyz_deg_to_quat(pose[3], pose[4], pose[5])
                tf_rs = TransformStamped()
                tf_rs.header.stamp = stamp
                tf_rs.header.frame_id = self.base_frame
                tf_rs.child_frame_id = 'regrasp_frame'
                tf_rs.transform.translation.x = float(pose[0]) / 1000.0
                tf_rs.transform.translation.y = float(pose[1]) / 1000.0
                tf_rs.transform.translation.z = float(pose[2]) / 1000.0
                tf_rs.transform.rotation.x = qx
                tf_rs.transform.rotation.y = qy
                tf_rs.transform.rotation.z = qz
                tf_rs.transform.rotation.w = qw
                transforms.append(tf_rs)

        return transforms

    def _build_station_config_msg(self) -> StationConfig:
        station = self.station_loader.station or {}
        bt = self.station_loader.board_transform
        board_cfg = station.get('board') or {}
        bf_cfg = station.get('board_frame') or {}

        plate_top_z = (
            float(bt.plate_top_z_mm)
            if bt is not None
            else float(bf_cfg.get('plate_top_z_mm', board_cfg.get('plate_top_z_mm', -9.95)))
        )
        mode = str(
            bf_cfg.get('mode')
            or board_cfg.get('board_frame_mode')
            or station.get('board_frame_mode')
            or 'software_mapper'
        )

        msg = StationConfig()
        msg.stamp = self.get_clock().now().to_msg()
        msg.station_version = int(self._station_version)
        msg.plate_top_z_mm = plate_top_z
        msg.board_frame_mode = mode
        msg.station_yaml_json = json.dumps(station, ensure_ascii=False, sort_keys=True)
        return msg

    def publish_all(self) -> None:
        with self._lock:
            transforms = self._build_transforms()
            if transforms:
                self._tf_broadcaster.sendTransform(transforms)
            cfg_msg = self._build_station_config_msg()
            self._config_pub.publish(cfg_msg)

    def _on_reload_timer(self) -> None:
        try:
            with self._lock:
                if self.station_loader.reload_if_changed():
                    self._station_version += 1
                    self.publish_all()
                    self.get_logger().info(
                        f'Station config reloaded (version={self._station_version})'
                    )
        except Exception as exc:
            self.get_logger().error(f'Failed to reload station config: {exc}')

    def _handle_save_calibration(
        self,
        request: SaveCalibration.Request,
        response: SaveCalibration.Response,
    ) -> SaveCalibration.Response:
        with self._lock:
            err = _validate_filename(request.filename)
            if err is not None:
                response.ok = False
                response.station_version = int(self._station_version)
                response.message = err
                return response

            target_path = (self.config_dir / request.filename).resolve()
            if target_path.parent != self.config_dir.resolve():
                response.ok = False
                response.station_version = int(self._station_version)
                response.message = 'path escapes config directory'
                return response

            raw_text = request.station_yaml_json or ''
            try:
                parsed: Any = json.loads(raw_text)
            except json.JSONDecodeError:
                if yaml is not None:
                    try:
                        parsed = yaml.safe_load(raw_text)
                    except Exception as exc:
                        response.ok = False
                        response.station_version = int(self._station_version)
                        response.message = f'invalid JSON/YAML payload: {exc}'
                        return response
                else:
                    response.ok = False
                    response.station_version = int(self._station_version)
                    response.message = 'invalid JSON payload'
                    return response

            if not isinstance(parsed, dict):
                response.ok = False
                response.station_version = int(self._station_version)
                response.message = 'station calibration payload must be a JSON/YAML object'
                return response

            try:
                self.config_dir.mkdir(parents=True, exist_ok=True)
                ext = target_path.suffix.lower()
                if ext in ('.yaml', '.yml') and yaml is not None:
                    serialized = yaml.safe_dump(parsed, sort_keys=False, allow_unicode=True)
                else:
                    serialized = json.dumps(parsed, indent=2, ensure_ascii=False)

                tmp_fd, tmp_name = tempfile.mkstemp(
                    prefix='.cal_', suffix='.tmp', dir=str(self.config_dir)
                )
                try:
                    with os.fdopen(tmp_fd, 'w', encoding='utf-8') as f:
                        f.write(serialized)
                        f.flush()
                        os.fsync(f.fileno())
                    os.replace(tmp_name, target_path)
                except Exception:
                    try:
                        os.unlink(tmp_name)
                    except OSError:
                        pass
                    raise

                self.station_loader.reload()
                self._station_version += 1
                self.publish_all()
            except Exception as exc:
                response.ok = False
                response.station_version = int(self._station_version)
                response.message = f'failed to save calibration: {exc}'
                return response

            response.ok = True
            response.station_version = int(self._station_version)
            response.message = f'saved {request.filename} (version={self._station_version})'
            return response


def main(args: Optional[List[str]] = None) -> None:
    import signal as _signal
    from rclpy.executors import ExternalShutdownException

    rclpy.init(args=args)
    node = StationTfNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        _signal.signal(_signal.SIGINT, _signal.SIG_IGN)
        try:
            node.destroy_node()
        except Exception:
            pass
        if rclpy.ok():
            rclpy.try_shutdown()


if __name__ == '__main__':
    main()
