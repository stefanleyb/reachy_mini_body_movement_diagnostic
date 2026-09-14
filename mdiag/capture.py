"""50 Hz target-chain capture from the daemon ``/api/state/ws/full`` stream.

Pure REST/WebSocket, no Reachy SDK, no media stack. One background thread reads
the full-state stream and writes one JSON row per sample straight to disk, so an
interrupted trial keeps its evidence. The runner tags the live context
(trial / method / phase / requested target / last command ack); every row
carries that tag plus the full requested -> daemon -> post-IK -> measured chain.

Daemon build note: ``target_body_yaw`` and ``target_head_joints`` are only in the
stream when the daemon's ``FullState`` model exposes them. On stock ``1.10.0``
they are dropped by the response model; the rows then carry ``null`` for those
two fields and ``target_fields_present`` stays ``False`` for the whole session
(see ``instrument/`` for an optional reversible re-exposure). Everything else is
captured from the stock stream.
"""

from __future__ import annotations

import json
import math
import os
import threading
import time
from typing import Any, Callable, Optional

try:  # optional at import time so the pure helpers stay testable without deps
    from websockets.sync.client import connect as _ws_connect
except Exception:  # noqa: BLE001
    _ws_connect = None  # type: ignore[assignment]

FULL_STATE_QS = (
    "with_control_mode=true"
    "&with_head_pose=true"
    "&with_head_joints=true"
    "&with_body_yaw=true"
    "&with_target_body_yaw=true"
    "&with_target_head_joints=true"
    "&with_antenna_positions=false"
    "&use_pose_matrix=false"
)


def _num(v: Any) -> Optional[float]:
    return float(v) if isinstance(v, (int, float)) and math.isfinite(v) else None


def _head_pose_components(head_pose: Any) -> Optional[dict[str, Optional[float]]]:
    """Complete present head pose ``{x,y,z,roll,pitch,yaw}`` (rad / m). Handles
    the XYZRPY dict and the 4x4 matrix; each component is ``None`` if missing /
    non-finite so ``head_pose_complete`` can be judged downstream."""
    if isinstance(head_pose, dict):
        return {k: _num(head_pose.get(k))
                for k in ("x", "y", "z", "roll", "pitch", "yaw")}
    if isinstance(head_pose, (list, tuple)):
        flat = list(head_pose)
        if len(flat) == 4 and all(isinstance(r, (list, tuple)) for r in flat):
            flat = [x for r in flat for x in r]
        if len(flat) != 16:
            return None
        m = [flat[0:4], flat[4:8], flat[8:12], flat[12:16]]
        try:
            return {
                "x": _num(m[0][3]), "y": _num(m[1][3]), "z": _num(m[2][3]),
                "yaw": _num(math.atan2(m[1][0], m[0][0])),
                "pitch": _num(math.atan2(-m[2][0], math.hypot(m[2][1], m[2][2]))),
                "roll": _num(math.atan2(m[2][1], m[2][2])),
            }
        except Exception:  # noqa: BLE001
            return None
    return None


def _head_world_yaw(head_pose: Any) -> Optional[float]:
    """World-frame head yaw (rad). Handles the XYZRPY dict and the 4x4 matrix."""
    if isinstance(head_pose, dict):
        return _num(head_pose.get("yaw"))
    if isinstance(head_pose, (list, tuple)):
        flat = list(head_pose)
        if len(flat) == 6:
            return _num(flat[5])
        if len(flat) == 16:
            m = [flat[0:4], flat[4:8], flat[8:12], flat[12:16]]
        elif len(flat) == 4 and all(isinstance(r, (list, tuple)) for r in flat):
            m = [list(r) for r in flat]
        else:
            return None
        try:
            return math.atan2(m[1][0], m[0][0])
        except Exception:  # noqa: BLE001
            return None
    return None


def sample_row(
    state: dict,
    ctx: dict,
    *,
    seq: int,
    t_mono: float,
    t_wall: float,
) -> dict[str, Any]:
    """Build one capture row from a parsed full-state message + live context.

    Pure: no I/O. ``ctx`` is the runner-supplied tag (trial ids, phase,
    requested target in rad, last command ack, move uuid/status).
    """
    body_yaw = _num(state.get("body_yaw"))
    head_joints = state.get("head_joints")
    present_joints = (
        [_num(v) for v in head_joints[:7]]
        if isinstance(head_joints, (list, tuple)) and head_joints
        else None
    )
    present_j0 = present_joints[0] if present_joints else None
    target_body_yaw = _num(state.get("target_body_yaw"))
    tgt_joints = state.get("target_head_joints")
    target_joints = (
        [_num(v) for v in tgt_joints[:7]]
        if isinstance(tgt_joints, (list, tuple)) and tgt_joints
        else None
    )
    target_j0 = target_joints[0] if target_joints else None
    head_pose_raw = state.get("head_pose")
    head_comps = _head_pose_components(head_pose_raw)
    head_pose_complete = bool(
        head_comps is not None
        and all(head_comps.get(k) is not None
                for k in ("x", "y", "z", "roll", "pitch", "yaw"))
    )
    head_world = _head_world_yaw(head_pose_raw)
    head_rel = (
        head_world - body_yaw
        if head_world is not None and body_yaw is not None
        else None
    )
    target_fields_present = ("target_body_yaw" in state) or ("target_head_joints" in state)
    aby = state.get("automatic_body_yaw_enabled")
    aby_enabled = bool(aby) if isinstance(aby, bool) else None

    errors: list[Any] = []
    if body_yaw is None:
        errors.append({"kind": "state", "detail": "body_yaw missing"})
    if head_world is None:
        errors.append({"kind": "state", "detail": "head_pose yaw missing"})
    if not head_pose_complete:
        errors.append({"kind": "state", "detail": "present head pose incomplete"})
    if present_joints is None or any(v is None for v in present_joints) \
            or len(present_joints) < 7:
        errors.append({"kind": "state", "detail": "present head joints incomplete"})

    row: dict[str, Any] = {
        "seq": seq,
        "t_mono": t_mono,
        "t_wall": t_wall,
        "daemon_ts": state.get("timestamp"),
        # live context tag
        "trial_id": ctx.get("trial_id"),
        "block": ctx.get("block"),
        "family_key": ctx.get("family_key"),
        "method": ctx.get("method"),
        "direction": ctx.get("direction"),
        "occurrence": ctx.get("occurrence"),
        "pair_id": ctx.get("pair_id"),
        "phase": ctx.get("phase"),
        # requested -> daemon -> post-IK -> measured chain
        "requested_target_body_yaw": _num(ctx.get("requested_target_rad")),
        "command_ack": ctx.get("command_ack"),
        "move_uuid": ctx.get("move_uuid"),
        "move_status": ctx.get("move_status"),
        "target_body_yaw": target_body_yaw,
        "target_head_joints_0": target_j0,
        "target_head_joints": target_joints,
        "measured_body_yaw": body_yaw,
        "present_head_joint_0": present_j0,
        "present_head_joints": present_joints,
        "present_head_pose": (
            {k: head_comps.get(k) for k in ("x", "y", "z", "roll", "pitch", "yaw")}
            if head_comps is not None else None
        ),
        "head_pose_complete": head_pose_complete,
        "head_world_yaw": head_world,
        "head_rel_yaw": head_rel,
        "control_mode": state.get("control_mode"),
        "automatic_body_yaw_enabled": aby_enabled,
        # Per-row evidence excludes the slowly refreshed configuration block;
        # TargetChainCapture records each distinct fingerprint once in the
        # session manifest. Dynamic values and poll health remain on every row.
        "body_motor_diagnostics": (
            {k: v for k, v in state["body_motor_diagnostics"].items()
             if k != "configuration"}
            if isinstance(state.get("body_motor_diagnostics"), dict) else None
        ),
        "target_fields_present": target_fields_present,
        "errors": errors,
    }
    return row


class TargetChainCapture:
    """Background 50 Hz reader of ``/api/state/ws/full`` -> JSONL on disk."""

    def __init__(
        self,
        host: str,
        port: int,
        samples_path: str,
        *,
        frequency: float = 60.0,
        on_row: Optional[Callable[[dict], None]] = None,
    ) -> None:
        self._url = (
            f"ws://{host}:{port}/api/state/ws/full?frequency={frequency}&{FULL_STATE_QS}"
        )
        self.samples_path = samples_path
        self.motor_configurations_path = os.path.join(
            os.path.dirname(samples_path), "motor_configurations.json"
        )
        self._on_row = on_row

        self._ws: Any = None
        self._thread: Optional[threading.Thread] = None
        self._stop = threading.Event()
        self._lock = threading.Lock()
        self._ctx: dict[str, Any] = {"phase": "idle"}
        self._latest: Optional[dict] = None
        self._latest_recv_mono = 0.0
        self._fp: Any = None
        self._seq = 0

        self.n_rows = 0
        self.n_parse_errors = 0
        self.n_recv_errors = 0
        self.target_fields_ever_present = False
        self.motor_configurations: dict[str, dict[str, Any]] = {}

    # -- lifecycle --------------------------------------------------------

    def start(self) -> None:
        if _ws_connect is None:  # pragma: no cover - deps always present in venv
            raise RuntimeError("websockets is required for live capture")
        self._fp = open(self.samples_path, "w")
        self._ws = _ws_connect(self._url, open_timeout=5, max_size=None)
        self._stop.clear()
        self._thread = threading.Thread(target=self._loop, daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        if self._ws is not None:
            try:
                self._ws.close()
            except Exception:  # noqa: BLE001
                pass
        if self._thread is not None:
            self._thread.join(timeout=2.0)
        if self._fp is not None:
            try:
                self._fp.flush()
                self._fp.close()
            except Exception:  # noqa: BLE001
                pass
            self._fp = None

    # -- context tagging ------------------------------------------------

    def set_context(self, **kw: Any) -> None:
        with self._lock:
            self._ctx.update(kw)

    def clear_command(self) -> None:
        with self._lock:
            self._ctx["command_ack"] = None
            self._ctx["move_uuid"] = None
            self._ctx["move_status"] = None
            self._ctx["requested_target_rad"] = None

    def context(self) -> dict[str, Any]:
        with self._lock:
            return dict(self._ctx)

    # -- live reads (abort monitor / stillness gate) -------------------

    def latest(self) -> Optional[dict]:
        with self._lock:
            return None if self._latest is None else dict(self._latest)

    def staleness_s(self) -> Optional[float]:
        with self._lock:
            if self._latest is None:
                return None
            return time.monotonic() - self._latest_recv_mono

    # -- loop --------------------------------------------------------

    def _remember_motor_configuration(self, state: dict[str, Any]) -> None:
        motor = state.get("body_motor_diagnostics")
        if not isinstance(motor, dict):
            return
        fingerprint = motor.get("configuration_fingerprint")
        configuration = motor.get("configuration")
        if not isinstance(fingerprint, str) or not isinstance(configuration, dict):
            return
        if fingerprint in self.motor_configurations:
            return
        health = motor.get("health")
        poll_sequence = health.get("poll_sequence") if isinstance(health, dict) else None
        self.motor_configurations[fingerprint] = {
            "configuration": configuration,
            "first_seen_poll_sequence": poll_sequence,
            "first_seen_wall_time": time.time(),
        }
        # Persist immediately so an interrupted session retains the full block.
        tmp = self.motor_configurations_path + ".tmp"
        try:
            with open(tmp, "w") as fp:
                json.dump(self.motor_configurations, fp, indent=2, sort_keys=True)
                fp.write("\n")
                fp.flush()
                os.fsync(fp.fileno())
            os.replace(tmp, self.motor_configurations_path)
        except Exception:  # noqa: BLE001 - capture rows must continue
            try:
                os.unlink(tmp)
            except OSError:
                pass

    def _loop(self) -> None:
        assert self._ws is not None
        while not self._stop.is_set():
            try:
                raw = self._ws.recv(timeout=2.0)
            except TimeoutError:
                self.n_recv_errors += 1
                continue
            except Exception:  # noqa: BLE001 - closed / teardown
                if not self._stop.is_set():
                    self.n_recv_errors += 1
                break
            now_m, now_w = time.monotonic(), time.time()
            if isinstance(raw, bytes):
                raw = raw.decode("utf-8")
            try:
                state = json.loads(raw)
            except ValueError:
                self.n_parse_errors += 1
                continue
            self._remember_motor_configuration(state)
            with self._lock:
                ctx = dict(self._ctx)
            row = sample_row(state, ctx, seq=self._seq, t_mono=now_m, t_wall=now_w)
            self._seq += 1
            self.n_rows += 1
            if row["target_fields_present"]:
                self.target_fields_ever_present = True
            with self._lock:
                self._latest = row
                self._latest_recv_mono = now_m
            try:
                self._fp.write(json.dumps(row) + "\n")
                if self._seq % 25 == 0:
                    self._fp.flush()
            except Exception:  # noqa: BLE001
                pass
            if self._on_row is not None:
                try:
                    self._on_row(row)
                except Exception:  # noqa: BLE001
                    pass
