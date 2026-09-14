"""In-process fake daemon + fake capture for ``--dry-run`` and offline tests.

A tiny body-yaw simulator, NOT a physics model. It reproduces the two effects
the diagnostic exists to measure so the whole flow (blocks, confirmations,
metrics, files, aborts, cleanup) can be rehearsed with no daemon and no robot:

* ``goto`` follows a min-jerk profile to its target;
* ``set_target`` approaches its target but settles a configurable few degrees
  short (the "servo undershoot" seen on Run 8);
* the fake capture streams the full requested -> daemon -> post-IK -> measured
  chain at ~50 Hz (with target fields present, i.e. as if the daemon were
  instrumented) so the metrics path is exercised end to end.

The numbers are cosmetic.
"""

from __future__ import annotations

import json
import math
import threading
import time
from typing import Any, Optional

from .kinematics_check import NEUTRAL_STEWART_JOINTS

_DEG = 180.0 / math.pi


def _min_jerk(x: float) -> float:
    x = max(0.0, min(1.0, x))
    return 10 * x**3 - 15 * x**4 + 6 * x**5


class SimState:
    """Shared body-yaw state driven by the fake client, read by the fake capture."""

    def __init__(
        self,
        *,
        set_target_undershoot_deg: float = 3.6,
        goto_undershoot_deg: float = 0.4,
        noise_deg: float = 0.03,
    ) -> None:
        self.lock = threading.Lock()
        self.body_yaw = 0.0
        self.requested_target = 0.0
        self.daemon_target = 0.0
        self._aim = 0.0               # steady-state the body relaxes toward when holding
        self._mode = "hold"           # "goto" | "hold"
        self._goto_from = 0.0
        self._goto_to = 0.0
        self._goto_t0 = time.monotonic()
        self._goto_dur = 1.5
        self._goto_active = False
        self.motor_mode = "disabled"
        self.tracking = False
        # automatic body yaw: `auto_body_yaw` is the APPLIED kinematics state
        # (what the shim's `automatic_body_yaw_enabled` reflects); `_auto_by_apply`
        # models whether a `set_automatic_body_yaw` call actually takes effect.
        self.auto_body_yaw = True
        self.auto_by_apply = True         # False -> command sent but not applied
        self.emit_auto_body_yaw = True    # False -> shim field absent from frames
        self.sdk_ws_broken = False        # True -> set_automatic_body_yaw raises
        self.state_stream_broken = False  # True -> /api/state/ws/full unreadable
        self.state_frozen = False         # True -> stream yields no frames (stale)
        self.set_target_undershoot_deg = set_target_undershoot_deg
        self.goto_undershoot_deg = goto_undershoot_deg
        self.noise_deg = noise_deg
        self._last_step = time.monotonic()
        self.force_body_yaw_deg: Optional[float] = None  # test hook for abort paths
        # --- head telemetry model ---------------------------------------
        # The real head stays straight *with the body* (canonical coordinated
        # command): world head yaw == body yaw, so head-relative yaw ~ 0. It is
        # NOT fixed at world yaw 0. Injection hooks drive the abort paths.
        self.inject_head_pitch_deg = 0.0
        self.inject_head_roll_deg = 0.0
        self.inject_head_xyz_m: tuple[float, float, float] = (0.0, 0.0, 0.0)
        self.inject_head_rel_yaw_deg = 0.0
        self.inject_stewart_target_dev_rad = 0.0
        self.drop_head_telemetry = False   # omit head_pose / head_joints entirely

    # -- commands -------------------------------------------------
    def start_goto(self, to_rad: float, dur: float) -> None:
        with self.lock:
            self._mode = "goto"
            self._goto_from = self.body_yaw
            self._goto_to = to_rad
            self._goto_t0 = time.monotonic()
            self._goto_dur = max(0.05, dur)
            self._goto_active = True
            self.requested_target = to_rad
            self.daemon_target = to_rad

    def goto_active(self) -> bool:
        with self.lock:
            return self._goto_active

    def set_target(self, to_rad: float) -> None:
        with self.lock:
            self._mode = "hold"
            self._goto_active = False
            self.requested_target = to_rad
            self.daemon_target = to_rad
            s = 1.0 if to_rad >= self.body_yaw else -1.0
            self._aim = to_rad - s * math.radians(self.set_target_undershoot_deg)

    def stop(self) -> None:
        with self.lock:
            self._goto_active = False
            self._mode = "hold"
            self.daemon_target = self.body_yaw
            self._aim = self.body_yaw

    # -- integration -------------------------------------------
    def step(self) -> None:
        now = time.monotonic()
        with self.lock:
            if self.force_body_yaw_deg is not None:
                self.body_yaw = math.radians(self.force_body_yaw_deg)
                return
            dt = now - self._last_step
            self._last_step = now
            if self._mode == "goto" and self._goto_active:
                frac = (now - self._goto_t0) / self._goto_dur
                if frac >= 1.0:
                    self._goto_active = False
                    under = math.radians(self.goto_undershoot_deg)
                    travel = self._goto_to - self._goto_from
                    s = 1.0 if travel >= 0 else -1.0
                    self.body_yaw = self._goto_to - s * under
                    self._mode = "hold"
                    self._aim = self.body_yaw
                    self.daemon_target = self._goto_to
                else:
                    self.body_yaw = self._goto_from + (
                        self._goto_to - self._goto_from
                    ) * _min_jerk(frac)
            else:
                # exponential relaxation toward the held steady-state
                self.body_yaw += (self._aim - self.body_yaw) * min(1.0, 6.0 * dt)
            self.body_yaw += math.radians(self.noise_deg) * math.sin(now * 40.0)

    def snapshot_state(self) -> dict[str, Any]:
        with self.lock:
            by = self.body_yaw
            dt = self.daemon_target
            rq = self.requested_target
            mode = self.motor_mode
        # post-IK body joint target == daemon body target when auto-body-yaw off
        rel = math.radians(self.inject_head_rel_yaw_deg)
        neutral = list(NEUTRAL_STEWART_JOINTS)
        tgt_stewart = [v + self.inject_stewart_target_dev_rad for v in neutral]
        out: dict[str, Any] = {
            "control_mode": mode,
            # head stays straight WITH the body: world yaw == body yaw (+ any
            # injected relative-yaw fault), canonical pitch/roll/translation.
            "head_pose": {
                "x": self.inject_head_xyz_m[0],
                "y": self.inject_head_xyz_m[1],
                "z": self.inject_head_xyz_m[2],
                "roll": math.radians(self.inject_head_roll_deg),
                "pitch": math.radians(self.inject_head_pitch_deg),
                "yaw": by + rel,
            },
            "head_joints": [by + rel] + neutral,
            "body_yaw": by,
            "target_body_yaw": dt,
            "target_head_joints": [dt] + tgt_stewart,
            "timestamp": time.strftime("%Y-%m-%dT%H:%M:%S"),
        }
        if self.drop_head_telemetry:
            out.pop("head_pose", None)
            out.pop("head_joints", None)
        if self.emit_auto_body_yaw:
            # the APPLIED kinematics state — never an echo of the requested value.
            # `auto_body_yaw = None` models the shim serialising `null` because
            # the backend could not report it.
            v = self.auto_body_yaw
            out["automatic_body_yaw_enabled"] = v if isinstance(v, bool) else None
        return out


class FakeMovementClient:
    def __init__(self, sim: Optional[SimState] = None) -> None:
        self.sim = sim or SimState()
        self._uuid_n = 0
        self._events: dict[str, str] = {}
        self._active: dict[str, dict[str, Any]] = {}   # uuid -> {result, done}
        self._updates_available = True
        self.next_goto_result = "completed"   # test hook: completed/failed/cancelled
        self.updates_error: Optional[str] = None

    # lifecycle
    def connect(self) -> None:
        pass

    def wait_ready(self, timeout: float = 10.0) -> None:
        pass

    def close(self) -> None:
        pass

    def __enter__(self) -> "FakeMovementClient":
        return self

    def __exit__(self, *exc: object) -> None:
        pass

    # identity
    def daemon_status_rest(self) -> dict:
        return {
            "version": "1.10.0-fake",
            "robot_name": "reachy_mini_fake",
            "camera_specs_name": "fake",
            "state": "running",
            "backend_status": {
                "motor_control_mode": self.sim.motor_mode,
                "control_loop_stats": {"mean_control_loop_frequency": 50.0},
            },
        }

    def kinematics_info(self) -> dict:
        return {"info": {"engine": "AnalyticalKinematics", "collision check": False}}

    def motor_status(self) -> str:
        return self.sim.motor_mode

    def set_motor_mode(self, mode: str) -> Any:
        self.sim.motor_mode = mode
        return {"status": f"motors changed to {mode} mode"}

    def set_motor_mode_cmd(self, mode: str) -> Any:
        return self.set_motor_mode(mode)

    def present_body_yaw(self) -> float:
        self.sim.step()
        return self.sim.body_yaw

    def present_head_pose_matrix(self):
        import numpy as np

        return np.eye(4)

    def head_pose_offset_from_neutral(self) -> float:
        return 0.02

    def tracked_face(self) -> Any:
        return {"status": "ok", "face_target": {"detected": False}}

    # preconditions
    def set_head_tracking(self, enabled: bool, weight: float = 1.0) -> Any:
        self.sim.tracking = enabled
        return {"status": "ok", "enabled": enabled}

    def set_automatic_body_yaw(self, enabled: bool) -> dict[str, Any]:
        if getattr(self.sim, "sdk_ws_broken", False):
            raise ConnectionError("fake: /ws/sdk unreachable")
        if self.sim.auto_by_apply:
            self.sim.auto_body_yaw = enabled     # applied
        # else: command sent but the daemon does not apply it
        return {"outcome": "sent", "acknowledged": False,
                "note": "fake fire-and-forget"}

    def await_instrumented_field(self, field: str, expected: Any, *,
                                 timeout_s: float = 5.0, min_frames: int = 3
                                 ) -> dict[str, Any]:
        if self.sim.state_stream_broken:
            return {"matched": False, "last_value": None, "field_present": False,
                    "n_frames": 0, "stale": True,
                    "reason": "state stream unreadable: fake"}
        n = 0
        present = False
        last: Any = None
        matched = False
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            if self.sim.state_frozen:
                break
            self.sim.step()
            snap = self.sim.snapshot_state()
            n += 1
            if field in snap:
                present = True
                last = snap[field]
                if last == expected:
                    matched = True
                    break
            time.sleep(0.02)
        stale = (n < min_frames) and not matched
        if matched:
            reason = "ok"
        elif stale:
            reason = f"stale — only {n} state frame(s)"
        elif not present:
            reason = f"field '{field}' missing from the instrumented state stream"
        else:
            reason = f"field '{field}' is {last!r}, expected {expected!r}"
        return {"matched": matched, "last_value": last, "field_present": present,
                "n_frames": n, "stale": stale, "reason": reason}

    def read_instrumented_field(self, field: str, *, timeout_s: float = 3.0
                                ) -> dict[str, Any]:
        r = self.await_instrumented_field(field, object(), timeout_s=timeout_s,
                                          min_frames=1)
        return {"present": r["field_present"], "value": r["last_value"],
                "n_frames": r["n_frames"]}

    # authoritative move-updates stream
    @property
    def updates_available(self) -> bool:
        return self._updates_available

    def drop_updates(self) -> None:
        self._updates_available = False
        self.updates_error = "fake: move-updates stream dropped"

    # Zone-A path — non-blocking start + authoritative poll
    def start_goto_body_yaw(self, target_rad: float, *, duration: float = 1.5
                            ) -> dict[str, Any]:
        self._uuid_n += 1
        uuid = f"fake-goto-{self._uuid_n}"
        self.sim.start_goto(target_rad, duration)
        self._active[uuid] = {"result": self.next_goto_result, "emitted": False}
        return {"uuid": uuid, "request": {"uuid": uuid}, "status": "started"}

    def _advance(self, uuid: str) -> None:
        self.sim.step()
        rec = self._active.get(uuid)
        if rec and not rec["emitted"] and not self.sim.goto_active():
            rec["emitted"] = True
            if rec["result"] == "cancelled":
                self.sim.stop()
                self._events[uuid] = "move_cancelled"
            elif rec["result"] == "failed":
                self._events[uuid] = "move_failed"
            else:
                self._events[uuid] = "move_completed"

    def goto_event(self, uuid: str) -> Optional[str]:
        self._advance(uuid)
        return self._events.get(uuid)

    def goto_terminal_status(self, uuid: str) -> Optional[str]:
        ev = self.goto_event(uuid)
        m = {"move_completed": "completed", "move_failed": "failed",
             "move_cancelled": "cancelled"}
        if ev in m:
            return m[ev]
        if not self._updates_available:
            return "unknown"
        return None

    def poll_goto(self, uuid: str) -> tuple[str, Optional[str]]:
        term = self.goto_terminal_status(uuid)
        if term is not None:
            return "terminal", term
        return ("running", None) if self.sim.goto_active() else ("gone", None)

    def await_goto(self, uuid: str, *, timeout: float, poll_cb: Any = None,
                   grace_s: float = 0.6) -> str:
        if uuid is None:
            return "no_uuid"
        deadline = time.monotonic() + timeout
        gone_since: Optional[float] = None
        while time.monotonic() < deadline:
            if poll_cb is not None:
                poll_cb()
            kind, status = self.poll_goto(uuid)
            if kind == "terminal":
                return status
            if kind == "gone":
                gone_since = gone_since or time.monotonic()
                if time.monotonic() - gone_since > grace_s:
                    return "unknown"
            else:
                gone_since = None
            time.sleep(0.01)
        return "timeout"

    def stop_move(self, uuid: Optional[str] = None) -> Any:
        self.sim.stop()
        return {"status": "ok"}

    # Zone-B path
    def set_body_target(self, target_rad: float) -> dict[str, Any]:
        if self.sim.goto_active():
            return {"status": "ignored", "reason": "move_running"}
        self.sim.set_target(target_rad)
        return {"status": "ok"}

    def set_body_yaw_hold(self, target_rad: float) -> dict[str, Any]:
        return self.set_body_target(target_rad)

    # play motions
    def wake_up_motion(self) -> Any:
        return {"uuid": "fake-wake"}

    def goto_sleep_motion(self) -> Any:
        return {"uuid": "fake-sleep"}


class FakeCapture:
    """Drop-in for :class:`capture.TargetChainCapture` backed by a SimState."""

    def __init__(self, sim: SimState, samples_path: str, *, hz: float = 50.0,
                 target_fields: bool = True, on_row: Any = None) -> None:
        self.sim = sim
        self.samples_path = samples_path
        self._hz = hz
        self._target_fields = target_fields
        self._on_row = on_row
        self._thread: Optional[threading.Thread] = None
        self._stop = threading.Event()
        self._lock = threading.Lock()
        self._ctx: dict[str, Any] = {"phase": "idle"}
        self._latest: Optional[dict] = None
        self._latest_t = 0.0
        self._fp: Any = None
        self._seq = 0
        self.n_rows = 0
        self.n_parse_errors = 0
        self.n_recv_errors = 0
        self.target_fields_ever_present = target_fields

    def start(self) -> None:
        self._fp = open(self.samples_path, "w")
        self._stop.clear()
        self._thread = threading.Thread(target=self._loop, daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=2.0)
        if self._fp is not None:
            self._fp.flush()
            self._fp.close()
            self._fp = None

    def set_context(self, **kw: Any) -> None:
        with self._lock:
            self._ctx.update(kw)

    def clear_command(self) -> None:
        with self._lock:
            for k in ("command_ack", "move_uuid", "move_status", "requested_target_rad"):
                self._ctx[k] = None

    def context(self) -> dict[str, Any]:
        with self._lock:
            return dict(self._ctx)

    def latest(self) -> Optional[dict]:
        with self._lock:
            return None if self._latest is None else dict(self._latest)

    def staleness_s(self) -> Optional[float]:
        with self._lock:
            if self._latest is None:
                return None
            return time.monotonic() - self._latest_t

    def _loop(self) -> None:
        from .capture import sample_row

        period = 1.0 / self._hz
        while not self._stop.is_set():
            self.sim.step()
            state = self.sim.snapshot_state()
            if not self._target_fields:
                state.pop("target_body_yaw", None)
                state.pop("target_head_joints", None)
                state.pop("automatic_body_yaw_enabled", None)
            with self._lock:
                ctx = dict(self._ctx)
            now = time.monotonic()
            row = sample_row(state, ctx, seq=self._seq, t_mono=now, t_wall=time.time())
            self._seq += 1
            self.n_rows += 1
            with self._lock:
                self._latest = row
                self._latest_t = now
            if self._fp is not None:
                self._fp.write(json.dumps(row) + "\n")
                if self._seq % 25 == 0:
                    self._fp.flush()
            if self._on_row is not None:
                try:
                    self._on_row(row)
                except Exception:  # noqa: BLE001
                    pass
            self._stop.wait(period)
