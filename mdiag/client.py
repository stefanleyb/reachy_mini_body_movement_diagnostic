"""Daemon client for the movement diagnostic — REST + a move-updates WebSocket.

Deliberately **not** ``reachy_mini.ReachyMini``: that constructs a
``MediaManager`` (WebRTC camera stream for a Wireless unit) on init — exactly the
load / hang the measurement must avoid. This talks straight to the daemon:

* REST ``/api/...`` for motor mode, head-tracking toggle, the daemon status /
  kinematics identity, ``goto`` (Zone-A path), ``set_target`` (Zone-B path),
  ``stop``, ``wake_up`` / ``goto_sleep`` and present body yaw / head pose;
* one persistent WebSocket on ``/api/move/ws/updates`` for authoritative goto
  ``started`` / ``completed`` / ``failed`` / ``cancelled`` events;
* a short-lived ``/ws/sdk`` connection only for ``SetAutomaticBodyYawCmd`` (the
  one command with no REST route). Daemon ``1.10.0`` ``/ws/sdk`` is
  **fire-and-forget** — the handler discards the response callback — so this
  send is never acknowledged. The disable is *verified* separately, by reading
  the shim's ``automatic_body_yaw_enabled`` field off ``/api/state/ws/full``
  (:meth:`await_instrumented_field`).

Every motion command is **body yaw only**. Nothing here opens a serial port.
"""

from __future__ import annotations

import json
import math
import socket
import threading
import time
from typing import Any, Optional

import numpy as np
import requests

try:
    import websockets.sync.client as _ws_sync
except Exception:  # noqa: BLE001
    _ws_sync = None  # type: ignore[assignment]

from .kinematics_check import canonical_head_pose_xyzrpy

INIT_HEAD_POSE = np.eye(4)
_DEG = 180.0 / math.pi


class MovementClient:
    def __init__(self, host: str, port: int = 8000, timeout: float = 5.0) -> None:
        self.host = host
        self.port = port
        self.timeout = timeout

        rest_host = host
        try:
            rest_host = socket.gethostbyname(host)
        except OSError:
            pass
        self._http = f"http://{rest_host}:{port}"
        self._session = requests.Session()

        self._move_ws: Any = None
        self._move_thread: Optional[threading.Thread] = None
        self._stop = threading.Event()
        self._lock = threading.Lock()
        self._move_events: dict[str, str] = {}       # uuid -> latest event type
        self._move_details: dict[str, str] = {}
        self._first_event = threading.Event()
        self._updates_ok = False
        self._updates_error: Optional[str] = None
        self._move_ws_alive = threading.Event()

    # -- lifecycle ------------------------------------------------------

    def connect(self) -> None:
        # probe REST once
        self.daemon_status_rest()
        # The move-updates stream is REQUIRED: it is the only authoritative
        # source of a goto's terminal result. Disappearance from
        # /api/move/running is NOT authoritative (the daemon removes completed,
        # failed and cancelled tasks from that list alike).
        if _ws_sync is None:
            self._updates_error = "websockets library unavailable"
            return
        try:
            self._move_ws = _ws_sync.connect(
                f"ws://{self.host}:{self.port}/api/move/ws/updates",
                open_timeout=self.timeout,
            )
            self._stop.clear()
            self._move_ws_alive.set()
            self._move_thread = threading.Thread(target=self._move_loop, daemon=True)
            self._move_thread.start()
            self._updates_ok = True
        except Exception as e:  # noqa: BLE001
            self._move_ws = None
            self._updates_ok = False
            self._updates_error = f"cannot open /api/move/ws/updates: {e}"

    @property
    def updates_available(self) -> bool:
        """True only while the authoritative move-updates stream is connected."""
        return self._updates_ok and self._move_ws_alive.is_set()

    @property
    def updates_error(self) -> Optional[str]:
        return self._updates_error

    def wait_ready(self, timeout: float = 10.0) -> None:
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            try:
                if self.present_body_yaw() is not None:
                    return
            except Exception:  # noqa: BLE001
                pass
            time.sleep(0.5)
        raise TimeoutError("daemon did not answer present_body_yaw in time")

    def close(self) -> None:
        self._stop.set()
        if self._move_ws is not None:
            try:
                self._move_ws.close()
            except Exception:  # noqa: BLE001
                pass
            self._move_ws = None

    def __enter__(self) -> "MovementClient":
        self.connect()
        return self

    def __exit__(self, *exc: object) -> None:
        self.close()

    # -- move-updates loop -------------------------------------------

    def _move_loop(self) -> None:
        assert self._move_ws is not None
        try:
            while not self._stop.is_set():
                try:
                    raw = self._move_ws.recv(timeout=2.0)
                except TimeoutError:
                    continue
                except Exception:  # noqa: BLE001
                    break
                if isinstance(raw, bytes):
                    raw = raw.decode("utf-8")
                try:
                    msg = json.loads(raw)
                except ValueError:
                    continue
                uid = msg.get("uuid")
                typ = msg.get("type")
                if uid and typ:
                    with self._lock:
                        self._move_events[uid] = typ
                        if msg.get("details"):
                            self._move_details[uid] = msg["details"]
                    self._first_event.set()
        finally:
            # the authoritative stream is gone -> every later goto result is
            # 'unknown' until reconnect (the runner treats that as an abort).
            if not self._stop.is_set():
                self._move_ws_alive.clear()

    def goto_event(self, uuid: str) -> Optional[str]:
        with self._lock:
            return self._move_events.get(uuid)

    def goto_detail(self, uuid: str) -> Optional[str]:
        with self._lock:
            return self._move_details.get(uuid)

    # -- REST helpers ----------------------------------------------

    def _get(self, path: str) -> Any:
        r = self._session.get(f"{self._http}{path}", timeout=self.timeout)
        r.raise_for_status()
        return r.json()

    def _post(self, path: str, body: Any = None) -> Any:
        r = self._session.post(f"{self._http}{path}", json=body, timeout=self.timeout)
        r.raise_for_status()
        return r.json()

    # -- identity / status --------------------------------------

    def daemon_status_rest(self) -> dict:
        return self._get("/api/daemon/status")

    def kinematics_info(self) -> dict:
        try:
            return self._get("/api/kinematics/info")
        except Exception as e:  # noqa: BLE001
            return {"error": str(e)}

    def motor_status(self) -> str:
        return self._get("/api/motors/status")["mode"]

    def set_motor_mode(self, mode: str) -> Any:
        return self._post(f"/api/motors/set_mode/{mode}")

    def set_motor_mode_cmd(self, mode: str) -> Any:  # ws fallback name kept for safety.py
        return self.set_motor_mode(mode)

    def present_body_yaw(self) -> Optional[float]:
        val = self._get("/api/state/present_body_yaw")
        if isinstance(val, dict):
            val = val.get("body_yaw", val.get("present_body_yaw"))
        return None if val is None else float(val)

    def present_head_pose_matrix(self) -> Optional[np.ndarray]:
        try:
            doc = self._get("/api/state/present_head_pose?use_pose_matrix=true")
        except Exception:  # noqa: BLE001
            return None
        m = doc.get("m") if isinstance(doc, dict) else None
        if m and len(m) == 16:
            return np.array(m, dtype=float).reshape(4, 4)
        return None

    def head_pose_offset_from_neutral(self) -> Optional[float]:
        m = self.present_head_pose_matrix()
        if m is None:
            return None
        return float(np.linalg.norm(m - INIT_HEAD_POSE))

    def tracked_face(self) -> Any:
        return self._get("/api/media/tracking/face")

    # -- measurement preconditions -----------------------------

    def set_head_tracking(self, enabled: bool, weight: float = 1.0) -> Any:
        if enabled:
            return self._post("/api/media/tracking/enable", {"weight": weight})
        return self._post("/api/media/tracking/disable")

    def set_automatic_body_yaw(self, enabled: bool) -> dict[str, Any]:
        """Send ``SetAutomaticBodyYawCmd`` over ``/ws/sdk`` — fire-and-forget.

        Daemon ``1.10.0`` never acknowledges ``/ws/sdk`` commands (the handler's
        ``send_response`` callback is a no-op), so a clean return means **sent,
        not acknowledged**. A transport failure (WS won't open / send raises)
        propagates as an exception — the caller must treat that as failure.
        Whether the disable actually took effect is verified separately via
        :meth:`await_instrumented_field`.
        """
        if _ws_sync is None:  # pragma: no cover
            raise RuntimeError("websockets required")
        from reachy_mini.io.protocol import SetAutomaticBodyYawCmd

        uri = f"ws://{self.host}:{self.port}/ws/sdk"
        with _ws_sync.connect(uri, open_timeout=self.timeout) as ws:
            ws.send(SetAutomaticBodyYawCmd(enabled=enabled).model_dump_json())
        return {
            "outcome": "sent",
            "acknowledged": False,
            "note": "daemon /ws/sdk is fire-and-forget; effect verified via state stream",
        }

    def await_instrumented_field(
        self,
        field: str,
        expected: Any,
        *,
        timeout_s: float = 5.0,
        min_frames: int = 3,
    ) -> dict[str, Any]:
        """Read ``/api/state/ws/full`` until ``field == expected``.

        Returns a dict: ``matched`` (bool), ``last_value``, ``field_present``,
        ``n_frames``, ``stale`` (too few frames), ``reason``. ``matched`` is
        ``True`` only on a fresh frame that actually carries the value; a missing
        field, a value that never becomes ``expected``, an unreadable stream or
        too few frames all return ``matched=False`` with a distinct ``reason``.
        """
        from .capture import FULL_STATE_QS

        url = (
            f"ws://{self.host}:{self.port}/api/state/ws/full"
            f"?frequency=30&{FULL_STATE_QS}"
        )
        n = 0
        present = False
        last: Any = None
        matched = False
        deadline = time.monotonic() + timeout_s
        try:
            if _ws_sync is None:  # pragma: no cover
                raise RuntimeError("websockets required")
            with _ws_sync.connect(url, open_timeout=self.timeout, max_size=None) as ws:
                while time.monotonic() < deadline:
                    try:
                        raw = ws.recv(timeout=max(0.2, deadline - time.monotonic()))
                    except TimeoutError:
                        break
                    if isinstance(raw, bytes):
                        raw = raw.decode("utf-8")
                    try:
                        doc = json.loads(raw)
                    except ValueError:
                        continue
                    n += 1
                    if field in doc:
                        present = True
                        last = doc[field]
                        if last == expected:
                            matched = True
                            break
        except Exception as e:  # noqa: BLE001
            return {
                "matched": False, "last_value": last, "field_present": present,
                "n_frames": n, "stale": True,
                "reason": f"state stream unreadable: {e}",
            }
        stale = (n < min_frames) and not matched
        if matched:
            reason = "ok"
        elif stale:
            reason = f"stale — only {n} state frame(s) in {timeout_s:.1f}s"
        elif not present:
            reason = f"field '{field}' missing from the instrumented state stream"
        else:
            reason = f"field '{field}' is {last!r}, expected {expected!r}"
        return {
            "matched": matched, "last_value": last, "field_present": present,
            "n_frames": n, "stale": stale, "reason": reason,
        }

    _NO_MATCH = object()

    def read_instrumented_field(self, field: str, *, timeout_s: float = 3.0
                                ) -> dict[str, Any]:
        """Read-only: is ``field`` on the state stream, and its current value."""
        r = self.await_instrumented_field(
            field, self._NO_MATCH, timeout_s=timeout_s, min_frames=1
        )
        return {"present": r["field_present"], "value": r["last_value"],
                "n_frames": r["n_frames"]}

    # -- motion: Zone-A path (goto) ----------------------------

    _EVENT_TO_STATUS = {
        "move_completed": "completed",
        "move_failed": "failed",
        "move_cancelled": "cancelled",
    }

    def start_goto_body_yaw(
        self, target_rad: float, *, duration: float = 1.5
    ) -> dict[str, Any]:
        """Start a body-yaw-only min-jerk goto and return immediately.

        The body yaw is carried by an explicit **canonical upright head pose**
        (``x=y=z=roll=pitch=0``, world-frame head yaw = commanded body yaw), so
        head-relative yaw stays 0 and the Stewart platform stays neutral for the
        whole trajectory. ``head_pose`` is **never** omitted: with ``head=None``
        the daemon's ``GotoMove`` substitutes the currently *measured* head pose
        and re-commands it through IK, which drove the head down into the body on
        2026-09-10.

        The caller must poll :meth:`goto_terminal_status` / :meth:`poll_goto`
        while running its own safety monitor — this method never blocks, so
        bounds / motor-mode / telemetry checks keep running for the whole move.
        """
        res = self._post(
            "/api/move/goto",
            {
                "head_pose": canonical_head_pose_xyzrpy(target_rad),
                "body_yaw": float(target_rad),
                "duration": float(duration),
                "interpolation": "minjerk",
            },
        )
        uuid = res.get("uuid") if isinstance(res, dict) else None
        return {"uuid": uuid, "request": res, "status": "started" if uuid else "no_uuid"}

    def goto_terminal_status(self, uuid: str) -> Optional[str]:
        """Authoritative terminal result, or ``None`` while still running.

        Returns ``completed`` / ``failed`` / ``cancelled`` only from a real
        move-updates event. Returns ``"unknown"`` when the authoritative stream
        is not available — disappearance from ``/api/move/running`` is **never**
        treated as completion.
        """
        ev = self.goto_event(uuid)
        if ev in self._EVENT_TO_STATUS:
            return self._EVENT_TO_STATUS[ev]
        if not self.updates_available:
            return "unknown"
        return None

    def poll_goto(self, uuid: str) -> tuple[str, Optional[str]]:
        """One-shot poll. Returns ``("running", None)`` or ``("terminal", <s>)``
        where ``<s>`` is ``completed`` / ``failed`` / ``cancelled`` / ``unknown``.

        ``unknown`` is emitted when the move has left ``/api/move/running`` but
        no terminal event was seen, or the authoritative stream is down.
        """
        term = self.goto_terminal_status(uuid)
        if term is not None:
            return "terminal", term
        # still no event and the stream is up: is it still actually running?
        try:
            running = {m.get("uuid") for m in self._get("/api/move/running")}
        except Exception:  # noqa: BLE001
            return "running", None  # transient REST error -> keep waiting
        if uuid in running:
            return "running", None
        return "gone", None  # left the list but no event yet -> caller grants a grace

    def await_goto(
        self,
        uuid: str,
        *,
        timeout: float,
        poll_cb: Optional[Any] = None,
        grace_s: float = 0.6,
    ) -> str:
        """Block (with ``poll_cb`` run each 50 ms) until an authoritative result.

        Never returns ``completed`` on absence of evidence. Result is one of
        ``completed`` / ``failed`` / ``cancelled`` / ``timeout`` / ``unknown``.
        ``poll_cb`` (e.g. the session's abort check) may raise to interrupt.
        """
        if uuid is None:
            return "no_uuid"
        deadline = time.monotonic() + timeout
        gone_since: Optional[float] = None
        while time.monotonic() < deadline:
            if poll_cb is not None:
                poll_cb()
            kind, status = self.poll_goto(uuid)
            if kind == "terminal":
                return status  # completed / failed / cancelled / unknown
            if kind == "gone":
                if gone_since is None:
                    gone_since = time.monotonic()
                elif time.monotonic() - gone_since > grace_s:
                    return "unknown"  # left the list, event never arrived
            else:
                gone_since = None
            time.sleep(0.05)
        return "timeout"

    def stop_move(self, uuid: Optional[str] = None) -> Any:
        if uuid is not None:
            return self._post("/api/move/stop", {"uuid": uuid})
        # stop every running move
        try:
            running = self._get("/api/move/running")
        except Exception:  # noqa: BLE001
            running = []
        out = []
        for m in running:
            u = m.get("uuid")
            if u:
                try:
                    out.append(self._post("/api/move/stop", {"uuid": u}))
                except Exception as e:  # noqa: BLE001
                    out.append({"error": str(e), "uuid": u})
        return out or {"status": "no_running_move"}

    # -- motion: Zone-B path (set_target) --------------------

    def set_body_target(self, target_rad: float) -> dict[str, Any]:
        """One absolute body-yaw ``set_target`` (REST). Same backend call as the
        app's Zone-B ``SetFullTargetCmd``; the REST route returns an explicit ack
        (``ok`` / ``ignored``).

        Sends ``target_head_pose`` and ``target_body_yaw`` **together**, every
        call (including every streamed step and the return-to-zero hold): the
        head pose is the canonical upright, body-forward pose for this body yaw,
        so ``head`` is never ``None`` and the head tracks the body with zero
        relative yaw and a neutral Stewart platform."""
        return self._post(
            "/api/move/set_target",
            {
                "target_head_pose": canonical_head_pose_xyzrpy(target_rad),
                "target_body_yaw": float(target_rad),
            },
        )

    # alias used by safety.safe_return_to_zero
    def set_body_yaw_hold(self, target_rad: float) -> dict[str, Any]:
        return self.set_body_target(target_rad)

    # -- daemon play motions --------------------------------

    def wake_up_motion(self) -> Any:
        return self._post("/api/move/play/wake_up")

    def goto_sleep_motion(self) -> Any:
        return self._post("/api/move/play/goto_sleep")
