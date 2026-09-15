"""Safety: abort conditions, mandatory wake, and the return-to-zero cleanup.

The abort *rule* (``check_abort``) is a pure function so it is fully unit
tested. ``AbortMonitor`` adds the periodic motor-mode poll around it. The wake
sequence and the cleanup drive the daemon and must only run with an operator
watching.

Every commanded move here is **body yaw only**. Nothing opens a second serial
connection to the motor controller — all motion goes through the daemon.
"""

from __future__ import annotations

import math
import time
from dataclasses import dataclass
from typing import Any, Optional

from .console import BOLD, CYAN, GREEN, RED, YELLOW, ask_yes_no, banner, c
from .kinematics_check import (
    DEFAULT_HEAD_SAFETY_TOL,
    HeadSafetyTol,
    evaluate_head_canonical_safety,
)

_DEG = 180.0 / math.pi

# --- diagnostic abort bounds (deliberately inside Run 8's behind/+-74 sector) ---
BODY_YAW_ABORT_DEG = 55.0
HEAD_BODY_SEP_ABORT_DEG = 60.0
TELEMETRY_LOSS_ABORT_S = 1.5
NEUTRAL_OFFSET_OK = 0.15  # Frobenius norm of (head_pose - I) that counts as neutral


@dataclass(frozen=True)
class AbortConfig:
    body_yaw_abort_deg: float = BODY_YAW_ABORT_DEG
    head_body_sep_abort_deg: float = HEAD_BODY_SEP_ABORT_DEG
    telemetry_loss_abort_s: float = TELEMETRY_LOSS_ABORT_S
    # head must stay at the canonical upright, body-forward pose for the whole
    # body trial (the 2026-09-10 failure was the head being driven downward)
    head_safety_tol: HeadSafetyTol = DEFAULT_HEAD_SAFETY_TOL


def check_canonical_head_abort(
    row: Optional[dict],
    *,
    cfg: AbortConfig = AbortConfig(),
    expect_target_stewart: bool = False,
) -> Optional[str]:
    """Abort reason if the complete head pose is no longer the canonical upright,
    body-forward pose (or its telemetry is incomplete), else ``None``. Pure.

    ``row=None`` is tolerated (startup is gated by the runner's telemetry wait).
    """
    if row is None:
        return None
    res = evaluate_head_canonical_safety(
        row, tol=cfg.head_safety_tol, expect_target_stewart=expect_target_stewart
    )
    if res["ok"]:
        return None
    return f"head left the canonical upright/body-forward pose: {res['reason']}"


def check_abort(
    row: Optional[dict],
    *,
    motor_mode: Optional[str],
    staleness_s: Optional[float],
    last_command_ack: Any = None,
    move_status: Optional[str] = None,
    cfg: AbortConfig = AbortConfig(),
) -> Optional[str]:
    """Return an abort reason string, or ``None`` when everything is in bounds.

    Pure. ``row`` is the latest :func:`capture.sample_row` output (or ``None``
    if no sample has landed yet).
    """
    # motor mode must stay 'enabled'
    if motor_mode is not None and motor_mode != "enabled":
        return f"motor_control_mode left 'enabled' (now '{motor_mode}')"

    # state telemetry loss
    if staleness_s is not None and staleness_s > cfg.telemetry_loss_abort_s:
        return f"state telemetry stale for {staleness_s:.2f}s (> {cfg.telemetry_loss_abort_s}s)"
    if row is None:
        # no sample yet is handled by the runner's startup wait, not here
        return None

    # ignored / failed command
    if isinstance(last_command_ack, dict):
        status = str(last_command_ack.get("status", "")).lower()
        if status and status not in ("ok", "started", "accepted"):
            return f"command not accepted: {last_command_ack!r}"
    if move_status is not None and str(move_status).lower() in (
        "move_failed",
        "failed",
        "error",
    ):
        return f"daemon move failed (status '{move_status}')"

    body = row.get("measured_body_yaw")
    if isinstance(body, (int, float)):
        if abs(body) * _DEG > cfg.body_yaw_abort_deg:
            return f"measured body yaw {body * _DEG:+.1f} deg beyond +-{cfg.body_yaw_abort_deg}"

    sep = row.get("head_rel_yaw")
    if isinstance(sep, (int, float)):
        if abs(sep) * _DEG > cfg.head_body_sep_abort_deg:
            return (
                f"raw head/body separation {abs(sep) * _DEG:.1f} deg "
                f"beyond {cfg.head_body_sep_abort_deg}"
            )

    errs = row.get("errors") or []
    if errs:
        return f"state error(s) in stream: {errs}"

    return None


class AbortMonitor:
    """Polls motor mode ~2 Hz and runs :func:`check_abort` on demand."""

    def __init__(self, client: Any, capture: Any, cfg: AbortConfig = AbortConfig()) -> None:
        self._client = client
        self._capture = capture
        self._cfg = cfg
        self._mode: Optional[str] = None
        self._mode_t = 0.0

    def motor_mode(self, max_age_s: float = 0.7) -> Optional[str]:
        now = time.monotonic()
        if now - self._mode_t > max_age_s:
            try:
                self._mode = self._client.motor_status()
            except Exception:  # noqa: BLE001 - a read failure is itself telemetry loss
                self._mode = "unknown"
            self._mode_t = now
        return self._mode

    def poll(self, last_command_ack: Any = None, move_status: Optional[str] = None) -> Optional[str]:
        # the authoritative goto-result stream must stay up for the whole run
        # -- deliberately NOT debounced (see test_safety.py's
        # test_cleanup_fails_with_update_stream_down_and_body_off_centre and
        # its "used to proceed as centred" history): without this stream a
        # goto's completion cannot be verified at all, so any drop, even
        # brief, has to stop new moves immediately. The debounce below is
        # only for the motor-mode poll, which is a redundant status read, not
        # the sole source of truth for whether a move landed.
        if hasattr(self._client, "updates_available") and not self._client.updates_available:
            err = getattr(self._client, "updates_error", None) or "connection lost"
            return f"authoritative move-updates stream unavailable ({err})"
        row = self._capture.latest()
        reason = check_abort(
            row,
            motor_mode=self.motor_mode(),
            staleness_s=self._capture.staleness_s(),
            last_command_ack=last_command_ack,
            move_status=move_status,
            cfg=self._cfg,
        )
        if reason:
            return reason
        # Every safety poll checks the measured physical head pose. The daemon's
        # A-goto target joints legitimately interpolate from the slightly
        # non-neutral measured wake pose, so require a neutral Stewart target
        # only in settled/hold phases—not while a goto is in motion.
        phase = row.get("phase") if isinstance(row, dict) else None
        expect_tgt = bool(
            getattr(self._capture, "target_fields_ever_present", False)
            and phase in ("settle", "hold")
        )
        return check_canonical_head_abort(
            row, cfg=self._cfg, expect_target_stewart=expect_tgt
        )


# --------------------------------------------------------------------------
# mandatory wake — per ../../../AGENTS.md, not automatable
# --------------------------------------------------------------------------

def motor_mode(client: Any) -> str:
    try:
        return client.motor_status()
    except Exception as e:  # noqa: BLE001
        print(c(f"  could not read motor status: {e}", RED))
        return "unknown"


def wake_sequence(client: Any, *, assume_yes: bool = False) -> bool:
    """enable motors -> verify enabled -> daemon wake_up -> ONE physical confirm.

    Returns True only after the operator physically confirms the head is clear.
    An accepted wake request / move UUID is **not** proof of wake.

    ``assume_yes`` skips ONLY the physical-confirmation prompt and is passed
    exclusively for ``--dry-run`` (no robot). It never applies to a real run.
    """
    banner("Mandatory wake sequence (AGENTS.md)", YELLOW)
    if assume_yes:
        print(c("  DRY RUN: no robot — skipping the physical head-clear confirmation.",
                YELLOW))
        try:
            client.set_motor_mode("enabled")
        except Exception:  # noqa: BLE001
            pass
        return True
    mode = motor_mode(client)
    if mode != "enabled":
        print("  enabling motors (they hold the current folded pose)...")
        try:
            client.set_motor_mode("enabled")
        except Exception:  # noqa: BLE001
            try:
                client.set_motor_mode_cmd("enabled")
            except Exception as e:  # noqa: BLE001
                print(c(f"  enable failed: {e}", RED))
                return False
        time.sleep(0.6)
        mode = motor_mode(client)
    if mode != "enabled":
        print(c("  motors did not report 'enabled' — aborting.", RED))
        return False

    print("  running the standard daemon wake_up motion (unfold to neutral)...")
    try:
        client.wake_up_motion()
    except Exception as e:  # noqa: BLE001
        print(c(f"  wake_up command failed: {e}", RED))
    deadline = time.monotonic() + 12.0
    reached = False
    while time.monotonic() < deadline:
        off = client.head_pose_offset_from_neutral()
        if off is not None and off <= NEUTRAL_OFFSET_OK:
            reached = True
            break
        time.sleep(0.3)
    if not reached:
        print(c("  pose stream did not verify awake-neutral; physical confirmation "
                "is required.", YELLOW))

    return ask_yes_no(
        c("  Look at the robot — is the head fully clear of the body and upright?", BOLD),
        None,
    )


AUTO_BODY_YAW_VERIFY_TIMEOUT_S = 6.0


def verify_measurement_preconditions(client: Any) -> tuple[bool, dict[str, Any]]:
    """Gate before any motion. Returns (ok, recorded_state).

    Requires: motor mode verified ``enabled``; the authoritative move-updates
    stream connected; head tracking disabled; automatic body yaw **verified
    disabled from the instrumented state stream**.

    For automatic body yaw the daemon ``1.10.0`` ``/ws/sdk`` is fire-and-forget
    (no ack is possible), so the tool: (1) sends ``set_automatic_body_yaw(False)``
    with the normal SDK command — a transport/send exception is a hard failure;
    (2) then waits, with a short bounded timeout, for the shim's
    ``automatic_body_yaw_enabled`` field (which reflects the value **actually
    applied to the kinematics engine**, not what was sent) to read ``false``.
    A missing field, a value that stays ``true``, a stale/empty stream, or an
    unreadable stream all refuse movement.

    The tool does **not** read the *prior* automatic-body-yaw state; during
    cleanup it restores the ordinary default (automatic body yaw on).
    """
    state: dict[str, Any] = {}
    mode = motor_mode(client)
    state["motor_control_mode_at_start"] = mode
    if mode != "enabled":
        print(c(f"  motor_control_mode is '{mode}', not 'enabled' — refusing to move.", RED))
        return False, state

    if not getattr(client, "updates_available", False):
        err = getattr(client, "updates_error", None) or "move-updates stream not connected"
        state["move_updates_error"] = err
        print(c(f"  authoritative goto-result stream unavailable ({err}) — "
                f"refusing to move (a goto's completion could not be verified).", RED))
        return False, state
    state["move_updates_stream"] = "connected"

    # face / head tracking OFF for the whole measurement
    try:
        ack = client.set_head_tracking(False)
        state["head_tracking_disable_ack"] = ack
        print("  daemon head tracking: disabled for the measurement.")
    except Exception as e:  # noqa: BLE001
        state["head_tracking_disable_error"] = str(e)
        print(c(f"  could not disable head tracking: {e}", RED))
        return False, state

    # automatic body yaw OFF — SEND (fire-and-forget) then VERIFY from the stream.
    try:
        send_res = client.set_automatic_body_yaw(False)
        state["automatic_body_yaw_disable_send"] = send_res  # a SEND, not an ack
    except Exception as e:  # noqa: BLE001
        state["automatic_body_yaw_disable_send_error"] = str(e)
        print(c(f"  could not send the automatic-body-yaw disable ({e}) — "
                f"refusing to move.", RED))
        return False, state

    verify = client.await_instrumented_field(
        "automatic_body_yaw_enabled", False,
        timeout_s=AUTO_BODY_YAW_VERIFY_TIMEOUT_S,
    )
    state["automatic_body_yaw_verified"] = verify
    if not verify.get("matched"):
        print(c(f"  automatic body yaw NOT verified disabled on the instrumented "
                f"state stream ({verify.get('reason')}) — refusing to move. "
                f"Is the instrument/ shim installed?", RED))
        return False, state
    print(c("  automatic body yaw: verified DISABLED on the instrumented state "
            "stream.", GREEN))

    try:
        face = client.tracked_face()
        state["tracked_face_after_disable"] = face
    except Exception:  # noqa: BLE001
        pass
    try:
        state["present_body_yaw_at_start"] = client.present_body_yaw()
    except Exception:  # noqa: BLE001
        state["present_body_yaw_at_start"] = None
    return True, state


# --------------------------------------------------------------------------
# cleanup — stop, hold, one slow body-only return to zero
# --------------------------------------------------------------------------

# A stationary pose in this band is physically safe for the standard fold.
# The stillness gate below remains mandatory: this is not permission to fold
# while a return move is still in progress.
RETURN_CENTRE_TOL_DEG = 4.0
RETURN_STILL_WINDOW_S = 0.8
RETURN_STILL_RANGE_DEG = 0.6
RETURN_CONFIRM_TIMEOUT_S = 12.0


def _confirm_body_centered(
    client: Any,
    *,
    tol_deg: float = RETURN_CENTRE_TOL_DEG,
    still_window_s: float = RETURN_STILL_WINDOW_S,
    still_range_deg: float = RETURN_STILL_RANGE_DEG,
    timeout_s: float = RETURN_CONFIRM_TIMEOUT_S,
    dry_run: bool = False,
) -> dict[str, Any]:
    """Confirm from MEASURED body yaw that the return finished: |yaw| <= tol and
    the yaw has been still over the trailing window. Independent of any goto
    result — used precisely when ``await_goto`` could not confirm (stream down).
    """
    poll_dt = 0.02 if dry_run else 0.06
    samples: list[tuple[float, float]] = []
    read_ok = 0
    read_fail = 0
    t0 = time.monotonic()
    last_deg: Optional[float] = None
    while time.monotonic() - t0 < timeout_s:
        try:
            v = client.present_body_yaw()
        except Exception:  # noqa: BLE001
            v = None
        now = time.monotonic()
        if v is None:
            read_fail += 1
        else:
            read_ok += 1
            last_deg = v * _DEG
            samples.append((now, last_deg))
            win = [y for (t, y) in samples if now - t <= still_window_s]
            covered = samples and samples[0][0] <= now - still_window_s + 1e-9
            still = bool(covered and len(win) >= 3
                         and (max(win) - min(win)) <= still_range_deg)
            within = abs(last_deg) <= tol_deg
            if still and within:
                return {
                    "confirmed": True, "still": True, "within_tol": True,
                    "final_body_yaw_deg": round(last_deg, 3),
                    "reads_ok": read_ok, "reads_fail": read_fail,
                    "detail": f"body still at {last_deg:+.2f} deg (<= {tol_deg} deg)",
                }
        time.sleep(poll_dt)

    if read_ok == 0:
        return {
            "confirmed": False, "still": None, "within_tol": None,
            "final_body_yaw_deg": None, "reads_ok": 0, "reads_fail": read_fail,
            "detail": "body yaw could not be read — return is unverified",
        }
    win = [y for (t, y) in samples if samples[-1][0] - t <= still_window_s]
    rng = (max(win) - min(win)) if len(win) >= 2 else None
    still = bool(rng is not None and rng <= still_range_deg)
    within = bool(last_deg is not None and abs(last_deg) <= tol_deg)
    return {
        "confirmed": False, "still": still, "within_tol": within,
        "final_body_yaw_deg": None if last_deg is None else round(last_deg, 3),
        "reads_ok": read_ok, "reads_fail": read_fail,
        "detail": (
            f"return NOT confirmed after {timeout_s:.0f}s: last yaw "
            f"{last_deg:+.2f} deg, still={still}, within_tol={within}"
        ),
    }


def safe_return_to_zero(client: Any, *, dry_run: bool = False,
                        confirm_timeout_s: Optional[float] = None) -> dict[str, Any]:
    """Stop any active move, hold measured body yaw, ONE slow goto -> 0, then
    CONFIRM the return from measured yaw + stillness before cleanup is declared
    safe. If it cannot be confirmed the move is stopped and ``cleanup_failed`` is
    set — the caller must NOT sleep the robot.
    """
    _timeout = confirm_timeout_s if confirm_timeout_s is not None else (
        3.0 if dry_run else RETURN_CONFIRM_TIMEOUT_S
    )
    banner("Cleanup — safe body-only return to zero", CYAN)
    out: dict[str, Any] = {}
    try:
        client.stop_move()
        out["stop_move"] = "sent"
    except Exception as e:  # noqa: BLE001
        out["stop_move_error"] = str(e)
    time.sleep(0.3)

    body = None
    try:
        body = client.present_body_yaw()
        out["body_yaw_before_return_deg"] = None if body is None else round(body * _DEG, 2)
    except Exception as e:  # noqa: BLE001
        out["body_yaw_read_error"] = str(e)

    # hold at the measured yaw so nothing lurches while we compute the return
    if body is not None:
        try:
            client.set_body_target(body)
            out["hold_at_measured"] = round(body * _DEG, 2)
        except Exception as e:  # noqa: BLE001
            out["hold_error"] = str(e)
        time.sleep(0.3)

    mag = abs(body) if body is not None else math.radians(30.0)
    duration = max(1.5, min(6.0, mag / 0.25))  # slow: ~14 deg/s
    out["return_duration_s"] = round(duration, 2)
    return_uuid: Optional[str] = None
    try:
        started = client.start_goto_body_yaw(0.0, duration=duration)
        out["return_goto"] = started
        return_uuid = started.get("uuid")
        if return_uuid:
            status = client.await_goto(return_uuid, timeout=duration + 5.0)
            out["return_goto_status"] = status
            if status != "completed":
                print(c(f"  return goto ended '{status}' (not an authoritative "
                        f"completion) — confirming from measured body yaw.", YELLOW))
        else:
            out["return_goto_status"] = "no_uuid"
    except Exception as e:  # noqa: BLE001
        out["return_goto_error"] = str(e)

    # Independent measured-yaw + stillness confirmation. This is the gate that
    # decides whether sleep is allowed — never the goto result alone.
    conf = _confirm_body_centered(client, dry_run=dry_run, timeout_s=_timeout)
    out["return_confirm"] = conf
    out["body_yaw_after_return_deg"] = conf.get("final_body_yaw_deg")

    if conf["confirmed"]:
        out["return_confirmed"] = True
        out["cleanup_failed"] = False
        print(c(f"  return confirmed: body still at "
                f"{conf['final_body_yaw_deg']:+.2f} deg.", GREEN))
        return out

    # Not confirmed: stop the (possibly still-active) return move and re-check
    # once. Then declare cleanup failed regardless.
    print(c(f"  {conf['detail']}", RED))
    try:
        client.stop_move(return_uuid) if return_uuid else client.stop_move()
        out["stop_move_after_unconfirmed"] = "sent"
    except Exception as e:  # noqa: BLE001
        out["stop_move_after_unconfirmed_error"] = str(e)
    time.sleep(0.1 if dry_run else 0.6)
    conf2 = _confirm_body_centered(
        client, timeout_s=min(_timeout, 1.0 if dry_run else 4.0), dry_run=dry_run
    )
    out["return_confirm_after_stop"] = conf2
    out["body_yaw_after_return_deg"] = conf2.get("final_body_yaw_deg",
                                                 out["body_yaw_after_return_deg"])
    out["return_confirmed"] = bool(conf2["confirmed"])
    out["cleanup_failed"] = not conf2["confirmed"]
    if conf2["confirmed"]:
        print(c(f"  return confirmed after stopping the move: body still at "
                f"{conf2['final_body_yaw_deg']:+.2f} deg.", GREEN))
    else:
        print(c("  CLEANUP FAILED — the body is NOT confirmed centred and still. "
                "The return move has been stopped. Do NOT sleep the robot; "
                "physically verify / recentre it first.", RED))
    return out


def sleep_prompt(client: Any, cleanup: Optional[dict[str, Any]] = None, *,
                 dry_run: bool = False) -> None:
    """Offer the normal fold + motor-disable — but ONLY if cleanup confirmed the
    body returned to centre and stopped. An unconfirmed return blocks sleep.
    """
    banner("Sleep / motor-disable (operator)", YELLOW)

    if cleanup is not None and cleanup.get("cleanup_failed"):
        y = cleanup.get("body_yaw_after_return_deg")
        print(c("  SLEEP BLOCKED — cleanup could not confirm the body returned to "
                "centre and stopped", RED))
        print(c(f"    last measured body yaw: "
                f"{'unknown' if y is None else f'{y:+.2f} deg'}   "
                f"({cleanup.get('return_confirm', {}).get('detail', '')})", RED))
        print(c("    The return move has been stopped. Physically verify the "
                "robot, recentre it (`python -m reachy_mini_body_following."
                "recenter`) or move it by hand, then sleep it manually.", RED))
        return

    try:
        client.set_head_tracking(False)
    except Exception:  # noqa: BLE001
        pass
    try:
        client.set_automatic_body_yaw(True)  # restore the ordinary default
    except Exception:  # noqa: BLE001
        pass
    if dry_run:
        print(c("  DRY RUN: no robot — sleep/motor-disable is the operator's step "
                "on a real run.", YELLOW))
        return
    try:
        proceed = ask_yes_no("  Fold the head into the body and disable motors now?", True)
    except EOFError:
        print(c("  no console — leaving the robot awake at neutral.", YELLOW))
        return
    if not proceed:
        print("  Left awake at neutral. Sleep it yourself when done.")
        return
    try:
        client.goto_sleep_motion()
        time.sleep(0.1 if dry_run else 6.0)
    except Exception as e:  # noqa: BLE001
        print(c(f"  goto_sleep failed: {e}", RED))
    try:
        client.set_motor_mode("disabled")
    except Exception:  # noqa: BLE001
        try:
            client.set_motor_mode_cmd("disabled")
        except Exception:  # noqa: BLE001
            pass
    print(c("  Robot asleep, motors disabled.", GREEN))
