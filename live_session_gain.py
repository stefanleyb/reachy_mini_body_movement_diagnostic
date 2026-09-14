#!/usr/bin/env python3
"""Hold the body motor at a position I gain for one live face-tracking session.

Run this in its own terminal, start the body-following app, try the robot, then
press Ctrl-C here. The gain is restored and verified on every exit path.

    ./live_session_gain.py --host reachy-mini.local          # I = 25
    ./live_session_gain.py --host reachy-mini.local --off    # just restore

Why a separate process rather than a daemon layer: the gain lives in volatile
memory, so it must be reapplied after each power cycle. For an experiment that
is a feature — when this process exits, for any reason, the robot is back to
stock. A layer would make it persist, which is wrong until it has been proven.

SAFETY. With a non-zero I gain the servo never gives up: handed a target the
mechanism cannot reach, it winds up and pushes until something gives. That
jammed the robot twice — at +-160 deg (I=200, 567 PWM, motor overload) and at
-150 deg (I=25, stalled at -143.6 deg holding 324 PWM). The reachable envelope
is asymmetric, roughly +150 / -143 deg.

So this refuses to run unless the ``body-motor-igain`` layer's clamp
(``BODY_YAW_LIMIT_DEG``) is inside that envelope. Nothing must be able to
command an angle the body cannot reach while an integrator is active.

This script is now mostly superseded by that layer, which applies the gain
permanently. It remains useful for trying a DIFFERENT gain value for one
session without touching the layer.
"""

from __future__ import annotations

import argparse
import os
import sys
import time
from typing import Any, Optional

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from mdiag.client import MovementClient  # noqa: E402
from mdiag.console import BOLD, CYAN, GREEN, RED, YELLOW, banner, c  # noqa: E402
from mdiag.pid_write import (  # noqa: E402
    PidWriteError,
    PositionIGainSession,
    motor_snapshot,
    read_position_gains,
)

DEFAULT_I_GAIN = 25
# The largest angle measured safe at I=25: error 0.41-0.47 deg, overshoot
# <= 1.49 deg, standing PWM 51-129 of 885. Beyond this we have either no data
# or a jam.
MAX_SAFE_CLAMP_DEG = 120.0
WATCH_PERIOD_S = 2.0
PWM_WARN = 150
TEMPERATURE_WARN_C = 45


def _layer_clamp_deg() -> Optional[float]:
    """The body-yaw limit configured in the body-motor-igain LAYER.

    The clamp used to live in the app; it now lives in the daemon layer, so the
    bound covers every client rather than one app. This reads it from the layer
    source so the two cannot drift apart.
    """
    here = os.path.dirname(os.path.abspath(__file__))
    layer = os.path.join(
        os.path.dirname(os.path.dirname(here)),
        "platform",
        "reachy_mini_daemon_layers",
        "layers",
        "body_motor_igain",
    )
    if layer not in sys.path:
        sys.path.insert(0, layer)
    import body_motor_igain
    return float(body_motor_igain.BODY_YAW_LIMIT_DEG)


def _check_clamp(log: Any = print) -> bool:
    try:
        limit = _layer_clamp_deg()
    except Exception as exc:  # noqa: BLE001
        log(c(f"  cannot read the layer's body-yaw limit: {exc}", RED))
        log("  With an integrator active, something must bound the commanded")
        log("  angle or an unreachable target jams the robot. Refusing to run.")
        return False
    if limit > MAX_SAFE_CLAMP_DEG:
        log(c(f"  The layer's limit is {limit:g} deg, beyond the "
              f"{MAX_SAFE_CLAMP_DEG:g} deg measured safe at this gain.", RED))
        return False
    log(f"  layer body-yaw clamp: +-{limit:g} deg (inside the measured safe region)")
    log(c("  NOTE: the body-motor-igain layer may already be applying a gain. "
          "Check with ../../platform/reachy_mini_layer_manager/manage.sh list.", YELLOW))
    return True


def _backend_state(host: str, port: int) -> tuple[Optional[str], Optional[str]]:
    """(daemon state, motor mode) straight from REST — works when the WS does not."""
    try:
        import requests
        r = requests.get(f"http://{host}:{port}/api/daemon/status", timeout=5)
        d = r.json()
        return d.get("state"), (d.get("backend_status") or {}).get("motor_control_mode")
    except Exception:  # noqa: BLE001
        return None, None


def _read_gains_with_retry(client: Any, host: str, port: int,
                           attempts: int = 4) -> Optional[dict]:
    """Read the gains, retrying the state stream.

    This robot's ``/api/state/ws/full`` handshake is intermittent — a connection
    can time out and the next one succeed immediately. A single attempt reported
    "is the layer enabled?" when the layer was fine and the socket simply had a
    bad moment, which is a misleading thing to tell someone standing at a robot.
    """
    for attempt in range(1, attempts + 1):
        try:
            return read_position_gains(client)
        except Exception as exc:  # noqa: BLE001
            if attempt < attempts:
                print(c(f"  state stream did not answer (attempt {attempt}/"
                        f"{attempts}) — retrying...", YELLOW))
                time.sleep(3.0)
                continue
            # Out of attempts: say which of the three causes it actually is.
            state, motors = _backend_state(host, port)
            print(c("\n  Could not read the motor telemetry.", RED))
            if state is None:
                print("  The daemon is not answering at all — check the network,")
                print("  or power-cycle the robot.")
            elif state != "running":
                print(f"  The daemon backend is '{state}', not running. Start it")
                print("  from the dashboard, then wait ~10 s for the stream.")
            else:
                print(f"  The daemon is running (motors: {motors}), so this is the")
                print("  state stream being flaky rather than a layer problem.")
                print("  Check the layer with:")
                print("    ../../platform/reachy_mini_layer_manager/manage.sh list")
                print("  and just try again — the socket often works on a retry.")
            print(f"\n  detail: {str(exc)[:140]}")
            return None
    return None


def watch(client: Any, i_gain: int) -> None:
    """Print motor state every couple of seconds until interrupted."""
    banner("Live session — running", CYAN)
    print(c(f"  position_i_gain = {i_gain} is ACTIVE.", GREEN))
    print("  Start the body-following app now and try the robot.")
    print(c("  Press Ctrl-C here when you are done — the gain is then removed.\n", BOLD))
    print(f"  {'time':>6s} {'body yaw':>9s} {'PWM':>6s} {'temp':>5s} {'err':>7s}")
    t0 = time.monotonic()
    worst_pwm = 0
    worst_temp = 0
    while True:
        try:
            snap = motor_snapshot(
                client.read_instrumented_field("body_motor_diagnostics",
                                               timeout_s=2.0))
        except Exception:  # noqa: BLE001 - a dropped socket must not end the session
            snap = None
        if snap is None:
            # Watching is informational; the gain stays applied and the restore
            # on exit is unaffected, so a dropped frame is not a reason to stop.
            print(c("   telemetry unavailable (gain still applied)", YELLOW))
            time.sleep(WATCH_PERIOD_S)
            continue
        d = snap.get("dynamic") or {}
        pwm = abs(d.get("present_pwm_raw") or 0)
        temp = d.get("present_temperature_c") or 0
        pos = ((d.get("present_position_pulses") or 2048) - 2048) * 360.0 / 4096.0
        err = d.get("goal_present_error_shortest_deg")
        worst_pwm, worst_temp = max(worst_pwm, pwm), max(worst_temp, temp)
        flags = ""
        if pwm >= PWM_WARN:
            flags += c("  HIGH PWM", RED)
        if temp >= TEMPERATURE_WARN_C:
            flags += c("  HOT", RED)
        print(f"  {time.monotonic() - t0:6.0f} {pos:+9.2f} {pwm:6d} {temp:4d}C "
              f"{(err if err is not None else float('nan')):+7.2f}{flags}")
        time.sleep(WATCH_PERIOD_S)


def main(argv: Optional[list[str]] = None) -> int:
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--host", default="reachy-mini.local")
    p.add_argument("--port", type=int, default=8000)
    p.add_argument("--i-gain", type=int, default=DEFAULT_I_GAIN)
    p.add_argument("--motor-id", type=int, default=10)
    p.add_argument("--off", action="store_true",
                   help="write the gain back to 0 and exit (moves nothing)")
    a = p.parse_args(argv)

    banner("Live face-tracking session with a position I gain", CYAN)
    client = MovementClient(a.host, a.port)
    try:
        client.connect()
    except Exception as exc:  # noqa: BLE001
        print(c(f"  cannot reach the daemon at {a.host}:{a.port}: "
                f"{type(exc).__name__}", RED))
        print("  Nothing was written. Power-cycling also clears any stale gain.")
        return 2

    try:
        gains = _read_gains_with_retry(client, a.host, a.port)
        if gains is None:
            return 2
        print(f"  gains in force: P={gains['position_p_gain']} "
              f"I={gains['position_i_gain']} D={gains['position_d_gain']}")

        if a.off:
            if gains["position_i_gain"] == 0 and gains["position_d_gain"] == 0:
                print(c("  already clean — nothing to do.", GREEN))
                return 0
            from mdiag.pid_write import write_gain
            for gain in ("position_i_gain", "position_d_gain"):
                if gains[gain] != 0:
                    seen = write_gain(a.host, a.port, a.motor_id, gain, 0,
                                      client=client)
                    print(c(f"  {gain} = {seen} (verified)", GREEN))
            return 0

        if not _check_clamp():
            return 2
        if gains["position_i_gain"] != 0 or gains["position_d_gain"] != 0:
            print(c("  a gain is already set — clear it first with --off", RED))
            return 2

        with PositionIGainSession(a.host, a.port, a.motor_id, client=client,
                                  log=print,
                                  gains={"position_i_gain": a.i_gain,
                                         "position_d_gain": 0}):
            try:
                watch(client, a.i_gain)
            except KeyboardInterrupt:
                print(c("\n  stopping — restoring the gain...", YELLOW))
    except PidWriteError as exc:
        print(c(f"  {exc}", RED))
        return 1
    except KeyboardInterrupt:
        print(c("\n  interrupted before the gain was applied.", YELLOW))
    finally:
        try:
            final = read_position_gains(client)
            print(f"\n  gains now: P={final['position_p_gain']} "
                  f"I={final['position_i_gain']} D={final['position_d_gain']}")
            if final["position_i_gain"] or final["position_d_gain"]:
                print(c("  *** NOT restored — power-cycle the robot ***", RED))
            else:
                print(c("  robot is back to stock.", GREEN))
        except Exception as exc:  # noqa: BLE001
            print(c(f"  could not confirm final gains: {exc}", RED))
            print(c("  power-cycle the robot to be sure.", RED))
        client.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
