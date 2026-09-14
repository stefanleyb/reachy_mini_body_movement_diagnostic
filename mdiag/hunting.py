"""Detect integral hunting, the one real risk of giving the servo an I gain.

With ``position_i_gain = 0`` the body stops wherever friction balances the
proportional term. An integrator removes that standing error, but against
stick-slip it can overshoot, reverse, overshoot again — a limit cycle. On a
face-following robot that reads as visible jitter.

Hunting is *oscillation while the goal is not moving*: the target is constant,
yet measured yaw keeps crossing it. That is distinguishable from ordinary
convergence, which approaches the target monotonically or with one overshoot.

Pure functions so the rule is unit-testable without a robot.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Optional, Sequence


@dataclass(frozen=True)
class HuntingConfig:
    min_reversals: int = 4           # direction changes within the window
    min_peak_to_peak_deg: float = 0.8  # ignore encoder-noise wobble
    window_s: float = 2.0
    pwm_abort: int = 620             # 70% of the 885 PWM limit
    pwm_abort_sustained_s: float = 3.0
    temperature_abort_c: int = 55    # the motor's own limit is 70


def count_reversals(values: Sequence[float], *, deadband_deg: float = 0.15) -> int:
    """Direction changes in a series, ignoring movements inside the deadband."""
    direction = 0
    reversals = 0
    anchor: Optional[float] = None
    for v in values:
        if anchor is None:
            anchor = v
            continue
        delta = v - anchor
        if abs(delta) < deadband_deg:
            continue
        new_direction = 1 if delta > 0 else -1
        if direction and new_direction != direction:
            reversals += 1
        direction = new_direction
        anchor = v
    return reversals


def is_hunting(
    samples: Sequence[tuple[float, float]],
    *,
    now: float,
    cfg: HuntingConfig = HuntingConfig(),
) -> Optional[str]:
    """``samples`` are ``(t_mono, body_yaw_deg)`` taken while the goal is constant.

    Returns a reason string when the body is oscillating, else ``None``.
    """
    window = [v for t, v in samples if now - t <= cfg.window_s]
    if len(window) < 8:
        return None
    peak_to_peak = max(window) - min(window)
    if peak_to_peak < cfg.min_peak_to_peak_deg:
        return None
    reversals = count_reversals(window)
    if reversals >= cfg.min_reversals:
        return (f"hunting: {reversals} reversals over {peak_to_peak:.2f} deg "
                f"in {cfg.window_s:.0f}s while the goal was constant")
    return None


def overshoot_deg(
    samples: Sequence[tuple[float, float]], start_deg: float, target_deg: float
) -> float:
    """How far past the target the body travelled, in degrees (0 if it never did).

    An integrator stores up push while the body lags during a move, then carries
    it beyond the target when the target stops. That is invisible in the final
    settled position — which is exactly why endpoint-only measurement missed it
    and a human watching the robot did not.
    """
    if not samples:
        return 0.0
    direction = 1.0 if target_deg >= start_deg else -1.0
    beyond = [(v - target_deg) * direction for _, v in samples]
    return max(0.0, max(beyond))


def settle_profile(
    samples: Sequence[tuple[float, float]], start_deg: float, target_deg: float,
    *, tolerance_deg: float = 0.5,
) -> dict:
    """Overshoot, crossings and time-to-settle for one move."""
    if not samples:
        return {"overshoot_deg": 0.0, "crossings": 0, "settle_s": None}
    t0 = samples[0][0]
    over = overshoot_deg(samples, start_deg, target_deg)
    direction = 1.0 if target_deg >= start_deg else -1.0
    signed = [(v - target_deg) * direction for _, v in samples]
    crossings = sum(1 for a, b in zip(signed, signed[1:]) if a * b < 0)
    settle_s = None
    for i, (t, _) in enumerate(samples):
        if all(abs(s) <= tolerance_deg for s in signed[i:]):
            settle_s = t - t0
            break
    return {"overshoot_deg": round(over, 2), "crossings": crossings,
            "settle_s": None if settle_s is None else round(settle_s, 2)}


def check_effort(
    pwm_samples: Sequence[tuple[float, int]],
    temperature_c: Optional[int],
    *,
    now: float,
    cfg: HuntingConfig = HuntingConfig(),
) -> Optional[str]:
    """Abort reasons from sustained effort or heat, independent of oscillation."""
    if temperature_c is not None and temperature_c >= cfg.temperature_abort_c:
        return (f"motor temperature {temperature_c} C >= "
                f"{cfg.temperature_abort_c} C abort bound")
    sustained = [t for t, p in pwm_samples
                 if abs(p) >= cfg.pwm_abort and now - t <= cfg.pwm_abort_sustained_s]
    if len(sustained) >= 8 and (max(sustained) - min(sustained)) >= \
            cfg.pwm_abort_sustained_s * 0.8:
        return (f"PWM stayed at or above {cfg.pwm_abort}/885 for "
                f"{cfg.pwm_abort_sustained_s:.0f}s — integral wind-up against a stop")
    return None
