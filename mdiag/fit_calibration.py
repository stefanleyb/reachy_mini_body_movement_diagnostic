"""Fit a body-yaw calibration law from a hysteresis-profile capture.

Input: a ``samples.jsonl`` from ``--hysteresis-profile`` run with the
``body-yaw-calibration`` layer **disabled**, so logical == raw and each sample
is one transform rather than a composition with the law being replaced.

The quantity fitted is the *plant loss*: commanding motor Goal ``G`` while
travelling in direction ``d`` leaves the body at Present ``P``, short of ``G``
and on the side it came from. The loss is

    loss(P, d) = G - P                                   (measured at the motor)

so the calibration that lands the body exactly on a requested logical angle
``L`` is

    raw_target = L + loss(L, d)

Run 2026-09-13 established that the loss follows the final position, not the
travel distance or speed, and that its sign is the travel direction in 18 of 18
trials. This module therefore fits one polynomial per branch and selects the
degree by leave-one-out cross-validation rather than by in-sample fit, so the
0.35-0.79 deg stiction floor is not mistaken for structure.
"""

from __future__ import annotations

import json
import math
from typing import Any, Optional

PULSES_PER_TURN = 4096
CENTRE_PULSES = 2048


def pulses_to_deg(pulses: float) -> float:
    """The mapping confirmed on the robot: direct drive, centre 2048, 1:1."""
    return (pulses - CENTRE_PULSES) * 360.0 / PULSES_PER_TURN


def _solve(a: list[list[float]], b: list[float]) -> Optional[list[float]]:
    """Gaussian elimination with partial pivoting; None if singular."""
    n = len(a)
    m = [row[:] + [b[i]] for i, row in enumerate(a)]
    for col in range(n):
        pivot = max(range(col, n), key=lambda r: abs(m[r][col]))
        if abs(m[pivot][col]) < 1e-12:
            return None
        m[col], m[pivot] = m[pivot], m[col]
        for r in range(n):
            if r == col:
                continue
            f = m[r][col] / m[col][col]
            for k in range(col, n + 1):
                m[r][k] -= f * m[col][k]
    return [m[i][n] / m[i][i] for i in range(n)]


def polyfit(xs: list[float], ys: list[float], degree: int) -> Optional[list[float]]:
    """Least-squares polynomial coefficients, lowest order first."""
    n = degree + 1
    if len(xs) < n:
        return None
    a = [[sum(x ** (i + j) for x in xs) for j in range(n)] for i in range(n)]
    b = [sum(y * x ** i for x, y in zip(xs, ys)) for i in range(n)]
    return _solve(a, b)


def polyval(coeffs: list[float], x: float) -> float:
    return sum(c * x ** i for i, c in enumerate(coeffs))


def loo_rmse(xs: list[float], ys: list[float], degree: int) -> Optional[float]:
    """Leave-one-out CV error: the honest test of whether a degree earns itself."""
    if len(xs) < degree + 2:
        return None
    total = 0.0
    for i in range(len(xs)):
        tx = xs[:i] + xs[i + 1:]
        ty = ys[:i] + ys[i + 1:]
        c = polyfit(tx, ty, degree)
        if c is None:
            return None
        total += (ys[i] - polyval(c, xs[i])) ** 2
    return math.sqrt(total / len(xs))


def endpoints_from_samples(path: str) -> list[dict[str, Any]]:
    """One settled endpoint per trial, taken from the last good motor snapshot."""
    per_trial: dict[str, list[dict]] = {}
    for line in open(path):
        row = json.loads(line)
        tid = row.get("trial_id")
        if not tid or row.get("phase") not in ("move", "settle", "hold"):
            continue
        motor = row.get("body_motor_diagnostics")
        if not motor or not motor.get("ok"):
            continue
        per_trial.setdefault(tid, []).append(row)

    out: list[dict[str, Any]] = []
    for tid, rows in per_trial.items():
        last = rows[-1]
        dyn = last["body_motor_diagnostics"]["dynamic"]
        goal = pulses_to_deg(dyn["goal_position_pulses"])
        present = pulses_to_deg(dyn["present_position_pulses"])
        first = rows[0]
        start = pulses_to_deg(
            first["body_motor_diagnostics"]["dynamic"]["present_position_pulses"]
        )
        travel = goal - start
        if abs(travel) < 1e-9:
            continue
        out.append({
            "trial_id": tid,
            "branch": "pos" if travel > 0 else "neg",
            "goal_deg": goal,
            "present_deg": present,
            "loss_deg": goal - present,
            "travel_deg": travel,
            "in_position": dyn["in_position"],
            "pwm": dyn["present_pwm_raw"],
        })
    return out
