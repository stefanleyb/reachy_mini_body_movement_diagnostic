"""Bounded trial matrix for the body-movement convergence diagnostic.

Pure data: no daemon, no robot. Generates the full repeated matrix from
``../../../coordination/archive/face_following_full_history.md`` *Body-movement convergence diagnostic — implementation
plan*:

* **central block** — ordinary central travel ``0 -> +-28/30/32 deg``, every
  variant run by ``A_GOTO``, ``B_STEP`` and ``B_STREAM``;
* **direction block** — the same ``+-45 deg`` endpoint approached from below
  (starts ``+-13/15/17``) and from above (starts ``+-47/49/50``), each pair run
  by ``A_GOTO`` and ``B_STEP``;
* **correction block** — Run-8-sized closing corrections ``+-43->46`` (3 deg),
  ``+-44->48`` (4 deg), ``+-45->50`` (5 deg), each pair run by ``A_GOTO`` and
  ``B_STEP``.

Every family is mirrored on the positive and negative side and is **never**
pooled left/right before inspection. Each family has exactly three matched
occurrences (the three predetermined variants). Within one occurrence the
identical (start, target) pair is exercised by every method assigned to that
family, in a counterbalanced order:

* central: the method order rotates ``A,B_STEP,B_STREAM`` / ``B_STEP,B_STREAM,A``
  / ``B_STREAM,A,B_STEP`` across the three variants (same rotation on both
  sides);
* two-method families: alternate ``A``-first / ``B_STEP``-first per occurrence,
  and reverse that alternation on the mirrored (negative) side.

Every command in the legacy matrix stays within +-50 deg. The separate
``build_end_range_blocks`` capability profile does not alter this matrix.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Any

METHODS = ("A_GOTO", "B_STEP", "B_STREAM")

BLOCKS = ("central", "direction", "correction")

BLOCK_TITLE = {
    "central": "Block 1 / 3 — ordinary central travel (0 -> +-28/30/32 deg)",
    "direction": "Block 2 / 3 — +-45 deg endpoint approached from below and above",
    "correction": "Block 3 / 3 — Run-8-sized closing corrections near the edge",
}

# Hard ceiling on any commanded target magnitude (deg). The plan forbids a
# +-70..80 deg phase; this is a generation-time assertion, not a runtime clamp.
MAX_COMMAND_DEG = 50.0


@dataclass(frozen=True)
class Trial:
    """One measured movement: one method driving one (start -> target) pair."""

    trial_id: str
    block: str
    family_key: str          # groups occurrences for per-cell range/median
    family_label: str        # human description of the cell
    direction: str           # "pos" | "neg"
    method: str              # A_GOTO | B_STEP | B_STREAM
    start_deg: float         # intended start (reached by a labelled setup move)
    target_deg: float        # intended final commanded target
    size_deg: float          # |target - start|
    occurrence: int          # 1..3 within the family
    pair_id: str             # identical (start,target) shared across methods
    order_in_pair: int       # 1-based counterbalanced position within the pair
    n_methods_in_pair: int
    n_repeats: int = 1       # consecutive identical retriggers, no reset between
    command_target_deg: float | None = None  # actuator command when calibrating
    duration_s: float | None = None  # per-trial A_GOTO duration; None = run default

    @property
    def start_rad(self) -> float:
        return math.radians(self.start_deg)

    @property
    def target_rad(self) -> float:
        return math.radians(self.target_deg)

    @property
    def command_deg(self) -> float:
        return self.target_deg if self.command_target_deg is None else self.command_target_deg

    @property
    def command_rad(self) -> float:
        return math.radians(self.command_deg)

    def as_dict(self) -> dict[str, Any]:
        d = {
            "trial_id": self.trial_id,
            "block": self.block,
            "family_key": self.family_key,
            "family_label": self.family_label,
            "direction": self.direction,
            "method": self.method,
            "start_deg": self.start_deg,
            "target_deg": self.target_deg,
            "size_deg": self.size_deg,
            "occurrence": self.occurrence,
            "pair_id": self.pair_id,
            "order_in_pair": self.order_in_pair,
            "n_methods_in_pair": self.n_methods_in_pair,
            "n_repeats": self.n_repeats,
            "command_target_deg": self.command_target_deg,
            "duration_s": self.duration_s,
        }
        return d


@dataclass
class Pair:
    """An occurrence: one (start, target) run by an ordered list of methods."""

    pair_id: str
    block: str
    direction: str
    start_deg: float
    target_deg: float
    occurrence: int
    trials: list[Trial] = field(default_factory=list)


@dataclass
class Block:
    name: str
    title: str
    pairs: list[Pair] = field(default_factory=list)

    @property
    def trials(self) -> list[Trial]:
        return [t for p in self.pairs for t in p.trials]


# --------------------------------------------------------------------------
# central block
# --------------------------------------------------------------------------

_CENTRAL_VARIANTS = (28.0, 30.0, 32.0)
_CENTRAL_ORDERS = {
    28.0: ("A_GOTO", "B_STEP", "B_STREAM"),
    30.0: ("B_STEP", "B_STREAM", "A_GOTO"),
    32.0: ("B_STREAM", "A_GOTO", "B_STEP"),
}


def _central_block() -> Block:
    blk = Block("central", BLOCK_TITLE["central"])
    for direction, sign in (("pos", 1.0), ("neg", -1.0)):
        for occ, v in enumerate(_CENTRAL_VARIANTS, start=1):
            start, target = 0.0, sign * v
            pid = f"C_{direction}_{int(v)}"
            pair = Pair(pid, "central", direction, start, target, occ)
            order = _CENTRAL_ORDERS[v]
            for k, method in enumerate(order, start=1):
                pair.trials.append(
                    Trial(
                        trial_id=f"{pid}_{method}",
                        block="central",
                        family_key=f"central|{direction}|{method}",
                        family_label=(
                            f"central travel 0 -> {direction} "
                            f"({method})"
                        ),
                        direction=direction,
                        method=method,
                        start_deg=start,
                        target_deg=target,
                        size_deg=abs(target - start),
                        occurrence=occ,
                        pair_id=pid,
                        order_in_pair=k,
                        n_methods_in_pair=len(order),
                    )
                )
            blk.pairs.append(pair)
    return blk


# --------------------------------------------------------------------------
# direction / backlash block
# --------------------------------------------------------------------------

_APPROACH = {
    "from_below": (13.0, 15.0, 17.0),
    "from_above": (47.0, 49.0, 50.0),
}
_DIR_TARGET_MAG = 45.0


def _two_method_order(occ: int, direction: str) -> tuple[str, ...]:
    """Alternate A-first / B_STEP-first per occurrence; reverse on the neg side."""
    base = ("A_GOTO", "B_STEP") if occ % 2 == 1 else ("B_STEP", "A_GOTO")
    return base if direction == "pos" else tuple(reversed(base))


def _direction_block() -> Block:
    blk = Block("direction", BLOCK_TITLE["direction"])
    for direction, sign in (("pos", 1.0), ("neg", -1.0)):
        for approach, starts in _APPROACH.items():
            for occ, s in enumerate(starts, start=1):
                start = sign * s
                target = sign * _DIR_TARGET_MAG
                pid = f"D_{direction}_{approach}_{int(s)}"
                pair = Pair(pid, "direction", direction, start, target, occ)
                order = _two_method_order(occ, direction)
                for k, method in enumerate(order, start=1):
                    pair.trials.append(
                        Trial(
                            trial_id=f"{pid}_{method}",
                            block="direction",
                            family_key=f"approach|{direction}|{approach}|{method}",
                            family_label=(
                                f"+-45 {direction} {approach.replace('_', ' ')} "
                                f"({method})"
                            ),
                            direction=direction,
                            method=method,
                            start_deg=start,
                            target_deg=target,
                            size_deg=abs(target - start),
                            occurrence=occ,
                            pair_id=pid,
                            order_in_pair=k,
                            n_methods_in_pair=len(order),
                        )
                    )
                blk.pairs.append(pair)
    return blk


# --------------------------------------------------------------------------
# small-correction block
# --------------------------------------------------------------------------

_CORRECTIONS = ((43.0, 46.0), (44.0, 48.0), (45.0, 50.0))


def _correction_block() -> Block:
    blk = Block("correction", BLOCK_TITLE["correction"])
    for direction, sign in (("pos", 1.0), ("neg", -1.0)):
        for occ, (s, t) in enumerate(_CORRECTIONS, start=1):
            start = sign * s
            target = sign * t
            pid = f"S_{direction}_{int(s)}_{int(t)}"
            pair = Pair(pid, "correction", direction, start, target, occ)
            order = _two_method_order(occ, direction)
            for k, method in enumerate(order, start=1):
                pair.trials.append(
                    Trial(
                        trial_id=f"{pid}_{method}",
                        block="correction",
                        family_key=f"correction|{direction}|{method}",
                        family_label=(
                            f"closing correction {direction} "
                            f"({method})"
                        ),
                        direction=direction,
                        method=method,
                        start_deg=start,
                        target_deg=target,
                        size_deg=abs(target - start),
                        occurrence=occ,
                        pair_id=pid,
                        order_in_pair=k,
                        n_methods_in_pair=len(order),
                    )
                )
            blk.pairs.append(pair)
    return blk


# --------------------------------------------------------------------------
# assembly
# --------------------------------------------------------------------------

def build_blocks() -> list[Block]:
    blocks = [_central_block(), _direction_block(), _correction_block()]
    _assert_matrix_ok(blocks)
    return blocks


def build_matrix() -> list[Trial]:
    return [t for b in build_blocks() for t in b.trials]


def build_end_range_blocks() -> list[Block]:
    """Small, separate capability profile for the measured body end range.

    Each target is approached from the measured near-zero setup position with
    one slow A-style goto. Two repetitions per side make a one-off result
    visible without turning this focused check into another large matrix.
    """
    blocks: list[Block] = []
    for index, magnitude in enumerate((70.0, 80.0, 90.0), start=1):
        # 90 deg gets 4 consecutive retriggers to the SAME target per side
        # (no return-to-zero goto between them) instead of the usual single
        # attempt, to test whether reissuing the identical goto after the
        # timed window closes gets measurably closer. 70/80 are unchanged.
        n_repeats = 4 if magnitude == 90.0 else 1
        retrig_note = (
            f", each with {n_repeats} consecutive retriggers (no reset "
            "between)" if n_repeats > 1 else ""
        )
        block = Block(
            f"end_range_{int(magnitude)}",
            f"End range {index} / 3 — 0 -> +- {magnitude:.0f} deg, two "
            f"repetitions{retrig_note}",
        )
        # Reverse the side order on repetition two. Each increasing magnitude
        # is a separate block so live execution pauses before advancing.
        order = (
            (1, "pos", magnitude), (1, "neg", -magnitude),
            (2, "neg", -magnitude), (2, "pos", magnitude),
        )
        for occurrence, direction, target in order:
            pair_id = f"E_{direction}_{int(magnitude)}_r{occurrence}"
            label = f"end range 0 -> {direction} {magnitude:.0f} deg (A_GOTO)"
            if n_repeats > 1:
                label += f", {n_repeats}x retrigger"
            trial = Trial(
                trial_id=f"{pair_id}_A_GOTO",
                block=block.name,
                family_key=f"end_range|{direction}|{int(magnitude)}|A_GOTO",
                family_label=label,
                direction=direction,
                method="A_GOTO",
                start_deg=0.0,
                target_deg=target,
                size_deg=magnitude,
                occurrence=occurrence,
                pair_id=pair_id,
                order_in_pair=1,
                n_methods_in_pair=1,
                n_repeats=n_repeats,
            )
            block.pairs.append(
                Pair(pair_id, block.name, direction, 0.0, target, occurrence, [trial])
            )
        blocks.append(block)
    return blocks


def build_end_range_matrix() -> list[Trial]:
    return [t for b in build_end_range_blocks() for t in b.trials]


def build_calibration_blocks() -> list[Block]:
    """Centred slow sweep at every 10 degrees from +-10 through +-100."""
    blocks: list[Block] = []
    for magnitude in range(10, 101, 10):
        block = Block(
            f"calibration_{magnitude}",
            f"Calibration curve — centred moves to +- {magnitude} deg",
        )
        # Alternate the first side to avoid always measuring one direction first.
        directions = (("pos", magnitude), ("neg", -magnitude))
        if (magnitude // 10) % 2 == 0:
            directions = tuple(reversed(directions))
        for direction, target in directions:
            pair_id = f"CAL_{direction}_{magnitude}"
            trial = Trial(
                trial_id=f"{pair_id}_A_GOTO",
                block=block.name,
                family_key=f"calibration|{direction}|{magnitude}|A_GOTO",
                family_label=f"calibration 0 -> {target:+d} deg",
                direction=direction,
                method="A_GOTO",
                start_deg=0.0,
                target_deg=float(target),
                size_deg=float(magnitude),
                occurrence=1,
                pair_id=pair_id,
                order_in_pair=1,
                n_methods_in_pair=1,
            )
            block.pairs.append(
                Pair(pair_id, block.name, direction, 0.0, float(target), 1, [trial])
            )
        blocks.append(block)
    return blocks


def build_calibration_matrix() -> list[Trial]:
    return [t for b in build_calibration_blocks() for t in b.trials]


# --------------------------------------------------------------------------
# calibrated A-goto command-response profile
# --------------------------------------------------------------------------

COMMAND_RESPONSE_SPEED_DPS = (10.0, 20.0, 30.0)


def _command_response_trial(
    *, block: str, factor: str, occurrence: int, start: float, target: float,
    speed_dps: float,
) -> Trial:
    travel = target - start
    direction = "pos" if travel > 0 else "neg"
    distance = abs(travel)
    speed_tag = str(int(speed_dps))
    start_tag = f"p{abs(int(start))}" if start >= 0 else f"n{abs(int(start))}"
    target_tag = f"p{abs(int(target))}" if target >= 0 else f"n{abs(int(target))}"
    pair_id = f"CR_{factor}_{start_tag}_{target_tag}_{speed_tag}dps"
    level = {
        "distance": f"{int(distance)}deg",
        "velocity": f"{speed_tag}dps",
        "origin": start_tag,
    }[factor]
    return Trial(
        trial_id=f"{pair_id}_A_GOTO",
        block=block,
        family_key=f"command_response|{factor}|{level}|{direction}|A_GOTO",
        family_label=(
            f"command response {start:+.0f}° → {target:+.0f}° at "
            f"{speed_dps:.0f}°/s"
        ),
        direction=direction,
        method="A_GOTO",
        start_deg=start,
        target_deg=target,
        size_deg=distance,
        occurrence=occurrence,
        pair_id=pair_id,
        order_in_pair=1,
        n_methods_in_pair=1,
        duration_s=distance / speed_dps,
    )


def build_command_response_blocks() -> list[Block]:
    """One-factor-at-a-time A-goto profile under the active calibration.

    * distance: fixed 0° origin and 20°/s, mirrored 10/30/60° travel;
    * velocity: fixed 0° origin and 30° travel, mirrored 10/20/30°/s;
    * origin: fixed 20° travel and 20°/s, in both directions from
      -40°, 0° and +40°.

    The repeated 0→±30° at 20°/s cell deliberately appears in the first
    two blocks: it is a small cross-block repeat that exposes sequence or warm-up
    drift without expanding the profile into a full factorial matrix.
    """
    specs: list[tuple[str, str, list[tuple[float, float, float]]]] = [
        (
            "command_response_distance",
            "Command response 1 / 3 — distance at fixed origin and velocity",
            [(0.0, sign * distance, 20.0)
             for distance in (10.0, 30.0, 60.0) for sign in (1.0, -1.0)],
        ),
        (
            "command_response_velocity",
            "Command response 2 / 3 — velocity at fixed origin and distance",
            [(0.0, sign * 30.0, speed)
             for speed in COMMAND_RESPONSE_SPEED_DPS for sign in (-1.0, 1.0)],
        ),
        (
            "command_response_origin",
            "Command response 3 / 3 — origin at fixed distance and velocity",
            [(origin, origin + sign * 20.0, 20.0)
             for origin in (-40.0, 0.0, 40.0) for sign in (1.0, -1.0)],
        ),
    ]

    blocks: list[Block] = []
    for block_name, title, cells in specs:
        block = Block(block_name, title)
        factor = block_name.removeprefix("command_response_")
        for occurrence, (start, target, speed) in enumerate(cells, start=1):
            trial = _command_response_trial(
                block=block_name,
                factor=factor,
                occurrence=occurrence,
                start=start,
                target=target,
                speed_dps=speed,
            )
            block.pairs.append(Pair(
                trial.pair_id, block_name, trial.direction, start, target,
                occurrence, [trial],
            ))
        blocks.append(block)

    trials = [t for b in blocks for t in b.trials]
    assert len(trials) == 18
    assert all(t.method == "A_GOTO" for t in trials)
    assert all(abs(t.start_deg) <= 40.0 and abs(t.target_deg) <= 60.0 for t in trials)
    assert all(t.duration_s is not None and t.duration_s > 0.0 for t in trials)
    return blocks


def build_command_response_matrix() -> list[Trial]:
    return [t for b in build_command_response_blocks() for t in b.trials]


# --------------------------------------------------------------------------
# speed / step-size profile — separate small battery, not part of end_range
# --------------------------------------------------------------------------
#
# Question this answers: is the daemon->motor tracking gap (see
# ../../../coordination/archive/face_following_full_history.md) roughly constant per commanded degree ("y = a*x + b"),
# and does it depend on how fast the command moves (deg/s), independent of
# whether the same total travel is issued as one big goto or many small ones?
#
# +-90 deg only. Per side: 2 speeds (fast/slow, expressed as seconds-per-
# commanded-degree so total nominal time matches across styles) x 2 styles
# (one single 90 deg goto, or nine consecutive 10 deg gotos back-to-back with
# no return to zero in between) = 4 conditions/side, 8 total. Every command
# still carries the canonical upright head pose bundled with body yaw (same
# safety invariant as every other trial in this file), and stays inside the
# existing +-95 deg abort ceiling.

SPEED_PROFILE_FAST_S_PER_DEG = 0.05   # 90 deg in 4.5 s -- matches end_range's pace
SPEED_PROFILE_SLOW_S_PER_DEG = 0.15   # 90 deg in 13.5 s -- 3x slower, same distance
SPEED_PROFILE_STEP_DEG = 10.0         # "stepped" style: 9 x 10 deg = 90 deg


@dataclass(frozen=True)
class SpeedTrial:
    """One speed/step-size condition: 0 -> +-90 deg, one speed, one style."""

    trial_id: str
    direction: str            # "pos" | "neg"
    speed_label: str          # "fast" | "slow"
    style: str                # "single" | "stepped"
    target_deg: float         # +90.0 or -90.0
    seconds_per_deg: float    # duration model; same avg deg/s across styles
    step_deg: float = SPEED_PROFILE_STEP_DEG

    @property
    def n_legs(self) -> int:
        return 1 if self.style == "single" else int(round(abs(self.target_deg) / self.step_deg))

    def leg_targets(self) -> list[float]:
        if self.style == "single":
            return [self.target_deg]
        sign = 1.0 if self.direction == "pos" else -1.0
        return [sign * self.step_deg * i for i in range(1, self.n_legs + 1)]

    def leg_duration_s(self) -> float:
        if self.style == "single":
            return self.seconds_per_deg * abs(self.target_deg)
        return self.seconds_per_deg * self.step_deg


def build_speed_profile_blocks() -> list[SpeedTrial]:
    """The 8-condition battery: 2 sides x 2 speeds x 2 styles."""
    trials: list[SpeedTrial] = []
    for direction, target in (("pos", 90.0), ("neg", -90.0)):
        for speed_label, spd in (
            ("fast", SPEED_PROFILE_FAST_S_PER_DEG),
            ("slow", SPEED_PROFILE_SLOW_S_PER_DEG),
        ):
            for style in ("single", "stepped"):
                trials.append(SpeedTrial(
                    trial_id=f"SPD_{direction}_{speed_label}_{style}",
                    direction=direction, speed_label=speed_label, style=style,
                    target_deg=target, seconds_per_deg=spd,
                ))
    return trials


def _assert_matrix_ok(blocks: list[Block]) -> None:
    trials = [t for b in blocks for t in b.trials]
    for t in trials:
        assert abs(t.target_deg) <= MAX_COMMAND_DEG + 1e-9, (
            f"{t.trial_id}: target {t.target_deg} exceeds +-{MAX_COMMAND_DEG}"
        )
        assert abs(t.start_deg) <= MAX_COMMAND_DEG + 1e-9, (
            f"{t.trial_id}: start {t.start_deg} exceeds +-{MAX_COMMAND_DEG}"
        )
        assert t.method in METHODS

    # every family has >= 3 matched occurrences
    fams: dict[str, set[int]] = {}
    for t in trials:
        fams.setdefault(t.family_key, set()).add(t.occurrence)
    for key, occs in fams.items():
        assert len(occs) >= 3, f"family {key} has only {len(occs)} occurrences"

    # every family is mirrored pos/neg
    mirror: dict[str, set[str]] = {}
    for t in trials:
        stem = t.family_key.replace("|pos|", "|*|").replace("|neg|", "|*|")
        mirror.setdefault(stem, set()).add(t.direction)
    for stem, dirs in mirror.items():
        assert dirs == {"pos", "neg"}, f"family {stem} not mirrored: {dirs}"

    # within one pair every method starts from the identical intended (start,target)
    pairs: dict[str, list[Trial]] = {}
    for t in trials:
        pairs.setdefault(t.pair_id, []).append(t)
    for pid, ts in pairs.items():
        starts = {round(x.start_deg, 6) for x in ts}
        targets = {round(x.target_deg, 6) for x in ts}
        assert len(starts) == 1 and len(targets) == 1, (
            f"pair {pid} not a single start/target: {starts} {targets}"
        )
        order = [x.order_in_pair for x in sorted(ts, key=lambda z: z.order_in_pair)]
        assert order == list(range(1, len(ts) + 1)), f"pair {pid} order gaps: {order}"


# --------------------------------------------------------------------------
# presentation helpers
# --------------------------------------------------------------------------

def block_preview(block: Block) -> list[str]:
    """Lines describing every move in a block, for the operator confirmation."""
    lines = [block.title, ""]
    for p in block.pairs:
        methods = " -> ".join(t.method for t in p.trials)
        lines.append(
            f"  {p.pair_id}: body {p.start_deg:+.0f} deg -> {p.target_deg:+.0f} deg"
            f"   [{methods}]"
        )
    n = len(block.trials)
    lines.append("")
    lines.append(f"  {len(block.pairs)} start/target pairs, {n} measured moves.")
    return lines


def matrix_summary(blocks: list[Block] | None = None) -> dict[str, Any]:
    blocks = build_blocks() if blocks is None else blocks
    out: dict[str, Any] = {"blocks": [], "n_trials": 0, "n_pairs": 0}
    for b in blocks:
        out["blocks"].append(
            {
                "name": b.name,
                "title": b.title,
                "n_pairs": len(b.pairs),
                "n_trials": len(b.trials),
                "pairs": [
                    {
                        "pair_id": p.pair_id,
                        "direction": p.direction,
                        "start_deg": p.start_deg,
                        "target_deg": p.target_deg,
                        "occurrence": p.occurrence,
                        "method_order": [t.method for t in p.trials],
                    }
                    for p in b.pairs
                ],
            }
        )
        out["n_trials"] += len(b.trials)
        out["n_pairs"] += len(b.pairs)
    return out


# --------------------------------------------------------------------------
# hysteresis / calibration-fit profile — run with the calibration layer OFF
# --------------------------------------------------------------------------
#
# Run 2026-09-13 (command-response) established, at the motor:
#
# * the command chain is exact — motor Goal tracks the post-IK target to under
#   one encoder count, and Present tracks the daemon's measured yaw to one count,
#   so every degree of endpoint error is the servo failing to reach its own goal;
# * that loss is signed against the direction of travel in 18 of 18 trials
#   (Coulomb friction under the P-only servo: position_i_gain = 0);
# * its magnitude follows the FINAL POSITION (r = +0.88), not the travel
#   distance (r = +0.50) and not the commanded speed (r = +0.02);
# * a single-valued law therefore cannot cancel it: at +-20 deg the two approach
#   directions differ by 1.93 and 2.99 deg under one identical calibration value.
#
# This profile measures both branches directly. Run it with the
# ``body-yaw-calibration`` layer DISABLED so logical == raw and each sample is
# one transform, not a composition with the law being replaced.

HYSTERESIS_TARGETS_DEG = tuple(range(-80, 81, 10))
HYSTERESIS_APPROACH_DEG = 20.0
HYSTERESIS_SPEED_DPS = 20.0          # velocity is irrelevant: r = +0.02
HYSTERESIS_SWEEPS = 3                # 3 repeats beat the 0.35-0.79 deg stiction floor

# The outer band. The app's reachable range is +-160 deg, which is a SOFTWARE
# convention in two places (``max_body_yaw`` in ``inverse_kinematics_safe`` and
# ``RAW_LIMIT_DEG`` in the calibration layer), not a measured mechanical stop:
# the motor's own position limits are 0..4095 pulses, a full turn. Because the
# loss follows position (r = +0.88) rather than travel, a law fitted only to
# +-80 deg cannot be extrapolated outward -- on the +-65 deg data a degree-1 and
# a degree-2 fit disagree by 18 deg at +160 deg and do not even agree on sign.
# This band closes that gap; run it only after reviewing the inner-band result,
# and watch PWM / current / temperature, since the position-dependent loss is
# consistent with a cable restoring torque that grows with excursion.
HYSTERESIS_OUTER_TARGETS_DEG = tuple(
    d for m in range(90, 161, 10) for d in (-m, m)
)


def _hysteresis_blocks(
    targets: tuple[int, ...],
    *,
    name: str,
    title: str,
    max_excursion_deg: float,
) -> list[Block]:
    """Shared builder: every target from both branches where both are reachable.

    At the extreme of the range only one branch physically exists (reaching
    +160 deg can only be approached from below), which is also the only branch
    that can occur in service. Those targets contribute one trial, not two.
    """
    blocks: list[Block] = []
    ordered = sorted(targets)
    for sweep in range(1, HYSTERESIS_SWEEPS + 1):
        block = Block(
            f"{name}_sweep_{sweep}",
            f"{title} — sweep {sweep} / {HYSTERESIS_SWEEPS}",
        )
        for index, target in enumerate(ordered):
            approaches = [("below", -1.0), ("above", +1.0)]
            if (index + sweep) % 2 == 0:
                approaches.reverse()
            for approach, sign in approaches:
                # Prefer the standard approach distance; near the end of the
                # range fall back to a shorter one rather than dropping the
                # branch, and drop it only when no approach fits -- which is
                # the honest case at the very limit, where that branch cannot
                # occur in service either.
                start = None
                for magnitude in (HYSTERESIS_APPROACH_DEG,
                                  HYSTERESIS_APPROACH_DEG / 2.0):
                    candidate = float(target) + sign * magnitude
                    if abs(candidate) <= max_excursion_deg:
                        start = candidate
                        break
                if start is None:
                    continue
                travel = float(target) - start
                direction = "pos" if travel > 0 else "neg"
                tag = (f"p{abs(int(target))}" if target >= 0
                       else f"n{abs(int(target))}")
                pair_id = f"HY_s{sweep}_{tag}_{approach}"
                trial = Trial(
                    trial_id=f"{pair_id}_A_GOTO",
                    block=block.name,
                    family_key=f"hysteresis|{tag}|{approach}|A_GOTO",
                    family_label=(f"hysteresis {start:+.0f}° → {target:+.0f}° "
                                  f"(from {approach})"),
                    direction=direction,
                    method="A_GOTO",
                    start_deg=start,
                    target_deg=float(target),
                    size_deg=abs(travel),
                    occurrence=sweep,
                    pair_id=pair_id,
                    order_in_pair=1,
                    n_methods_in_pair=1,
                    duration_s=abs(travel) / HYSTERESIS_SPEED_DPS,
                )
                block.pairs.append(Pair(
                    pair_id, block.name, direction, start, float(target),
                    sweep, [trial],
                ))
        blocks.append(block)

    trials = [t for b in blocks for t in b.trials]
    assert all(t.method == "A_GOTO" for t in trials)
    assert all(abs(t.start_deg) <= max_excursion_deg for t in trials)
    assert all(t.duration_s is not None and t.duration_s > 0.0 for t in trials)
    return blocks


def build_hysteresis_outer_blocks() -> list[Block]:
    """The +-90..160 deg band, to be combined with the inner-band capture."""
    return _hysteresis_blocks(
        HYSTERESIS_OUTER_TARGETS_DEG,
        name="hysteresis_outer",
        title="Hysteresis outer band — every target from below and from above",
        max_excursion_deg=160.0,
    )


def build_hysteresis_outer_matrix() -> list[Trial]:
    return [t for b in build_hysteresis_outer_blocks() for t in b.trials]


def build_hysteresis_blocks() -> list[Block]:
    """Each target approached from below and from above, three times.

    One block per sweep rather than per target: the three sweeps are then
    independent repeats of the whole range, which both averages the stiction
    scatter and exposes drift or warm-up across the session.
    """
    blocks: list[Block] = []
    for sweep in range(1, HYSTERESIS_SWEEPS + 1):
        block = Block(
            f"hysteresis_sweep_{sweep}",
            f"Hysteresis sweep {sweep} / {HYSTERESIS_SWEEPS} — "
            f"every target from below and from above",
        )
        for index, target in enumerate(HYSTERESIS_TARGETS_DEG):
            approaches = [("below", -HYSTERESIS_APPROACH_DEG),
                          ("above", +HYSTERESIS_APPROACH_DEG)]
            # Alternate which branch is measured first so a systematic
            # first-move effect cannot land on one branch only.
            if (index + sweep) % 2 == 0:
                approaches.reverse()
            for approach, offset in approaches:
                start = float(target) + offset
                travel = float(target) - start
                direction = "pos" if travel > 0 else "neg"
                tag = (f"p{abs(int(target))}" if target >= 0
                       else f"n{abs(int(target))}")
                pair_id = f"HY_s{sweep}_{tag}_{approach}"
                trial = Trial(
                    trial_id=f"{pair_id}_A_GOTO",
                    block=block.name,
                    family_key=f"hysteresis|{tag}|{approach}|A_GOTO",
                    family_label=(f"hysteresis {start:+.0f}° → {target:+.0f}° "
                                  f"(from {approach})"),
                    direction=direction,
                    method="A_GOTO",
                    start_deg=start,
                    target_deg=float(target),
                    size_deg=abs(travel),
                    occurrence=sweep,
                    pair_id=pair_id,
                    order_in_pair=1,
                    n_methods_in_pair=1,
                    duration_s=abs(travel) / HYSTERESIS_SPEED_DPS,
                )
                block.pairs.append(Pair(
                    pair_id, block.name, direction, start, float(target),
                    sweep, [trial],
                ))
        blocks.append(block)

    trials = [t for b in blocks for t in b.trials]
    assert len(trials) == len(HYSTERESIS_TARGETS_DEG) * 2 * HYSTERESIS_SWEEPS
    assert all(t.method == "A_GOTO" for t in trials)
    assert all(abs(t.start_deg) <= 100.0 for t in trials)
    assert all(abs(t.target_deg) <= 80.0 for t in trials)
    assert all(t.duration_s is not None and t.duration_s > 0.0 for t in trials)
    return blocks


def build_hysteresis_matrix() -> list[Trial]:
    return [t for b in build_hysteresis_blocks() for t in b.trials]


# --------------------------------------------------------------------------
# blind-spot profile — the dimensions the hysteresis fit did NOT cover
# --------------------------------------------------------------------------
#
# The 2026-09-13 hysteresis capture produced a 4-parameter law
#
#     loss(P, d) = a + b*P + sign(travel) * (c + e*|P|)
#
# with a 0.21 deg median residual, but it was trained on a narrow slice:
# positions +-80 deg only, essentially ONE travel distance (~20 deg), ONE speed
# (20 deg/s) and one method (A_GOTO), with no move smaller than 9 deg. The app
# meanwhile commands |target| up to 111 deg and makes 3-5 deg corrections.
#
# Three assumptions are therefore untested, and each would break the law in a
# different way:
#
# A. **Travel distance.** The law says the loss depends on the final position
#    and the direction only. Every fitting sample had the same travel, so a
#    distance term would have been silently absorbed into the constant.
# B. **Micro-moves.** Below the friction band (2*(c + e*|P|), i.e. ~1.5 deg at
#    centre rising to ~4.3 deg at +-80) a commanded move may not break stiction
#    at all. That is the suspected ping-pong mechanism, and it is entirely
#    unmeasured: nothing smaller than 9 deg was ever commanded.
# C. **Speed at large excursion.** Velocity looked irrelevant (r = +0.02), but
#    that came from six points at one target magnitude near centre, where the
#    spring is weakest. It has never been tested where the spring is strong.
#
# Run this AFTER --hysteresis-outer-profile, which closes the range gap.

BLINDSPOT_SWEEPS = 2
BLINDSPOT_DISTANCE_TARGETS = (40.0, -40.0, 120.0, -120.0)
BLINDSPOT_DISTANCES_DEG = (3.0, 10.0, 40.0)
BLINDSPOT_MICRO_POSITIONS = (0.0, 60.0, -60.0, 120.0, -120.0)
BLINDSPOT_MICRO_SIZES_DEG = (1.0, 2.0)
BLINDSPOT_MICRO_SPEED_DPS = 2.0      # deliberate, not fast: the question is whether
                                     # the move breaks stiction at all, so hold the
                                     # speed constant and let duration follow size
BLINDSPOT_SPEED_TARGETS = (70.0, -70.0, 140.0, -140.0)
BLINDSPOT_SPEEDS_DPS = (10.0, 40.0)
BLINDSPOT_SPEED_TRAVEL_DEG = 20.0
BLINDSPOT_MAX_EXCURSION_DEG = 160.0
BLINDSPOT_MIN_DURATION_S = 0.15    # low enough that the distance block stays at a
                                   # constant 20 deg/s: a floor would turn its 3 deg
                                   # cell into a speed change and confound the factor


def _blindspot_trial(
    *, block: str, factor: str, level: str, start: float, target: float,
    duration_s: float, sweep: int,
) -> Trial:
    travel = target - start
    direction = "pos" if travel > 0 else "neg"
    approach = "below" if travel > 0 else "above"
    tag = f"p{abs(int(round(target)))}" if target >= 0 else f"n{abs(int(round(target)))}"
    pair_id = f"BS_{factor}_{tag}_{level}_{approach}_s{sweep}"
    return Trial(
        trial_id=f"{pair_id}_A_GOTO",
        block=block,
        family_key=f"blindspot|{factor}|{tag}|{level}|{approach}|A_GOTO",
        family_label=(f"{factor} {start:+.0f}° → {target:+.0f}° ({level}, from {approach})"),
        direction=direction,
        method="A_GOTO",
        start_deg=start,
        target_deg=target,
        size_deg=abs(travel),
        occurrence=sweep,
        pair_id=pair_id,
        order_in_pair=1,
        n_methods_in_pair=1,
        duration_s=max(duration_s, BLINDSPOT_MIN_DURATION_S),
    )


def build_blindspot_blocks() -> list[Block]:
    """Distance-independence, micro-moves and speed-at-excursion, mirrored."""
    blocks: list[Block] = []
    for sweep in range(1, BLINDSPOT_SWEEPS + 1):
        specs: list[tuple[str, str, str, list[tuple[float, float, float, str]]]] = []

        # A. travel distance at a fixed target: does the loss depend on it?
        cells_a: list[tuple[float, float, float, str]] = []
        for target in BLINDSPOT_DISTANCE_TARGETS:
            for distance in BLINDSPOT_DISTANCES_DEG:
                for sign in (-1.0, +1.0):        # from below / from above
                    start = target + sign * distance
                    if abs(start) > BLINDSPOT_MAX_EXCURSION_DEG:
                        continue
                    cells_a.append((start, target, distance / 20.0, f"{int(distance)}deg"))
        specs.append(("blindspot_distance",
                      "Blind spot 1 / 3 — travel distance at a fixed target",
                      "distance", cells_a))

        # B. micro-moves: below the friction band, does the body move at all?
        cells_b: list[tuple[float, float, float, str]] = []
        for position in BLINDSPOT_MICRO_POSITIONS:
            for size in BLINDSPOT_MICRO_SIZES_DEG:
                for sign in (+1.0, -1.0):
                    target = position + sign * size
                    if abs(target) > BLINDSPOT_MAX_EXCURSION_DEG:
                        continue
                    cells_b.append((position, target,
                                    size / BLINDSPOT_MICRO_SPEED_DPS, f"{size:g}deg"))
        specs.append(("blindspot_micro",
                      "Blind spot 2 / 3 — micro-moves inside the friction band",
                      "micro", cells_b))

        # C. speed where the restoring spring is strong.
        cells_c: list[tuple[float, float, float, str]] = []
        for target in BLINDSPOT_SPEED_TARGETS:
            for speed in BLINDSPOT_SPEEDS_DPS:
                for sign in (-1.0, +1.0):
                    start = target + sign * BLINDSPOT_SPEED_TRAVEL_DEG
                    if abs(start) > BLINDSPOT_MAX_EXCURSION_DEG:
                        continue
                    cells_c.append((start, target, BLINDSPOT_SPEED_TRAVEL_DEG / speed,
                                    f"{int(speed)}dps"))
        specs.append(("blindspot_speed",
                      "Blind spot 3 / 3 — speed where the spring is strong",
                      "speed", cells_c))

        for block_name, title, factor, cells in specs:
            block = Block(f"{block_name}_sweep_{sweep}",
                          f"{title} — sweep {sweep} / {BLINDSPOT_SWEEPS}")
            for start, target, duration, level in cells:
                trial = _blindspot_trial(
                    block=block.name, factor=factor, level=level,
                    start=start, target=target, duration_s=duration, sweep=sweep,
                )
                block.pairs.append(Pair(trial.pair_id, block.name, trial.direction,
                                        start, target, sweep, [trial]))
            blocks.append(block)

    trials = [t for b in blocks for t in b.trials]
    assert all(t.method == "A_GOTO" for t in trials)
    assert all(abs(t.start_deg) <= BLINDSPOT_MAX_EXCURSION_DEG for t in trials)
    assert all(abs(t.target_deg) <= BLINDSPOT_MAX_EXCURSION_DEG for t in trials)
    assert all(t.duration_s is not None and t.duration_s >= BLINDSPOT_MIN_DURATION_S
               for t in trials)
    assert all(t.size_deg > 0.0 for t in trials)
    return blocks


def build_blindspot_matrix() -> list[Trial]:
    return [t for b in build_blindspot_blocks() for t in b.trials]
