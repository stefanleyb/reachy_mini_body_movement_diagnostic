"""Pure helpers for composing the target-shim systemd drop-in so it works
*alongside* the robot's existing corrected-daemon overlay
(``frame_pose_sync.conf``), which also assigns ``PYTHONPATH``.

systemd applies drop-ins in **lexicographic filename order** and keeps the last
``Environment=`` assignment for a given variable. So the target shim's drop-in
must:

* be named so it sorts **after** ``frame_pose_sync.conf`` (``zz-*`` does);
* set ``PYTHONPATH`` to ``<shim dir>:<the effective value it is overriding>`` so
  the corrected overlay's directory is preserved, not dropped.

``manage.sh`` shells out to this module; the tests exercise it directly.
"""

from __future__ import annotations

import sys

# Sorts after "frame_pose_sync.conf" (and any "NN-*.conf") — systemd then keeps
# THIS PYTHONPATH assignment, and we compose the prior value into it.
DROPIN_BASENAME = "zz-movement-diagnostic-targets.conf"


def sorts_after(name_a: str, name_b: str) -> bool:
    """True when systemd applies ``name_a`` after ``name_b`` (so a wins)."""
    return name_a > name_b


def compose_pythonpath(effective_prev: str, shim_dir: str) -> str:
    """``<shim_dir>:<effective_prev without dups/empties>``."""
    parts = [shim_dir]
    for p in (effective_prev or "").split(":"):
        if p and p not in parts:
            parts.append(p)
    return ":".join(parts)


def effective_after_last_wins(dropins: list[tuple[str, str]]) -> str:
    """Given ``[(filename, PYTHONPATH value)]`` for every drop-in that assigns
    PYTHONPATH, return the value systemd keeps (last by filename order)."""
    if not dropins:
        return ""
    return sorted(dropins, key=lambda kv: kv[0])[-1][1]


def verify_effective(effective_after: str, shim_dir: str,
                     fps_dir: str | None) -> tuple[bool, list[str]]:
    """Both the shim dir and (if present) the corrected-overlay dir must survive
    in the resolved PYTHONPATH."""
    parts = [p for p in (effective_after or "").split(":") if p]
    missing = []
    if shim_dir not in parts:
        missing.append(shim_dir)
    if fps_dir and fps_dir not in parts:
        missing.append(fps_dir)
    return (not missing), missing


# tiny CLI so manage.sh can call it without embedding python
def _main(argv: list[str]) -> int:
    if not argv:
        print("usage: dropin_plan.py <name|compose|verify> ...", file=sys.stderr)
        return 2
    cmd = argv[0]
    if cmd == "name":
        print(DROPIN_BASENAME)
        return 0
    if cmd == "compose":  # compose <effective_prev> <shim_dir>
        print(compose_pythonpath(argv[1], argv[2]))
        return 0
    if cmd == "verify":   # verify <effective_after> <shim_dir> [<fps_dir>]
        ok, missing = verify_effective(argv[1], argv[2],
                                       argv[3] if len(argv) > 3 else None)
        if ok:
            print("ok")
            return 0
        print("missing:" + ",".join(missing), file=sys.stderr)
        return 1
    print(f"unknown: {cmd}", file=sys.stderr)
    return 2


if __name__ == "__main__":
    raise SystemExit(_main(sys.argv[1:]))
