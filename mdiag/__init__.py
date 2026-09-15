"""Body-movement convergence diagnostic — support package.

A separate, single-purpose measurement tool for the Reachy Mini body-following
workstream. It compares the two body-motion paths the app actually uses
(``A_GOTO`` = Zone-A 1.5 s min-jerk body-only ``goto``; ``B_STEP`` = Zone-B
one-shot absolute ``set_target``) plus a deterministic ``B_STREAM`` moving-target
stress case, at identical endpoints, and records the full requested -> daemon ->
post-IK -> measured target chain at 50 Hz.

It is **not** body-following version 0.10: it never runs the handoff controller,
has no face inputs, and changes no PID / calibration / limits / daemon code.
See ``../../../coordination/archive/face_following_full_history.md`` *Body-movement convergence diagnostic — implementation
plan* for the authoritative brief.
"""
