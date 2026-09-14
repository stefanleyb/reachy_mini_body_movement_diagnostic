#!/usr/bin/env bash
#
# Reversible, systemd-managed install of the daemon target-chain re-exposure
# shim, for the movement-diagnostic session only.
#
# It does NOT change the daemon's ExecStart, working directory, user, or any
# other environment variable, and it PRESERVES the robot's existing
# corrected-daemon overlay (frame_pose_sync.conf). It only adds a drop-in that
# sets PYTHONPATH to "<shim dir>:<the value it overrides>", named so it sorts
# AFTER frame_pose_sync.conf (systemd keeps the last assignment), and it
# LIVE-VERIFIES after restart that BOTH the target fields and the corrected
# overlay are active — rolling back if not.
#
# Run on the daemon host (the robot's Raspberry Pi), as root.
#
#   sudo ./manage.sh install    [--unit reachy-mini-daemon.service] [--host 127.0.0.1]
#                               [--port 8000] [--daemon-python /venvs/mini_daemon/bin/python]
#        ./manage.sh status      [--unit ...] [--host ...] [--port ...]
#   sudo ./manage.sh uninstall  [--unit ...]
#
# Add --dry-run to print the steps (incl. the composed PYTHONPATH) without
# touching anything.

set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
UNIT="reachy-mini-daemon.service"
HOST="127.0.0.1"
PORT="8000"
DAEMON_PY="/venvs/mini_daemon/bin/python"
DRY_RUN=0
SYSTEMCTL="${SYSTEMCTL:-systemctl}"

ACTION="${1:-}"
shift || true
while [ $# -gt 0 ]; do
  case "$1" in
    --unit) UNIT="$2"; shift 2 ;;
    --host) HOST="$2"; shift 2 ;;
    --port) PORT="$2"; shift 2 ;;
    --daemon-python) DAEMON_PY="$2"; shift 2 ;;
    --dropin-dir) DROPIN_DIR_OVERRIDE="$2"; shift 2 ;;
    --install-dir) INSTALL_DIR_OVERRIDE="$2"; shift 2 ;;
    --dry-run) DRY_RUN=1; shift ;;
    *) echo "unknown arg: $1" >&2; exit 2 ;;
  esac
done

INSTALL_DIR="${INSTALL_DIR_OVERRIDE:-/opt/movement-diagnostic-instrument}"
DROPIN_DIR="${DROPIN_DIR_OVERRIDE:-/etc/systemd/system/${UNIT}.d}"
DROPIN_NAME="$(python3 "${HERE}/dropin_plan.py" name)"
DROPIN="${DROPIN_DIR}/${DROPIN_NAME}"
FPS_CONF="${DROPIN_DIR}/frame_pose_sync.conf"
STATE_FILE="${INSTALL_DIR}/.install_state"

say()  { printf '  %s\n' "$*"; }
die()  { printf '  ERROR: %s\n' "$*" >&2; exit 1; }
run()  { if [ "$DRY_RUN" = 1 ]; then printf '  [dry-run] %s\n' "$*"; else eval "$*"; fi; }

need_root() {
  # When every privileged path is redirected (--dropin-dir AND --install-dir),
  # nothing under /etc or /opt is touched, so root is not required. That only
  # happens in the sandboxed test harness; a real install writes to system dirs.
  if [ -n "${DROPIN_DIR_OVERRIDE:-}" ] && [ -n "${INSTALL_DIR_OVERRIDE:-}" ]; then
    return 0
  fi
  if [ "$(id -u)" != 0 ] && [ "$DRY_RUN" != 1 ]; then
    die "must run as root (use sudo)"
  fi
}

pick_daemon_python() {
  if [ -x "$DAEMON_PY" ]; then return 0; fi
  say "WARNING: daemon interpreter '$DAEMON_PY' not found — falling back to python3."
  say "         pass --daemon-python <path> to use the real daemon venv."
  DAEMON_PY="$(command -v python3)"
}

unit_exists() { $SYSTEMCTL cat "$UNIT" >/dev/null 2>&1; }

effective_pythonpath() {
  # what systemd resolves for the service now (base unit + all drop-ins,
  # last Environment=PYTHONPATH wins), empty if unset.
  $SYSTEMCTL show "$UNIT" -p Environment 2>/dev/null \
    | sed -n 's/^Environment=//p' \
    | tr ' ' '\n' \
    | sed -n 's/^PYTHONPATH=//p' \
    | tail -n1
}

fps_dir_from_conf() {
  [ -f "$FPS_CONF" ] || return 0
  sed -n 's/^Environment=PYTHONPATH=//p' "$FPS_CONF" | tr ':' '\n' \
    | grep -m1 'frame_pose_sync' || true
}

reachy_mini_file() {   # $1 = PYTHONPATH to use
  env PYTHONPATH="${1:-}" "$DAEMON_PY" - <<'PY' 2>/dev/null || true
import reachy_mini, sys
sys.stdout.write(getattr(reachy_mini, "__file__", "") or "")
PY
}

verify_live() {   # $1 = effective service PYTHONPATH   $2 = expected reachy_mini dir
  # Run with the DAEMON interpreter AND the service's effective PYTHONPATH, so
  # verify_overlay.py's own `import reachy_mini` resolves exactly as the running
  # daemon does — otherwise the "overlay not shadowed" check is meaningless.
  env PYTHONPATH="${1:-}" "$DAEMON_PY" "${HERE}/verify_overlay.py" \
    "$HOST" "$PORT" "${2:-}"
}

wait_daemon() {
  for _ in $(seq 1 45); do
    curl -sf -m 3 "http://${HOST}:${PORT}/api/daemon/status" >/dev/null 2>&1 && return 0
    sleep 2
  done
  return 1
}

do_status() {
  unit_exists || die "unit '$UNIT' not found"
  pick_daemon_python
  local fps; fps="$(fps_dir_from_conf)"
  say "unit               : $UNIT"
  say "daemon python      : $DAEMON_PY"
  say "frame_pose_sync    : $([ -f "$FPS_CONF" ] && echo "PRESENT ($fps)" || echo 'not installed')"
  say "target drop-in     : $([ -f "$DROPIN" ] && echo yes || echo no)  ($DROPIN)"
  say "install dir        : $([ -d "$INSTALL_DIR" ] && echo present || echo absent)"
  local eff; eff="$(effective_pythonpath || true)"
  say "effective PYTHONPATH: $eff"
  say "live check         :"
  verify_live "$eff" "$fps" | sed 's/^/    /' || say "    (verification FAILED or daemon unreachable)"
}

do_install() {
  need_root
  unit_exists || die "unit '$UNIT' not found — pass the right --unit"
  pick_daemon_python

  local prev fps
  prev="$(effective_pythonpath || true)"
  fps="$(fps_dir_from_conf)"
  say "existing effective PYTHONPATH : '${prev:-<unset>}'"
  say "corrected overlay (frame_pose_sync) : $([ -f "$FPS_CONF" ] && echo "PRESENT ($fps)" || echo 'not installed')"
  if [ -f "$FPS_CONF" ] && [ -z "$fps" ]; then
    die "frame_pose_sync.conf present but no frame_pose_sync PYTHONPATH found in it — refusing (cannot prove preservation)."
  fi

  # record reachy_mini's resolution BEFORE we touch anything, to prove the
  # overlay is not shadowed afterwards.
  local rm_before; rm_before="$(reachy_mini_file "$prev")"
  say "reachy_mini before : ${rm_before:-<unresolved>}"

  local composed
  composed="$(python3 "${HERE}/dropin_plan.py" compose "$prev" "$INSTALL_DIR")"
  say "composed PYTHONPATH: $composed"
  say "drop-in name       : $DROPIN_NAME  (sorts after frame_pose_sync.conf: $(python3 -c "import sys;sys.path.insert(0,'${HERE}');import dropin_plan as d;print(d.sorts_after('${DROPIN_NAME}','frame_pose_sync.conf'))"))"

  run "install -d -m 0755 '$INSTALL_DIR'"
  run "install -m 0644 '${HERE}/expose_targets.py' '${INSTALL_DIR}/expose_targets.py'"
  run "install -m 0644 '${HERE}/sitecustomize.py' '${INSTALL_DIR}/sitecustomize.py'"
  run "install -d -m 0755 '$DROPIN_DIR'"

  local content
  content="# Added by body_movement_diagnostic/instrument/manage.sh — reversible.
# Composes the target-chain shim into PYTHONPATH while PRESERVING the value it
# overrides (incl. the frame_pose_sync corrected-overlay dir).
# Remove with:  ./manage.sh uninstall --unit ${UNIT}
[Service]
Environment=PYTHONPATH=${composed}
"
  if [ "$DRY_RUN" = 1 ]; then
    say "[dry-run] would write $DROPIN:"; printf '%s\n' "$content" | sed 's/^/    | /'
    say "[dry-run] would daemon-reload + restart $UNIT, then verify_overlay.py"
    return 0
  fi
  printf '%s' "$content" > "$DROPIN"
  printf 'unit=%s\nfps_dir=%s\nprev_pythonpath=%s\nreachy_mini_before=%s\n' \
    "$UNIT" "$fps" "$prev" "$rm_before" > "$STATE_FILE"

  # warn about any OTHER drop-in that also assigns PYTHONPATH and sorts after us
  local f
  for f in "${DROPIN_DIR}"/*.conf; do
    [ -e "$f" ] || continue
    [ "$f" = "$DROPIN" ] && continue
    if grep -q '^Environment=PYTHONPATH=' "$f" 2>/dev/null \
       && [[ "$(basename "$f")" > "$DROPIN_NAME" ]]; then
      say "WARNING: '$f' also sets PYTHONPATH and sorts AFTER our drop-in — it would win."
    fi
  done

  $SYSTEMCTL daemon-reload
  $SYSTEMCTL restart "$UNIT"
  say "waiting for the daemon ..."
  wait_daemon || { rollback "daemon did not come back"; }

  local eff; eff="$(effective_pythonpath || true)"
  if ! python3 "${HERE}/dropin_plan.py" verify "$eff" "$INSTALL_DIR" "$fps" >/dev/null; then
    rollback "resolved PYTHONPATH '$eff' is missing the shim dir and/or the corrected overlay dir"
  fi

  say "live verification :"
  if ! verify_live "$eff" "$fps" | sed 's/^/    /'; then
    rollback "verify_overlay.py did not confirm BOTH target fields and the corrected overlay"
  fi

  local rm_after; rm_after="$(reachy_mini_file "$eff")"
  if [ -n "$rm_before" ] && [ "$rm_before" != "$rm_after" ]; then
    rollback "reachy_mini now resolves from '$rm_after' (was '$rm_before') — overlay shadowed"
  fi

  say "installed and verified. Run the movement diagnostic; 'uninstall' when finished."
}

rollback() {
  say "ROLLING BACK: $*"
  rm -f "$DROPIN"                       # our drop-in only; never frame_pose_sync.conf
  rm -rf "$INSTALL_DIR"
  $SYSTEMCTL daemon-reload || true
  $SYSTEMCTL restart "$UNIT" || true
  wait_daemon || say "  (daemon did not confirm healthy after rollback — check it)"
  die "install failed and was rolled back"
}

do_uninstall() {
  need_root
  pick_daemon_python
  local fps=""
  [ -f "$STATE_FILE" ] && fps="$(sed -n 's/^fps_dir=//p' "$STATE_FILE")"
  [ -n "$fps" ] || fps="$(fps_dir_from_conf)"

  run "rm -f '$DROPIN'"
  run "rm -rf '$INSTALL_DIR'"
  # NEVER touch frame_pose_sync.conf; only remove the dir if now empty
  run "rmdir --ignore-fail-on-non-empty '$DROPIN_DIR' 2>/dev/null || true"
  run "$SYSTEMCTL daemon-reload"
  run "$SYSTEMCTL restart '$UNIT'"
  [ "$DRY_RUN" = 1 ] && { say "[dry-run] done"; return 0; }
  wait_daemon || say "  (daemon did not confirm healthy — check it)"

  say "post-uninstall verification:"
  if "$DAEMON_PY" "${HERE}/check_targets.py" "$HOST" "$PORT" >/dev/null 2>&1; then
    say "  WARNING: target fields STILL exposed — another drop-in may set the shim."
  else
    say "  target chain no longer exposed."
  fi
  if [ -f "$FPS_CONF" ]; then
    local rm_now; rm_now="$(reachy_mini_file "$(effective_pythonpath)")"
    case "$rm_now" in
      "${fps}"/*) say "  corrected overlay (frame_pose_sync) still active ($rm_now)." ;;
      *)          say "  corrected overlay (frame_pose_sync) still installed at $FPS_CONF"
                  say "  (reachy_mini now: ${rm_now:-<unresolved>})." ;;
    esac
  fi
}

case "$ACTION" in
  install)   do_install ;;
  status)    do_status ;;
  uninstall) do_uninstall ;;
  *) echo "usage: $0 <install|status|uninstall> [--unit N] [--host H] [--port P] [--daemon-python P] [--dry-run]" >&2; exit 2 ;;
esac
