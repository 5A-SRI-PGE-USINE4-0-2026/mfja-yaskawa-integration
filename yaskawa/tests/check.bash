#!/usr/bin/env bash
set -eo pipefail
mfja_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
mfja_mode="${1:-}"
mfja_arm="${2:-hc10}"
case "$mfja_mode:$mfja_arm" in
  mock:hc10|mock:hc10dt|isole:hc10|isole:hc10dt|isole:deux|salle315:hc10|salle315:hc10dt|salle315:deux|pick-place:hc10|pick-place:deux|pick-gripper:hc10|pick-gripper:deux|pick-shuttle:hc10|pick-shuttle:deux) ;;
  *) printf 'Usage: %s {mock|isole|salle315|pick-gripper|pick-place|pick-shuttle} {hc10|hc10dt|deux} [cycles]\n' "$0" >&2; exit 2 ;;
esac
case "$mfja_arm" in
  hc10) mfja_sides=(right) ;;
  hc10dt) mfja_sides=(left) ;;
  deux) mfja_sides=(right left) ;;
esac
mfja_launch=("$mfja_mode" "$mfja_arm" --headless)
mfja_check=(python "$mfja_root/yaskawa/tests/verify_motoros2.py" "${mfja_sides[@]}")
mfja_timeout=230s
case "$mfja_mode" in
  isole) mfja_check+=(--world empty) ;;
  salle315) mfja_check+=(--world room_315_only) ;;
  pick-gripper)
    mfja_launch=(salle315 "$mfja_arm" --headless pick_place:=true)
    mfja_check=(pick-place --gripper-only)
    mfja_timeout=120s ;;
  pick-place)
    mfja_launch=(salle315 "$mfja_arm" --headless pick_place:=true)
    mfja_check=(pick-place --cycles "${3:-2}")
    mfja_timeout=500s ;;
  pick-shuttle)
    mfja_launch=(salle315 "$mfja_arm" --headless shuttle_place:=true)
    mfja_check=(pick-place --shuttle)
    mfja_timeout=420s ;;
esac
mkdir -p "$mfja_root/.yaskawa/log"
mfja_logs="$(mktemp -d "$mfja_root/.yaskawa/log/check-$mfja_mode-$mfja_arm.XXXXXX")"
printf 'Traces dans %s\n' "$mfja_logs"
setsid "$mfja_root/lancer_yaskawa_motoros2.sh" "${mfja_launch[@]}" \
  > "$mfja_logs/launch.log" 2>&1 &
mfja_pid=$!
mfja_cleanup() {
  for mfja_signal in INT TERM KILL; do
    if ! kill -0 -- "-$mfja_pid" 2>/dev/null; then break; fi
    kill "-$mfja_signal" -- "-$mfja_pid" 2>/dev/null || true
    for mfja_attempt in {1..50}; do
      if ! kill -0 -- "-$mfja_pid" 2>/dev/null; then break; fi
      sleep 0.1
    done
  done
  wait "$mfja_pid" 2>/dev/null || true
}
trap mfja_cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
timeout --signal=INT --kill-after=25s "$mfja_timeout" "$mfja_root/lancer_yaskawa_motoros2.sh" "${mfja_check[@]}" \
  2>&1 | tee "$mfja_logs/result.jsonl"
