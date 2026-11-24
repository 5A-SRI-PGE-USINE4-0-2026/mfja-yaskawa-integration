#!/usr/bin/env bash
set -eo pipefail
mfja_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"

case "${1:-}" in
  ''|--help|-h)
    cat <<'EOF'
Simulation MotoROS2 MFJA
  ./lancer_yaskawa_motoros2.sh mock [hc10|hc10dt]
  ./lancer_yaskawa_motoros2.sh isole [hc10|hc10dt|deux] [--headless]
  ./lancer_yaskawa_motoros2.sh salle315 [hc10|hc10dt|deux] [--headless]
  ./lancer_yaskawa_motoros2.sh salle315 deux pick_place:=true
  ./lancer_yaskawa_motoros2.sh salle315 deux shuttle_place:=true
  ./lancer_yaskawa_motoros2.sh pick-place [--cycles N] [--config FICHIER] [--gripper-only|--shuttle]
  ./lancer_yaskawa_motoros2.sh moveit [side:=left|right] [scene:=room_315|empty|mock]
  ./lancer_yaskawa_motoros2.sh ros2 <commande>
  ./lancer_yaskawa_motoros2.sh python <script> [arguments]
EOF
    exit 0 ;;
esac

source "$mfja_root/yaskawa/env.bash"
mfja_overlay="$mfja_root/.yaskawa/install/local_setup.bash"
if [[ ! -f "$mfja_overlay" ]]; then
  printf 'Construire d’abord la pile avec yaskawa/build.bash.\n' >&2
  exit 1
fi
source "$mfja_overlay"

mfja_mode="$1"
shift
case "$mfja_mode" in
  ros2) exec ros2 "$@" ;;
  python) exec python3 "$@" ;;
  pick-place)
    exec 8>>"$mfja_root/.yaskawa/pick-place.lock"
    if ! flock -n 8; then
      printf 'Une séquence de pince est déjà en cours.\n' >&2
      exit 1
    fi
    exec python3 -m pick_place.cycle "$@" ;;
  moveit) exec ros2 launch "$mfja_root/yaskawa/moveit_motoros2.launch.py" "$@" ;;
  mock|isole|salle315) ;;
  *) printf 'Mode inconnu %s. Utiliser --help.\n' "$mfja_mode" >&2; exit 2 ;;
esac

mfja_robot=hc10
[[ "$mfja_mode" != salle315 ]] || mfja_robot=deux
if [[ "${1:-}" == hc10 || "${1:-}" == hc10dt || "${1:-}" == deux ]]; then
  mfja_robot="$1"
  shift
fi
case "$mfja_robot" in
  hc10) mfja_arms=right ;;
  hc10dt) mfja_arms=left ;;
  deux) mfja_arms=left,right ;;
esac
mfja_gui=true
if [[ "${1:-}" == --headless ]]; then
  mfja_gui=false
  shift
fi

mkdir -p "$mfja_root/audit"
exec 9>>"$mfja_root/audit/simulation.lock"
if ! flock -n 9; then
  printf 'Une simulation MFJA utilise déjà ce verrou.\n' >&2
  exit 1
fi
mkdir -p "$ROS_LOG_DIR"
case "$mfja_mode" in
  mock)
    if [[ "$mfja_robot" == deux ]]; then
      printf 'Le mode mock attend hc10 ou hc10dt.\n' >&2
      exit 2
    fi
    exec ros2 launch mfja_yaskawa_bringup yaskawa_mock.launch.py "robot_model:=$mfja_robot" "$@" ;;
  isole)
    exec ros2 launch mfja_yaskawa_gazebo yaskawa_gazebo.launch.py \
      "robots:=$mfja_arms" "gui:=$mfja_gui" "gz_partition:=$GZ_PARTITION" "$@" ;;
  salle315)
    exec ros2 launch "$mfja_root/yaskawa/room_315_motoros2.launch.py" \
      "arms:=$mfja_arms" "gui:=$mfja_gui" "gz_partition:=$GZ_PARTITION" "$@" ;;
esac
