# Source from a Bash script. This environment is local to the simulation.
mfja_yaskawa_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
source /opt/ros/jazzy/setup.bash

mfja_deps_root="$mfja_yaskawa_root/.yaskawa/deps/root"
mfja_ros_prefix="$mfja_deps_root/opt/ros/jazzy"
if [[ -d "$mfja_ros_prefix" ]]; then
  mfja_python_version="$(python3 -c 'import sys; print(f"{sys.version_info.major}.{sys.version_info.minor}")')"
  export AMENT_PREFIX_PATH="$mfja_ros_prefix${AMENT_PREFIX_PATH:+:$AMENT_PREFIX_PATH}"
  export CMAKE_PREFIX_PATH="$mfja_ros_prefix:$mfja_deps_root/usr${CMAKE_PREFIX_PATH:+:$CMAKE_PREFIX_PATH}"
  mfja_multiarch="$(gcc -dumpmachine)"
  export LIBRARY_PATH="$mfja_deps_root/usr/lib/$mfja_multiarch${LIBRARY_PATH:+:$LIBRARY_PATH}"
  export LD_LIBRARY_PATH="$mfja_ros_prefix/lib:$mfja_ros_prefix/lib/$mfja_multiarch:$mfja_deps_root/usr/lib/$mfja_multiarch:$mfja_deps_root/usr/lib/llvm-18/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
  export PYTHONPATH="$mfja_ros_prefix/lib/python$mfja_python_version/site-packages:$mfja_ros_prefix/local/lib/python$mfja_python_version/dist-packages:$mfja_deps_root/usr/lib/python3/dist-packages${PYTHONPATH:+:$PYTHONPATH}"
  export GZ_SIM_SYSTEM_PLUGIN_PATH="$mfja_ros_prefix/lib${GZ_SIM_SYSTEM_PLUGIN_PATH:+:$GZ_SIM_SYSTEM_PLUGIN_PATH}"
fi

if [[ ! -f "$mfja_yaskawa_root/install/local_setup.bash" ]]; then
  printf 'Construire d’abord les paquets natifs MFJA avec colcon. Voir le README du dépôt.\n' >&2
  return 1
fi
source "$mfja_yaskawa_root/install/local_setup.bash"
export PYTHONPATH="$mfja_yaskawa_root/yaskawa${PYTHONPATH:+:$PYTHONPATH}"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-73}"
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export ROS_STATIC_PEERS=''
export GZ_IP=127.0.0.1
export GZ_PARTITION="mfja_estelle_${ROS_DOMAIN_ID}"
export ROS_LOG_DIR="$mfja_yaskawa_root/.yaskawa/log/ros"
