# ros_env.sh  -  every VS Code task loads this first (see tasks.json).  Edit freely.
#
# It does what your Ubuntu terminal does when you open it: load ROS 2 Humble and this workspace.
# The tasks also start an interactive bash, so everything you export in ~/.bashrc is loaded too.
# Put extra settings for all tasks at the bottom, for example:   export OGRE_RTT_MODE=Copy

_ws="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

if [ ! -f /opt/ros/humble/setup.bash ]; then
  echo "ERROR: /opt/ros/humble/setup.bash was not found - is ROS 2 Humble installed in this Ubuntu?"
  return 1 2>/dev/null || exit 1
fi
source /opt/ros/humble/setup.bash

if [ -f "$_ws/install/setup.bash" ]; then
  source "$_ws/install/setup.bash"
  _state="built"
else
  _state="NOT built yet - run the task 'Build workspace' first"
fi

# ---- your own settings for every task go below this line ----


echo "[ROS 2 ${ROS_DISTRO:-?} | workspace $_ws ($_state) | display ${DISPLAY:-none}]"
if [ -z "${DISPLAY:-}${WAYLAND_DISPLAY:-}" ]; then
  echo "WARNING: no display found, so Gazebo and RViz cannot open a window (they need WSLg: run 'wsl --update' in Windows, then restart Ubuntu)."
fi
unset _ws _state
