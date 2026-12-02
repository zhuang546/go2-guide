# Source this file from the Ubuntu terminal. No robot commands are sent.
if [[ ! -f /opt/ros/humble/setup.bash || ! -f "${HOME}/unitree_ros2/cyclonedds_ws/install/setup.bash" ]]; then
  printf '%s\n' 'ROS 2 Humble / Unitree messages are not installed yet. Run setup_ros2_humble.sh first.' >&2
  return 1
fi
source /opt/ros/humble/setup.bash
source "${HOME}/unitree_ros2/cyclonedds_ws/install/setup.bash"
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export ROS_LOCALHOST_ONLY=0
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"
if [[ -n "${GO2_NETWORK_INTERFACE:-}" ]]; then
  if [[ ! "$GO2_NETWORK_INTERFACE" =~ ^[A-Za-z0-9_.:-]+$ ]] || ! ip link show dev "$GO2_NETWORK_INTERFACE" >/dev/null 2>&1; then
    printf '%s\n' 'GO2_NETWORK_INTERFACE does not match an Ubuntu network interface.' >&2
    return 1
  fi
  export CYCLONEDDS_URI="<CycloneDDS><Domain><General><Interfaces><NetworkInterface name=\"${GO2_NETWORK_INTERFACE}\" priority=\"default\" multicast=\"default\"/></Interfaces></General></Domain></CycloneDDS>"
fi
printf '%s\n' 'ROS 2 Humble + Unitree environment loaded. No motion command has been sent.'
