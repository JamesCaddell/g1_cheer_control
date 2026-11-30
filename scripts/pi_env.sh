# Source from ~/.bashrc on the Pi:   echo 'source ~/g1_cheer_ws/src/HW_Cheer/scripts/pi_env.sh' >> ~/.bashrc
# Pi 5, Ubuntu 24.04, ROS 2 Jazzy, wired straight to the G1 on eth0 (192.168.123.0/24).

source /opt/ros/jazzy/setup.bash
[ -f "$HOME/g1_cheer_ws/install/setup.bash" ] && source "$HOME/g1_cheer_ws/install/setup.bash"

export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export ROS_DOMAIN_ID=0                       # Unitree DDS runs on domain 0
G1_IFACE=${G1_IFACE:-eth0}
export CYCLONEDDS_URI="<CycloneDDS><Domain><General><Interfaces><NetworkInterface name=\"${G1_IFACE}\" priority=\"default\" multicast=\"default\"/></Interfaces></General></Domain></CycloneDDS>"

# Folder holding wave.csv, wings.csv, ... (session launch reads this as the default)
export G1_GESTURE_DIR=${G1_GESTURE_DIR:-$HOME/g1_cheer_ws/src/g1_gestures/gestures}
