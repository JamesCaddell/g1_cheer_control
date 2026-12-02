# Source from ~/.bashrc on the Pi:   echo 'source ~/g1_cheer_ws/src/HW_Cheer/scripts/pi_env.sh' >> ~/.bashrc
# Pi 5, Ubuntu 24.04, ROS 2 Jazzy, wired to the G1 robot LAN on eth0 (192.168.123.0/24).
# The gesture controller runs on the G1 (192.168.123.164); both sides must use CycloneDDS + domain 0.

source /opt/ros/jazzy/setup.bash
[ -f "$HOME/g1_cheer_ws/install/setup.bash" ] && source "$HOME/g1_cheer_ws/install/setup.bash"

export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export ROS_DOMAIN_ID=0                       # Unitree DDS runs on domain 0
G1_IFACE=${G1_IFACE:-eth0}
export CYCLONEDDS_URI="<CycloneDDS><Domain><General><Interfaces><NetworkInterface name=\"${G1_IFACE}\" priority=\"default\" multicast=\"default\"/></Interfaces></General></Domain></CycloneDDS>"
