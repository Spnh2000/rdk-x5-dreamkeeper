#!/bin/bash
# Start the RViz view on the laptop (viz/view.launch.py).
#
# The laptop has several networks (Wi-Fi, the robot cable); ROS 2 found the
# board's topics but got no data until DDS was limited to the address on the
# board's network. LAPTOP_IP: the laptop's address there (default: the first one
# in 192.168.127.0/24, the RDK X5's default network).
#
#   viz/run_viz.sh                    # robot, markers, RViz
#   LAPTOP_IP=192.168.127.100 viz/run_viz.sh rviz:=false
set -euo pipefail
HERE=$(cd "$(dirname "$0")" && pwd)
IP=${LAPTOP_IP:-$(ip -4 -o addr | awk '{print $4}' | cut -d/ -f1 | grep '^192\.168\.127\.' | head -1)}
if [ -z "$IP" ]; then
    echo "no address in 192.168.127.0/24: set LAPTOP_IP to the laptop's address on the board's network" >&2
    exit 1
fi
PROFILE=$(mktemp --suffix=.xml)
trap 'rm -f "$PROFILE"' EXIT
cat > "$PROFILE" <<EOF
<?xml version="1.0" encoding="UTF-8" ?>
<profiles xmlns="http://www.eprosima.com/XMLSchemas/fastRTPS_Profiles">
  <transport_descriptors>
    <transport_descriptor>
      <transport_id>board_lan</transport_id>
      <type>UDPv4</type>
      <interfaceWhiteList><address>$IP</address></interfaceWhiteList>
    </transport_descriptor>
  </transport_descriptors>
  <participant profile_name="board_lan" is_default_profile="true">
    <rtps>
      <userTransports><transport_id>board_lan</transport_id></userTransports>
      <useBuiltinTransports>false</useBuiltinTransports>
    </rtps>
  </participant>
</profiles>
EOF
export FASTRTPS_DEFAULT_PROFILES_FILE=$PROFILE
# started from VS Code installed as a snap, GUI programs inherit the snap's GTK/GIO
# paths and RViz dies ("Settings schema ... does not contain a key named
# 'antialiasing'"): drop them
if [ -n "${SNAP:-}" ]; then
    unset GTK_PATH GTK_EXE_PREFIX GTK_IM_MODULE_FILE GIO_MODULE_DIR GSETTINGS_SCHEMA_DIR \
        GDK_PIXBUF_MODULE_FILE GDK_PIXBUF_MODULEDIR LOCPATH
    export XDG_DATA_DIRS=${XDG_DATA_DIRS_VSCODE_SNAP_ORIG:-/usr/local/share:/usr/share}
fi
set +u
source /opt/ros/humble/setup.bash
set -u
echo "ROS 2 on $IP only; starting the view"
ros2 launch "$HERE/view.launch.py" "$@"
