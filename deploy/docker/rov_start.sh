#!/bin/bash
# The start of our ROS 2 extension (deploy/docker/Dockerfile.rov): rov_bringup in the background, then the base
# image's own /start.sh (nginx + the ttyd web terminal), which keeps the container alive.
#
# Settings: environment variables, set in the extension's permissions (robot/bluerov2/blueos/extensions/uw_rov.json)
#   UW_AUTOSTART   1 = launch rov_bringup at start (default 1)
#   UW_VEHICLE     topic namespace (default rov1)
#   UW_FCU_URL     MAVROS -> ArduSub (default tcp://127.0.0.1:5777, BlueOS's internal TCP server)
#   UW_FOXGLOVE    1 = foxglove_bridge on UW_FOXGLOVE_PORT (default 1, 8765)
#   UW_RECORD      1 = record the "light" profile into /root/persistent_ws/bags (default 0)
#   ROS_DOMAIN_ID  (default 73)
# The bringup log: /root/persistent_ws/logs/bringup.log (on the host: /usr/blueos/extensions/ros2/logs/).
# The JSON relay of the HIL (/usr/local/bin/uw_json_relay.py) is NOT started here: `uw hil pi up` starts it, so a
# vehicle never has one listening on 127.0.0.1:9002.
# no `set -u`: ROS's setup.bash reads unset variables
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-73}"
if [ "${UW_AUTOSTART:-1}" = 1 ]; then
    mkdir -p /root/persistent_ws/logs
    (
        source /opt/ros/jazzy/setup.bash
        source /root/uw_ws/install/setup.bash
        tf() { [ "$1" = 1 ] && echo true || echo false; }
        exec ros2 launch rov_bringup bringup.launch.py vehicle:="${UW_VEHICLE:-rov1}" \
            fcu_url:="${UW_FCU_URL:-tcp://127.0.0.1:5777}" foxglove:="$(tf "${UW_FOXGLOVE:-1}")" \
            foxglove_port:="${UW_FOXGLOVE_PORT:-8765}" record:="$(tf "${UW_RECORD:-0}")"
    ) >> /root/persistent_ws/logs/bringup.log 2>&1 &
fi
exec /start.sh "$@"
