#!/bin/bash
# usage: run_zenoh.sh [IP[:PORT] ...]
# Starts the local zenoh router and connects it to the routers of the given machines (port 7447 unless given),
# so that car_to_car_sync can subscribe to their ROS domains through it. Machines that are not up yet are
# retried every few seconds.
# Platoon: vehicle i gives the base station and vehicles 1..i-1, the base station gives nothing.
source /opt/ros/humble/setup.bash
source $HOME/ws/install/setup.bash
endpoints=""
for host in "$@"; do
    [[ $host == *:* ]] || host="$host:7447"
    endpoints+="\"tcp/$host\","
done
if [ -n "$endpoints" ]; then
    export ZENOH_CONFIG_OVERRIDE="connect/endpoints=[${endpoints%,}]"
    echo "zenoh router connects to: ${endpoints%,}"
fi
ros2 run rmw_zenoh_cpp rmw_zenohd
