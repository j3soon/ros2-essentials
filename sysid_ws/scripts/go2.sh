#!/usr/bin/env bash
set -eo pipefail

usage() {
    echo "Usage: $0 {probe|hal} INTERFACE | {record|collect} INTERFACE RUN_DIR" >&2
    exit 2
}

case "${1:-}" in
    probe|hal) [[ $# == 2 ]] || usage ;;
    record|collect) [[ $# == 3 && -n "$3" ]] || usage ;;
    *) usage ;;
esac

interface=$2
if [[ ! "$interface" =~ ^[a-zA-Z0-9_.-]+$ || "$interface" == lo ]] ||
    ! ip -4 -o addr show dev "$interface" scope global | grep -E ' inet 192\.168\.123\.[0-9]+/24 ' >/dev/null; then
    echo "Configure the dedicated Go2 Ethernet interface with an address on 192.168.123.0/24." >&2
    exit 1
fi

workspace=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
source /opt/ros/humble/setup.bash
source /home/user/sysid-hal/install/local_setup.bash

export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp ROS_LOCALHOST_ONLY=0 ROS_DOMAIN_ID=0
export CYCLONEDDS_URI="<CycloneDDS><Domain><General><Interfaces><NetworkInterface name=\"$interface\" /></Interfaces></General></Domain></CycloneDDS>"

case "$1" in
    probe)
        exec timeout 15s ros2 topic echo --once --qos-reliability best_effort \
            /lowstate unitree_go/msg/LowState
        ;;
    record)
        mkdir -p -- "$3"
        exec ros2 bag record --output "$3/bag" \
            /lowstate /lowcmd /utlidar/lidar_state /blind_state_legged /control_signal_legged
        ;;
    hal|collect)
        if [[ ! -t 0 ]]; then
            echo "Run $1 from an interactive terminal at the Go2 test stand." >&2
            exit 1
        fi
        read -r -p "Confirm the Go2 is secured, the test area is clear and the stop procedure is ready. Type GO2 to proceed: " answer
        [[ "$answer" == GO2 ]] || exit 1
        if [[ "$1" == hal ]]; then
            exec /home/user/sysid-hal/install/go2_hal/bin/go2_hal
        fi

        collector="$workspace/vendor/sim2real-robot-identification/run_collection_quadruped_ros2.py"
        if [[ ! -f "$collector" ]]; then
            echo "Collector source is missing: $collector" >&2
            exit 1
        fi
        mkdir -p -- "$3"
        cd -- "$3"
        export SIM2REAL_ROBOT_IDENTIFICATION_SOURCED=1
        exec /home/user/sysid-collector/bin/python "$collector" \
            --ros-args -r /blind_state:=/blind_state_legged
        ;;
esac
