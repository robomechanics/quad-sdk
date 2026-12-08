#!/bin/bash
quad_env_scripts=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
quad_env_repo=$(cd "$quad_env_scripts/../.." && pwd)
quad_env_workspace=$(cd "$quad_env_repo/../.." && pwd)
# Prefer the build produced by scripts/build_conga.sh in this checkout.
# QUAD_SDK_SETUP explicitly selects a different workspace/overlay.
if [[ -n "${QUAD_SDK_SETUP:-}" ]]; then
    quad_env_setup="$QUAD_SDK_SETUP"
else
    if [[ -f /.dockerenv ]]; then
        quad_env_profile=conga-container
    else
        quad_env_profile=conga-host
    fi
    quad_env_setup=""
    for quad_env_candidate in \
        "$quad_env_repo/install/$quad_env_profile/setup.bash" \
        "$quad_env_repo/install/conga/setup.bash" \
        "$quad_env_workspace/install/setup.bash"; do
        if [[ -f "$quad_env_candidate" ]]; then
            quad_env_setup="$quad_env_candidate"
            break
        fi
    done
fi
if [[ ! -f "$quad_env_setup" ]]; then
    echo "No Quad-SDK overlay found; build first or set QUAD_SDK_SETUP to an existing setup.bash." >&2
    return 1
fi
source "$quad_env_setup" || return

# Find the robot's own IP on the Unitree MCU subnet (192.168.123.0/24).
# The MCU is at 192.168.123.161; we just need an address on the same subnet.
ROBOT_MCU_IP=$(ip -4 -o addr show | awk '$4 ~ /^192\.168\.123\./ {split($4, a, "/"); print a[1]; exit}')
# The Unitree SDK ChannelFactory::Init() needs the interface NAME (e.g. enP8p1s0),
# not the IP. Detect it on the same subnet so it survives dongle/interface renames.
ROBOT_MCU_IFACE=$(ip -4 -o addr show | awk '$4 ~ /^192\.168\.123\./ {print $2; exit}')
if [[ -z "$ROBOT_MCU_IP" ]]; then
    echo "WARNING: No interface has an IP on 192.168.123.0/24 (MCU network)."
    echo "         The Unitree MCU will be unreachable. Check that the built-in"
    echo "         ethernet is up and has an address on that subnet."
else
    echo "Robot MCU-side IP detected: $ROBOT_MCU_IP (interface $ROBOT_MCU_IFACE)"
fi

# Find the robot's own IP on the ROS2 comms subnet (192.168.8.0/24).
# The remote computer lives at 192.168.8.103.
ROBOT_ROS_IP=$(ip -4 -o addr show | awk '$4 ~ /^192\.168\.8\./ {split($4, a, "/"); print a[1]; exit}')
if [[ -z "$ROBOT_ROS_IP" ]]; then
    echo "WARNING: No interface has an IP on 192.168.8.0/24 (ROS2 comms network)."
    echo "         The remote computer at 192.168.8.103 will be unreachable."
    echo "         Check that the USB-Ethernet dongle is plugged in."
else
    echo "Robot ROS2-side IP detected: $ROBOT_ROS_IP"
fi

export ROBOT_MCU_IP
export ROBOT_MCU_IFACE
export ROBOT_ROS_IP

echo "Setting ROS_DOMAIN_ID to 42 and RMW_IMPLEMENTATION to rmw_cyclonedds_cpp"
export ROS_DOMAIN_ID=42
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI="${CYCLONEDDS_URI:-file://$quad_env_scripts/cyclone_dds_robot.xml}"
