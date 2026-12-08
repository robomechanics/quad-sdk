#!/bin/bash

echo "Syncing clock with remote computer"
sudo iw dev wlan0 set power_save off

# Start chronyd if not already running (systemctl not available in container)
if ! chronyc tracking &>/dev/null; then
    echo "Starting chronyd..."
    sudo chronyd
    sleep 2
fi
sudo chronyc -a makestep

echo "Checking chrony status"
chronyc tracking || true
chronyc sources || true


# Resolve from the sourced script, independent of the account/workspace path.
quad_env_scripts=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
source "$quad_env_scripts/init_robot.sh"
