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

export ROS_DOMAIN_ID=42
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI="${CYCLONEDDS_URI:-file://$quad_env_scripts/cyclone_dds_remote.xml}"
