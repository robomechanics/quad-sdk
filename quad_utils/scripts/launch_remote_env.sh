#!/bin/bash

# Resolve from the sourced script, independent of the account/workspace path.
quad_env_scripts=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
source "$quad_env_scripts/init_remote.sh"
