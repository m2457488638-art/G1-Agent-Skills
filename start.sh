#!/bin/bash
set -eu
cd "$(dirname "$0")"
export PROJECT_ROOT="${PROJECT_ROOT:-$HOME/unitree_sim_isaaclab}"
exec "${ISAAC_PYTHON:-$HOME/anaconda3/envs/unitree_sim_env/bin/python}" -u scripts/service.py "$@"
