#!/usr/bin/env bash
# Sequential overnight SIMULATION chain (ROS 2 Jazzy + Clearpath Jackal 0.50 m/s):
#   1) 250-trial dynamic-obstacle suite (5 scenarios x 10 seeds x 5 arms)
#   2) sleep 15s for Docker teardown
#   3) 150-trial 50-world BARN sweep (50 worlds x 3 controllers)
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"
mkdir -p results
echo "SIMULATION overnight chain start $(date -Is)"
python3 -u runners/run_dynamic_jazzy.py
echo "SIMULATION dynamic suite finished rc=$? $(date -Is)"
sleep 15
python3 -u runners/run_barn_50world.py
echo "SIMULATION overnight chain complete $(date -Is)"
