#!/usr/bin/env bash
set -euo pipefail

# run the reusable numerical and planning checks without ROS or vehicle connections
SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd -- "$SCRIPT_DIR/.." && pwd)"
cd "$REPO_ROOT"
./scripts/test_workbench.sh -DUAM_REQUIRE_ALGORITHMS=ON
"${UAM_TEST_PYTHON:-python3}" tests/test_experiment_runner.py

# compile the actual adapter boundary checks without ROS or aircraft connections
cmake -S tests -B build/runtime
cmake --build build/runtime
ctest --test-dir build/runtime --output-on-failure
