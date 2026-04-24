#!/usr/bin/env bash
set -e

SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
BUILD_DIR="$SCRIPT_DIR/build"

mkdir -p "$BUILD_DIR"
cd "$BUILD_DIR"

cmake ..
make -j"$(nproc)"

# Forward arguments to synthesis executable
# Expected argument order:
#   1. maximize/minimize      - policy direction
#   2. pessimistic/optimistic - aggregation type
#   3. modelFile              - path to .txt or .csv model file
#   4. iterationNum (opt)     - max iterations (default: -1 = auto)
#   5. epsilon (opt)          - convergence threshold (default: 1e-4)
#   6. randomSeed (opt)       - random seed for random cluster generation (default: 0)
# Example: ./run.sh maximize optimistic ../problems/example.txt 1000 1e-5
"$BUILD_DIR/synthesis" "$@"
