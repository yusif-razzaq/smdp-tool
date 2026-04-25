# SMDP Tool

A C++ tool for synthesis and model checking on set-valued Markov decision processes (SMDPs).

## What This Repository Contains

- `synthesis.cpp`: loads a model, computes a policy, and reports per-state lower/upper bounds.
- `smdp/`: core SMDP data structures and value-iteration implementation.
- `problems/`: input format docs and example model files.
- `run.sh`: convenience script to configure/build and run `synthesis`.
- `results/`: JSON outputs from successful runs.

## Build

Requirements:

- CMake >= 3.10
- C++11 compiler

Build manually:

```bash
mkdir -p build
cd build
cmake ..
make -j"$(nproc)"
```

Or use:

```bash
./run.sh ...args...
```

## Run Synthesis

```bash
./run.sh maximize optimistic ../problems/example.txt
```

Arguments:

1. policy direction: `maximize` or `minimize`
2. policy type: `pessimistic` or `optimistic`
3. model path: `.txt` or `.csv`
4. optional iteration limit (default `-1`)
5. optional epsilon (default `1e-4`)

Example with all options:

```bash
./run.sh maximize optimistic ../problems/example1.csv 100 0.001
```

## Run Model Checking

After building, run directly from `build/`:

```bash
./build/modelChecking maximize optimistic ../problems/example.txt
```

## Output

Console output includes one line per state:

- chosen action
- lower bound value
- upper bound value

A result JSON file is also written to `results/` with:

- setup metadata
- timing and memory stats
- per-state synthesized/action/bound values

## Input Formats

See `problems/README.txt` for the full and current TXT/CSV model definitions.
