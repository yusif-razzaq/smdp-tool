Problem definition files for the BMDP synthesis tool.

Preferred format: YAML
----------------------------------------
Create `problems/<name>.yaml` with:
- `num_actions`: number of actions per state
- `terminal_states`: list of terminal state indices (optional)
- `labels`: proposition labels (optional, needed for model checking formulas)
- `steps_min`: lower-bound transition matrix
- `steps_max`: upper-bound transition matrix

Matrix layout (same as MATLAB in `main.m`):
- Rows are state-action pairs
- Columns are successor states
- Row index mapping:
    row = state * num_actions + action

Example YAML:
    num_actions: 2
    terminal_states: [2, 3]
    labels:
      init: [1, 0, 0, 0]
      R2:   [0, 0, 1, 0]
      R3:   [0, 0, 0, 1]
    steps_min:
      - [0.0, 0.05, 0.0, 0.0]
      - [0.0, 0.05, 0.0, 0.0]
      - [0.0, 0.12, 0.15, 0.57]
      - [0.0, 0.0, 0.5, 0.44]
      - [0.0, 0.0, 1.0, 0.0]
      - [0.98, 0.0, 0.0, 0.0]
      - [0.0, 0.0, 0.0, 1.0]
      - [0.0, 0.0, 0.0, 1.0]
    steps_max:
      - [0.05, 1.0, 0.0, 0.0]
      - [0.05, 1.0, 0.0, 0.0]
      - [0.0, 0.23, 0.2, 0.62]
      - [0.0, 0.0, 0.56, 0.5]
      - [0.0, 0.0, 1.0, 0.0]
      - [1.0, 0.0, 0.05, 0.0]
      - [0.0, 0.0, 0.0, 1.0]
      - [0.0, 0.0, 0.0, 1.0]

Legacy format: TXT
----------------------------------------
`problems/<name>.txt` is still supported:
- First line:  number_of_states
- Second line: number_of_actions
- Third line:  number_of_terminal_states
- Next lines: terminal states (one per line)
- Remaining lines:
    current_state  action  successor_state  p_min  p_max

Run:
    python run_bmdp.py --problem <name> --policy maximize --type pessimistic

Model checking (Bounded/Unbounded Until):
----------------------------------------
The launcher also supports a MATLAB-like bounded-until workflow:

    python run_bmdp.py --mode model_checking --problem <name> \
      --phi1 '~"R3"' --phi2 '"R2"' --k 5 --bound '>=' --p-threshold 0.5

Notes:
- Formula syntax supports quoted labels with `~`, `&`, `|`, and parentheses.
- `k >= 1`: bounded until with k steps.
- `0 < k < 1`: iterative unbounded approximation (k as tolerance).
- All model-checking value iteration is executed in C++ (`model_checking`).
- YAML and Python are used for problem definition, formula parsing, and
  launching the C++ backend.

