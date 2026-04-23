Problem definition files for the SMDP synthesis tool.

SMDP format: TXT
----------------------------------------
File layout:
1) `number_of_states number_of_actions`
2) `number_of_reach_states reach_state_1 reach_state_2 ...`
3) `number_of_avoid_states avoid_state_1 avoid_state_2 ...`
4) `number_of_clusters`
5) cluster dictionary rows:

    cluster_id cluster_size state_1 state_2 ... state_k

6) `number_of_transition_rows`
7) sparse transition rows:

    current_state action num_nonzero cluster_id_1 probability_1 ... cluster_id_n probability_n

where:
- current_state: source state ID
- action: action ID available at current_state
- cluster dictionary defines cluster IDs once and reuses them in transition rows
- num_nonzero: number of non-zero cluster-probability pairs for this (state, action)

Important semantics:
- Reach states are initialized with value 1.
- Avoid states are initialized with value 0.
- Other states are initialized with value 0.
- Successors are clusters (sets of states), not single states.
- For each fixed (state, action), probabilities across all listed clusters must sum to 1.
- Reach/Avoid states should not need outgoing transitions.
- State IDs are zero-based and should be in [0, number_of_states - 1].

Example header lines:
- `6 2` means 6 states and 2 actions.
- `1 5` means Reach = {5}.
- `1 4` means Avoid = {4}.

Reference example:
- `problems/example.txt`

