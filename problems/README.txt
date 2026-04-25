Problem definition files for the SMDP synthesis tool.

========================================
CSV Format (explicit successors)
========================================

Layout:

1) num_states,num_actions,num_noise
2) noise_prob_1,noise_prob_2,...,noise_prob_num_noise
3+) transition rows:

    state,action,noise,successor_1,successor_2,...,successor_k

Semantics:

- state/action/noise in rows are 1-based in CSV and converted internally to 0-based
- successors in columns 4+ define the destination cluster explicitly
- each row contributes probability noise_prob_noise to its (state, action, cluster)
- if the same (state, action, cluster) appears multiple times, probabilities are accumulated
- states with no outgoing transition rows are treated as absorbing reach states
- transition rows must include at least one successor state

Example row:

- 1,1,200,26,27,28,29

means:

- (state=1, action=1, noise=200) transitions to cluster {26,27,28,29}

Reference:

- problems/example1.csv
Problem definition files for the SMDP synthesis tool.

========================================
CSV Format (cluster dictionary)
========================================

Layout:

1) number_of_states number_of_actions
2) number_of_reach_states reach_state_1 reach_state_2 ...
3) number_of_avoid_states avoid_state_1 avoid_state_2 ...
4) number_of_clusters
5) cluster dictionary rows (repeated number_of_clusters times):

   cluster_id cluster_size state_1 state_2 ... state_k

6) number_of_transition_rows
7) sparse transition rows (repeated number_of_transition_rows times):

   current_state action num_nonzero cluster_id_1 probability_1 ... cluster_id_n probability_n

Notes:

- states and actions are zero-based
- successors are clusters (sets of states)
- for each fixed (state, action), probabilities should sum to 1
- reach states start with value 1
- avoid states and all other states start with value 0
- transition rows are ignored for source states declared as reach/avoid

Example header:

- 6 2      -> 6 states, 2 actions
- 1 5      -> Reach = {5}
- 1 4      -> Avoid = {4}

Reference:

- problems/example.txt


========================================
CSV Format (explicit successors)
========================================

Layout:

1) num_states,num_actions,num_noise
2) noise_prob_1,noise_prob_2,...,noise_prob_num_noise
3+) transition rows:

    state,action,noise,successor_1,successor_2,...,successor_k

Semantics:

- state/action/noise in rows are 1-based in CSV and converted internally to 0-based
- successors in columns 4+ define the destination cluster explicitly
- each row contributes probability noise_prob_noise to its (state, action, cluster)
- if the same (state, action, cluster) appears multiple times, probabilities are accumulated
- states with no outgoing transition rows are treated as absorbing reach states

Example row:

- 1,1,200,26,27,28,29

means:

- (state=1, action=1, noise=200) transitions to cluster {26,27,28,29}

Reference:

- problems/example1.csv

