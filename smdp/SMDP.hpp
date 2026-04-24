#ifndef MDP_SMDP_HPP
#define MDP_SMDP_HPP

#include "smdp/ClusterMarkovProcess.hpp"

#include <set>
#include <map>
#include <vector>
#include <iostream>

#include <boost/unordered_map.hpp>

namespace MDP
{
    /// Definition of a bounded-parameter Markov decision process
    /// TODO: Change State and Action references to pointers to prevent object slicing
    class SMDP
    {
        public:
            typedef std::map<State::StateID, Action::ActionID> Policy;

            struct CompactTransition
            {
                std::vector<State::StateID> destinationStates;
                double probability;
            };

            static const std::set<Action::ActionID>  NO_ACTIONS;
            static const std::vector<State::StateID> NO_STATES;
            static const std::pair<double, double>   NO_PROBABILITY;

            SMDP();
            ~SMDP();

            /// Add the given state to the SMDP with a specified value (default zero)
            void addState(State* st, double value = 0.0);
            /// Add the given action to the SMDP
            void addAction(Action* act);

            State* getState(const State::StateID& id) const;
            Action* getAction(const Action::ActionID& id) const;

            /// Add a transition from state (st) to cluster state (dest) using action (act) with the given probabily
            /// If a transition for this triple exists, nothing will be changed
            void addTransition(State::StateID st, Action::ActionID act, std::set<State::StateID> dest, double prob);

            /// Updates the existing transition for this triple.  If the transition does
            /// not exist, nothing will be changed
            void updateTransition(State::StateID st, Action::ActionID act, std::set<State::StateID> dest, double prob);

            /// Clear all states and actions from the SMDP
            void clear();

            /// Retrieve the total number of states
            unsigned int getNumStates(void) const;
            /// Retrieve the total number of distinct actions
            unsigned int getNumActions(void) const;
            /// Retrieve the number of valid actions at state st
            unsigned int getNumActions(State::StateID st) const;
            /// Retrieve the value associated with a particular state
            double getValue(const State::StateID& st) const;
            /// Update the value associated with a particular state
            void setValue(const State::StateID& st, double value);

            /// Return the set of valid actions for the given state
            const std::set<Action::ActionID>& getActionsAtState(State::StateID st) const;
            /// Return the set of possible destinations for the given state-action pair
            const std::vector<std::set<State::StateID>>& getDestinations(State::StateID st, Action::ActionID act) const;
            /// Return the probability for the state-action-destination pair
            const double& getProbability(State::StateID st, Action::ActionID act, std::set<State::StateID> dest) const;
            /// Return compact transitions for the given state-action pair.
            const std::vector<CompactTransition>& getCompactTransitions(State::StateID st, Action::ActionID act) const;
            /// Return true if a transition already exists between this state/action/destination triple
            bool transitionExists(State::StateID st, Action::ActionID act, std::set<State::StateID> dest) const;

            /// Checks to see if this SMDP is a valid SMDP
            bool isValid(void) const;
            /// A hack function to normalize probabilities.  Ensures this SMDP is valid.
            void makeProbabilitiesValid(void);

            /// Draws a policy (Markov chain) using DOT format
            void drawPolicy(const Policy& policy, std::ostream& o=std::cout) const;

        protected:
            /// A compact, contiguous representation of transitions for fast iteration.
            boost::unordered_map<Result, std::vector<CompactTransition>, ResultHash, ResultHash> compactTransitions_;
            /// Transient storage used to provide backward-compatible getDestinations API.
            mutable std::vector<std::set<State::StateID> > scratchDestinations_;
            /// A mapping of states to the possible actions available
            boost::unordered_map<State::StateID, std::set<Action::ActionID> >                 actionList_;

            /// The list of states in the SMDP
            std::map<State::StateID, State*>    states_;
            /// The list of actions in the SMDP
            std::map<Action::ActionID, Action*> actions_;

            /// The value function for states in the SMDP
            std::map<State::StateID, double>   value_;
    };
}

#endif
