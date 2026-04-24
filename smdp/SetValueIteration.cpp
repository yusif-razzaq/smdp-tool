#include "smdp/SetValueIteration.hpp"
#include <algorithm>
#include <limits>
#include <iostream>
#include <boost/tuple/tuple.hpp>

using namespace MDP;

#define F_EQ(a,b) (fabs(a-b) < 1e-6)

MDP::SetValueIteration::SetValueIteration(const SMDP& smdp) : smdp_(smdp), discount_(0.95) {}

MDP::SetValueIteration::~SetValueIteration() {}

void MDP::SetValueIteration::setDiscount(double discount)
{
    discount_ = discount;
}

void MDP::SetValueIteration::computePessimisticPolicy(SMDP::Policy& policy, bool maxPolicy, std::vector<double>& values, int iterationNum ,double eps) const
{
    computePolicy(policy, maxPolicy, iterationNum, eps, values, true);
}

void MDP::SetValueIteration::computeOptimisticPolicy(SMDP::Policy& policy, bool maxPolicy, std::vector<double>& values, int iterationNum, double eps) const
{
    computePolicy(policy, maxPolicy, iterationNum, eps, values, false);
}

void MDP::SetValueIteration::computePolicy(SMDP::Policy& policy, bool maxPolicy, int iterationNum, double eps, std::vector<double>& values, bool pessimistic) const
{
    const TransitionCache cache = buildTransitionCache();
    values.resize(cache.size(), 0.0);

    for (size_t i = 0; i < cache.size(); ++i)
    {
        if (cache[i].actions.empty())
            values[i] = cache[i].baseValue;
    }

    // u1 and u2 are variables that indicate the largest difference in values for a bellman update
    double u = std::numeric_limits<double>::infinity();
    unsigned int iterations = 0;

    // Iterate until the max change is < eps
    std::cout << "Performing value iteration..." << std::endl;
    while ((iterationNum == -1 && u > eps ) || (iterationNum != -1 && iterations < iterationNum))
    {
        if (iterations % 10 == 0)
            std::cout << "Iteration " << iterations << ": max value change = " << u << std::endl;
        u = bellmanUpdateMax(values, cache, pessimistic, maxPolicy);
        iterations++;
    }
    
    extractPolicyMax(values, policy, cache, pessimistic, maxPolicy);
}

MDP::SetValueIteration::TransitionCache MDP::SetValueIteration::buildTransitionCache() const
{
    TransitionCache cache(smdp_.getNumStates());

    for (unsigned int s = 0; s < smdp_.getNumStates(); ++s)
    {
        StateCache& stateCache = cache[s];
        stateCache.baseValue = smdp_.getValue(s);

        const std::set<Action::ActionID>& actions = smdp_.getActionsAtState(s);
        stateCache.actions.reserve(actions.size());

        for (std::set<Action::ActionID>::const_iterator a = actions.begin(); a != actions.end(); ++a)
        {
            ActionCache actionCache;
            actionCache.actionId = *a;

            const std::vector<SMDP::CompactTransition>& transitions = smdp_.getCompactTransitions(s, *a);
            actionCache.clusters.reserve(transitions.size());

            for (size_t j = 0; j < transitions.size(); ++j)
            {
                ClusterCache clusterCache;
                clusterCache.probability = transitions[j].probability;
                clusterCache.states = transitions[j].destinationStates;

                actionCache.clusters.push_back(clusterCache);
            }

            stateCache.actions.push_back(actionCache);
        }
    }

    return cache;
}

// Updating the value function to maximize cost
double MDP::SetValueIteration::bellmanUpdateMax(std::vector<double>& values, const TransitionCache& cache,
    bool pessimistic, bool maxPolicy) const
{
    double maxDiff = 0.0;

    std::vector<double> newValues(values.size(), 0.0);

    for (size_t s = 0; s < cache.size(); ++s)
    {
        const StateCache& stateCache = cache[s];
        const double base = stateCache.baseValue;

        if (stateCache.actions.empty()) {
            newValues[s] = base;
            continue;
        }

        double best = maxPolicy
            ? -std::numeric_limits<double>::infinity()
            : std::numeric_limits<double>::infinity();

        for (size_t a = 0; a < stateCache.actions.size(); ++a) {
            double actionValue = base;
            const ActionCache& actionCache = stateCache.actions[a];

            for (size_t j = 0; j < actionCache.clusters.size(); ++j) {
                const ClusterCache& cluster = actionCache.clusters[j];
                if (cluster.states.empty())
                    continue;

                double adversaryValue = pessimistic
                    ? std::numeric_limits<double>::infinity()
                    : -std::numeric_limits<double>::infinity();

                for (size_t q = 0; q < cluster.states.size(); ++q) {
                    const double v = values[cluster.states[q]];
                    if (pessimistic) {
                        if (v < adversaryValue) 
                            adversaryValue = v;
                    } else {
                        if (v > adversaryValue) 
                            adversaryValue = v;
                    }
                }

                actionValue += cluster.probability * adversaryValue;
            }

            actionValue *= discount_;
            if (maxPolicy)
            {
                if (actionValue > best)
                    best = actionValue;
            }
            else
            {
                if (actionValue < best)
                    best = actionValue;
            }
        }

        newValues[s] = best;
    }

    // Update value function with new vals
    for(size_t i = 0; i < values.size(); ++i)
    {
        double oldval = values[i];
        values[i] = newValues[i];

        // Check for the max diff.
        // TODO: Check if we need to do abs.  Probably, since we are working with upper and lower bounds
        if (fabs(values[i] - oldval) > maxDiff)
            maxDiff = fabs(values[i] - oldval);
    }

    return maxDiff;
}

// Extracts a policy that minimizes cost
void MDP::SetValueIteration::extractPolicyMax(const std::vector<double>& values, SMDP::Policy& policy,
    const TransitionCache& cache, bool pessimistic, bool maxPolicy) const
{
    policy.clear();

    // Need to map each state to an action
    for (size_t i = 0; i < cache.size(); ++i) {
        const StateCache& stateCache = cache[i];
        double best = maxPolicy
            ? -std::numeric_limits<double>::infinity()
            : std::numeric_limits<double>::infinity();
        Action::ActionID bestAction = std::numeric_limits<Action::ActionID>::max();

        if (stateCache.actions.empty()) {
            policy[i] = bestAction;
            continue;
        }

        for (size_t a = 0; a < stateCache.actions.size(); ++a) {
            const ActionCache& actionCache = stateCache.actions[a];
            double actionValue = stateCache.baseValue;

            for (size_t j = 0; j < actionCache.clusters.size(); ++j) {
                const ClusterCache& cluster = actionCache.clusters[j];
                if (cluster.states.empty())
                    continue;

                double adversaryValue = pessimistic
                    ? std::numeric_limits<double>::infinity()
                    : -std::numeric_limits<double>::infinity();

                for (size_t q = 0; q < cluster.states.size(); ++q) {
                    const double v = values[cluster.states[q]];
                    if (pessimistic) {
                        if (v < adversaryValue)
                            adversaryValue = v;
                    } else {
                        if (v > adversaryValue)
                            adversaryValue = v;
                    }
                }

                actionValue += cluster.probability * adversaryValue;
            }
            actionValue *= discount_;

            if (maxPolicy)
            {
                if (actionValue > best)
                {
                    best = actionValue;
                    bestAction = actionCache.actionId;
                }
            }
            else
            {
                if (actionValue < best)
                {
                    best = actionValue;
                    bestAction = actionCache.actionId;
                }
            }
        }

        policy[i] = bestAction;
    }
}