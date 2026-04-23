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
    // Initializing the interval values for each state - zeroes for everybody!
    //std::vector<double> maxVals(smdp_.getNumStates(), 0.0); // max expected costs
    //std::vector<double> minVals(smdp_.getNumStates(), 0.0); // min expected costs
    values.resize(smdp_.getNumStates(), 0.0);

    for (unsigned int i = 0; i < smdp_.getNumStates(); i++)
    {
        if (smdp_.getActionsAtState(i).size() == 0)
            values[i] = smdp_.getValue(i);
    }

    // u1 and u2 are variables that indicate the largest difference in values for a bellman update
    double u = std::numeric_limits<double>::infinity();
    unsigned int iterations = 0;

    MDPTransitions transitions;

    // Iterate until the max change is < eps
    while ((iterationNum == -1 && u > eps ) || (iterationNum != -1 && iterations < iterationNum))
    {
        u = bellmanUpdateMax(values, transitions, pessimistic, maxPolicy);
        iterations++;
    }
    
    extractPolicyMax(values, policy, pessimistic, maxPolicy);
}

// Updating the value function to maximize cost
double MDP::SetValueIteration::bellmanUpdateMax(std::vector<double>& values, const MDPTransitions& transitions,
    bool pessimistic, bool maxPolicy) const
{
    double maxDiff = 0.0;

    std::vector<double> newValues(values.size(), 0.0);

    for (size_t s = 0; s < smdp_.getNumStates(); ++s)
    {
        double base = smdp_.getValue(s);
        const std::set<Action::ActionID>& actions = smdp_.getActionsAtState(s);

        if (actions.empty()) {
            newValues[s] = base;
            continue;
        }

        double best = maxPolicy
            ? -std::numeric_limits<double>::infinity()
            : std::numeric_limits<double>::infinity();

        for (std::set<Action::ActionID>::const_iterator a = actions.begin(); a != actions.end(); ++a) {
            double actionValue = base;
            const std::vector<std::set<State::StateID>>& clusters = smdp_.getDestinations(s, *a);

            for (size_t j = 0; j < clusters.size(); ++j) {
                const std::set<State::StateID>& cluster = clusters[j];
                if (cluster.empty())
                    continue;

                double adversaryValue = pessimistic
                    ? std::numeric_limits<double>::infinity()
                    : -std::numeric_limits<double>::infinity();

                for (std::set<State::StateID>::const_iterator q = cluster.begin(); q != cluster.end(); ++q) {
                    const double v = values[*q];
                    if (pessimistic) {
                        if (v < adversaryValue) 
                            adversaryValue = v;
                    } else {
                        if (v > adversaryValue) 
                            adversaryValue = v;
                    }
                }

                const double p = smdp_.getProbability(s, *a, cluster);
                actionValue += p * adversaryValue;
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
    bool pessimistic, bool maxPolicy) const
{
    policy.clear();

    // Need to map each state to an action
    for (unsigned int i = 0; i < smdp_.getNumStates(); ++i) {
        double best = maxPolicy
            ? -std::numeric_limits<double>::infinity()
            : std::numeric_limits<double>::infinity();
        Action::ActionID bestAction = std::numeric_limits<Action::ActionID>::max();

        const std::set<Action::ActionID>& actions = smdp_.getActionsAtState(i);
        if (actions.empty()) {
            policy[i] = bestAction;
            continue;
        }

        for (std::set<Action::ActionID>::iterator a = actions.begin(); a != actions.end(); ++a) {
            double actionValue = smdp_.getValue(i);

            const std::vector<std::set<State::StateID>>& dest = smdp_.getDestinations(i, *a);
            for (size_t j = 0; j < dest.size(); ++j) {
                const std::set<State::StateID>& cluster = dest[j];
                if (cluster.empty())
                    continue;

                double adversaryValue = pessimistic
                    ? std::numeric_limits<double>::infinity()
                    : -std::numeric_limits<double>::infinity();

                for (std::set<State::StateID>::const_iterator q = cluster.begin(); q != cluster.end(); ++q) {
                    const double v = values[*q];
                    if (pessimistic) {
                        if (v < adversaryValue)
                            adversaryValue = v;
                    } else {
                        if (v > adversaryValue)
                            adversaryValue = v;
                    }
                }

                const double p = smdp_.getProbability(i, *a, cluster);
                actionValue += p * adversaryValue;
            }
            actionValue *= discount_;

            if (maxPolicy)
            {
                if (actionValue > best)
                {
                    best = actionValue;
                    bestAction = *a;
                }
            }
            else
            {
                if (actionValue < best)
                {
                    best = actionValue;
                    bestAction = *a;
                }
            }
        }

        policy[i] = bestAction;
    }
}