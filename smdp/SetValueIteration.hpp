#ifndef MDP_IVI_HPP
#define MDP_IVI_HPP

#include "smdp/ClusterMarkovProcess.hpp"
#include "smdp/SMDP.hpp"
#include <boost/unordered_map.hpp>

#include <map>
#include <vector>

namespace MDP
{
    // Interval value iteration that minimizes an interval valued cost-to-go function
    class SetValueIteration
    {
    public:
        SetValueIteration(const SMDP& smdp);
        ~SetValueIteration();

        void setDiscount(double discount);

        // Compute a policy that maximizes expected cost
        // In a game-theoretic context, this is an adversarial scenario where the MDP
        // chosen is the worst possible
        void computePessimisticPolicy(SMDP::Policy& policy, bool maxPolicy, 
            std::vector<double>& values, int iterationNum=-1, double eps=1e-4) const;

        // Compute a policy that minimizes expected cost
        // In a game-theoretic context, this is a cooperative scenario where the MDP
        // chosen is the friendliest possible
        void computeOptimisticPolicy(SMDP::Policy& policy, bool maxPolicy, 
            std::vector<double>& values, int iterationNum=-1, double eps=1e-4) const;

    protected:
        // Compute a policy (either optimistic or pessimistic)
        void computePolicy(SMDP::Policy& policy, bool maxPolicy, int iterationNum, double eps, 
            std::vector<double>& values, bool pessimistic) const;

        struct ClusterCache
        {
            double probability;
            std::vector<State::StateID> states;
        };

        struct ActionCache
        {
            Action::ActionID actionId;
            std::vector<ClusterCache> clusters;
        };

        struct StateCache
        {
            double baseValue;
            std::vector<ActionCache> actions;
        };

        typedef std::vector<StateCache> TransitionCache;

        TransitionCache buildTransitionCache() const;

        double bellmanUpdateMax(std::vector<double>& values, const TransitionCache& cache,
            bool pessimistic, bool maxPolicy) const;

        void extractPolicyMax(const std::vector<double>& values,
                      SMDP::Policy& policy, const TransitionCache& cache,
                      bool pessimistic, bool maxPolicy) const;

        const SMDP& smdp_;
        double discount_;
    };
}

#endif
