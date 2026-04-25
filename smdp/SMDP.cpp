#include "smdp/SMDP.hpp"

using namespace MDP;

#include <cmath>
#include <iomanip>
#include <limits>
#include <sstream>
#include <stdexcept>

namespace
{
    bool sameStates(const std::set<MDP::State::StateID>& lhs, const std::vector<MDP::State::StateID>& rhs)
    {
        if (lhs.size() != rhs.size())
            return false;

        std::set<MDP::State::StateID>::const_iterator it = lhs.begin();
        for (size_t i = 0; i < rhs.size(); ++i, ++it)
        {
            if (*it != rhs[i])
                return false;
        }

        return true;
    }

    std::string clusterToLabel(const std::set<MDP::State::StateID>& cluster)
    {
        std::ostringstream ss;
        ss << "{";

        std::set<MDP::State::StateID>::const_iterator it = cluster.begin();
        while (it != cluster.end())
        {
            ss << *it;
            ++it;
            if (it != cluster.end())
                ss << ",";
        }

        ss << "}";
        return ss.str();
    }

    std::string clusterToLabel(const std::vector<MDP::State::StateID>& cluster)
    {
        std::ostringstream ss;
        ss << "{";

        for (size_t i = 0; i < cluster.size(); ++i)
        {
            ss << cluster[i];
            if (i + 1 < cluster.size())
                ss << ",";
        }

        ss << "}";
        return ss.str();
    }

    std::string clusterToNodeID(const std::set<MDP::State::StateID>& cluster)
    {
        std::ostringstream ss;
        ss << "q";

        if (cluster.empty())
            ss << "_empty";

        for (std::set<MDP::State::StateID>::const_iterator it = cluster.begin(); it != cluster.end(); ++it)
            ss << "_" << *it;

        return ss.str();
    }

    std::string clusterToNodeID(const std::vector<MDP::State::StateID>& cluster)
    {
        std::ostringstream ss;
        ss << "q";

        if (cluster.empty())
            ss << "_empty";

        for (size_t i = 0; i < cluster.size(); ++i)
            ss << "_" << cluster[i];

        return ss.str();
    }
}

const std::set<Action::ActionID>  SMDP::NO_ACTIONS     = std::set<Action::ActionID>();
const std::vector<State::StateID> SMDP::NO_STATES      = std::vector<State::StateID>();
const std::pair<double, double>   SMDP::NO_PROBABILITY = std::make_pair<double, double>(-1, -1);

MDP::SMDP::SMDP()
{
}

MDP::SMDP::~SMDP()
{
    clear();
}

void MDP::SMDP::addState(State* st, double cost)
{
    states_.insert(std::pair<State::StateID, State*>(st->getID(), st));
    value_[st->getID()] = cost;
}

void MDP::SMDP::addAction(Action* act)
{
    actions_.insert(std::pair<Action::ActionID, Action*>(act->getID(), act));
}

MDP::State* MDP::SMDP::getState(const State::StateID& id) const
{
    std::map<State::StateID, State*>::const_iterator it = states_.find(id);
    if (it != states_.end())
        return it->second;

    return NULL;
}

MDP::Action* MDP::SMDP::getAction(const Action::ActionID& id) const
{
    std::map<Action::ActionID, Action*>::const_iterator it = actions_.find(id);
    if (it != actions_.end())
        return it->second;

    return NULL;
}

void MDP::SMDP::addTransition(State::StateID st, Action::ActionID act, std::set<State::StateID> dest, double prob)
{
    // Make sure the source state exists.
    if (states_.find(st) == states_.end())
    {
        std::cout << "[Warning] Initial state with id " << st << " does NOT exist. NOT adding transition." << std::endl;
        return;
    }

    // Make sure all states in destination cluster exist.
    for (std::set<State::StateID>::const_iterator it = dest.begin(); it != dest.end(); ++it)
    {
        if (states_.find(*it) == states_.end())
        {
            std::cout << "[Warning] Destination state with id " << *it << " does NOT exist. NOT adding transition." << std::endl;
            return;
        }
    }

    // Make sure the action exists.
    if (actions_.find(act) == actions_.end())
    {
        std::cout << "[Warning] Action with id " << act << " does NOT exist. NOT adding transition." << std::endl;
        return;
    }

    if (prob < 0.0 || prob > 1.0)
        throw std::runtime_error("Transition probability must be in [0, 1]");

    // Check if the transition already exists.
    boost::unordered_map<Result, std::vector<CompactTransition>, ResultHash, ResultHash>::iterator it;
    it = compactTransitions_.find(Result(st, act));
    if (it != compactTransitions_.end())
    {
        for (size_t i = 0; i < it->second.size(); ++i)
        {
            if (sameStates(dest, it->second[i].destinationStates))
            {
                const double newProbability = it->second[i].probability + prob;
                if (newProbability > 1.0 + 1e-12)
                {
                    std::cout << "[Warning] Transition from state " << st << " using action " << act
                              << " to destination cluster " << clusterToLabel(dest)
                              << " exceeds probability 1.0 after accumulation (" << newProbability << ")." << std::endl;
                }

                it->second[i].probability = newProbability;
                return;
            }
        }
    }

    // Add transition and maintain secondary indexes.

    CompactTransition compactTransition;
    compactTransition.probability = prob;
    compactTransition.destinationStates.reserve(dest.size());
    for (std::set<State::StateID>::const_iterator it = dest.begin(); it != dest.end(); ++it)
        compactTransition.destinationStates.push_back(*it);
    compactTransitions_[Result(st, act)].push_back(compactTransition);

    actionList_[st].insert(act);
}

void MDP::SMDP::updateTransition(State::StateID st, Action::ActionID act, std::set<State::StateID> dest, double prob)
{
    if(!transitionExists(st, act, dest))
    {
        std::cout << "[Warning] Transition from state " << st << " using action " << act
                  << " to destination cluster " << clusterToLabel(dest)
                  << " does not exist. Cannot update something that never was." << std::endl;
        return;
    }

    if (prob < 0.0 || prob > 1.0)
        throw std::runtime_error("Transition probability must be in [0, 1]");

    boost::unordered_map<Result, std::vector<CompactTransition>, ResultHash, ResultHash>::iterator it;
    it = compactTransitions_.find(Result(st, act));
    if (it != compactTransitions_.end())
    {
        for (size_t i = 0; i < it->second.size(); ++i)
        {
            if (sameStates(dest, it->second[i].destinationStates))
            {
                it->second[i].probability = prob;
                break;
            }
        }
    }
}

void MDP::SMDP::clear()
{
    compactTransitions_.clear();
    scratchDestinations_.clear();
    actionList_.clear();

    /*
    for(std::map<State::StateID, State*>::iterator it = states_.begin(); it != states_.end(); ++it)
        delete it->second;
    */
    states_.clear();


    /*
    for(std::map<Action::ActionID, Action*>::iterator it = actions_.begin(); it != actions_.end(); ++it)
        delete it->second;
    */
    actions_.clear();
    value_.clear();
}

const std::set<Action::ActionID>& MDP::SMDP::getActionsAtState(State::StateID st) const
{
    boost::unordered_map<State::StateID, std::set<Action::ActionID> >::const_iterator it;
    it = actionList_.find(st);

    if (it == actionList_.end())
        return NO_ACTIONS;

    return it->second;
}

const std::vector<std::set<State::StateID>>& MDP::SMDP::getDestinations(State::StateID st, Action::ActionID act) const
{
    static const std::vector<std::set<State::StateID> > NO_CLUSTERS;

    boost::unordered_map<Result, std::vector<CompactTransition>, ResultHash, ResultHash>::const_iterator it;
    it = compactTransitions_.find(Result(st, act));
    if (it == compactTransitions_.end())
        return NO_CLUSTERS;

    scratchDestinations_.clear();
    scratchDestinations_.reserve(it->second.size());
    for (size_t i = 0; i < it->second.size(); ++i)
        scratchDestinations_.push_back(std::set<State::StateID>(
            it->second[i].destinationStates.begin(), it->second[i].destinationStates.end()));

    return scratchDestinations_;
}

const double& MDP::SMDP::getProbability(State::StateID st, Action::ActionID act, std::set<State::StateID> dest) const
{
    static const double NO_PROBABILITY_VALUE = -1.0;

    boost::unordered_map<Result, std::vector<CompactTransition>, ResultHash, ResultHash>::const_iterator it;
    it = compactTransitions_.find(Result(st, act));
    if (it == compactTransitions_.end())
        return NO_PROBABILITY_VALUE;

    for (size_t i = 0; i < it->second.size(); ++i)
    {
        if (sameStates(dest, it->second[i].destinationStates))
            return it->second[i].probability;
    }

    return NO_PROBABILITY_VALUE;
}

const std::vector<MDP::SMDP::CompactTransition>& MDP::SMDP::getCompactTransitions(State::StateID st, Action::ActionID act) const
{
    boost::unordered_map<Result, std::vector<CompactTransition>, ResultHash, ResultHash>::const_iterator it;
    it = compactTransitions_.find(Result(st, act));

    static const std::vector<CompactTransition> NO_COMPACT_TRANSITIONS;

    if (it == compactTransitions_.end())
        return NO_COMPACT_TRANSITIONS;

    return it->second;
}

bool MDP::SMDP::transitionExists(State::StateID st, Action::ActionID act, std::set<State::StateID> dest) const
{
    boost::unordered_map<Result, std::vector<CompactTransition>, ResultHash, ResultHash>::const_iterator it;
    it = compactTransitions_.find(Result(st, act));
    if (it == compactTransitions_.end())
        return false;

    for (size_t i = 0; i < it->second.size(); ++i)
    {
        if (sameStates(dest, it->second[i].destinationStates))
            return true;
    }

    return false;
}

unsigned int MDP::SMDP::getNumStates(void) const
{
    return states_.size();
}

unsigned int MDP::SMDP::getNumActions(void) const
{
    return actions_.size();
}

unsigned int MDP::SMDP::getNumActions(State::StateID st) const
{
    return getActionsAtState(st).size();
}

double MDP::SMDP::getValue(const State::StateID& st) const
{
    std::map<State::StateID, double>::const_iterator it = value_.find(st);
    if (it == value_.end())
        return std::numeric_limits<double>::infinity();

    return it->second;
}

void MDP::SMDP::setValue(const State::StateID& st, double value)
{
    std::map<State::StateID, double>::iterator it = value_.find(st);
    if (it == value_.end())
        throw std::runtime_error("Attempting to set value for a state that does not exist in the SMDP");

    it->second = value;
}

bool MDP::SMDP::isValid(void) const
{
    bool valid = true;
    const double epsilon = 1e-6;

    std::map<State::StateID, State*>::const_iterator stateIt;
    for (stateIt = states_.begin(); stateIt != states_.end() && valid; ++stateIt)
    {
        const State::StateID st = stateIt->first;
        const std::set<Action::ActionID>& actions = getActionsAtState(st);
        std::set<Action::ActionID>::const_iterator it;
        for (it = actions.begin(); it != actions.end() && valid; ++it)
        {
            const std::vector<CompactTransition>& transitions = getCompactTransitions(st, *it);

            if (transitions.empty())
            {
                valid = false;
                std::cout << "Invalid SMDP (state " << st << " action " << *it
                          << "): no destination clusters." << std::endl;
                continue;
            }

            double sumProb = 0.0;

            for (size_t k = 0; k < transitions.size() && valid; ++k)
            {
                const double prob = transitions[k].probability;
                sumProb += prob;

                if (prob < 0.0 || prob > 1.0)
                {
                    valid = false;
                    std::cout << "Invalid SMDP (state " << st << " action " << *it << "): probability out of [0,1] ["
                              << prob << "]" << std::endl;
                }
            }

            if (std::fabs(1.0 - sumProb) > epsilon)
            {
                valid = false;
                std::cout << "Invalid SMDP (state " << st << " action " << *it
                          << "): probabilities do not sum to 1.0 [" << sumProb << "]" << std::endl;
            }
        }
    }

    return valid;
}

void MDP::SMDP::makeProbabilitiesValid(void)
{
    const double epsilon = 1e-12;

    std::map<State::StateID, State*>::const_iterator stateIt;
    for (stateIt = states_.begin(); stateIt != states_.end(); ++stateIt)
    {
        const State::StateID st = stateIt->first;
        const std::set<Action::ActionID>& actions = getActionsAtState(st);

        std::set<Action::ActionID>::const_iterator it;
        for (it = actions.begin(); it != actions.end(); ++it)
        {
            boost::unordered_map<Result, std::vector<CompactTransition>, ResultHash, ResultHash>::iterator transIt;
            transIt = compactTransitions_.find(Result(st, *it));
            if (transIt == compactTransitions_.end())
                continue;

            std::vector<CompactTransition>& transitions = transIt->second;
            double sumProb = 0.0;

            for (size_t k = 0; k < transitions.size(); ++k)
                sumProb += transitions[k].probability;

            if (std::fabs(sumProb) < epsilon)
                continue;

            if (std::fabs(1.0 - sumProb) > 1e-6)
            {
                for (size_t k = 0; k < transitions.size(); ++k)
                    transitions[k].probability /= sumProb;
            }
        }
    }

    std::cout << "After making probabilites valid, SMDP is " << (isValid() ? "VALID" : " STILL INVALID!") << std::endl;
}

void MDP::SMDP::drawPolicy(const MDP::SMDP::Policy& policy, std::ostream& o) const
{
    o << std::setprecision(6) << "digraph MarkovChain{" << std::endl;

    // Defining all states
    std::map<State::StateID, State*>::const_iterator stateit;
    for (stateit = states_.begin(); stateit != states_.end(); ++stateit)
    {
        std::map<MDP::State::StateID, double>::const_iterator it = value_.find(stateit->second->getID());

        if (it == value_.end())
            throw std::runtime_error("Failed to find value value for state");

        double value = it->second;
        if (value < 0)
            o << stateit->second->getID() << " [color=blue] [shape=box]" << std::endl;
        else
            o << stateit->second->getID() << std::endl;
    }

    // Add transition edges to cluster nodes.
    for (stateit = states_.begin(); stateit != states_.end(); ++stateit)
    {
        MDP::SMDP::Policy::const_iterator it = policy.find(stateit->second->getID());

        if (it == policy.end())
            throw std::runtime_error("Failed to find action for a state in the policy");

        MDP::Action::ActionID act = it->second;
        const std::vector<CompactTransition>& transitions = getCompactTransitions(stateit->second->getID(), act);
        for (size_t j = 0; j < transitions.size(); ++j)
        {
            const std::string clusterNodeID = clusterToNodeID(transitions[j].destinationStates);
            const std::string clusterLabel = clusterToLabel(transitions[j].destinationStates);

            o << clusterNodeID << " [shape=ellipse,label=\"" << clusterLabel << "\"]" << std::endl;

            const double probability = transitions[j].probability;
            o << std::setprecision(6) << stateit->second->getID() << " -> " << clusterNodeID
              << " [label=\"" << probability << "\"]" << std::endl;
        }
    }

    o << "}" << std::endl;
}
