#include <smdp/SMDP.hpp>
#include <smdp/SetValueIteration.hpp>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iostream>
#include <limits>
#include <sstream>
#include <string>
#include <set>
#include <vector>

void readFile(const char* filename, MDP::SMDP &smdp,
	std::vector<MDP::State>& vecState, std::vector<MDP::Action>& vecAction)
{
	unsigned stateNum, actNum;
	std::set<unsigned int> reachStates;
	std::set<unsigned int> avoidStates;
	unsigned int numClusters, clusterId, clusterSize;
	unsigned int numRows, cur, act, numNonzero;
	double prob;
	std::ifstream fin (filename);

	if (!fin)
	{
		std::cout << "Could NOT open the file" << std::endl;
		return;
	}
	
	// line 1: number_of_states number_of_actions
	fin >> stateNum >> actNum;
	fin.ignore(std::numeric_limits<std::streamsize>::max(), '\n');

	// line 2: number_of_reach_states reach_state_1 ...
	std::string line;
	if (!std::getline(fin, line))
	{
		std::cout << "Invalid file format: missing reach-state line" << std::endl;
		return;
	}
	{
		std::istringstream iss(line);
		unsigned int reachNum = 0;
		iss >> reachNum;
		for (unsigned int i = 0; i < reachNum; i++)
		{
			unsigned int reachState = 0;
			if (!(iss >> reachState))
			{
				std::cout << "Invalid file format: reach-state line has fewer states than declared" << std::endl;
				return;
			}
			reachStates.insert(reachState);
		}
	}

	// line 3: number_of_avoid_states avoid_state_1 ...
	if (!std::getline(fin, line))
	{
		std::cout << "Invalid file format: missing avoid-state line" << std::endl;
		return;
	}
	{
		std::istringstream iss(line);
		unsigned int avoidNum = 0;
		iss >> avoidNum;
		for (unsigned int i = 0; i < avoidNum; i++)
		{
			unsigned int avoidState = 0;
			if (!(iss >> avoidState))
			{
				std::cout << "Invalid file format: avoid-state line has fewer states than declared" << std::endl;
				return;
			}
			avoidStates.insert(avoidState);
		}
	}

	// assign value 1 to reach states and 0 to avoid/non-terminal states
	for (unsigned int i=0; i<stateNum; i++)
	{
		vecState.push_back(MDP::State(i));
		if (reachStates.find(i) != reachStates.end())
			smdp.addState(&vecState[i], 1.0);
		else
			smdp.addState(&vecState[i], 0.0);
	}

	// add actions
	for (unsigned int i =0; i < actNum; i++)
	{
		vecAction.push_back(MDP::Action(i));
		smdp.addAction(&vecAction[i]);
	}

	// Read cluster dictionary.
	// Format per line: cluster_id cluster_size state1 state2 ... stateN
	fin >> numClusters;
	std::vector<std::set<MDP::State::StateID> > clusters(numClusters);
	for (unsigned int i = 0; i < numClusters; i++)
	{
		fin >> clusterId >> clusterSize;
		if (clusterId >= numClusters)
		{
			std::cout << "Invalid cluster id " << clusterId << std::endl;
			return;
		}

		for (unsigned int j = 0; j < clusterSize; j++)
		{
			unsigned int stateId;
			fin >> stateId;
			clusters[clusterId].insert(stateId);
		}
	}

	// Read sparse transitions.
	// Format per row: state action num_nonzero cluster_id1 prob1 cluster_id2 prob2 ...
	fin >> numRows;
	for (unsigned int row = 0; row < numRows; row++)
	{
		fin >> cur >> act >> numNonzero;

		for (unsigned int k = 0; k < numNonzero; k++)
		{
			fin >> clusterId >> prob;
			if (clusterId >= numClusters)
			{
				std::cout << "Invalid cluster id " << clusterId << std::endl;
				return;
			}

			if (avoidStates.find(cur) == avoidStates.end() && reachStates.find(cur) == reachStates.end())
				smdp.addTransition(cur, act, clusters[clusterId], prob);
		}
	}
	fin.close();
}

int main(int argc, char **argv)
{
	char* policyType;
	double eps = 1e-4;
	int iterationNum = -1;
	bool maxPolicy = true;
	
	if (argc < 3)
	{
		std::cout << std::endl;
		std::cout << "**** need to specify a policy type (maximize/minimize pessimistic/optimistic) ****" << std::endl;
		std::cout << "inputs: (maximize/minimize) (pessimistic/optimistic) modelFile NumberOfIterations(optional) epsilon(optional)" << std::endl;
		std::cout << std::endl;
		return 0;
	}

	if (strcmp(argv[1] , "maximize") && strcmp(argv[1] , "minimize"))
	{
		std::cout << std::endl;
		std::cout << "**** maximize policy OR minimize policy? ****" << std::endl;
		std::cout << std::endl;
		return 0;
	}

	if (strcmp(argv[2] , "pessimistic") && strcmp(argv[2] , "optimistic"))
	{
		std::cout << std::endl;
		std::cout << "**** policy types are pessimistic or optimistic ****" << std::endl;
		std::cout << std::endl;
		return 0;
	}
	
	policyType = argv[2];
	if (argc >= 3 && (strcmp(argv[1], "minimize") ==0) )
		maxPolicy = false;
	if (argc < 4)
	{
		std::cout << std::endl;
		std::cout << "**** need to specify an input model file ****" << std::endl;
		std::cout << std::endl;
		return 0;
	}

	const char* modelFilename = argv[3];
	if (argc >= 5)
		iterationNum = atoi(argv[4]);
	if (argc >= 6)
		eps = atof(argv[5]);
	
	//___________________________________________________________________________________________________
	// SETTING UP SMDP MODEL
	//---------------------------------------------------------------------------------------------------
	MDP::SMDP smdp;
	std::vector<MDP::State> vecState;
	std::vector<MDP::Action> vecAction;

	readFile(modelFilename, smdp, vecState, vecAction);

	// check if smdp is valid
	smdp.isValid();
	//---------------------------------------------------------------------------------------------------

	//___________________________________________________________________________________________________
	// SMDP SET VALUE ITERATION
	//---------------------------------------------------------------------------------------------------
	MDP::SetValueIteration svi(smdp);

	MDP::SMDP::Policy policy;
	std::vector<double> values;

	// set the dicount rate
	svi.setDiscount(1.);

	// compute policy
	if (strcmp(policyType,"pessimistic") == 0)
		svi.computePessimisticPolicy(policy, maxPolicy, values, iterationNum, eps);
	else
		svi.computeOptimisticPolicy(policy, maxPolicy, values, iterationNum, eps);

	// Preserve synthesized values before evaluating the induced model.
	std::vector<double> synthesizedValues = values;
	//--------------------------------------------------------------------------------------------------


	//___________________________________________________________________________________________________
	// SETTING UP SMC
	// build an SMC (new SMDP) with the computed policy to find the lower bounds for optimistic or upper bounds for pessimistic
	//---------------------------------------------------------------------------------------------------
	MDP::SMDP smc;

	unsigned int stateNum = smdp.getNumStates();
	std::vector<MDP::State> vecStateSmc;

	// add states to SMC with values copied from SMDP
	for (unsigned int i = 0; i < stateNum; i++)
	{
		vecStateSmc.push_back(MDP::State(i));
		smc.addState(&vecStateSmc[i], smdp.getValue(i));
	}

	// add actions
	MDP::Action smcAction = 0;
	smc.addAction(&smcAction);

	// add the transition probabilities to smc
	for (MDP::SMDP::Policy::iterator it = policy.begin(); it != policy.end(); it++)
	{
		std::vector<std::set<MDP::State::StateID> > dest = smdp.getDestinations(it->first, it->second);
		for (unsigned int i = 0; i < dest.size(); i++)
		{
			double prob = smdp.getProbability(it->first, it->second, dest[i]);
			smc.addTransition(it->first, 0, dest[i], prob);
		}		
	}

	//___________________________________________________________________________________________________
	// SMC SET VALUE ITERATION
	//---------------------------------------------------------------------------------------------------
	MDP::SetValueIteration svi_smc(smc);

	MDP::SMDP::Policy smcPolicyLower;
	MDP::SMDP::Policy smcPolicyUpper;
	std::vector<double> lowerValues;
	std::vector<double> upperValues;

	// set the dicount rate
	svi_smc.setDiscount(1.);

	// Evaluate both lower and upper bounds on the induced single-action model.
	svi_smc.computePessimisticPolicy(smcPolicyLower, maxPolicy, lowerValues, iterationNum, eps);
	svi_smc.computeOptimisticPolicy(smcPolicyUpper, maxPolicy, upperValues, iterationNum, eps);

	//--------------------------------------------------------------------------------------------------
	

	// print policy & bounds
	std::cout << std::endl;
	for (MDP::SMDP::Policy::iterator it = policy.begin(); it != policy.end(); it++)
	{
		int mu = it->second;
		std::cout << "state: " << it->first
			<< " | action: " << mu
			// << " | synthesized: " << synthesizedValues[it->first]
			<< " | lower: " << lowerValues[it->first]
			<< " | upper: " << upperValues[it->first] << std::endl;
	}
	std::cout << std::endl;
	return 0;
}