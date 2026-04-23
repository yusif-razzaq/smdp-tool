#include <smdp/SMDP.hpp>
#include <smdp/SetValueIteration.hpp>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iostream>
#include <set>
#include <vector>

void readFile(const char* filename, MDP::SMDP &smdp,
	std::vector<MDP::State>& vecState, std::vector<MDP::Action>& vecAction)
{
	unsigned stateNum, actNum, reachState, reachNum, avoidState, avoidNum, cur, act, clusterSize;
	std::set<unsigned int> reachStates;
	std::set<unsigned int> avoidStates;
	double prob;
	std::ifstream fin (filename);

	if (!fin)
	{
		std::cout << "Could NOT open the file" << std::endl;
		return;
	}
	
	// read model size and goal/unsafe set sizes
	fin >> stateNum >> actNum >> reachNum;

	// read reach states
	for (unsigned int i = 0; i < reachNum; i++)
	{
		fin >> reachState;
		reachStates.insert(reachState);
	}

	// read avoid states
	fin >> avoidNum;
	for (unsigned int i = 0; i < avoidNum; i++)
	{
		fin >> avoidState;
		avoidStates.insert(avoidState);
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

	// add transitions
	// Format: state action cluster_size cluster_state1 ... cluster_stateN probability
	while (!fin.eof()) {
		fin >> cur;
		if (fin.eof())
			break;

		fin >> act >> clusterSize;

		std::set<MDP::State::StateID> cluster;
		for (unsigned int i = 0; i < clusterSize; i++)
		{
			unsigned int stateId;
			fin >> stateId;
			cluster.insert(stateId);
		}

		fin >> prob;

		if (avoidStates.find(cur) == avoidStates.end() && reachStates.find(cur) == reachStates.end())
			smdp.addTransition(cur, act, cluster, prob);
	}
	fin.close();
}

int main(int argc, char **argv)
{
	double eps = 1e-4;
	int iterationNum = -1;
	bool maxPolicy = true; //true = maximization and false = minimization
	
	if (argc < 2)
	{
		std::cout << std::endl;
		std::cout << "**** NEED SMDP MODEL ****" << std::endl;
		std::cout << "inputs: (SMDP model file name) NumberOfIterations(optional) epsilon(optional)" << std::endl;
		std::cout << std::endl;
		return 0;
	}

	/*if (strcmp(argv[1] , "maximize") && strcmp(argv[1] , "minimize"))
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
		maxPolicy = false;*/
	if (argc >= 3)
		iterationNum = atoi(argv[2]);
	if (argc >= 4)
		eps = atof(argv[3]);
	
/*	std::cout << std::endl;
	std::cout << "******************************" << std::endl;
	if (maxPolicy)
		std::cout << "maxPolicy = " << "maximize" << std::endl;
	else
		std::cout << "maxPolicy = " << "minimize" << std::endl;

	std::cout << "policyType = " << policyType << std::endl;
	std::cout << "Number of Iterations = " << iterationNum << std::endl;
	std::cout << "eps = " << eps << std::endl;
	std::cout << "******************************" << std::endl;
	std::cout << std::endl;*/

	
	//___________________________________________________________________________________________________
	// SETTING UP SMDP MODEL
	//---------------------------------------------------------------------------------------------------
	MDP::SMDP smdp;
	std::vector<MDP::State> vecState;
	std::vector<MDP::Action> vecAction;

	readFile(argv[1], smdp, vecState, vecAction);

	// check if smdp is valid
	smdp.isValid();
	//---------------------------------------------------------------------------------------------------

	//___________________________________________________________________________________________________
	// SMDP SET VALUE ITERATION
	//---------------------------------------------------------------------------------------------------
	MDP::SetValueIteration ivi(smdp);

	MDP::SMDP::Policy optimisticPolicy;
	MDP::SMDP::Policy pessimisticPolicy;
	std::vector<double> optimisticVals;
	std::vector<double> pessimisticVals;

	// set the dicount rate
	ivi.setDiscount(1.);

	// compute upper and lower satisfaction bounds
	ivi.computeOptimisticPolicy(optimisticPolicy, maxPolicy, optimisticVals, iterationNum, eps);
	ivi.computePessimisticPolicy(pessimisticPolicy, maxPolicy, pessimisticVals, iterationNum, eps);
	//--------------------------------------------------------------------------------------------------
	

	// print policy & bounds
	std::cout << std::endl;
	for (unsigned int s = 0; s < smdp.getNumStates(); s++)
	{
		int optAction = optimisticPolicy.find(s) != optimisticPolicy.end() ? optimisticPolicy[s] : -1;
		int pessAction = pessimisticPolicy.find(s) != pessimisticPolicy.end() ? pessimisticPolicy[s] : -1;
		double lower = (s < pessimisticVals.size()) ? pessimisticVals[s] : 0.0;
		double upper = (s < optimisticVals.size()) ? optimisticVals[s] : 0.0;

		std::cout << "state: " << s
			<< " | action_opt: " << optAction
			<< " | action_pess: " << pessAction
			<< " | lower: " << lower
			<< " | upper: " << upper << std::endl;
	}
	std::cout << std::endl;
	return 0;
}