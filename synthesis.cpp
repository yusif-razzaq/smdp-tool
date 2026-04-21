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
	unsigned stateNum, actNum, termState, termNum, cur, act, dest;
	std::vector<unsigned int> stateTerm;
	double prob;
	std::ifstream fin (filename);

	if (!fin)
	{
		std::cout << "Could NOT open the file" << std::endl;
		return;
	}
	
	// read the first 3 numbers
	fin >> stateNum >> actNum >> termNum;

	//std::cout << "StateNum = " << stateNum << "; actNum = " << actNum << "; termNum = " << termNum << std::endl;

	// read terminal states
	for (unsigned int i =0; i< termNum; i++)
	{
		fin >> termState;
		//std::cout << termState << std::endl;
		stateTerm.push_back(termState);
	}

	// add smdp states with the correct value
	for (unsigned int i=0; i<stateNum; i++)
	{
		vecState.push_back(MDP::State(i));

		bool termFlag = false;
		for (unsigned int j=0 ; j<stateTerm.size(); j++)
		{
			if (stateTerm[j] == i)
			{
				termFlag = true;
				break;
			}
		}

		if (termFlag)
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
	while (!fin.eof())
	{
		fin >> cur;
		if (fin.eof())
			break;

		fin >> act >> dest >> prob;

		bool termFlag = false;

		//fin >> cur >> act >> dest >> pmin >> pmax;

		for (unsigned int i = 0; i < stateTerm.size(); i++)
		{
			if (stateTerm[i] == cur)
			{
				termFlag = true;
				break;
			}
		}

		if (!termFlag)
			smdp.addTransition(cur, act, {dest}, prob);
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
	MDP::SetValueIteration ivi(smdp);

	MDP::SMDP::Policy policy;
	std::vector<double> values;

	// set the dicount rate
	ivi.setDiscount(1.);

	// compute policy
	if (strcmp(policyType,"pessimistic") == 0)
		ivi.computePessimisticPolicy(policy, maxPolicy, values, iterationNum, eps);
	else
		ivi.computeOptimisticPolicy(policy, maxPolicy, values, iterationNum, eps);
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
	MDP::SetValueIteration ivi_smc(smc);

	MDP::SMDP::Policy smcPolicy;

	// set the dicount rate
	ivi_smc.setDiscount(1.);

	// compute policy
	if (strcmp(policyType,"pessimistic") == 0)
		ivi_smc.computeOptimisticPolicy(smcPolicy, maxPolicy, values, iterationNum, eps);
	else
		ivi_smc.computePessimisticPolicy(smcPolicy, maxPolicy, values, iterationNum, eps);

	//--------------------------------------------------------------------------------------------------
	

	// print policy & bounds
	std::cout << std::endl;
	for (MDP::SMDP::Policy::iterator it = policy.begin(); it != policy.end(); it++)
	{
		int mu = it->second;

		std::cout << it->first << " " << mu << " " << values[it->first] << std::endl;
	}
	std::cout << std::endl;
	return 0;
}