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
	while (!fin.eof()) {
		fin >> cur;
		if (fin.eof())
			break;

		fin >> act >> dest >> prob;

		bool termFlag = false;

		//fin >> cur >> act >> dest >> pmin >> pmax;

		for (unsigned int i = 0; i < stateTerm.size(); i++) {
			if (stateTerm[i] == cur) {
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

	MDP::SMDP::Policy policy;
	std::vector<double> values;

	// set the dicount rate
	ivi.setDiscount(1.);

	// compute values for the optimistic case
	ivi.computeOptimisticPolicy(policy, maxPolicy, values, iterationNum, eps);

	// compute values for the pessimistic case
	ivi.computePessimisticPolicy(policy, !maxPolicy, values, iterationNum, eps);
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