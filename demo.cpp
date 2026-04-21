#include <smdp/SMDP.hpp>
#include <smdp/SetValueIteration.hpp>
#include <cstdlib>
#include <cstring>


int main(int argc, char **argv)
{
	char* policyType;
	double eps = 1e-4;
	int iterationNum = -1;
	bool maxPolicy = true;
	
	if (argc < 3)
	{
		std::cout << std::endl;
		std::cout << "**** need to specify a policy type (maximiz/minimize pessimistic/optimistic) ****" << std::endl;
		std::cout << "inputs: (maximize/minimize) (pessimistic/optimistic) NumberOfIterations(optional) epsilon(optional)" << std::endl;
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
	if (argc >= 4)
		iterationNum = atoi(argv[3]);
	if (argc >= 5)
		eps = atof(argv[4]);
	
	//___________________________________________________________________________________________________
	// SETTING UP SMDP MODEL
	//---------------------------------------------------------------------------------------------------
	MDP::SMDP smdp;

	unsigned int stateNum = 3;
	unsigned int actionNum = 2;
	std::vector<MDP::State> vecState;
	std::vector<MDP::Action> vecAction;
	MDP::SMDP::Policy policy;

	// add states to smdp with cost 0 every where and cost 1 at the terminal states
	for (unsigned int i = 0; i < stateNum; i++)
	{
		vecState.push_back(MDP::State(i));

		if(i<stateNum-1)
			smdp.addState(&vecState[i]);
		else
			smdp.addState(&vecState[i],1.0);
	}

	// add actions to bmpd
	for (unsigned int i =0; i < actionNum; i++)
	{
		vecAction.push_back(MDP::Action(i));
		smdp.addAction(&vecAction[i]);
	}

	// add the tranistion probabilities to smdp
	for (unsigned int i =0; i <stateNum -1 ;i++)
	{
		for(unsigned int j=0; j<actionNum; j++)
		{
			for(unsigned int k=0; k<stateNum;k++)
			{
				//smdp.addTransition(i, j, k, .1, .9);
				if (i==0 && k==1 && j == 0)
					smdp.addTransition(i, j, {k}, .1);
				else if (i==0 && k==2 && j == 0)
					smdp.addTransition(i, j, {k}, .8);
				else if (i==1 && k==0 && j == 0)
					smdp.addTransition(i, j, {k}, .5);
				else if (i==1 && k==2 && j == 0)
					smdp.addTransition(i, j, {k}, .4);
				else if (i==2 && k==0 && j == 0)
					smdp.addTransition(i, j, {k}, .8);
				else if (i==2 && k==1 && j == 0)
					smdp.addTransition(i, j, {k}, .1);
				else if (i==0 && k==1 && j == 1)
					smdp.addTransition(i, j, {k}, .7);
				else if (i==0 && k==2 && j == 1)
					smdp.addTransition(i, j, {k}, .2);

			}
		}
	}

	// check if bmpd is valid
	smdp.isValid();
	//---------------------------------------------------------------------------------------------------

	//___________________________________________________________________________________________________
	// SMDP INTERVAL VALUE ITERATION
	//---------------------------------------------------------------------------------------------------
	MDP::SetValueIteration ivi(smdp);

	std::vector<double> values;

	// set the dicount rate
	ivi.setDiscount(1.);

	//compute policy.  maxVals and minVals are the upper and lower bounds of transitin probabilties
	if (strcmp(policyType,"pessimistic") == 0)
		ivi.computePessimisticPolicy(policy, maxPolicy, values, iterationNum, eps);
	else
		ivi.computeOptimisticPolicy(policy, maxPolicy, values, iterationNum, eps);
	//------------------------------------------------------------------------------------------------


	//___________________________________________________________________________________________________
	// SETTING UP SMC
	// build an SMC (new SMDP) with the computed policy to find the lower bounds for optimistic or upper bounds for pessimistic
	//---------------------------------------------------------------------------------------------------
	MDP::SMDP smc;

	// add states to IMC with cost 0 every where and cost 1 at the terminal states
	for (unsigned int i = 0; i < stateNum; i++)
	{
		vecState.push_back(MDP::State(i));

		if(i<stateNum-1)
			smc.addState(&vecState[i]);
		else
			smc.addState(&vecState[i], 1.0);
	}

	// add actions
	MDP::Action smcAction = 0;
	smc.addAction(&smcAction);

	// add the tranistion probabilities to smc
	for (MDP::SMDP::Policy::iterator it = policy.begin(); it != policy.end(); it++)
	{
		std::vector<std::set<MDP::State::StateID>> dest = smdp.getDestinations(it->first, it->second);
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

	//compute policy.  maxVals and minVals are the upper and lower bounds of transitin probabilties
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
		//std::cout << it->first << " " << mu << " [" << values[it->first] << "," << values[it->first] << "]" << std::endl;		
		//std::cout << smdp.getCost(it->first) << std::endl;
	}
	std::cout << std::endl;
	return 0;
}