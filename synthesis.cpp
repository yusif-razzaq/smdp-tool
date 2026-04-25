#include <smdp/SMDP.hpp>
#include <smdp/SetValueIteration.hpp>
#include <algorithm>
#include <chrono>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <cerrno>
#include <fstream>
#include <iostream>
#include <map>
#include <limits>
#include <sstream>
#include <string>
#include <set>
#include <vector>
#include <sys/stat.h>
#include "tools.hpp"

std::vector<std::string> splitCsvLine(const std::string& line)
{
	std::vector<std::string> tokens;
	std::stringstream ss(line);
	std::string token;
	while (std::getline(ss, token, ','))
	{
		std::stringstream ts(token);
		std::string trimmed;
		ts >> trimmed;
		if (!trimmed.empty())
			tokens.push_back(trimmed);
	}
	return tokens;
}

std::set<MDP::State::StateID> randomSuccessorCluster(unsigned int stateNum, std::mt19937& rng)
{
	const unsigned int maxSucc = std::min(5u, stateNum);
	const unsigned int minSucc = std::min(2u, maxSucc);

	std::uniform_int_distribution<unsigned int> sizeDist(minSucc, maxSucc);
	const unsigned int clusterSize = sizeDist(rng);

	std::vector<unsigned int> pool;
	pool.reserve(stateNum);
	for (unsigned int i = 0; i < stateNum; i++)
		pool.push_back(i);

	std::shuffle(pool.begin(), pool.end(), rng);

	std::set<MDP::State::StateID> cluster;
	for (unsigned int i = 0; i < clusterSize; i++)
		cluster.insert(pool[i]);

	return cluster;
}
	
void readCSVFile(const char* filename, MDP::SMDP &smdp,
	std::vector<MDP::State>& vecState, std::vector<MDP::Action>& vecAction,
	InputMetadata& metadata, unsigned long randomSeed)
{
	std::ifstream fin(filename);
	if (!fin)
	{
		std::cout << "Could NOT open CSV file" << std::endl;
		return;
	}

	std::string line;
	if (!std::getline(fin, line))
	{
		std::cout << "Invalid CSV format: missing header line" << std::endl;
		return;
	}

	std::vector<std::string> header = splitCsvLine(line);
	if (header.size() != 3)
	{
		std::cout << "Invalid CSV format: first line must be num_states,num_actions,num_noise" << std::endl;
		return;
	}

	const unsigned int stateNum = static_cast<unsigned int>(std::atoi(header[0].c_str()));
	const unsigned int actNum = static_cast<unsigned int>(std::atoi(header[1].c_str()));
	const unsigned int noiseNum = static_cast<unsigned int>(std::atoi(header[2].c_str()));
	metadata.stateNum = stateNum;
	metadata.actionNum = actNum;
	metadata.noiseNum = noiseNum;
	metadata.randomSeed = randomSeed;
	metadata.modelFormat = "csv";

	if (!std::getline(fin, line))
	{
		std::cout << "Invalid CSV format: missing noise probability line" << std::endl;
		return;
	}

	std::vector<std::string> probTokens = splitCsvLine(line);
	if (probTokens.size() != noiseNum)
	{
		std::cout << "Invalid CSV format: noise probability count " << probTokens.size() << " does not match num_noise " << noiseNum << std::endl;
		return;
	}

	// States with no outgoing rows are treated as absorbing reach states.
	for (unsigned int i = 0; i < stateNum; i++)
	{
		vecState.push_back(MDP::State(i));
		smdp.addState(&vecState[i], 1.0);
	}

	for (unsigned int i = 0; i < actNum; i++)
	{
		vecAction.push_back(MDP::Action(i));
		smdp.addAction(&vecAction[i]);
	}

	std::vector<double> noiseProb(noiseNum, 0.0);
	for (unsigned int i = 0; i < noiseNum; i++)
		noiseProb[i] = std::atof(probTokens[i].c_str());

	while (std::getline(fin, line))
	{
		if (line.empty())
			continue;

		std::vector<std::string> tokens = splitCsvLine(line);
		if (tokens.size() < 4)
			continue;

		const unsigned int state = static_cast<unsigned int>(std::atoi(tokens[0].c_str())) - 1; // Assuming states are 1-indexed in CSV
		const unsigned int action = static_cast<unsigned int>(std::atoi(tokens[1].c_str())) - 1; // Assuming actions are 1-indexed in CSV
		const unsigned int noise = static_cast<unsigned int>(std::atoi(tokens[2].c_str())) - 1; // Assuming noise levels are 1-indexed in CSV

		if (state >= stateNum || action >= actNum || noise >= noiseNum)
			continue;

		std::set<MDP::State::StateID> cluster;
		for (size_t i = 3; i < tokens.size(); ++i)
		{
			const unsigned int successor = static_cast<unsigned int>(std::atoi(tokens[i].c_str())) - 1;
			if (successor >= stateNum)
			{
				std::cout << "Invalid successor state id " << tokens[i] << std::endl;
				return;
			}
			cluster.insert(successor);
		}

		if (cluster.empty())
		{
			std::cout << "Invalid CSV format: transition row must include at least one successor state" << std::endl;
			return;
		}
		
		const double p = noiseProb[noise];
		smdp.addTransition(state, action, cluster, p);
		smdp.setValue(state, 0.0); // Assuming the cost is the noise probability for this transition
	}

	smdp.setValue(stateNum - 1, 0.0); // Assuming the last state is an avoid state

	// Normalize probabilities for each (state, action) to ensure valid distributions.
	// for (size_t i = 0; i < transitions.size(); i++)
	// {
	// 	const std::pair<unsigned int, unsigned int> key =
	// 		std::make_pair(transitions[i].state, transitions[i].action);
	// 	const double total = pairTotals[key];
	// 	if (total <= 0.0)
	// 		continue;

	// 	smdp.addTransition(transitions[i].state, transitions[i].action,
	// 		transitions[i].cluster, transitions[i].prob / total);
	// }
}

void readFile(const char* filename, MDP::SMDP &smdp,
	std::vector<MDP::State>& vecState, std::vector<MDP::Action>& vecAction,
	InputMetadata& metadata)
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
	metadata.stateNum = stateNum;
	metadata.actionNum = actNum;
	metadata.noiseNum = 0;
	metadata.randomSeed = 0;
	metadata.modelFormat = "txt";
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
	unsigned long randomSeed = 0;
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
	if (argc >= 7)
		randomSeed = std::strtoul(argv[6], NULL, 10);

	typedef std::chrono::steady_clock Clock;
	auto tStart = Clock::now();
	
	//___________________________________________________________________________________________________
	// SETTING UP SMDP MODEL
	//---------------------------------------------------------------------------------------------------
	MDP::SMDP smdp;
	std::vector<MDP::State> vecState;
	std::vector<MDP::Action> vecAction;
	InputMetadata metadata;

	const std::string modelFile(modelFilename);
	auto tBuildStart = Clock::now();
	if (modelFile.size() >= 4 && modelFile.substr(modelFile.size() - 4) == ".csv")
	{
		if (randomSeed == 0)
			randomSeed = static_cast<unsigned long>(std::random_device{}());
		readCSVFile(modelFilename, smdp, vecState, vecAction, metadata, randomSeed);
	}
	else
		readFile(modelFilename, smdp, vecState, vecAction, metadata);

	// check if smdp is valid
	smdp.isValid();
	auto tBuildEnd = Clock::now();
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
	auto tSolvePolicyStart = Clock::now();
	if (strcmp(policyType,"pessimistic") == 0)
		svi.computePessimisticPolicy(policy, maxPolicy, values, iterationNum, eps);
	else
		svi.computeOptimisticPolicy(policy, maxPolicy, values, iterationNum, eps);
	auto tSolvePolicyEnd = Clock::now();

	// Preserve synthesized values before evaluating the induced model.
	std::vector<double> synthesizedValues = values;
	//--------------------------------------------------------------------------------------------------


	//___________________________________________________________________________________________________
	// SETTING UP SMC
	// build an SMC (new SMDP) with the computed policy to find the lower bounds for optimistic or upper bounds for pessimistic
	//---------------------------------------------------------------------------------------------------
	MDP::SMDP smc;
	auto tBuildInducedStart = Clock::now();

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
		const std::vector<MDP::SMDP::CompactTransition>& transitions = smdp.getCompactTransitions(it->first, it->second);
		for (unsigned int i = 0; i < transitions.size(); i++)
		{
			const std::set<MDP::State::StateID> destination(
				transitions[i].destinationStates.begin(), transitions[i].destinationStates.end());
			smc.addTransition(it->first, 0, destination, transitions[i].probability);
		}
	}
	auto tBuildInducedEnd = Clock::now();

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
	auto tSolveBoundsStart = Clock::now();
	svi_smc.computePessimisticPolicy(smcPolicyLower, maxPolicy, lowerValues, iterationNum, eps);
	svi_smc.computeOptimisticPolicy(smcPolicyUpper, maxPolicy, upperValues, iterationNum, eps);
	auto tSolveBoundsEnd = Clock::now();

	//--------------------------------------------------------------------------------------------------

	const double buildMs = std::chrono::duration_cast<std::chrono::microseconds>(tBuildEnd - tBuildStart).count() / 1000.0;
	const double solvePolicyMs = std::chrono::duration_cast<std::chrono::microseconds>(tSolvePolicyEnd - tSolvePolicyStart).count() / 1000.0;
	const double buildInducedMs = std::chrono::duration_cast<std::chrono::microseconds>(tBuildInducedEnd - tBuildInducedStart).count() / 1000.0;
	const double solveBoundsMs = std::chrono::duration_cast<std::chrono::microseconds>(tSolveBoundsEnd - tSolveBoundsStart).count() / 1000.0;
	const long vmRssKB = readProcStatusValueKB("VmRSS:");
	const long vmHwmKB = readProcStatusValueKB("VmHWM:");

	const std::string benchDir = pickBenchDirectory();
	if (!ensureDirectoryExists(benchDir))
		std::cout << "Warning: could not create benchmark directory: " << benchDir << std::endl;

	char tsBuf[32];
	std::time_t now = std::time(NULL);
	std::tm* tmNow = std::localtime(&now);
	if (tmNow)
		std::strftime(tsBuf, sizeof(tsBuf), "%Y%m%d-%H%M%S", tmNow);
	else
		std::snprintf(tsBuf, sizeof(tsBuf), "unknown-time");

	const std::string benchPath =
		benchDir + "/" + std::string(tsBuf) + ".json";

	writeBenchJson(
		benchPath,
		modelFile,
		policyType,
		maxPolicy,
		iterationNum,
		eps,
		metadata,
		buildMs,
		solvePolicyMs,
		buildInducedMs,
		solveBoundsMs,
		vmRssKB,
		vmHwmKB,
		policy,
		synthesizedValues,
		lowerValues,
		upperValues);

	// print policy & bounds
	if (false) {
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
	}

	std::cout << "benchmark json: " << benchPath << std::endl;
	std::cout << std::endl;
	auto tEnd = Clock::now();
	(void)tStart;
	(void)tEnd;
	return 0;
}