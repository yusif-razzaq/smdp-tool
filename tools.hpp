#pragma once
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
#include <random>
#include <sstream>
#include <string>
#include <set>
#include <vector>
#include <sys/stat.h>
#include <smdp/SMDP.hpp>


struct InputMetadata
{
	unsigned int stateNum;
	unsigned int actionNum;
	unsigned int noiseNum;
	unsigned long randomSeed;
	std::string modelFormat;

	InputMetadata()
		: stateNum(0), actionNum(0), noiseNum(0), randomSeed(0), modelFormat("txt")
	{}
};

namespace
{
	long readProcStatusValueKB(const std::string& key)
	{
		std::ifstream fin("/proc/self/status");
		if (!fin)
			return -1;

		std::string line;
		while (std::getline(fin, line))
		{
			if (line.compare(0, key.size(), key) == 0)
			{
				std::istringstream iss(line.substr(key.size()));
				long value = -1;
				iss >> value;
				return value;
			}
		}

		return -1;
	}

	bool ensureDirectoryExists(const std::string& path)
	{
		struct stat st;
		if (stat(path.c_str(), &st) == 0)
			return S_ISDIR(st.st_mode);

		return mkdir(path.c_str(), 0755) == 0;
	}

	std::string pickBenchDirectory()
	{
		struct stat st;
		if (stat("bench", &st) == 0 && S_ISDIR(st.st_mode))
			return "bench";
		if (stat("../bench", &st) == 0 && S_ISDIR(st.st_mode))
			return "../bench";
		if (ensureDirectoryExists("bench"))
			return "bench";
		return "../bench";
	}

	std::string baseFilename(const std::string& path)
	{
		std::string::size_type slash = path.find_last_of("/");
		if (slash == std::string::npos)
			return path;
		return path.substr(slash + 1);
	}

	double safeAverage(const std::vector<double>& values)
	{
		if (values.empty())
			return 0.0;

		double sum = 0.0;
		for (size_t i = 0; i < values.size(); i++)
			sum += values[i];
		return sum / static_cast<double>(values.size());
	}

	void writeBenchJson(
		const std::string& outputPath,
		const std::string& modelFilename,
		const std::string& policyType,
		bool maxPolicy,
		int iterationNum,
		double eps,
		const InputMetadata& metadata,
		double buildMs,
		double solvePolicyMs,
		double buildInducedMs,
		double solveBoundsMs,
		long vmRssKB,
		long vmHwmKB,
		const MDP::SMDP::Policy& policy,
		const std::vector<double>& synthesizedValues,
		const std::vector<double>& lowerValues,
		const std::vector<double>& upperValues)
	{
		std::ofstream fout(outputPath.c_str());
		if (!fout)
		{
			std::cout << "Warning: could not write benchmark file: " << outputPath << std::endl;
			return;
		}

		const double totalMs = buildMs + solvePolicyMs + buildInducedMs + solveBoundsMs;
		const double lowerAvg = safeAverage(lowerValues);
		const double upperAvg = safeAverage(upperValues);

		fout << "{\n";
		fout << "  \"setup\": {\n";
		fout << "    \"model_file\": \"" << modelFilename << "\",\n";
		fout << "    \"model_name\": \"" << baseFilename(modelFilename) << "\",\n";
		fout << "    \"model_format\": \"" << metadata.modelFormat << "\",\n";
		fout << "    \"num_states\": " << metadata.stateNum << ",\n";
		fout << "    \"num_actions\": " << metadata.actionNum << ",\n";
		fout << "    \"num_noise\": " << metadata.noiseNum << ",\n";
		fout << "    \"random_seed\": " << metadata.randomSeed << ",\n";
		fout << "    \"policy_type\": \"" << policyType << "\",\n";
		fout << "    \"policy_direction\": \"" << (maxPolicy ? "maximize" : "minimize") << "\",\n";
		fout << "    \"iteration_limit\": " << iterationNum << ",\n";
		fout << "    \"epsilon\": " << eps << ",\n";
		fout << "    \"memory\": {\n";
		fout << "      \"vm_rss_kb\": " << vmRssKB << ",\n";
		fout << "      \"vm_hwm_kb\": " << vmHwmKB << "\n";
		fout << "    },\n";
		fout << "    \"timings_ms\": {\n";
		fout << "      \"build_smdp\": " << buildMs << ",\n";
		fout << "      \"solve_policy\": " << solvePolicyMs << ",\n";
		fout << "      \"build_induced_model\": " << buildInducedMs << ",\n";
		fout << "      \"solve_bounds\": " << solveBoundsMs << ",\n";
		fout << "      \"total\": " << totalMs << "\n";
		fout << "    },\n";
		fout << "    \"results_summary\": {\n";
		fout << "      \"num_policy_states\": " << policy.size() << ",\n";
		fout << "      \"avg_lower\": " << lowerAvg << ",\n";
		fout << "      \"avg_upper\": " << upperAvg << "\n";
		fout << "    }\n";
		fout << "  },\n";
		fout << "  \"states\": [\n";

		for (unsigned int s = 0; s < metadata.stateNum; s++)
		{
			int action = -1;
			MDP::SMDP::Policy::const_iterator it = policy.find(s);
			if (it != policy.end())
				action = static_cast<int>(it->second);

			const double synthesized = s < synthesizedValues.size() ? synthesizedValues[s] : 0.0;
			const double lower = s < lowerValues.size() ? lowerValues[s] : 0.0;
			const double upper = s < upperValues.size() ? upperValues[s] : 0.0;

			fout << "    {\"state_id\": " << s
				 << ", \"policy_action\": " << action
				 << ", \"synthesized_value\": " << synthesized
				 << ", \"lower_value\": " << lower
				 << ", \"upper_value\": " << upper << "}";

			if (s + 1 != metadata.stateNum)
				fout << ",";
			fout << "\n";
		}

		fout << "  ]\n";
		fout << "}\n";
	}

}