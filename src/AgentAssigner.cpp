#pragma once

#include <climits>
#include <string>
#include <vector>
#include <cstdio>
#include <queue>
#include <iostream>
#include <set>
#include <stack>
#include <chrono>
#include <random>
#include "CBSHelper.h"
#include "AgentAssigner.h"
#include <tuple>
#include "TPG.h"
#include <random>
#include <chrono>
#include "common.h"
#include "Matcher.h"
#include <nlohmann/json.hpp>





bool AgentAssigner::readMapFile(std::string &file, std::vector<std::vector<int>> &map)
{
	freopen(file.c_str(), "r", stdin);
	// pass info
	for (int i = 0; i < 4; ++i)
	{
		scanf("%[^\n]", &buff);
		getchar();
	}

	memset(buff, 0, sizeof(buff));
	map.clear();
	// read map
	while (scanf("%s", buff) != EOF)
	{
		getchar();
		int len = strlen(buff);
		if (len == 0)
			break;
		std::vector<int> line;
		for (int i = 0; i < len; ++i)
		{
			if (buff[i] == '.' || buff[i] == 'R')
			{
				line.push_back(0);
			}
			else if (buff[i] == '@')
			{
				line.push_back(1);
			}
			else
			{
				line.push_back(2);
			}
		}
		map.push_back(line);
	}
	fclose(stdin);
	// check size
	rowNum = map.size();
	colNum = map[0].size();
	for (int i = 1; i < rowNum; ++i)
	{
		if (map[i].size() != map[i - 1].size())
		{
			return false;
		}
	}
	if (rowNum == 0 || colNum == 0)
	{
		return false;
	}
	return true;
}

bool AgentAssigner::readTaskFile(std::string &file, std::vector<std::pair<std::pair<int, int>, std::pair<int, int>>> &task,
								 std::vector<std::pair<int, int>> &agent)
{
	std::ifstream infile(file);
	if (!infile.is_open())
	{
		std::cerr << "Unable to open file: " << file << std::endl;
		return false;
	}

	std::string line;
	// read task
	std::getline(infile, line);
	int task_num = std::stoi(line);
	for (int i = 0; i < task_num; ++i)
	{
		std::getline(infile, line);
		std::istringstream iss(line);
		int sx, sy, gx, gy;
		iss >> sx >> sy >> gx >> gy;
		task.emplace_back(std::make_pair(std::make_pair(sx, sy), std::make_pair(gx, gy)));
	}

	// read agent
	std::getline(infile, line); // skip the title line
	for (int i = 0; i < agentNum; ++i)
	{
		std::getline(infile, line);
		std::istringstream iss(line);
		std::string temp;
		int sx, sy;
		for (int j = 0; j < 4; ++j)
		{
			iss >> temp; // skip the first 4 items
		}
		iss >> sx >> sy;
		agent.emplace_back(std::make_pair(sx, sy));
	}

	infile.close();
	return true;
}


void AgentAssigner::getShelfTraj(vector<vector<pair<int, int>>> &rawSolution, string solution)
{
	std::vector<std::vector<int>> map; // 0: empty;1: shelf; 2:obstacle
	std::vector<std::pair<std::pair<int, int>, std::pair<int, int>>> task;

	// ---------------- Read info and init the shelf MAPF plan ----------------
	bool flagMap = readMapFile(rawMapFile, map);
	bool flagTask = readTaskFile(rawAgentFile, task, agent);
	if (!flagMap || !flagTask)
	{
		if (!flagMap)
		{
			std::cerr << "invalid map" << std::endl;
			exit(1);
		}
		if (!flagTask)
		{
		std:
			cerr << "invalid task" << std::endl;
			exit(2);
		}
	}
	rowNum = map.size();
	colNum = map[0].size();
	rawMap = map;
	rawTask = task;
	vector<vector<pair<pair<pair<int, int>, pair<int, int>>, int>>> rawConstraints;
	// if there's obstacle then lowMap = true, else lowMap = false
	std::vector<std::vector<bool>> lowMap;
	lowMap.resize(rowNum, std::vector<bool>(colNum, false));
	// add safe locations
	for (auto oneAgent : agent)
	{
		lowMap[oneAgent.first][oneAgent.second] = true;
		parkLoc.push_back(oneAgent);
	}
	// add empty shelves
	set<pair<int, int>> task_loc;
	for (auto &oneTask : task)
	{
		task_loc.insert(oneTask.first);
	}
	for (int i = 0; i < rowNum; ++i)
	{
		for (int j = 0; j < colNum; ++j)
		{
			if (map[i][j] && !task_loc.count(make_pair(i, j)))
			{
				task.push_back(make_pair(make_pair(i, j), make_pair(i, j)));
			}
		}
	}

	// Check if solution file exists and read JSON solution
	if (solution != "")
	{
		std::ifstream solutionFile(solution);
		if (solutionFile.good())
		{
			solutionFile.close();
		
			// Read JSON solution file
			std::ifstream in(solution);
			if (!in.is_open()) {
				std::cerr << "Unable to open solution json file: " << solution << std::endl;
				exit(1);
			}

			nlohmann::json json_log;
			in >> json_log;
			in.close();

			// Extract paths from JSON (matching the output format you provided)
			if (json_log.contains("paths")) {
				const auto& paths_json = json_log["paths"];
				
				// Get the number of agents from the paths
				taskNum = paths_json.size();
				rawSolution.resize(taskNum);
				
				// For each agent, get its solution path
				for (int i = 0; i < taskNum; ++i) {
					std::string task_id = std::to_string(i);
					const auto& path = paths_json[task_id];
					rawSolution[i].clear();
					
					for (const auto& step : path) {
						if (step.size() >= 2) {
							int x = step[0];
							int y = step[1];
							rawSolution[i].emplace_back(std::make_pair(x, y));
						}
					}
				}
				
				return; // Exit early since we have the solution
			} else {
				std::cerr << "JSON file does not contain 'paths' field" << std::endl;
				exit(1);
			}
		}
	}
	else{
		// shuffle tasks to add randomness, then robustness
		if (randomStart)
		{
			std::shuffle(task.begin(), task.end(), g);
		}
		// run for main track
		bool rawSucc = runCBS(lowMap, task, rawConstraints, rawSolution, true);
		mapfTime = std::chrono::duration<double>(std::chrono::system_clock::now() - program_start_time).count();
		if (!rawSucc)
		{
			exit(1);
		}
	}


}


AgentAssigner::AgentAssigner(std::string _m, std::string _a, std::string solution, int _k, bool _bal, bool _skp, int _fut, bool _usepp, bool _priorpp,
							 bool _nocycle, bool _mlapp, CBSHelper &_c, std::mt19937 _g, bool initR, bool logAll, 
							 int switch_option, bool complete, int option, bool replan_all, bool adv_est,
							 int overhead, int traj_replan_option, int heap_threshold, int single_replan_option,
							 int heu_option, int framework_option, int sipp_option):
							 rawMapFile(_m), rawAgentFile(_a), agentNum(_k), cbs(_c), balancedMatch(_bal), skipConflict(_skp), futureSteps(_fut), usePP(_usepp), priorPP(_priorpp), nocycle(_nocycle), MLAPP(_mlapp), g(_g),
							 SWITCH_OPTION(switch_option), COMPLETE(complete), ASSIGNMENT_OPTION(option), REPLAN_ALL(replan_all), ADV_EST(adv_est),
							 pickup_offset(overhead), release_offset(overhead), TRAJ_REPLAN_OPTION(traj_replan_option), heap_threshold(heap_threshold), SINGLE_REPLAN_OPTION(single_replan_option),
							 DIS_OPTION(heu_option), FRAMEWORK_OPTION(framework_option), SIPP_OPTION(sipp_option)
{
	program_start_time = std::chrono::system_clock::now();
	roundedMatch = balancedMatch;
	agents_heap.set_trial_threshold(heap_threshold);

	// ---------------- Init taskTrajInfo ----------------
	vector<vector<pair<int, int>>> rawSolution;
	getShelfTraj(rawSolution, solution);


	vector<vector<vector<pair<int, int>>>> sameLoc(
		rowNum, vector<vector<pair<int, int>>>(
					colNum, vector<pair<int, int>>(0))); // save when one agent pass a location(vetex) in this solution
	// save path
	vector<vector<pair<int, int>>> simp_rawSolution(rawSolution.size());
	// simplify rawSolution and init taskTrajInfo
	std::map<tuple<int, int>, tuple<int, int>> oriTaskStep2simpTaskStep;
	// simplify rawSolution
	taskNum = rawSolution.size();
	for (int j = 0; j < rawSolution.size(); j++)
	{
		auto innerVec = rawSolution[j];
		if (innerVec.empty())
			continue;

		std::vector<std::pair<int, int>> simplified;
		simplified.push_back(innerVec[0]);
		oriTaskStep2simpTaskStep[make_pair(j, 0)] = make_tuple(j, simplified.size() - 1);
		for (size_t i = 1; i < innerVec.size(); ++i)
		{
			// If current element is the same as the last one in simplified, skip
			if (innerVec[i] == simplified.back())
			{
				oriTaskStep2simpTaskStep[make_pair(j, i)] = make_tuple(j, simplified.size() - 1);
				continue;
			}
			else
			{
				simplified.push_back(innerVec[i]);
				oriTaskStep2simpTaskStep[make_pair(j, i)] = make_tuple(j, simplified.size() - 1);
			}
		}
		simp_rawSolution[j] = simplified;
	}
	taskTrajInfo.resize(simp_rawSolution.size());
	for (int i = 0; i < simp_rawSolution.size(); ++i)
	{
		taskTrajInfo[i].resize(simp_rawSolution[i].size());
		for (int j = 0; j < simp_rawSolution[i].size(); ++j)
		{
			taskTrajInfo[i][j].loc = simp_rawSolution[i][j];
		}
	}

	for (int i = 0; i < rawSolution.size(); ++i)
	{
		for (int j = 0; j < rawSolution[i].size(); ++j)
		{
			int x = rawSolution[i][j].first;
			int y = rawSolution[i][j].second;
			sameLoc[x][y].push_back(make_pair(-j, i));
		}
	}

	// add dep
	for (int i = 0; i < rowNum; ++i)
	{
		for (int j = 0; j < colNum; ++j){
			if (sameLoc[i][j].size() > 1)
			{
				sort(sameLoc[i][j].begin(), sameLoc[i][j].end());

				for (int l = 0; l < sameLoc[i][j].size() - 1; ++l)
				{
					int pointLID = sameLoc[i][j][l].second;
					int pointLTime = -sameLoc[i][j][l].first;
					for (int r = l + 1; r < sameLoc[i][j].size(); ++r)
					{
						int pointRID = sameLoc[i][j][r].second;
						int pointRTime = -sameLoc[i][j][r].first;
						if (pointLID != pointRID)
						{

							auto simp_pointL = oriTaskStep2simpTaskStep[make_pair(pointLID, pointLTime)];
							auto simp_pointR = oriTaskStep2simpTaskStep[make_pair(pointRID, pointRTime)];
							if (find(taskTrajInfo[get<0>(simp_pointL)][get<1>(simp_pointL)].deps.begin(), taskTrajInfo[get<0>(simp_pointL)][get<1>(simp_pointL)].deps.end(), make_pair(get<0>(simp_pointR), get<1>(simp_pointR))) != taskTrajInfo[get<0>(simp_pointL)][get<1>(simp_pointL)].deps.end())
							{
								continue;
							}

							if (find(taskTrajInfo[get<0>(simp_pointL)][get<1>(simp_pointL)].deps.begin(), taskTrajInfo[get<0>(simp_pointL)][get<1>(simp_pointL)].deps.end(), make_pair(get<0>(simp_pointR), get<1>(simp_pointR))) == taskTrajInfo[get<0>(simp_pointL)][get<1>(simp_pointL)].deps.end())
							{
								taskTrajInfo[get<0>(simp_pointL)][get<1>(simp_pointL)].deps.emplace_back(make_pair(get<0>(simp_pointR), get<1>(simp_pointR)));
							}
							
						}
					}
				}
			}
		}
	}

	
	// ---------------- initilize graph; taskStep2id; id2taskStep ----------------
	int vertexID = 0;
	for (int i = 0; i < simp_rawSolution.size(); ++i)
	{
		for (int j = 0; j < simp_rawSolution[i].size(); ++j)
		{
			taskStep2id[make_tuple(i, j)] = vertexID;
			id2taskStep[vertexID] = make_tuple(i, j);
			vertexID += 1;
		}
	}
	// add type 1 depdencny
	for (int i = 0; i < taskNum; ++i)
	{
		for (int j = 0; j < taskTrajInfo[i].size(); ++j)
		{
			if (j > 0)
			{
				int from_id = taskStep2id[make_tuple(i, j - 1)];
				int to_id = taskStep2id[make_tuple(i, j)];
				curr_graph.addEdge(from_id, to_id);
			}
		}
	}
	// add type 2 depdencny
	for (int i = 0; i < taskNum; ++i)
	{
		for (int j = 0; j < taskTrajInfo[i].size(); ++j)
			if (taskTrajInfo[i][j].deps.size() > 0)
			{
				for (auto dep : taskTrajInfo[i][j].deps)
				{
					int fromID = taskStep2id[make_tuple(dep.first, dep.second + one_robust_offset)];
					int toVertexID = taskStep2id[make_tuple(i, j)];
					curr_graph.addEdge(fromID, toVertexID);
				}
			}
	}
	if (curr_graph.hasCycle())
	{
		exit(1);
	}

	// initilize trajStep_Sat_Lastest
	for (int i = 0; i < taskTrajInfo.size(); ++i)
	{
		trajStep_Sat_Lastest[make_pair(i, 0)] = INT_MAX; // the first step is always satisfied
		trajStep_Sat_Earliest[make_pair(i, 0)] = 0; // the first step is always satisfied
		for (int j = 1; j < taskTrajInfo[i].size(); ++j)
		{
			trajStep_Sat_Lastest[make_pair(i, j)] = INT_MAX;
			trajStep_Sat_Earliest[make_pair(i, j)] = INT_MAX;
		}
	}

	// initilize variables
	agentIdle = vector<bool>(agentNum, false);
	taskStopStep.resize(taskNum, 0);
	agent_avail_time.resize(agentNum, 0);
	agent_prePaths.resize(agentNum);
	agentPickupLen.resize(agentNum, 0);
	agentCarryLen.resize(agentNum, 0);
	agentDummyLen.resize(agentNum, 0);
	agent_Paths.resize(agentNum);
	agent_prePaths.resize(agentNum);
	agentCarryingStep.resize(agentNum);
	agentRelease.resize(agentNum, false);
	taskPlannedStep.resize(taskNum, 0);
	agentDummyPaths.resize(agentNum);
	task_startStep_in_graph.resize(taskNum, 0);
	agent_assignTask.resize(agentNum, -1);
	pre_task_avail_time.resize(taskNum, INT_MAX);
	pre_taskPlannedStep.resize(taskNum, 0);

	if (taskNum > 1000){
		large_scale_speedUp = true;
	}

	for (int i = 0; i < agentNum; ++i)
	{
		resultTrack.push_back(vector<std::tuple<pair<int, int>, int, int, int>>(1, std::make_tuple(parkLoc[i], -2, -1, -1)));
	}
	// init lowMap_with_shelves with agent location and finisehed shelves as static obstacles
	lowMap_with_shelves = vector<vector<bool>>(rowNum, vector<bool>(colNum, false));
	for (auto oneAgent : agent)
	{
		lowMap_with_shelves[oneAgent.first][oneAgent.second] = true;
	}
	for (int shelf_i = 0; shelf_i < taskNum; ++shelf_i)
	{
		if (taskPlannedStep[shelf_i] == taskTrajInfo[shelf_i].size() - 1)
		{
			finished_shelves.insert(shelf_i);
			auto shelf_loc = taskTrajInfo[shelf_i].back().loc;
			lowMap_with_shelves[shelf_loc.first][shelf_loc.second] = true;
		}
	}
	updateVertexTime(vertex_time, estimate_makespan);


	init_time = std::chrono::duration<double>(std::chrono::system_clock::now() - program_start_time).count();
}


void AgentAssigner::printTraj()
{
}


void AgentAssigner::printTrajTillPark()
{
	auto program_time = std::chrono::duration<double>(std::chrono::system_clock::now() - program_start_time).count();
	int makespan = 0;
	int sum_of_cost = 0;
	int agent_travel_time = 0;
	int pickup_count = 0;
	for (int i = 0; i < resultTrack.size(); ++i)
	{
		makespan = max(makespan, (int)resultTrack[i].size());
		sum_of_cost += resultTrack[i].size();
		// add agentDummyPaths to make all path the same length
		for (auto & loc : agentDummyPaths[i]){
			resultTrack[i].push_back({loc, -2, -1, -1});
		}

		for (int t = 0; t < resultTrack[i].size(); ++t)
		{
			auto one_state_info = resultTrack[i][t];
			int state = get<1>(one_state_info);
			if (state == -1){
				agent_travel_time += 1;
			}
			if (t > 0 && state >= 0 && get<1>(resultTrack[i][t-1]) < 0){
				pickup_count += 1;
			}
		}
	}

	int traj_sum = 0;
	for (int i = 0; i < taskTrajInfo.size(); ++i)
	{
		traj_sum += taskTrajInfo[i].size();
	}

	int rearrage_shelf_num = 0;
	for (int taskID = 0; taskID < taskNum; ++taskID)
	{
		if (taskTrajInfo[taskID][0].loc != taskTrajInfo[taskID].back().loc)
		{
			rearrage_shelf_num += 1;
		}
	}

	int pickup_droppoff_overhead = (pickup_offset + 1) * pickup_count + (release_offset + 1) * pickup_count - rearrage_shelf_num * 2;

	cout << "sum_of_cost : " << sum_of_cost << " makespan : " << makespan  << " agent_travel_time : " << agent_travel_time << " pickup_count : " << pickup_count << " rearrage_shelf_num : " << rearrage_shelf_num << " pickup_droppoff_overhead : " << pickup_droppoff_overhead  << " traj_sum : " << traj_sum << " gap : " << sum_of_cost - traj_sum 
		<< " runtime : " << program_time << " agent_path_finding_time : " << agent_path_finding_time << " init_sol_time : " << init_sol_time << " init_time : " << init_time << endl;
}

bool AgentAssigner::Run()
{
	while (finished_shelves.size() < taskNum)
	{
		TaskAssignment();

		if (FRAMEWORK_OPTION == 0){
			PlanPaths();
		}
		else if (FRAMEWORK_OPTION == 1){
			PlanPathsSep(SWITCH_OPTION, TRAJ_REPLAN_OPTION);
		}

		UpdateDepGraph();


	}

	printTrajTillPark();

	return true;
}



void AgentAssigner::PlanPathsSep(int SWITCH_copy, int TRAJ_REPLAN_copy){

	SWITCH_OPTION = 0;
	TRAJ_REPLAN_OPTION = 0;
	PlanPaths();
	if (SWITCH_copy > 0 && TRAJ_REPLAN_copy == 0)
	{
		SWITCH_OPTION = SWITCH_copy;
		agents_heap.makeAllMovable();
		PlanPaths();
	}
	else if (TRAJ_REPLAN_copy > 0 && SWITCH_copy == 0)
	{
		TRAJ_REPLAN_OPTION = TRAJ_REPLAN_copy;
		agents_heap.makeAllMovable();
		PlanPaths();
	}
	else if (TRAJ_REPLAN_copy > 0 && SWITCH_copy > 0)
	{
		SWITCH_OPTION = SWITCH_copy;
		TRAJ_REPLAN_OPTION = TRAJ_REPLAN_copy;
		agents_heap.makeAllMovable();
		PlanPaths();
	}
	SWITCH_OPTION = SWITCH_copy;
	TRAJ_REPLAN_OPTION = TRAJ_REPLAN_copy;

}


// udpate matched result stores in global variable --- agent_assignTask
void AgentAssigner::TaskAssignment()
{
	// get the current carrying task and its assigned agent
	map<int,int> task_carryingAgent;
	for (auto& agent : agents_heap.getAllAgents()) {
		task_carryingAgent[get<2>(resultTrack[agent.agentId].back())] = agent.agentId;
	}

	vector<int> task_avail_time;
	task_avail_time.resize(taskNum);
	int avail_task_num = 0;
	// update task_avail_time to save some repeating computation cost
	for (int i = 0; i < taskNum; ++i)
	{
		if (large_scale_speedUp && pre_task_avail_time[i] != INT_MAX && pre_taskPlannedStep[i] == taskPlannedStep[i]){
			task_avail_time[i] = pre_task_avail_time[i];
			avail_task_num++;
			continue;
		}
 

		if (taskPlannedStep[i] < taskTrajInfo[i].size() - 1) // only check unfinished tasks
		{
			int next_step_type2_sat_time = getType2SatTime(i, taskPlannedStep[i] + 1);
			if (next_step_type2_sat_time == INT_MAX){
				task_avail_time[i] = INT_MAX;
			}
			else{
				avail_task_num++;
				task_avail_time[i] = max(trajStep_Sat_Earliest[make_pair(i, taskPlannedStep[i])], next_step_type2_sat_time - 1); // just use trajStep_Sat_Earliest to estimate to be a upper bound
			}
				
		}
		else
		{
			task_avail_time[i] = INT_MAX;
		}
	}
	pre_task_avail_time = task_avail_time;
	pre_taskPlannedStep = taskPlannedStep;

	// log the current state if no available agents or tasks
	vector<int> agent_task_match(agentNum, -1);
	vector<vector<int>> dis = vector<vector<int>>(agentNum, vector<int>(taskNum, -1));
	// create distance matrix between agents and tasks
	int agent_total_num = agentNum;
	if (DIS_OPTION == 3 && avail_task_num >= agentNum){
		agent_total_num = max(avail_task_num, agentNum);
		dis.assign(agent_total_num, std::vector<int>(taskNum, -1));
	}
	for (int agent_i = 0; agent_i < agent_total_num; ++agent_i)
	{
		for (int task_j = 0; task_j < taskNum; ++task_j)
		{

			if (task_avail_time[task_j] == INT_MAX){ // task not available either finished or not available due to type-2 dependency
				dis[agent_i][task_j] = -1;
				continue;
			}

			avail_task_num += 1;
			
			if (DIS_OPTION == 0){ // agent start from its current location
				int agent_task_dis = abs(getAgentLoc(agent_i).first - getTaskLoc(task_j).first) + abs(getAgentLoc(agent_i).second - getTaskLoc(task_j).second);
				dis[agent_i][task_j] = max(agent_task_dis, (int)(task_avail_time[task_j] - (resultTrack[agent_i].size() - 1)));
			}
			else if (DIS_OPTION == 1){ // agent start from the end location of its current carrying task
				// estimate earliest start time for the task
				int carrying_task = get<2>(resultTrack[agent_i].back());
				int agent_task_dis = abs(getAgentLoc(agent_i).first - getTaskLoc(task_j).first) + abs(getAgentLoc(agent_i).second - getTaskLoc(task_j).second); 
				int remain_dis = 0;
				if (carrying_task != -1){
					remain_dis = taskTrajInfo[carrying_task].size() - 1 - taskPlannedStep[carrying_task]; // the remaining distance to the task
					auto task_end_loc = taskTrajInfo[carrying_task].back().loc;
					agent_task_dis = abs(task_end_loc.first - getTaskLoc(task_j).first) + abs(task_end_loc.second - getTaskLoc(task_j).second);
				}
				dis[agent_i][task_j] = max(agent_task_dis, (int)(task_avail_time[task_j] - (resultTrack[agent_i].size() - 1 + remain_dis)));
			}
			else if (DIS_OPTION == 2 || DIS_OPTION == 3){ // delay

				if (agent_i < agentNum){
					int agent_task_dis = abs(getAgentLoc(agent_i).first - getTaskLoc(task_j).first) + abs(getAgentLoc(agent_i).second - getTaskLoc(task_j).second);
					int carrying_task = get<2>(resultTrack[agent_i].back());
					int delay = 0;
					int earliest_carry_normT = max(0, 1 + (int)(task_avail_time[task_j] - (resultTrack[agent_i].size() - 1)));
					if (task_j != carrying_task){
						delay = max(0, (int)((resultTrack[agent_i].size() - 1) + agent_task_dis + pickup_offset - task_avail_time[task_j]));
						earliest_carry_normT = max(1 + agent_task_dis + pickup_offset, 1 + (int)(task_avail_time[task_j] - (resultTrack[agent_i].size() - 1)));
					}
					dis[agent_i][task_j] = 1000 * delay  + earliest_carry_normT; // first minimize delay, then travel distance
				}
				else{
					dis[agent_i][task_j] = 10000 * max(1, estimate_makespan + (int)lowMap_with_shelves[0].size()*2 - task_avail_time[task_j]);
				}
				
			}

		}
	}

	// match agents to tasks
	if (ASSIGNMENT_OPTION == 0 || ASSIGNMENT_OPTION == 1)
	{
		auto matcher = Matcher(dis);
		matcher.Hungarian(agent_task_match);
	}
	else if (ASSIGNMENT_OPTION == 2)
	{
		agent_task_match = GreedyAssign(dis);
	}
	matched_agent = 0;
	matched_task = agent_task_match[0];
	for (int agent_i = 0; agent_i < agentNum; agent_i++)
	{
		// task estimate start time = available time + estimate delay
		if (agent_task_match[agent_i] != -1 && betterMatch(agent_i, agent_task_match[agent_i], task_avail_time, dis))
		{
			matched_agent = agent_i;
			matched_task = agent_task_match[agent_i];
		}
	}
	assert(matched_task != -1);
	



	// if the task is currently assigned to some agent release the agent
	if (task_carryingAgent.count(matched_task)) {
		agents_heap.remove(task_carryingAgent[matched_task]); 
		agent_assignTask[task_carryingAgent[matched_task]] = -1; // reset the task assignment
	}

	// update the information in the agents_heap
	agents_heap.update({matched_agent, (int)(resultTrack[matched_agent].size() - 1), true, 0}); // use (resultTrack[matched_agent].size() - 1) as a rough estimate of agent start time
	agent_assignTask[matched_agent] = matched_task; // update the task assignment

}


void AgentAssigner::PlanPaths()
{

	TPG TPG;
	rebuild_TPG = true;
	matched_planned = false; // has the matched pair been planned
	agents_heap.reset_fail_count();
	// plan paths for non-idle agent (agent that has a task)
	while (!agents_heap.empty() && agents_heap.top().movable != false)
	{

		AgentTime replan_agent = agents_heap.top();
		int agentID = replan_agent.agentId;
		int taskID;
		if (agentID != matched_agent){
			taskID = get<1>(resultTrack[agentID].back()); // get the task ID that the agent is carrying
		}
		else{
			taskID = matched_task; // get the task ID that the matched agent is carrying
		}

		int failed_count = replan_agent.fail_count;
		int next_loc_type2_sat_time = getType2SatTime(taskID, taskPlannedStep[taskID] + 1);
		int next_loc_avail_start = (next_loc_type2_sat_time == INT_MAX) ? INT_MAX : next_loc_type2_sat_time + t_collision_offset; // the earliest time that can reach the next location, t_collision_offset to wait one more step and avoid the "T" collision

		// if the task is not the newly assigned task; then this task needs to be continue carried; if the next location is available but needs to wait too long, unassign it; if it's not availbe wait till replan / switch to release
		// if the continue carrying this task takes no less time than picking update another task  resultTrack[agentID].size() + pickup_offset = agent current time (resultTrack[agentID].size() - 1) + 1 (move one step to the next location) + pickup_offset
		// e.g. resultTrack[agentID].size() = 10; current agent at timestep 9; it can start a dffierent task at 9 + 1 + pickup_offset = 10 + pickup_offset; if continue carrying, this location should be available at 9 - release_offset + 2 (+ 1 equals just at the next step, then it's taking the same cost the same for moving current shelf and another shelf, + 2 means it cost more than moving another shelf )
		if ((agentID != matched_agent || (agentID == matched_agent && matched_planned)) && (next_loc_avail_start != INT_MAX && next_loc_avail_start >= resultTrack[agentID].size() + pickup_offset + 1))
		{
			agents_heap.remove(agentID); 
			agent_assignTask[agentID] = -1; // reset the task assignment
			continue;
		}

		// IF end point can continue ; end time should available at the time arrived at that location ; "pickup_offset + release_offset" is beucase allowing the task to hold and wait, if it's (pickup_offset + release_offset) timestep we can already relase and pickup a nearby task
		if (next_loc_avail_start != INT_MAX) // check if the next step of the task is reachable
		{
			int succ = SingleAgentPlanPathAdv(agentID, taskID, TPG);
			if (succ)
			{
				agents_heap.makeAllMovable();
				if (SWITCH_OPTION == 0 && TRAJ_REPLAN_OPTION == 0){
					agents_heap.update({agentID, (int)resultTrack[agentID].size() - 1, false, failed_count});
				}else{ // if SWITCH_OPTION > 0 or TRAJ_REPLAN_OPTION > 0, then we can probably release the constrained step 
					agents_heap.update({agentID, (int)resultTrack[agentID].size() - 1, true, failed_count});
					updateVertexTime(vertex_time, estimate_makespan);
				}
				if (agentID == matched_agent) // if the agent is the matched agent, then we can mark it as planned
				{
					matched_planned = true;
				}
			}
			else
			{
				agents_heap.update({agentID, replan_agent.time, false, failed_count + 1});
			}
			
		}
		else if (SWITCH_OPTION > 0 && next_loc_avail_start == INT_MAX && SwitchableMain(taskID, taskPlannedStep[taskID] + 1)){
			rebuild_TPG = true;
			int succ = SingleAgentPlanPathAdv(agentID, taskID, TPG);
			if (succ)
			{
				agents_heap.makeAllMovable();
				agents_heap.update({agentID, (int)resultTrack[agentID].size() - 1, false, failed_count});
			}
			else
			{
				agents_heap.update({agentID, replan_agent.time, false, failed_count + 1});
			}
		}else if (TRAJ_REPLAN_OPTION > 0 && next_loc_avail_start == INT_MAX && trajReplan(taskID, TPG)){
			int succ = SingleAgentPlanPathAdv(agentID, taskID, TPG);
			if (succ)
			{
				agents_heap.makeAllMovable();
				agents_heap.update({agentID, (int)resultTrack[agentID].size() - 1, false, failed_count});
				
			}
			else
			{
				agents_heap.update({agentID, replan_agent.time, false, failed_count + 1});
			}
		}
		else
		{ // skip
			agents_heap.update({agentID, replan_agent.time, false, failed_count + 1});
		}


		// if the end point is already the end of the trajectory; not movable and skip
		if (taskPlannedStep[taskID] >= taskTrajInfo[taskID].size() - 1)
		{
			agents_heap.remove(agentID);
			agent_assignTask[agentID] = -1; // reset the task assignment
			continue;
		}
	}
}

// return the available SYSTEM time of the task at step
int AgentAssigner::getType2SatTime(int taskID, int step)
{
	if (step >= taskTrajInfo[taskID].size())
	{
		cerr << "Error : step " << step << " is larger than taskTrajInfo[taskID].size() " << taskTrajInfo[taskID].size() << endl;
		exit(1);
	}

	int dep_sat_time = 0; // the time when the dependency of the task is satisfied
	for (auto dep : taskTrajInfo[taskID][step].deps)
	{
		if (dep.first == taskID)
		{
			continue; // skip the dependency on itself
		}
		dep_sat_time = max(dep_sat_time, trajStep_Sat_Earliest[make_pair(dep.first, dep.second + 1)]); // the time when the dependency is satisfied
		if (dep_sat_time == INT_MAX){
			return INT_MAX; // if one dependency is not satisfied, then return INT_MAX
		}
	}


	return dep_sat_time; // the time when the task is available
}

bool AgentAssigner::SingleAgentPlanPathAdv(int agentID, int taskID, TPG & TPG)
{
	auto start_time = std::chrono::system_clock::now();
	if (SINGLE_REPLAN_OPTION > 0){
		if (rebuild_TPG){
			TPG.build_TPG(graph_start_t, resultTrack, taskTrajInfo, task_startStep_in_graph, taskPlannedStep, curr_graph, taskStep2id, id2taskStep);
			rebuild_TPG = false; // no need to update TPG again
		}
		auto single_replan_succ = trajReplanSingle(agentID, taskID, TPG.mapf, TPG);

		if (taskPlannedStep[taskID] >= taskTrajInfo[taskID].size() - 1) // if the task reach the end due to trajectory replan
		{
			trajStep_Sat_Lastest[{taskID, taskPlannedStep[taskID]}] = (trajStep_Sat_Lastest[{taskID, taskPlannedStep[taskID]}] == INT_MAX) ? graph_start_t : min(trajStep_Sat_Lastest[{taskID, taskPlannedStep[taskID]}], graph_start_t);
			trajStep_Sat_Earliest[{taskID, taskPlannedStep[taskID]}] = (trajStep_Sat_Earliest[{taskID, taskPlannedStep[taskID]}] == INT_MAX) ? graph_start_t : min(trajStep_Sat_Earliest[{taskID, taskPlannedStep[taskID]}], graph_start_t);
			finished_shelves.insert(taskID);
			auto shelf_loc = taskTrajInfo[taskID].back().loc;
			lowMap_with_shelves[shelf_loc.first][shelf_loc.second] = true;
			agent_path_finding_time += std::chrono::duration<double>(std::chrono::system_clock::now() - start_time).count();
			return false; // if the task is already at the end, then return false; meaning the agent is not able to move further
		}
	}


	pair<int, int> agent_curr_loc = getAgentLoc(agentID);
	bool matched_agent_first_plan = (agentID == matched_agent && !matched_planned); // if the agent is the matched agent and not planned yet
	bool continue_carrying = (taskID == get<1>(resultTrack[agentID].back()) && get<0>(resultTrack[agentID].back()) == taskTrajInfo[taskID][taskPlannedStep[taskID]].loc && get<3>(resultTrack[agentID].back()) == taskPlannedStep[taskID]);		// if the agent is carrying the same task as the matched task and already planned
	int agent_start_time = resultTrack[agentID].size() - 1;							// the time when the agent starts to plan the path
	if (continue_carrying)
	{
		agent_start_time -= release_offset;
	}

	// construct the carrying path
	vector<pair<int, int>> futureShelfTraj;
	vector<int> futureShelfTrajStep;
	auto [task_end_step, task_earliest_start] = getFinishTimeAdv(agentID, taskID, agent_start_time, continue_carrying);
	for (int i = taskPlannedStep[taskID]; i <= task_end_step; ++i) 
	{
		futureShelfTraj.push_back(taskTrajInfo[taskID][i].loc);
		futureShelfTrajStep.push_back(i);

	}
	for (int i = 0; i < pickup_offset; i++)
	{
		futureShelfTraj.insert(futureShelfTraj.begin(), taskTrajInfo[taskID][taskPlannedStep[taskID]].loc); // insert the first location of the task
		futureShelfTrajStep.insert(futureShelfTrajStep.begin(), taskPlannedStep[taskID]);
	}
	for (int i = 0; i < release_offset; i++)
	{
		futureShelfTraj.push_back(taskTrajInfo[taskID][task_end_step].loc); // push the last location of the task
		futureShelfTrajStep.push_back(task_end_step);
	}
	if (continue_carrying && pickup_offset > 0) // pop the pickup action for overhead 1; the agent is just at trajectory 0; 
	{
		futureShelfTraj.erase(futureShelfTraj.begin(), futureShelfTraj.begin() + pickup_offset); // remove the previouse release_offset step and the first release_offset locations
		futureShelfTrajStep.erase(futureShelfTrajStep.begin(), futureShelfTrajStep.begin() + pickup_offset); // remove the previouse release_offset step and the first release_offset locations
	}

	if (continue_carrying){
		// agent_start_time
	}

	if (!matched_agent_first_plan && continue_carrying && task_earliest_start - agent_start_time > pickup_offset + release_offset){
		return false;
	}


	// build constraint table
	auto agent_obstacle_map = vector<vector<bool>>(rowNum, vector<bool>(colNum, false)); // map to mark the occupied locations by agents
	for (int agent_id = 0; agent_id < agentNum; ++agent_id)
	{
		if (agent_id == agentID)
		{
			continue; // skip the current agent
		}
		// mark the agent's parking location as occupied
		agent_obstacle_map[parkLoc[agent_id].first][parkLoc[agent_id].second] = true;
	}
	SIPP path_planner(agent_obstacle_map, agent_curr_loc, futureShelfTraj.front(), pickup_offset, SIPP_OPTION);
	PathTable path_table(path_planner.map_size, path_planner.map_size);
	for (int agent_i = 0; agent_i < agentNum; ++agent_i)
	{
		if (agent_i == agentID)
		{
			continue; // skip the current agent and idle agents
		}
		int edge_collision_offset = 1; // to avoid edge collision, the other agents should stay at least one step earlier
		path_table.insertPathAllowAfterTuplePath(agent_i, resultTrack[agent_i], agent_obstacle_map[0].size(), max(agent_start_time - edge_collision_offset, 0), 0);			 // insert the current location to the path, start from "agent_start_time - 1" to avoid edge collision for the start time step
		int dummy_start_idx = max(0, agent_start_time - (int)(resultTrack[agent_i].size() - 1));
		if (dummy_start_idx <= agentDummyPaths[agent_i].size() - 1){ // no need to avoid if the timestep passed 
			path_table.insertPathAllowAfter(agent_i, agentDummyPaths[agent_i], agent_obstacle_map[0].size(), 0, max(dummy_start_idx - edge_collision_offset, 0), resultTrack[agent_i].size()); // insert the current location to the path
		}
	}
	ConstraintTable constraint_table(agent_obstacle_map[0].size(), path_planner.map_size, &path_table);

	// SIPP path finding
	vector<pair<int, int>> pickupPath;
	vector<pair<int, int>> carryPath;
	vector<pair<int, int>> dummyPath;
	vector<int> carrySteps;
	bool succ = path_planner.MultiLabelPathFinding(constraint_table, agent_start_time, task_earliest_start, continue_carrying, futureShelfTraj.front(), futureShelfTraj, parkLoc[agentID], pickupPath, carryPath, carrySteps, dummyPath);

	// corner case: if matched_agent_first_plan and continue carrying and path not found ; try plan path for not continue carrying
	if (matched_agent_first_plan && continue_carrying && !succ)
	{
		// add pickup movement
		for (int i = 0; i < 1 + pickup_offset; i++)
		{
			futureShelfTraj.insert(futureShelfTraj.begin(), taskTrajInfo[taskID][taskPlannedStep[taskID]].loc); // insert the first location of the task
			futureShelfTrajStep.insert(futureShelfTrajStep.begin(), taskPlannedStep[taskID]);
		}
		agent_start_time += release_offset;
		pickupPath.clear();
		carryPath.clear();
		carrySteps.clear();
		succ = path_planner.MultiLabelPathFinding(constraint_table, agent_start_time, task_earliest_start, false, futureShelfTraj.front(), futureShelfTraj, parkLoc[agentID], pickupPath, carryPath, carrySteps, dummyPath);
	}

	if (!succ && matched_agent_first_plan)
	{
		cerr << "Error : can not find path for agent " << agentID << " taskID " << taskID << " at step " << taskPlannedStep[taskID] << endl;
		if (continue_carrying)
		{
			cerr << "continue carrying the same task failed, try to release the shelf first" << endl;
		}
		else
		{
			cerr << "try to pickup the shelf again" << endl;
		}
		exit(1);
	}

	// update resultTrack; agentDummyPaths; taskPlannedStep;
	if (succ)
	{
		resultTrack[agentID].resize(agent_start_time + 1); // "+1" cuz current time = size - 1
		for (int i = 0; i < pickupPath.size(); ++i)
		{
			resultTrack[agentID].emplace_back(pickupPath[i], -1, taskID, taskPlannedStep[taskID]); // add the pickup path to the resultTrack
		}

		for (int i = 0; i < carrySteps.size(); ++i)
		{
			int trajStep = futureShelfTrajStep[carrySteps[i]];
			resultTrack[agentID].emplace_back(carryPath[i], taskID, taskID, trajStep); // add the carrying path to the resultTrack
			if (find(carrySteps.begin() + i + 1, carrySteps.end(), carrySteps[i]) == carrySteps.end())
			{
				if (trajStep_Sat_Lastest[make_pair(taskID, trajStep)] == INT_MAX){
					trajStep_Sat_Lastest[make_pair(taskID, trajStep)] = resultTrack[agentID].size() - 1; // update the trajStep_Sat_Lastest for the task at the carrying step
				}
			}

			if (carrySteps[i] - 1 >=0 && find(carrySteps.begin() + i + 1, carrySteps.end(), carrySteps[i] - 1) == carrySteps.end())
			{
				if (trajStep_Sat_Earliest[make_pair(taskID, trajStep)] == INT_MAX){
					trajStep_Sat_Earliest[make_pair(taskID, trajStep)] = resultTrack[agentID].size() - 1; // update the trajStep_Sat_Earliest for the task at the carrying step
				}
			}
		}
		agentDummyPaths[agentID] = dummyPath;		 // update the dummy path for the agent
		taskPlannedStep[taskID] = futureShelfTrajStep.back(); // update the task planned step to the last step of the carrying path
		if (taskPlannedStep[taskID] == taskTrajInfo[taskID].size() - 1) finished_shelves.insert(taskID); // add the task to the finished shelves


		if (!rebuild_TPG && (TRAJ_REPLAN > 0 || SINGLE_REPLAN_OPTION > 0)){ // if not rebuilding TPG, then upate it; otherwise the shelf_constrain_mapfStep will be updated in TPG.build_TPG()
			for (int mapf_planned_t = TPG.shelf_constrain_mapfStep[taskID]+1; mapf_planned_t < TPG.mapf_oriStep[taskID].size(); ++mapf_planned_t)
			{
				if (mapf_planned_t == TPG.mapf_oriStep[taskID].size() - 1 || (TPG.mapf_oriStep[taskID][mapf_planned_t - 1] == taskPlannedStep[taskID] && (TPG.mapf_oriStep[taskID][mapf_planned_t] != taskPlannedStep[taskID] )))
				{
					TPG.shelf_constrain_mapfStep[taskID] = mapf_planned_t - 1; // update the shelf_constrain_mapfStep to the next step
					break;
				}
			}
		}

		
	}


	agent_path_finding_time += std::chrono::duration<double>(std::chrono::system_clock::now() - start_time).count();
	return succ;
}

std::pair<int, int> AgentAssigner::getFinishTimeAdv(int agentID, int taskID, int agent_start_time, bool continue_carrying) // return {task_finish_step, the earliest time can move to the NEXT STEP of taskID}
{
	int agent_earlist_carry_est = agent_start_time + abs(getAgentLoc(agentID).first - getTaskLoc(taskID).first) + abs(getAgentLoc(agentID).second - getTaskLoc(taskID).second);
	int preStep_type2_sat_time = getType2SatTime(taskID, taskPlannedStep[taskID] + 1);
	assert (preStep_type2_sat_time != INT_MAX); // the preStep_type2_sat_time should not be INT_MAX, otherwise the task is not available
	int preStep_finish_time = max(preStep_type2_sat_time + t_collision_offset, trajStep_Sat_Lastest[make_pair(taskID, taskPlannedStep[taskID])] + 1); // use the agent start time as a uppper estimate of the available time
	int task_earlist_start_time = max(preStep_type2_sat_time + t_collision_offset - 1, trajStep_Sat_Lastest[make_pair(taskID, taskPlannedStep[taskID])] + 1 - (int)continue_carrying); // if continue carrying can pickup the task at trajStep_Sat_Lastest[make_pair(taskID, taskPlannedStep[taskID])]
	for (int j = taskPlannedStep[taskID] + 2; j <= taskTrajInfo[taskID].size() - 1; j++)
	{	
		int next_loc_type2_sat_time = getType2SatTime(taskID, j);
		int next_loc_avail = (next_loc_type2_sat_time == INT_MAX) ? INT_MAX : max(preStep_finish_time + 1, next_loc_type2_sat_time + t_collision_offset); // the earliest time that can reach the next location, t_collision_offset to wait one more step and avoid the "T" collision
		// time to wait at step taskPlannedStep[taskID]
		int taskWaitTime = next_loc_avail - (j - taskPlannedStep[taskID]) - task_earlist_start_time;
		if (next_loc_type2_sat_time == INT_MAX || taskWaitTime >= pickup_offset + release_offset + 1)
		{
			return {max(j - 1, taskPlannedStep[taskID] + 1), max(0, (int)(preStep_finish_time - ((j-1) - (taskPlannedStep[taskID] + 1) )))}; // return the last step and the available time
		}
		preStep_finish_time = next_loc_avail; // update the pre available time
	}
	return {taskTrajInfo[taskID].size() - 1, max(0, (int)(preStep_finish_time - ((taskTrajInfo[taskID].size() - 1) - (taskPlannedStep[taskID] + 1))))}; // return the last step and the available time
}

void AgentAssigner::UpdateDepGraph()
{
	bool all_agent_updated = true;
	int min_start_t = INT_MAX;
	int pre_graph_start_t = graph_start_t;
	for (int agentID = 0; agentID < agentNum; ++agentID)
	{
		if (resultTrack[agentID].size() <= graph_start_t + 1)
		{
			all_agent_updated = false;
			break;
		}
		min_start_t = min(min_start_t, (int)resultTrack[agentID].size() - 1 - release_offset); // find the minimum start time of all agents
	}

	

	// update the dependency graph
	if (all_agent_updated)
	{
		graph_start_t = min_start_t;
		// remove all the passed nodes
		
		for (int agentID = 0; agentID < agentNum; ++agentID)
		{
			for (int t = pre_graph_start_t; t <= graph_start_t; ++t)
			{
				// resultTrack[agentID][t]
				int state = get<1>(resultTrack[agentID][t]);
				if (state >= 0)
				{
					int taskID = get<2>(resultTrack[agentID][t]);
					int curr_step = get<3>(resultTrack[agentID][t]);
					if (curr_step > 0 && t >= trajStep_Sat_Earliest[make_pair(taskID, curr_step)] && t > trajStep_Sat_Lastest[make_pair(taskID, curr_step - 1)])
					{
						// remove passed node 
						curr_graph.removeNode(taskStep2id[make_tuple(taskID, curr_step - 1)]);
						// remove type 2 edge 
						int fromNode = taskStep2id[make_tuple(taskID, curr_step)]; 
						auto toNodes = curr_graph.fromTo[fromNode];
						for (auto toNode : toNodes)
						{
							int to_taskID = get<0>(id2taskStep[toNode]);
							if (to_taskID != taskID)
							{
								curr_graph.removeEdge(fromNode, toNode); 
							}
						}
						task_startStep_in_graph[taskID] = max(task_startStep_in_graph[taskID], curr_step);
					}
				}
			}
		}
	}
}




bool AgentAssigner::betterMatch(int agentID, int taskID, vector<int> & task_avail_time, vector<vector<int>> & dis)
{


	if (taskID == -1) return false; // if the task is not available, return false
	if (matched_task == -1) return true; // if the matched task is not available, return true


	int curr_agent_task_dis = abs(getAgentLoc(agentID).first - getTaskLoc(taskID).first) + abs(getAgentLoc(agentID).second - getTaskLoc(taskID).second);
	int best_agent_task_dis = abs(getAgentLoc(matched_agent).first - getTaskLoc(matched_task).first) + abs(getAgentLoc(matched_agent).second - getTaskLoc(matched_task).second);		
	
	int curr_task_earliest_move = max(task_avail_time[taskID], (int)resultTrack[agentID].size() - 1 + curr_agent_task_dis + pickup_offset);
	int best_task_earliest_move = max(task_avail_time[matched_task], (int)resultTrack[matched_agent].size() - 1 + best_agent_task_dis + pickup_offset);

	int curr_task_delay = max(0, curr_task_earliest_move - task_avail_time[taskID]);
	int best_task_delay = max(0, best_task_earliest_move - task_avail_time[matched_task]);
	
	// return (int)resultTrack[agentID].size() <  (int)resultTrack[matched_agent].size(); // earliest finished agent
	if (ASSIGNMENT_OPTION == 0){
		return curr_task_earliest_move < best_task_earliest_move;
	}
	else if (ASSIGNMENT_OPTION == 1){ // hungarian prefer smaller distance
		int curr_remain_dis = 0;
		// if (agent_assignTask[agentID] != -1){
		// 	curr_remain_dis = taskTrajInfo[agent_assignTask[agentID]].size() - 1 - taskPlannedStep[agent_assignTask[agentID]]; // the remaining distance of the current task
		// }
		int best_remain_dis = 0;
		// if (agent_assignTask[matched_agent] != -1){
		// 	best_remain_dis = taskTrajInfo[agent_assignTask[matched_agent]].size() - 1 - taskPlannedStep[agent_assignTask[matched_agent]]; // the remaining distance of the matched task
		// }
		int curr_agent_start_time = resultTrack[agentID].size() - 1 + curr_remain_dis; // the start time of the current agent
		int best_agent_start_time = resultTrack[matched_agent].size() - 1 + best_remain_dis; // the start time of the matched agent
		return curr_agent_start_time < best_agent_start_time; // prioritize the agent with smaller start time

	}

}


bool AgentAssigner::SwitchableMain(int taskID, int taskStep)
{

	auto switch_start = std::chrono::system_clock::now();
	bool switch_succ = false;
	switch_count++;

	vector<pair<int, int>> removed_edges; // list of (from_vID, to_vID) edges that are removed
	vector<pair<pair<int, int>, pair<int, int>>> updated_task_step;
	std::unordered_set<std::pair<int, int>, pair_hash_map> created_edges;
	switched_trail = 0;



	bool succ = AdvSwitchable(curr_graph, -1, -1, taskID, taskStep, 0, updated_task_step, created_edges);



	if (!succ)
	{
		switch_succ = false;
	}
	else
	{
		auto start_update = std::chrono::system_clock::now();
		for (auto one_from_to : updated_task_step)
		{
			if (one_from_to.first.first == -1 && one_from_to.first.second == -1)
			{
				updateNodeDep(one_from_to.second.first, one_from_to.second.second);
			}
			else
			{
				updateEdgeDep(one_from_to.first.first, one_from_to.first.second, one_from_to.second.first, one_from_to.second.second);
			}
		}
		// debug_time["SWITCH_OPTION -- update result"] += std::chrono::duration<double>(std::chrono::system_clock::now() - start_update).count();

		switch_succ = true;
	}


	if (switch_succ)
	{
		switch_succ_count++;
	}
	// debug_time["SWITCH_OPTION -- total"] += std::chrono::duration<double>(std::chrono::system_clock::now() - switch_start).count();

	return switch_succ;
}



bool AgentAssigner::AdvSwitchable(DirectedGraph & graph, int fromTask, int fromTaskStep, int taskID, int taskStep, int depth, vector<pair<pair<int, int>, pair<int, int>>> &updated_task_step, std::unordered_set<std::pair<int, int>, pair_hash_map> & created_edges)
{
	if (switched_trail > switched_trail_threshold){
		return false;
	}
	switched_trail += 1;
	vector<pair<int,int>> added_fromTo_edge;
	vector<pair<int,int>> removed_fromTo_edge;
	// debug_time["SWITCH_OPTION -- AdvSwitchable -- copyGraph"] += graph.debug_build_time;
	auto part1_start_time = std::chrono::system_clock::now();


	if (taskStep == taskTrajInfo[taskID].size() - 1)
	{ // all other task must pass it's end location first
		return false;
	}

	vector<int> cycle;

	bool succ;
	if  (fromTask != -1 && fromTaskStep != -1)
	{
		succ = SwitchEdge(graph, cycle, fromTask, fromTaskStep, taskID, taskStep, added_fromTo_edge, removed_fromTo_edge);
	}
	else
	{
		succ = SwitchVertex(graph, cycle, taskID, taskStep, added_fromTo_edge, removed_fromTo_edge); // returns true if there's no cycle OR only one cycle
	}
	updated_task_step.push_back(make_pair(make_pair(fromTask, fromTaskStep), make_pair(taskID, taskStep))); // push back the current task step

	if (succ && cycle.size() == 0)
	{
		
		// check if the new estimate makespan is smaller than the current estimate makespan
		std::unordered_map<int, int> new_est_vertex_time;
		int new_estimate_makespan = 0;
		updateVertexTime(new_est_vertex_time, new_estimate_makespan);
		int ori_est_sum_of_cost = 0; 
		int new_est_sum_of_cost = 0;
		for (int task_i = 0; task_i < taskNum; ++task_i)
		{
			ori_est_sum_of_cost = ori_est_sum_of_cost + vertex_time[taskStep2id[make_tuple(task_i, taskTrajInfo[task_i].size() - 1)]];
			new_est_sum_of_cost = new_est_sum_of_cost + vertex_time[taskStep2id[make_tuple(task_i, taskTrajInfo[task_i].size() - 1)]];
		}
		// return true;
		if (new_estimate_makespan <= estimate_makespan  && new_est_sum_of_cost <= ori_est_sum_of_cost){ 
			estimate_makespan = new_estimate_makespan;
			vertex_time = new_est_vertex_time; // update the vertex time
			return true;
		}
		else{
			updated_task_step.pop_back();
			for (auto one_edge : added_fromTo_edge)
			{
				graph.removeEdge(one_edge.first, one_edge.second);
			}
			for (auto one_edge : removed_fromTo_edge)
			{
				graph.addEdge(one_edge.first, one_edge.second);
			}
			return false; // if the new estimate makespan is not smaller, return false
		}
	}
	else if (succ && cycle.size() > 1) // try to break the cycle
	{ 	
		// sort the cycle by estimate new to_node complication time & only keep the type 2 edges 
		auto sorted_cycle_edges = sortCycleEdges(cycle);
		for (auto [fromNode, toNode] : sorted_cycle_edges)
		{ 	// start from 1 to skip the newly added edge
			auto part3_start_time = std::chrono::system_clock::now();
			if (created_edges.find({fromNode, toNode}) != created_edges.end())
			{
				continue;
			}
			int to_taskID = get<0>(id2taskStep[toNode]);
			int to_taskStep = get<1>(id2taskStep[toNode]);
			int from_taskID = get<0>(id2taskStep[fromNode]);
			int from_taskStep = get<1>(id2taskStep[fromNode]);


			created_edges.insert(make_pair(fromNode, toNode));
			if (depth < switch_depth_threshold)
			{
				// debug_time["SWITCH_OPTION -- AdvSwitchable -- part3"] += std::chrono::duration<double>(std::chrono::system_clock::now() - part3_start_time).count();
				bool succ = AdvSwitchable(graph, from_taskID, from_taskStep, to_taskID, to_taskStep, depth + 1, updated_task_step, created_edges);
				if (succ)
				{
					return true;
				}
			}else{
				// debug_time["SWITCH_OPTION -- AdvSwitchable -- part3"] += std::chrono::duration<double>(std::chrono::system_clock::now() - part3_start_time).count();
			}
			created_edges.erase(std::make_pair(fromNode, toNode));
		}
	}


	updated_task_step.pop_back();
	for (auto one_edge : added_fromTo_edge)
	{
		graph.removeEdge(one_edge.first, one_edge.second);
	}
	for (auto one_edge : removed_fromTo_edge)
	{
		graph.addEdge(one_edge.first, one_edge.second);
	}
	return false;
}




// returns true if there's no cycle or only one cycle
// SwitchVertex will switch all the type-2 in_edges of (taskID, taskStep); so the original cycle must be broken; but there could be new cycles introduced by other task's dependencies
bool AgentAssigner::SwitchVertex(DirectedGraph & graph, vector<int> &cycle, int taskID, int taskStep, vector<pair<int,int>> & added_fromTo_edge, vector<pair<int,int>> & removed_fromTo_edge)
{

	int ori_to_TaskID = taskID;
	int ori_to_TaskStep = taskStep; // try to free the next location
	int ori_to_vID = taskStep2id[make_tuple(taskID, ori_to_TaskStep)];
	
	auto from_nodes_vID = graph.toFrom.at(ori_to_vID);
	bool succ = true;
	int num_of_cycle = 0;
	int cycle_start_node = -1;
	int num_type1_edge = 0;


	for (auto ori_from_vID : from_nodes_vID)
	{
		int ori_from_TaskID = get<0>(id2taskStep[ori_from_vID]);
		int ori_from_TaskStep = get<1>(id2taskStep[ori_from_vID]);



		if (ori_from_TaskID == ori_to_TaskID)
		{ // same task skip type-1 edge
			num_type1_edge++;
			continue;
		}


		if (ori_from_TaskStep - 1 <= taskPlannedStep[ori_from_TaskID]){ 
			return false;
		}

		if (ori_from_TaskStep <= taskPlannedStep[ori_from_TaskID]) // when from task reach ori_from_TaskStep; the  type-2 edge should be removed
		{
		}


		int new_from_vertexID = taskStep2id[make_tuple(ori_to_TaskID, ori_to_TaskStep + one_robust_offset)];
		int new_to_vertexID = taskStep2id[make_tuple(ori_from_TaskID, ori_from_TaskStep - one_robust_offset)];


		graph.removeEdge(ori_from_vID, ori_to_vID);
		graph.addEdge(new_from_vertexID, new_to_vertexID);
		added_fromTo_edge.push_back(make_pair(new_from_vertexID, new_to_vertexID));
		removed_fromTo_edge.push_back(make_pair(ori_from_vID, ori_to_vID));
		auto get_cycle_start = std::chrono::system_clock::now();
		auto cycles = graph.getCycleInGraph(new_from_vertexID);
		
		// debug_time["SWITCH_OPTION -- switch vertex -- getCycle "] += std::chrono::duration<double>(std::chrono::system_clock::now() - get_cycle_start).count();
		if (cycles.size() > 0 && num_of_cycle == 0)
		{
			if (cycles.size() > 1)
			{
				return false;
			}
			else if (cycles.size() == 1)
			{ // get the cycle and try to break it later on
				cycle = cycles[0];
				cycle_start_node = new_from_vertexID;

				
			}
			num_of_cycle++;
		}
		else if (cycles.size() > 0 && num_of_cycle >= 1)
		{
			return false;
		}
	}

	if (from_nodes_vID.size() == num_type1_edge)
	{
		return false;
	}


	if (succ && cycle_start_node != -1 && num_of_cycle == 1){
		auto cycles = graph.getCycleInGraph(cycle_start_node); // update the cycle to the latest one
		if (cycles.size() == 1){
			cycle = cycles[0];
		}
		else if(cycles.size() == 0){
			cycle.clear();
		}
	}

	
	return succ;
}

// returns true if there's no cycle or only one cycle
bool AgentAssigner::SwitchEdge(DirectedGraph &graph, vector<int> &cycle, int ori_from_TaskID, int ori_from_TaskStep, int ori_to_TaskID, int ori_to_TaskStep, vector<pair<int,int>> & added_fromTo_edge, vector<pair<int,int>> & removed_fromTo_edge)
{
	int ori_to_vID = taskStep2id[make_tuple(ori_to_TaskID, ori_to_TaskStep)];
	int ori_from_vID = taskStep2id[make_tuple(ori_from_TaskID, ori_from_TaskStep)];

	if (ori_from_TaskID == ori_to_TaskID)
	{
		// type-1 edge can not be switched
		return false;
	}


	if (ori_from_TaskStep - 1 <= taskPlannedStep[ori_from_TaskID]){ 
		return false;
	}

	if (ori_from_TaskStep <= taskPlannedStep[ori_from_TaskID]) // when from task reach ori_from_TaskStep; the  type-2 edge should be removed
	{
	}

	int new_from_vertexID = taskStep2id[make_tuple(ori_to_TaskID, ori_to_TaskStep + one_robust_offset)];
	int new_to_vertexID = taskStep2id[make_tuple(ori_from_TaskID, ori_from_TaskStep - one_robust_offset)];

	graph.removeEdge(ori_from_vID, ori_to_vID);
	graph.addEdge(new_from_vertexID, new_to_vertexID);
	added_fromTo_edge.push_back(make_pair(new_from_vertexID, new_to_vertexID));
	removed_fromTo_edge.push_back(make_pair(ori_from_vID, ori_to_vID));
	auto cycles = graph.getCycleInGraph(new_from_vertexID);
	bool succ = false;
	if (cycles.size() > 1)
	{
		succ = false;
	}
	else if (cycles.size() == 1)
	{ // get the cycle and try to break it later on
		cycle = cycles[0];
		if (cycle.size() <= 2)
		{
			cycle.push_back(cycle[0]); // add the first node to the end of the cycle
		}
		succ = true;
	}
	else if (cycles.size() == 0)
	{
		succ = true;
	}

	return succ;
}




void AgentAssigner::updateNodeDep(int ori_to_TaskID, int ori_to_TaskStep)
{
	auto deps = taskTrajInfo[ori_to_TaskID][ori_to_TaskStep].deps;

	// udpate the taskTrajInfo
	for (auto dep : deps)
	{
		if (dep.second < taskPlannedStep[dep.first])
		{ // already passed the dep step
			continue;
		}
		// remove dep from current ori_to_TaskID
		auto it = std::find(taskTrajInfo[ori_to_TaskID][ori_to_TaskStep].deps.begin(), taskTrajInfo[ori_to_TaskID][ori_to_TaskStep].deps.end(), dep);
		if (it != deps.end())
		{
			taskTrajInfo[ori_to_TaskID][ori_to_TaskStep].deps.erase(it);
		}
		

		auto new_dep = make_pair(ori_to_TaskID, ori_to_TaskStep);
		if (std::find(taskTrajInfo[dep.first][dep.second].deps.begin(), taskTrajInfo[dep.first][dep.second].deps.end(), new_dep) == taskTrajInfo[dep.first][dep.second].deps.end())
		{
			// add dep to original dep
			taskTrajInfo[dep.first][dep.second].deps.emplace_back(new_dep);
		}
	}
}

void AgentAssigner::updateEdgeDep(int ori_from_TaskID, int ori_from_TaskStep, int ori_to_TaskID, int ori_to_TaskStep)
{

	// udpate the taskTrajInfo
	auto dep = make_pair(ori_from_TaskID, ori_from_TaskStep - 1);
	// remove dep from current ori_to_TaskID
	auto it = std::find(taskTrajInfo[ori_to_TaskID][ori_to_TaskStep].deps.begin(), taskTrajInfo[ori_to_TaskID][ori_to_TaskStep].deps.end(), dep);
	if (it != taskTrajInfo[ori_to_TaskID][ori_to_TaskStep].deps.end())
	{
		taskTrajInfo[ori_to_TaskID][ori_to_TaskStep].deps.erase(it);
	}

	auto new_dep = make_pair(ori_to_TaskID, ori_to_TaskStep);
	if (std::find(taskTrajInfo[dep.first][dep.second].deps.begin(), taskTrajInfo[dep.first][dep.second].deps.end(), new_dep) == taskTrajInfo[dep.first][dep.second].deps.end())
	{

		// add dep to original dep
		taskTrajInfo[dep.first][dep.second].deps.emplace_back(new_dep);
	}
}



void AgentAssigner::updateVertexTime(std::unordered_map<int, int> & estimate_vertex_time, int & est_makespan){
	curr_graph.id2taskStep = id2taskStep; 
	 
	std::unordered_map<int, int> fixed_node_time;
	for (int task_i = 0; task_i < taskNum; ++task_i)
	{
		for (int step = task_startStep_in_graph[task_i]; step <= taskPlannedStep[task_i]; ++step)
		{
			int vID = taskStep2id[make_tuple(task_i, step)];
			fixed_node_time[vID] = trajStep_Sat_Earliest[make_pair(task_i, step)]; // may not have the trajStep_Sat_Latest, so use trajStep_Sat_Earliest as a rough estimate 
		}
	}
	auto result = curr_graph.computeNodeTimesWithMax(fixed_node_time);
	estimate_vertex_time = std::move(result.first);  // Move for efficiency if result.first is no longer needed
	est_makespan = result.second;



}



vector<pair<int, int>> AgentAssigner::sortCycleEdges(vector<int> cycle) {
	vector<pair<int, int>> sorted_edges;

	for (int i = 1; i < static_cast<int>(cycle.size()) - 2; ++i) { // start from 1 to skip the newly added edge
		int from_vID = cycle[i];
		int to_vID = cycle[i + 1];
		int from_taskID = get<0>(id2taskStep[from_vID]);
		int to_taskID = get<0>(id2taskStep[to_vID]);
		if (from_taskID == to_taskID) continue;
		sorted_edges.emplace_back(from_vID, to_vID);
	}

	std::sort(sorted_edges.begin(), sorted_edges.end(), // prioritize edges the the from_node (new to_node) has the largest estimate makespan 
			  [this](const pair<int, int>& a, const pair<int, int>& b) {
				  return vertex_time[a.first] > vertex_time[b.first]; 
			  });

	return sorted_edges;
}



bool AgentAssigner::trajReplan(int taskID, TPG & TPG)
{
	if (rebuild_TPG){
		TPG_build_count += 1; // increase the TPG build count
		TPG.build_TPG(graph_start_t, resultTrack, taskTrajInfo, task_startStep_in_graph, taskPlannedStep, curr_graph, taskStep2id, id2taskStep);
		rebuild_TPG = false; // no need to update TPG again
	}

	for (int shelf_i = 0; shelf_i < taskNum; ++shelf_i)
	{
		if (taskPlannedStep[shelf_i] == taskTrajInfo[shelf_i].size() - 1)
		{
			finished_shelves.insert(shelf_i);
			auto shelf_loc = taskTrajInfo[shelf_i].back().loc;
			lowMap_with_shelves[shelf_loc.first][shelf_loc.second] = true;
		}
	}

	bool replan_succ = trajReplanGroup(taskID, TPG.mapf, TPG);
	return replan_succ;
}

// replan the path for the parent task which is not carrying
bool AgentAssigner::trajReplanGroup(int taskID, vector<vector<pair<int, int>>> mapf_solution, TPG &TPG)
{

	SIPP path_planner(lowMap_with_shelves, mapf_solution[taskID][0], mapf_solution[taskID].back(), pickup_offset);

	// build PathTable
	PathTable path_table(path_planner.map_size, path_planner.map_size);

	// get the set of dependent tasks
	set<int> removal_set;
	int opt_end_step = min((int)(taskTrajInfo[taskID].size() - 1), taskPlannedStep[taskID] + traj_replan_window);
	for (int step = taskPlannedStep[taskID]; step <= opt_end_step; ++step)
	{
		auto deps = taskTrajInfo[taskID][step].deps;
		for (auto dep : deps)
		{
			if (dep.first == taskID) continue; // type 1

			// if the constraint task is staying at the same location OR the task is now carrying by another agent
			if (taskPlannedStep[dep.first] == dep.second || find(agent_assignTask.begin(), agent_assignTask.end(), dep.first) != agent_assignTask.end()) 
			{
				return false;
			}
			
			if (trajStep_Sat_Earliest[{dep.first, dep.second+1}] == INT_MAX) // if it's an unsatisfied / unplanned type-2 dependency 
			{
				removal_set.insert(dep.first);
			}
		}
	}

	if (removal_set.size() == 0){
		// debug_time["trajRelan -- pathtable total"] += std::chrono::duration<double>(std::chrono::system_clock::now() - build_table_start_time).count();
		return false;
	}


	// hold the planned steps for non-removal tasks till constrained step
	for (int shelf_i = 0; shelf_i < taskTrajInfo.size(); ++shelf_i)
	{
		if (removal_set.find(shelf_i) != removal_set.end())
		{
			auto planned_sol = mapf_solution[shelf_i];
			planned_sol.resize(TPG.shelf_constrain_mapfStep[shelf_i]); // + 1
			path_table.insertPathAllowAfter(shelf_i,  planned_sol, rawMap[0].size(), planned_sol.size() - 1, 0, 0, false);
		}
		else if(shelf_i != taskID)
		{
			path_table.insertPathAllowAfter(shelf_i,  mapf_solution[shelf_i], rawMap[0].size(), TPG.shelf_constrain_mapfStep[shelf_i], 0, 0);
		}
	}



	// hold the traj_replan_window for current task
	int holding_end_step = getHoldEndStep(mapf_solution[taskID], TPG.shelf_constrain_mapfStep[taskID], traj_replan_window);
	path_table.insertPathAllowAfter(taskID, mapf_solution[taskID], rawMap[0].size(), holding_end_step, 0, 0);

	// random replan priority
	std::vector<int> removal_vec(removal_set.begin(), removal_set.end());
	std::shuffle(removal_vec.begin(), removal_vec.end(), g);

	// replan path for shelves in removal_vec
	ConstraintTable constraint_table(rawMap[0].size(), path_planner.map_size, &path_table);
	std::unordered_map<int, vector<pair<int, int>>> shelf_newPath;
	bool replan_succ = true;
	for (auto shelf_i : removal_vec)
	{
		path_planner.update_config(mapf_solution[shelf_i][TPG.shelf_constrain_mapfStep[shelf_i]], mapf_solution[shelf_i].back(), mapf_solution[shelf_i].size()); // update the start and end location of the path planner
		auto new_traj = path_planner.findPathTraj(constraint_table, TPG.shelf_constrain_mapfStep[shelf_i]);
		if (new_traj.size() == 0)
		{
			replan_succ = false;
			break;
		}
		else
		{
			auto new_path = path_planner.formatPath(new_traj);
			// add the path before contrain to the beginning
			auto reserved_path = mapf_solution[shelf_i];
			reserved_path.resize(TPG.shelf_constrain_mapfStep[shelf_i]); 
			new_path.insert(new_path.begin(), reserved_path.begin(), reserved_path.end());
			shelf_newPath[shelf_i] = new_path;
			path_table.insertPathAllowAfter(shelf_i, new_path, rawMap[0].size(), TPG.shelf_constrain_mapfStep[shelf_i], 0, 0);
		}
	}
	
	for (auto &shelf_path : shelf_newPath)
	{
		int shelf_i = shelf_path.first;
		auto simp_path = getSimpTraj(shelf_path.second);
		auto ori_simp_path = getSimpTraj(mapf_solution[shelf_i]);
		int ori_size = mapf_solution[shelf_i].size();
		mapf_solution[shelf_i].clear();
		mapf_solution[shelf_i] = shelf_path.second; // update the mapf_solution with the new path
		
		if (simp_path.size() > ori_simp_path.size() || shelf_path.second.size() > mapf_solution[shelf_i].size())
		{
			replan_succ = false;
		}
		else{
		}
	}







	if (replan_succ){
		std::map<int, std::vector<int>> mapfStep_simpStep; // save the original step for the removal shelves
		vector<vector<PointInfo>> taskTrajInfo_copy = taskTrajInfo; // copy the taskTrajInfo to update the information
		DirectedGraph graph_copy = curr_graph; // copy the current graph to update the information
		auto trajStep_Sat_Lastest_copy = trajStep_Sat_Lastest; // copy the trajStep_Sat_Lastest to update the information
		auto trajStep_Sat_Earliest_copy = trajStep_Sat_Earliest; // copy the trajStep_Sat_Earliest to update the information

		set<pair<int,int>> new_pass_locs; // save the new pass locations for the shelves in removal_vec
		// map<pair<int, int>, pair<int, int>> oriTaskStep_simpTaskStep; // map from (taskID, taskStep) to (vertexID, loc)
		map<int, vector<pair<int,int>>> shelf_newSimpTraj; // save the step and the sat time for the task
		auto part1_start_time = std::chrono::system_clock::now();
		map<int, vector<pair<int,int>>> shelf_planned_step_removed_edges; // save the planned steps for the shelves in removal_vec to remove the edges later on; if the replanned trajectory is longer than TPG.shelf_constrain_mapfStep
		// SEC 1 : remove dep in taskTrajInfo & curr_graph & trajStep_Sat_Lastest for removed shelves ; 
		for (int one_remove_shelf : removal_vec)
		{
			for (int i = TPG.shelf_constrain_mapfStep[one_remove_shelf] + 1; i < mapf_solution[one_remove_shelf].size(); ++i)
			{
				new_pass_locs.insert(mapf_solution[one_remove_shelf][i]);
			}


			for (auto toNode : curr_graph.fromTo[taskStep2id[{one_remove_shelf, taskPlannedStep[one_remove_shelf] + 1}]]) {
				auto fromNode = taskStep2id[{one_remove_shelf, taskPlannedStep[one_remove_shelf] + 1}];
				shelf_planned_step_removed_edges[one_remove_shelf].push_back(make_pair(fromNode, toNode));
			}

			// remove dep in taskTrajInfo & curr_graph & trajStep_Sat_Lastest for removed shelves ; 
			for (int replan_step = taskPlannedStep[one_remove_shelf] + 1; replan_step <= taskTrajInfo[one_remove_shelf].size() - 1; ++replan_step) // remove the imformation from trajectory replannstep + 1 
			{
				if (replan_step + 1 <= taskTrajInfo[one_remove_shelf].size() - 1 ){ 
					auto same_loc_dep_nodes = curr_graph.fromTo[taskStep2id[{one_remove_shelf, replan_step + 1}]]; // get the to nodes of the current node
					for (auto toNode : same_loc_dep_nodes) // remove the dep from contrained node
					{
						int cons_shelf = get<0>(id2taskStep[toNode]);
						int cons_step = get<1>(id2taskStep[toNode]); // get the step ID from the to node
						auto it = std::find(taskTrajInfo[cons_shelf][cons_step].deps.begin(), taskTrajInfo[cons_shelf][cons_step].deps.end(), make_pair(one_remove_shelf, replan_step));
						if (it != taskTrajInfo[cons_shelf][cons_step].deps.end())
						{
							taskTrajInfo[cons_shelf][cons_step].deps.erase(it); // remove the dep
						}
					}
				}
				curr_graph.removeNode(taskStep2id[make_tuple(one_remove_shelf, replan_step)]); // remove the node from the graph
				trajStep_Sat_Lastest.erase(make_pair(one_remove_shelf, replan_step)); // remove the step from trajStep_Sat_Lastest
				trajStep_Sat_Earliest.erase(make_pair(one_remove_shelf, replan_step)); // remove the step from trajStep_Sat_Earliest
			}
			
			taskTrajInfo[one_remove_shelf].resize(taskPlannedStep[one_remove_shelf] + 1); // remove the steps after the planned step ; + 1 becuase the index start from 0
			// simplify the trajectory & update mapfStep_simpStep & update trajStep_Sat_Lastest
			
			vector<pair<int, int>> simplified_traj; 
			for (int i = 0; i <= taskPlannedStep[one_remove_shelf]; ++i)
			{
				simplified_traj.push_back(taskTrajInfo[one_remove_shelf][i].loc);
			}
			mapfStep_simpStep[one_remove_shelf] = TPG.mapf_oriStep[one_remove_shelf];
			mapfStep_simpStep[one_remove_shelf].resize(TPG.shelf_constrain_mapfStep[one_remove_shelf] + 1); // only keep till planned step - 1 ; "-1" beucase the constrained step is contained 
			
			
			for (int i = TPG.shelf_constrain_mapfStep[one_remove_shelf] + 1; i < mapf_solution[one_remove_shelf].size(); ++i)
			{
				if (mapf_solution[one_remove_shelf][i] != mapf_solution[one_remove_shelf][i - 1])
				{
					simplified_traj.push_back(mapf_solution[one_remove_shelf][i]);
					trajStep_Sat_Lastest[make_pair(one_remove_shelf, simplified_traj.size() - 1)] = INT_MAX; // set the sat time to 0 for the new step
					trajStep_Sat_Earliest[make_pair(one_remove_shelf, simplified_traj.size() - 1)] = INT_MAX; // set the sat time to 0 for the new step
				}
				mapfStep_simpStep[one_remove_shelf].emplace_back(simplified_traj.size() - 1); // add the original step to the mapfStep_simpStep
			}
			shelf_newSimpTraj[one_remove_shelf] = simplified_traj;
		}

		// debug_time["trajRelan -- part1"] += std::chrono::duration<double>(std::chrono::system_clock::now() - part1_start_time).count();
		auto part2_start_time = std::chrono::system_clock::now();
		// SEC 2 : update information in taskTrajInfo.loc & curr_graph type 1 for removed shelves ; check cycles 
		for (int one_remove_shelf : removal_vec)
		{
			taskTrajInfo[one_remove_shelf].resize(shelf_newSimpTraj[one_remove_shelf].size()); // resize the taskTrajInfo to the new size
			for (int i = taskPlannedStep[one_remove_shelf] + 1; i < shelf_newSimpTraj[one_remove_shelf].size(); ++i)
			{
				taskTrajInfo[one_remove_shelf][i].loc = shelf_newSimpTraj[one_remove_shelf][i]; // update the location of the taskTrajInfo
				//  add type-1 edge to the graph
				int curr_node_id = taskStep2id[make_tuple(one_remove_shelf,  i)];
				int pre_node_id = taskStep2id[make_tuple(one_remove_shelf, i - 1)];
				curr_graph.addEdge(pre_node_id, curr_node_id); // add the edge to the graph
				if (curr_graph.hasCycleFromNode(curr_node_id))
				{
					curr_graph = graph_copy; // reset the graph to the original one
					taskTrajInfo = taskTrajInfo_copy; // reset the taskTrajInfo to the original one
					trajStep_Sat_Lastest = trajStep_Sat_Lastest_copy; // reset the trajStep_Sat_Lastest to the original one
					trajStep_Sat_Earliest = trajStep_Sat_Earliest_copy; // reset the trajStep_Sat_Earliest to the original one
					return false; // return false if the graph has cycle
				}
			}
		}
		// debug_time["trajRelan -- part2"] += std::chrono::duration<double>(std::chrono::system_clock::now() - part2_start_time).count();

		
		auto part3_start_time = std::chrono::system_clock::now();
		vector<vector<vector<pair<int, int>>>> sameLoc(
			rowNum, vector<vector<pair<int, int>>>(
						colNum, vector<pair<int, int>>(0))); // save when one agent pass a location(vetex) in this solution

		// get the sameLoc for mapf_solution
		for (int shelf_i = 0; shelf_i < mapf_solution.size(); ++shelf_i)
		{
			for (int mapf_t = 0; mapf_t < mapf_solution[shelf_i].size(); ++mapf_t)
			{
				auto loc = mapf_solution[shelf_i][mapf_t];
				sameLoc[loc.first][loc.second].emplace_back(mapf_t, shelf_i);
			}
		}

		// debug_time["trajRelan -- part3"] += std::chrono::duration<double>(std::chrono::system_clock::now() - part3_start_time).count();
		auto part4_start_time = std::chrono::system_clock::now();
		for (auto loc : new_pass_locs){
			
			// sort the sameLoc by the first element of the pair
			std::sort(sameLoc[loc.first][loc.second].begin(), sameLoc[loc.first][loc.second].end());
			for (int from_idx = 0; from_idx < sameLoc[loc.first][loc.second].size(); ++from_idx)
			{
				int from_shelfID = sameLoc[loc.first][loc.second][from_idx].second;
				int from_shelfTime = sameLoc[loc.first][loc.second][from_idx].first;
				for (int to_idx = from_idx + 1; to_idx < sameLoc[loc.first][loc.second].size(); ++to_idx)
				{
					int to_shelfID = sameLoc[loc.first][loc.second][to_idx].second;
					int to_shelfTime = sameLoc[loc.first][loc.second][to_idx].first;
					// only update the taskTrajInfo and curr_graph if the from_shelfID OR to_shelfID are in the removal_vec
					if (from_shelfID != to_shelfID && (find(removal_vec.begin(), removal_vec.end(), from_shelfID) != removal_vec.end() || find(removal_vec.begin(), removal_vec.end(), to_shelfID) != removal_vec.end()))
					{

						int from_step;
						int to_step;

						if (find(removal_vec.begin(), removal_vec.end(), from_shelfID) == removal_vec.end())
						{
							from_step = TPG.mapf_oriStep[from_shelfID][from_shelfTime] + 1; // get the original step for the shelf in the mapf_solution
						}
						else // get the simplified step from mapfStep_simpStep
						{
							from_step = mapfStep_simpStep[from_shelfID][from_shelfTime] + 1; // get the simplified step for the shelf in the mapf_solution
						}

						if (find(removal_vec.begin(), removal_vec.end(), to_shelfID) == removal_vec.end())
						{
							to_step = TPG.mapf_oriStep[to_shelfID][to_shelfTime]; // get the original step for the shelf in the mapf_solution
						}
						else // get the simplified step from mapfStep_simpStep
						{
							to_step = mapfStep_simpStep[to_shelfID][to_shelfTime]; // get the simplified step for the shelf in the mapf_solution
						}



						if ((to_step <= taskPlannedStep[to_shelfID]))
						{
							cerr << "Error : dep from shelf " << from_shelfID << " step " << from_step - 1 << " to shelf " << to_shelfID << " step " << to_step << " is added before the planned step, this may cause sth wrong" << endl;
							exit(1); // exit the program if the graph has cycle
						}

						if (find(taskTrajInfo[to_shelfID][to_step].deps.begin(), taskTrajInfo[to_shelfID][to_step].deps.end(), make_pair(from_shelfID, from_step - 1)) == taskTrajInfo[to_shelfID][to_step].deps.end())
						{
							taskTrajInfo[to_shelfID][to_step].deps.emplace_back(make_pair(from_shelfID, from_step - 1)); // add the dep to the taskTrajInfo
						}

						curr_graph.addEdge(taskStep2id[make_tuple(from_shelfID, from_step)], taskStep2id[make_tuple(to_shelfID, to_step)]); // add the edge to the graph
						
					}
				}
			}
			
		}


		// add shelf_planned_step_removed_edges back
		for (auto one_shelf_edges : shelf_planned_step_removed_edges)
		{
			int shelf_i = one_shelf_edges.first;
			for (auto edge : one_shelf_edges.second)
			{
				auto fromNode = edge.first;
				auto toNode = edge.second;
				curr_graph.addEdge(fromNode, toNode); // add the edge to the graph
			}
		}

		auto part4_1_start_time = std::chrono::system_clock::now();
		if (curr_graph.hasCycle())
		{
			curr_graph = graph_copy; // reset the graph to the original one
			taskTrajInfo = taskTrajInfo_copy; // reset the taskTrajInfo to the original one
			trajStep_Sat_Lastest = trajStep_Sat_Lastest_copy; // reset the trajStep_Sat_Lastest to the original one
			trajStep_Sat_Earliest = trajStep_Sat_Earliest_copy; // reset the trajStep_Sat_Earliest to the original one
			return false; // return false if the graph has cycle
		}
		else{
			std::unordered_map<int, int> new_est_vertex_time;
			int new_estimate_makespan = 0;
			updateVertexTime(new_est_vertex_time, new_estimate_makespan);
			int ori_est_sum_of_cost = 0; 
			int new_est_sum_of_cost = 0;
			for (int task_i = 0; task_i < taskNum; ++task_i)
			{
				ori_est_sum_of_cost = ori_est_sum_of_cost + vertex_time[taskStep2id[make_tuple(task_i, taskTrajInfo[task_i].size() - 1)]];
				new_est_sum_of_cost = new_est_sum_of_cost + vertex_time[taskStep2id[make_tuple(task_i, taskTrajInfo[task_i].size() - 1)]];
			}
			// return true;
			if (new_estimate_makespan > estimate_makespan  || new_est_sum_of_cost > ori_est_sum_of_cost){ 
				curr_graph = graph_copy; // reset the graph to the original one
				taskTrajInfo = taskTrajInfo_copy; // reset the taskTrajInfo to the original one
				trajStep_Sat_Lastest = trajStep_Sat_Lastest_copy; // reset the trajStep_Sat_Lastest to the original one
				trajStep_Sat_Earliest = trajStep_Sat_Earliest_copy; // reset the trajStep_Sat_Earliest to the original one
				return false;
			}
			else{ // replan succ; update the estimate
				estimate_makespan = new_estimate_makespan;
				vertex_time = new_est_vertex_time; // update the vertex time
			}
		}
		// debug_time["trajRelan -- part4_2"] += std::chrono::duration<double>(std::chrono::system_clock::now() - part4_1_start_time).count();


		// debug_time["trajRelan -- part4"] += std::chrono::duration<double>(std::chrono::system_clock::now() - part4_start_time).count();



		if (replan_succ){
			// udpate based on mapfStep_simpStep
			for (auto one_update_info : mapfStep_simpStep)
			{
				int one_remove_shelfID = one_update_info.first;
				TPG.mapf[one_remove_shelfID].clear(); // clear the mapf for the shelf
				TPG.mapf[one_remove_shelfID] = mapf_solution[one_remove_shelfID]; // update the mapf for the shelf
				TPG.mapf_oriStep[one_remove_shelfID].clear();
				TPG.mapf_oriStep[one_remove_shelfID] = one_update_info.second;

				if (taskPlannedStep[one_remove_shelfID] >= taskTrajInfo[one_remove_shelfID].size() - 1)
				{
					trajStep_Sat_Lastest[{one_remove_shelfID, taskPlannedStep[one_remove_shelfID]}] = (trajStep_Sat_Lastest[{one_remove_shelfID, taskPlannedStep[one_remove_shelfID]}] == INT_MAX) ? graph_start_t : min(trajStep_Sat_Lastest[{one_remove_shelfID, taskPlannedStep[one_remove_shelfID]}], graph_start_t);
					trajStep_Sat_Earliest[{one_remove_shelfID, taskPlannedStep[one_remove_shelfID]}] = (trajStep_Sat_Earliest[{one_remove_shelfID, taskPlannedStep[one_remove_shelfID]}] == INT_MAX) ? graph_start_t : min(trajStep_Sat_Earliest[{one_remove_shelfID, taskPlannedStep[one_remove_shelfID]}], graph_start_t);
					finished_shelves.insert(one_remove_shelfID);
					auto shelf_loc = taskTrajInfo[one_remove_shelfID].back().loc;
					lowMap_with_shelves[shelf_loc.first][shelf_loc.second] = true;
				}
			}
		}
	}
	return replan_succ;
}


vector<pair<int, int>> AgentAssigner::getSimpTraj(vector<pair<int, int>> &traj)
{
	vector<pair<int, int>> simplified_traj;

	for (int i = 0; i < traj.size(); ++i)
	{
		if (i == 0 || traj[i] != traj[i - 1])
		{
			simplified_traj.push_back(traj[i]);
		}
	}
	return simplified_traj;
}



int AgentAssigner::getHoldEndStep(vector<pair<int, int>> &traj, int start_step, int replan_window)
{

	vector<pair<int, int>> simplified_traj;
	vector<int> original_indices;

	for (int i = start_step; i < traj.size() - 1; ++i)
	{
		if (i == start_step || traj[i] != traj[i + 1])
		{
			simplified_traj.push_back(traj[i]);
			original_indices.push_back(i);
			if (simplified_traj.size() > replan_window)
			{
				return i;
			}
		}	
	}
	return traj.size() - 1;

}



vector<int> AgentAssigner::GreedyAssign(vector<vector<int>> dis)
{

    int round_num = 1;
    vector<int> match(agentNum, -1);
    for (int i = 0; i < round_num; ++i)
    {
        // get the min valid in dis except -1
        int min_dis = INT_MAX;
        int min_agent = -1;
        int min_task = -1;
        for (int j = 0; j < agentNum; ++j)
        {
            for (int k = 0; k < taskNum; ++k)
            {
                if (dis[j][k] != -1 && dis[j][k] < min_dis)
                {
                    min_dis = dis[j][k];
                    min_agent = j;
                    min_task = k;
                }
            }
        }
        // update match & dis
        if (min_task != -1 && min_agent != -1)
        {
            for (int j = 0; j < agentNum; ++j)
            {
                dis[j][min_task] = -1;
            }
            for (int k = 0; k < taskNum; ++k)
            {
                dis[min_agent][k] = -1;
            }
            match[min_agent] = min_task;
        }
    }
    return match;
}





bool AgentAssigner::trajReplanSingle(int agentID, int taskID, vector<vector<pair<int, int>>>  mapf_solution, TPG & TPG)
{

	SpaceTimeAStar path_planner(lowMap_with_shelves, mapf_solution[taskID][TPG.shelf_constrain_mapfStep[taskID]], mapf_solution[taskID].back(), pickup_offset);

	// build PathTable
	PathTable path_table(path_planner.map_size, true);

	// hold the planned steps for non-removal tasks till constrained step
	for (int shelf_i = 0; shelf_i < taskTrajInfo.size(); ++shelf_i)
	{
		if (shelf_i == taskID) continue; // skip current shelf
		path_table.insertPathAllowAfter(shelf_i,  mapf_solution[shelf_i], rawMap[0].size(), TPG.shelf_constrain_mapfStep[shelf_i], 0, 0);
	}

	// replan path 
	ConstraintTable constraint_table(rawMap[0].size(), path_planner.map_size, &path_table);
	std::unordered_map<int, vector<pair<int, int>>> shelf_newPath;
	bool replan_succ = true;

	bool continue_carrying = (taskID == get<1>(resultTrack[agentID].back()) && get<0>(resultTrack[agentID].back()) == taskTrajInfo[taskID][taskPlannedStep[taskID]].loc && get<3>(resultTrack[agentID].back()) == taskPlannedStep[taskID]);		// if the agent is carrying the same task as the matched task and already planned
	int agent_start_time = resultTrack[agentID].size() - 1;	// the time when the agent starts to plan the path
	if (continue_carrying)
	{
		agent_start_time -= release_offset;
	}
	auto [task_end_step, task_earliest_start] = getFinishTimeAdv(agentID, taskID, agent_start_time, continue_carrying);
	Path new_traj;
	if (SINGLE_REPLAN_OPTION == 1){
		new_traj = path_planner.findPathMinCost(constraint_table, path_table.loc_earlistT, TPG.shelf_constrain_mapfStep[taskID], task_end_step - taskPlannedStep[taskID] + 1, mapf_solution[taskID].size(), taskTrajInfo[taskID].size() - taskPlannedStep[taskID]);
	}
	else if (SINGLE_REPLAN_OPTION == 2){
		new_traj = path_planner.findPathMaxCarry(constraint_table, path_table.loc_earlistT, TPG.shelf_constrain_mapfStep[taskID], task_end_step - taskPlannedStep[taskID] + 1, mapf_solution[taskID].size(), taskTrajInfo[taskID].size() - taskPlannedStep[taskID]);
	}

	if (new_traj.size() == 0)
	{
		return false;
	}
	else
	{
		// auto new_path = path_planner.formatPath(new_traj, true);
		vector<pair<int, int>> new_path;
		for (auto &step : new_traj)
		{
			new_path.push_back({step.location / path_planner.num_of_cols, step.location % path_planner.num_of_cols});
		}
		// add the path before contrain to the beginning
		auto reserved_path = mapf_solution[taskID];
		reserved_path.resize(TPG.shelf_constrain_mapfStep[taskID]); 
		new_path.insert(new_path.begin(), reserved_path.begin(), reserved_path.end());

		auto simp_path = getSimpTraj(new_path);
		auto ori_simp_path = getSimpTraj(mapf_solution[taskID]);
		int ori_size = mapf_solution[taskID].size();
		mapf_solution[taskID].clear();
		mapf_solution[taskID] = new_path; // update the mapf_solution with the new path
		
		if (simp_path.size() > ori_simp_path.size() || new_path.size() > mapf_solution[taskID].size())
		{
			replan_succ = false;
		}
		else{
		}
	}






	if (replan_succ){
		auto removal_vec = {taskID}; // set of shelves to be removed
		std::map<int, std::vector<int>> mapfStep_simpStep; // save the original step for the removal shelves
		vector<vector<PointInfo>> taskTrajInfo_copy = taskTrajInfo; // copy the taskTrajInfo to update the information
		DirectedGraph graph_copy = curr_graph; // copy the current graph to update the information
		auto trajStep_Sat_Lastest_copy = trajStep_Sat_Lastest; // copy the trajStep_Sat_Lastest to update the information
		auto trajStep_Sat_Earliest_copy = trajStep_Sat_Earliest; // copy the trajStep_Sat_Earliest to update the information

		set<pair<int,int>> new_pass_locs; // save the new pass locations for the shelves in removal_vec
		// map<pair<int, int>, pair<int, int>> oriTaskStep_simpTaskStep; // map from (taskID, taskStep) to (vertexID, loc)
		map<int, vector<pair<int,int>>> shelf_newSimpTraj; // save the step and the sat time for the task
		auto part1_start_time = std::chrono::system_clock::now();
		map<int, vector<pair<int,int>>> shelf_planned_step_removed_edges; // save the planned steps for the shelves in removal_vec to remove the edges later on; if the replanned trajectory is longer than TPG.shelf_constrain_mapfStep

		// SEC 1 : remove dep in taskTrajInfo & curr_graph & trajStep_Sat_Lastest for removed shelves ; 
		for (int one_remove_shelf : removal_vec)
		{
			for (int i = TPG.shelf_constrain_mapfStep[one_remove_shelf] + 1; i < mapf_solution[one_remove_shelf].size(); ++i)
			{
				new_pass_locs.insert(mapf_solution[one_remove_shelf][i]);
			}

			for (auto toNode : curr_graph.fromTo[taskStep2id[{one_remove_shelf, taskPlannedStep[one_remove_shelf] + 1}]]) {
				auto fromNode = taskStep2id[{one_remove_shelf, taskPlannedStep[one_remove_shelf] + 1}];
				shelf_planned_step_removed_edges[one_remove_shelf].push_back(make_pair(fromNode, toNode));
			}

			// remove dep in taskTrajInfo & curr_graph & trajStep_Sat_Lastest for removed shelves ; 
			for (int replan_step = taskPlannedStep[one_remove_shelf] + 1; replan_step <= taskTrajInfo[one_remove_shelf].size() - 1; ++replan_step) // remove the imformation from trajectory replannstep + 1 
			{
				if (replan_step + 1 <= taskTrajInfo[one_remove_shelf].size() - 1 ){
					auto same_loc_dep_nodes = curr_graph.fromTo[taskStep2id[{one_remove_shelf, replan_step + 1}]]; // get the to nodes of the current node
					for (auto toNode : same_loc_dep_nodes) // remove the dep from contrained node
					{
						int cons_shelf = get<0>(id2taskStep[toNode]);
						int cons_step = get<1>(id2taskStep[toNode]); // get the step ID from the to node
						auto it = std::find(taskTrajInfo[cons_shelf][cons_step].deps.begin(), taskTrajInfo[cons_shelf][cons_step].deps.end(), make_pair(one_remove_shelf, replan_step));
						if (it != taskTrajInfo[cons_shelf][cons_step].deps.end())
						{
							taskTrajInfo[cons_shelf][cons_step].deps.erase(it); // remove the dep
						}
					}
				}
				curr_graph.removeNode(taskStep2id[make_tuple(one_remove_shelf, replan_step)]); // remove the node from the graph
				trajStep_Sat_Lastest.erase(make_pair(one_remove_shelf, replan_step)); // remove the step from trajStep_Sat_Lastest
				trajStep_Sat_Earliest.erase(make_pair(one_remove_shelf, replan_step)); // remove the step from trajStep_Sat_Earliest
			}
			taskTrajInfo[one_remove_shelf].resize(taskPlannedStep[one_remove_shelf] + 1); // remove the steps after the planned step ; + 1 becuase the index start from 0
			// simplify the trajectory & update mapfStep_simpStep & update trajStep_Sat_Lastest
			
			vector<pair<int, int>> simplified_traj; 
			for (int i = 0; i <= taskPlannedStep[one_remove_shelf]; ++i)
			{
				simplified_traj.push_back(taskTrajInfo[one_remove_shelf][i].loc);
			}
			mapfStep_simpStep[one_remove_shelf] = TPG.mapf_oriStep[one_remove_shelf];
			mapfStep_simpStep[one_remove_shelf].resize(TPG.shelf_constrain_mapfStep[one_remove_shelf] + 1); // only keep till planned step - 1 ; "-1" beucase the constrained step is contained 
			
			
			for (int i = TPG.shelf_constrain_mapfStep[one_remove_shelf] + 1; i < mapf_solution[one_remove_shelf].size(); ++i)
			{
				if (mapf_solution[one_remove_shelf][i] != mapf_solution[one_remove_shelf][i - 1])
				{
					simplified_traj.push_back(mapf_solution[one_remove_shelf][i]);
					trajStep_Sat_Lastest[make_pair(one_remove_shelf, simplified_traj.size() - 1)] = INT_MAX; // set the sat time to 0 for the new step
					trajStep_Sat_Earliest[make_pair(one_remove_shelf, simplified_traj.size() - 1)] = INT_MAX; // set the sat time to 0 for the new step
				}
				mapfStep_simpStep[one_remove_shelf].emplace_back(simplified_traj.size() - 1); // add the original step to the mapfStep_simpStep
			}
			shelf_newSimpTraj[one_remove_shelf] = simplified_traj;
		}

		// debug_time["trajRelan -- part1"] += std::chrono::duration<double>(std::chrono::system_clock::now() - part1_start_time).count();
		auto part2_start_time = std::chrono::system_clock::now();
		// SEC 2 : update information in taskTrajInfo.loc & curr_graph type 1 for removed shelves ; check cycles 
		for (int one_remove_shelf : removal_vec)
		{
			taskTrajInfo[one_remove_shelf].resize(shelf_newSimpTraj[one_remove_shelf].size()); // resize the taskTrajInfo to the new size
			for (int i = taskPlannedStep[one_remove_shelf] + 1; i < shelf_newSimpTraj[one_remove_shelf].size(); ++i)
			{
				taskTrajInfo[one_remove_shelf][i].loc = shelf_newSimpTraj[one_remove_shelf][i]; // update the location of the taskTrajInfo
				//  add type-1 edge to the graph
				int curr_node_id = taskStep2id[make_tuple(one_remove_shelf,  i)];
				int pre_node_id = taskStep2id[make_tuple(one_remove_shelf, i - 1)];
				curr_graph.addEdge(pre_node_id, curr_node_id); // add the edge to the graph
				if (curr_graph.hasCycleFromNode(curr_node_id))
				{
					curr_graph = graph_copy; // reset the graph to the original one
					taskTrajInfo = taskTrajInfo_copy; // reset the taskTrajInfo to the original one
					trajStep_Sat_Lastest = trajStep_Sat_Lastest_copy; // reset the trajStep_Sat_Lastest to the original one
					trajStep_Sat_Earliest = trajStep_Sat_Earliest_copy; // reset the trajStep_Sat_Earliest to the original one
					return false; // return false if the graph has cycle
				}
			}
		}
		// debug_time["trajRelan -- part2"] += std::chrono::duration<double>(std::chrono::system_clock::now() - part2_start_time).count();

		
		auto part3_start_time = std::chrono::system_clock::now();
		vector<vector<vector<pair<int, int>>>> sameLoc(
			rowNum, vector<vector<pair<int, int>>>(
						colNum, vector<pair<int, int>>(0))); // save when one agent pass a location(vetex) in this solution

		// get the sameLoc for mapf_solution
		for (int shelf_i = 0; shelf_i < mapf_solution.size(); ++shelf_i)
		{
			for (int mapf_t = 0; mapf_t < mapf_solution[shelf_i].size(); ++mapf_t)
			{
				auto loc = mapf_solution[shelf_i][mapf_t];
				sameLoc[loc.first][loc.second].emplace_back(mapf_t, shelf_i);
			}
		}

		// debug_time["trajRelan -- part3"] += std::chrono::duration<double>(std::chrono::system_clock::now() - part3_start_time).count();
		auto part4_start_time = std::chrono::system_clock::now();
		for (auto loc : new_pass_locs){
			
			// sort the sameLoc by the first element of the pair
			std::sort(sameLoc[loc.first][loc.second].begin(), sameLoc[loc.first][loc.second].end());
			for (int from_idx = 0; from_idx < sameLoc[loc.first][loc.second].size(); ++from_idx)
			{
				int from_shelfID = sameLoc[loc.first][loc.second][from_idx].second;
				int from_shelfTime = sameLoc[loc.first][loc.second][from_idx].first;
				for (int to_idx = from_idx + 1; to_idx < sameLoc[loc.first][loc.second].size(); ++to_idx)
				{
					int to_shelfID = sameLoc[loc.first][loc.second][to_idx].second;
					int to_shelfTime = sameLoc[loc.first][loc.second][to_idx].first;
					// only update the taskTrajInfo and curr_graph if the from_shelfID OR to_shelfID are in the removal_vec
					if (from_shelfID != to_shelfID && (from_shelfID == taskID || to_shelfID == taskID))
					{

						int from_step;
						int to_step;

						if (from_shelfID != taskID) // get the original step for the shelf in the mapf_solution
						{
							from_step = TPG.mapf_oriStep[from_shelfID][from_shelfTime] + 1; // get the original step for the shelf in the mapf_solution
						}
						else // get the simplified step from mapfStep_simpStep
						{
							from_step = mapfStep_simpStep[from_shelfID][from_shelfTime] + 1; // get the simplified step for the shelf in the mapf_solution
						}

						if (to_shelfID != taskID) // get the original step for the shelf in the mapf_solution
						{
							to_step = TPG.mapf_oriStep[to_shelfID][to_shelfTime]; // get the original step for the shelf in the mapf_solution
						}
						else // get the simplified step from mapfStep_simpStep
						{
							to_step = mapfStep_simpStep[to_shelfID][to_shelfTime]; // get the simplified step for the shelf in the mapf_solution
						}


						if ((to_step <= taskPlannedStep[to_shelfID]))
						{
							cerr << "Error : dep from shelf " << from_shelfID << " step " << from_step - 1 << " to shelf " << to_shelfID << " step " << to_step << " is added before the planned step, this may cause sth wrong" << endl;
							exit(1); // exit the program if the graph has cycle
						}

						if (find(taskTrajInfo[to_shelfID][to_step].deps.begin(), taskTrajInfo[to_shelfID][to_step].deps.end(), make_pair(from_shelfID, from_step - 1)) == taskTrajInfo[to_shelfID][to_step].deps.end())
						{
							taskTrajInfo[to_shelfID][to_step].deps.emplace_back(make_pair(from_shelfID, from_step - 1)); // add the dep to the taskTrajInfo
						}

						curr_graph.addEdge(taskStep2id[make_tuple(from_shelfID, from_step)], taskStep2id[make_tuple(to_shelfID, to_step)]); // add the edge to the graph
						
					}
				}
			}
			
		}


		// add shelf_planned_step_removed_edges back
		for (auto one_shelf_edges : shelf_planned_step_removed_edges)
		{
			int shelf_i = one_shelf_edges.first;
			for (auto edge : one_shelf_edges.second)
			{
				auto fromNode = edge.first;
				auto toNode = edge.second;
				curr_graph.addEdge(fromNode, toNode); // add the edge to the graph
			
			}
		}

		auto part4_1_start_time = std::chrono::system_clock::now();
		if (curr_graph.hasCycle())
		{
			curr_graph = graph_copy; // reset the graph to the original one
			taskTrajInfo = taskTrajInfo_copy; // reset the taskTrajInfo to the original one
			trajStep_Sat_Lastest = trajStep_Sat_Lastest_copy; // reset the trajStep_Sat_Lastest to the original one
			trajStep_Sat_Earliest = trajStep_Sat_Earliest_copy; // reset the trajStep_Sat_Earliest to the original one
			return false; // return false if the graph has cycle
		}
		else{
			std::unordered_map<int, int> new_est_vertex_time;
			int new_estimate_makespan = 0;
			updateVertexTime(new_est_vertex_time, new_estimate_makespan);
			int ori_est_sum_of_cost = 0; 
			int new_est_sum_of_cost = 0;
			for (int task_i = 0; task_i < taskNum; ++task_i)
			{
				ori_est_sum_of_cost = ori_est_sum_of_cost + vertex_time[taskStep2id[make_tuple(task_i, taskTrajInfo[task_i].size() - 1)]];
				new_est_sum_of_cost = new_est_sum_of_cost + vertex_time[taskStep2id[make_tuple(task_i, taskTrajInfo[task_i].size() - 1)]];
			}
			// return true;
			if (new_estimate_makespan > estimate_makespan  || new_est_sum_of_cost > ori_est_sum_of_cost){ 
				curr_graph = graph_copy; // reset the graph to the original one
				taskTrajInfo = taskTrajInfo_copy; // reset the taskTrajInfo to the original one
				trajStep_Sat_Lastest = trajStep_Sat_Lastest_copy; // reset the trajStep_Sat_Lastest to the original one
				trajStep_Sat_Earliest = trajStep_Sat_Earliest_copy; // reset the trajStep_Sat_Earliest to the original one
				return false;
			}
			else{ // replan succ; update the estimate
				estimate_makespan = new_estimate_makespan;
				vertex_time = new_est_vertex_time; // update the vertex time
			}
		}
		// debug_time["trajRelan -- part4_2"] += std::chrono::duration<double>(std::chrono::system_clock::now() - part4_1_start_time).count();


		// debug_time["trajRelan -- part4"] += std::chrono::duration<double>(std::chrono::system_clock::now() - part4_start_time).count();



		if (replan_succ){
			// udpate based on mapfStep_simpStep
			for (auto one_update_info : mapfStep_simpStep)
			{
				int one_remove_shelfID = one_update_info.first;
				TPG.mapf[one_remove_shelfID].clear(); // clear the mapf for the shelf
				TPG.mapf[one_remove_shelfID] = mapf_solution[one_remove_shelfID]; // update the mapf for the shelf
				TPG.mapf_oriStep[one_remove_shelfID].clear();
				TPG.mapf_oriStep[one_remove_shelfID] = one_update_info.second;
			}
		}
	}

	return replan_succ;
}

