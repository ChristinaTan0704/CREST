#pragma once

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
		if (printAll)
			printf("%d:%s\n", len, buff);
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
		if (printAll)
			std::cout << i << ": " << sx << " " << sy << " " << gx << " " << gy << std::endl;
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
		if (printAll)
			std::cout << sx << " " << sy << std::endl;
		agent.emplace_back(std::make_pair(sx, sy));
	}

	infile.close();
	return true;
}

void AgentAssigner::getShelfTraj(vector<vector<pair<int, int>>> &rawSolution)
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
	// shuffle tasks to add randomness, then robustness
	if (randomStart)
	{
		std::shuffle(task.begin(), task.end(), g);
	}
	// run for main track
	auto start = std::chrono::system_clock::now();
	bool rawSucc = runCBS(lowMap, task, rawConstraints, rawSolution, true);
	mapfTime = std::chrono::duration<double>(std::chrono::system_clock::now() - program_start_time).count();
	if (!rawSucc)
	{
		cout << "raw task do not have valid solution" << endl;
		exit(1);
	}
}

AgentAssigner::AgentAssigner(std::string _m, std::string _a, int _k, bool _bal, bool _skp, int _fut, bool _usepp, bool _priorpp,
							 bool _nocycle, bool _mlapp, CBSHelper &_c, std::mt19937 _g, bool initR, bool logAll) : rawMapFile(_m), rawAgentFile(_a), agentNum(_k), cbs(_c), balancedMatch(_bal), skipConflict(_skp), futureSteps(_fut), usePP(_usepp), priorPP(_priorpp), nocycle(_nocycle), MLAPP(_mlapp), g(_g),
																													agents_heap(heap_threshold)
{
	program_start_time = std::chrono::system_clock::now();
	roundedMatch = balancedMatch;
	// ---------------- Init taskTrajInfo ----------------
	vector<vector<pair<int, int>>> rawSolution;
	getShelfTraj(rawSolution);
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
		if (print_debug) cout << " ori " << j << " " << 0 << " new " << j << " " << simplified.size() - 1 << endl;
		for (size_t i = 1; i < innerVec.size(); ++i)
		{
			// If current element is the same as the last one in simplified, skip
			if (innerVec[i] == simplified.back())
			{
				oriTaskStep2simpTaskStep[make_pair(j, i)] = make_tuple(j, simplified.size() - 1);
				if (print_debug) cout << " ori " << j << " " << i << " new " << j << " " << simplified.size() - 1 << endl;
				continue;
			}
			else
			{
				simplified.push_back(innerVec[i]);
				oriTaskStep2simpTaskStep[make_pair(j, i)] = make_tuple(j, simplified.size() - 1);
				if (print_debug) cout << " ori " << j << " " << i << " new " << j << " " << simplified.size() - 1 << endl;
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
								if (print_debug) cout << "Already added dep " << get<0>(simp_pointL) << " at time " << get<1>(simp_pointL) << " to " << get<0>(simp_pointR) << " at time " << get<1>(simp_pointR) << endl;
								continue;
							}

							if (find(taskTrajInfo[get<0>(simp_pointL)][get<1>(simp_pointL)].deps.begin(), taskTrajInfo[get<0>(simp_pointL)][get<1>(simp_pointL)].deps.end(), make_pair(get<0>(simp_pointR), get<1>(simp_pointR))) == taskTrajInfo[get<0>(simp_pointL)][get<1>(simp_pointL)].deps.end())
							{
								taskTrajInfo[get<0>(simp_pointL)][get<1>(simp_pointL)].deps.emplace_back(make_pair(get<0>(simp_pointR), get<1>(simp_pointR)));
							}
							if (print_debug) cout << "ori dep " << pointLID << " at time " << pointLTime << " to " << pointRID << " at time " << pointRTime << endl;
							if (print_debug) cout << "new dep " << get<0>(simp_pointL) << " at time " << get<1>(simp_pointL) << " to " << get<0>(simp_pointR) << " at time " << get<1>(simp_pointR) << endl;
							
						}
					}
				}
			}
		}
	}


	cout << "Shelf trajectory: " << endl;
	for (int i = 0; i < taskTrajInfo.size(); ++i)
	{
		cout << "task " << i << " (length " << taskTrajInfo[i].size() << ") : ";
		int traj_t = 0;
		for (auto &loc : taskTrajInfo[i])
		{
			cout << "(t " << traj_t << ")" << loc.loc.first << "," << loc.loc.second << "-->";
			traj_t += 1;
		}
		cout << endl;
	}

	// ---------------- initilize graph; taskStep2id; id2taskStep ----------------
	int vertexID = 0;
	for (int i = 0; i < simp_rawSolution.size(); ++i)
	{
		for (int j = 0; j < simp_rawSolution[i].size(); ++j)
		{
			taskStep2id[make_tuple(i, j)] = vertexID;
			id2taskStep[vertexID] = make_tuple(i, j);
			cout << "vertexID " << vertexID << " task " << i << " step " << j << " loc " << " [ " << simp_rawSolution[i][j].first << ", " << simp_rawSolution[i][j].second << " ] " << endl;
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
	int dep_edge_num = 0;
	for (int i = 0; i < taskNum; ++i)
	{
		for (int j = 0; j < taskTrajInfo[i].size(); ++j)
			if (taskTrajInfo[i][j].deps.size() > 0)
			{
				for (auto dep : taskTrajInfo[i][j].deps)
				{
					if (print_debug) cout << i << " at time " << j << " share same loc with " << dep.first << " at time" << dep.second << endl;
					dep_edge_num += 1;
					if (dep.second + 1 >= taskTrajInfo[dep.first].size())
					{
						cout << "Error dep " << i << " at time " << j << " depends on " << dep.first << " at time" << dep.second << " taskTrajInfo[dep.first].size() " << taskTrajInfo[dep.first].size() << endl;
					}
					int fromID = taskStep2id[make_tuple(dep.first, dep.second + one_robust_offset)];
					int toVertexID = taskStep2id[make_tuple(i, j)];
					curr_graph.addEdge(fromID, toVertexID);
				}
			}
	}
	if (curr_graph.hasCycle())
	{
		cout << "Error : Initial graph has cycle" << endl;
		exit(1);
	}
	else
	{
		cout << "num of depedency edges " << dep_edge_num << endl;
		cout << "Good, initial graph has no cycle" << endl;
	}

	// initilize trajStep_Sat
	for (int i = 0; i < taskTrajInfo.size(); ++i)
	{
		trajStep_Sat[make_pair(i, 0)] = 0; // the first step is always satisfied
		for (int j = 1; j < taskTrajInfo[i].size(); ++j)
		{
			trajStep_Sat[make_pair(i, j)] = INT_MAX;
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
	pre_taskPlannedStep.resize(taskNum, 0);
	agent_assignTask.resize(agentNum, -1);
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
	cout << "preplan done" << endl;
	init_time = std::chrono::duration<double>(std::chrono::system_clock::now() - program_start_time).count();
}

void AgentAssigner::printTrajTillPark()
{
	// TODO add dummy path

	int debug_len = resultTrack[0].size();
	for (int i = 0; i < resultTrack.size(); ++i)
	{

		cout << "result path for agent " << i << " (length " << findLastIndex(resultTrack[i]) << " / " << resultTrack[i].size() << ") : ";
		int sys_t = 0;
		for (auto &loc : resultTrack[i])
		{
			cout << get<0>(loc).first << "," << get<0>(loc).second << "(t " << sys_t << " state " << get<1>(loc) << " task " << get<2>(loc) << ", " << get<3>(loc) << ")" << "-->";
			sys_t += 1;
		}
		cout << endl;
		
	}

	int makespan = 0;
	int sum_of_cost = 0;
	for (int i = 0; i < resultTrack.size(); ++i)
	{
		// int lastIndex = findLastIndex(resultTrack[i]);
		makespan = max(makespan, (int)resultTrack[i].size());
		sum_of_cost += resultTrack[i].size();
	}

	int traj_sum = 0;
	for (int i = 0; i < taskTrajInfo.size(); ++i)
	{
		traj_sum += taskTrajInfo[i].size();
	}
	auto program_time = std::chrono::duration<double>(std::chrono::system_clock::now() - program_start_time).count();
	cout << "makespan: " << makespan << " sum_of_cost: " << sum_of_cost << " pickup_count: " << pickup_count << " succ_rate : " << (float)switch_succ_count / (float)switch_count << " switch_succ_count : " << switch_succ_count << " switch_count : " << switch_count << " traj_sum : " << traj_sum << " travel_dis : " << sum_of_cost - traj_sum << " runtime : " << program_time << " agent_path_finding_time : " << agent_path_finding_time << " init_sol_time : " << init_sol_time << " init_time : " << init_time << endl;
}

bool AgentAssigner::Run()
{
	vector<int> agent_task_match;
	int TRAJ_PLAN_OPTION_copy = TRAJ_PLAN_OPTION;
	int SWITCH_copy = SWITCH;
	double finished_shelves_ratio;
	
	while (finished_shelves.size() < taskNum)
	{
		finished_shelves_ratio = (1.0 * finished_shelves.size()) / taskNum;
		debug_time.clear();
		debug_time["SWITCH -- total"] = 0.0;
		debug_time["SWITCH -- update result"] = 0.0;
		debug_time["SWITCH -- switch edge total "] = 0.0;
		debug_time["SWITCH -- switch vertex total "] = 0.0;
		debug_time["SWITCH -- switch vertex -- getCycle "] = 0.0;
		debug_time["SWITCH -- switch edge -- getCycle"] = 0.0;
		debug_time["SWITCH -- AdvSwitchable"] = 0.0;
		debug_time["SWITCH -- AdvSwitchable -- part1"] = 0.0;
		debug_time["SWITCH -- AdvSwitchable -- part2"] = 0.0;
		debug_time["SWITCH -- AdvSwitchable -- part3"] = 0.0;
		debug_time["pathFinding -- total"] = 0.0;
		debug_time["pathFinding -- A*"] = 0.0;
		debug_time["continue moving"] = 0.0;
		auto run_time1 = std::chrono::system_clock::now();
		cout << "current graph_start_t : " << graph_start_t + 1 << "=========================" << finished_shelves.size() << "/" << taskNum << " finished_ratio" << finished_shelves_ratio << endl;
		 
		auto start_time = std::chrono::system_clock::now();
		TaskAssignment();
		debug_time["TaskAssignment"] = std::chrono::duration<double>(std::chrono::system_clock::now() - start_time).count();
		// SWITCH = 0;
		// TRAJ_PLAN_OPTION = 0;
		PlanPaths();
		// if (SWITCH_copy > 0)
		// {
		// 	SWITCH = SWITCH_copy;
		// 	agents_heap.makeAllMovable();
		// 	PlanPaths();
		// }
		UpdateDepGraph();

		// print runtime information
		if (print_progress)
		{
			debug_time["One_round_total"] = std::chrono::duration<double>(std::chrono::system_clock::now() - run_time1).count();
			cout << "###### check time #### " << endl;
			for (auto &debug_t : debug_time)
			{
				cout << debug_t.first << " : " << debug_t.second << " seconds" << endl;
			}
			cout << "check_TPG_times : " << " TPG_build_count " << TPG_build_count << " TPG_update_count " << TPG_update_count << " TPG_call_time " << TPG_call_time << endl;
			if (print_debug) printTrajTillPark();
		}
	}

	// print the result
	cout << "Shelf trajectory: " << endl;
	for (int i = 0; i < taskTrajInfo.size(); ++i)
	{
		cout << "task " << i << " (length " << taskTrajInfo[i].size() << ") : ";
		int traj_t = 0;
		for (auto &loc : taskTrajInfo[i])
		{
			cout << "(t " << traj_t << ")" << loc.loc.first << "," << loc.loc.second << "-->";
			traj_t += 1;
		}
		cout << endl;
	}
	printTrajTillPark();

	return true;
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
	// update task_avail_time to save some repeating computation cost
	for (int i = 0; i < taskNum; ++i)
	{
		if (taskPlannedStep[i] < taskTrajInfo[i].size() - 1) // only check unfinished tasks
		{
			int next_step_type2_sat_time = getType2SatTime(i, taskPlannedStep[i] + 1);
			if (next_step_type2_sat_time == INT_MAX){
				task_avail_time[i] = INT_MAX;
				if (print_debug) cout << "task " << i << " at step " << taskPlannedStep[i] << " is not available, set task_avail_time to INT_MAX" << endl;
			}
			else{
				task_avail_time[i] = max(trajStep_Sat[make_pair(i, taskPlannedStep[i])], next_step_type2_sat_time - 1);
				if (print_debug) cout << "task " << i << " at step " << taskPlannedStep[i] << " can be picked up at time " << task_avail_time[i] << "  graph_start_t " << graph_start_t << endl;
			}
				
		}
		else
		{
			task_avail_time[i] = INT_MAX;
			if (print_debug) cout << "task " << i << " at step " << taskPlannedStep[i] << " is finished, set task_avail_time to INT_MAX" << endl;
		}
	}


	// log the current state if no available agents or tasks
	vector<int> agent_task_match(agentNum, -1);
	vector<vector<int>> dis = vector<vector<int>>(agentNum, vector<int>(taskNum, -1));
	// create distance matrix between agents and tasks
	for (int agent_i = 0; agent_i < agentNum; ++agent_i)
	{
		int last_task = get<2>(resultTrack[agent_i].back());
		int last_task_step = get<3>(resultTrack[agent_i].back());
		for (int task_j = 0; task_j < taskNum; ++task_j)
		{

			if (task_avail_time[task_j] == INT_MAX){ // task not available
				dis[agent_i][task_j] = -1;
				continue;
			}

			// estimate earliest start time for the task
			int agent_task_dis = abs(getAgentLoc(agent_i).first - getTaskLoc(task_j).first) + abs(getAgentLoc(agent_i).second - getTaskLoc(task_j).second);
			int agent_earliest_move = resultTrack[agent_i].size() - 1 + agent_task_dis + pickup_offset;
			if (task_j == last_task && last_task != -1 && taskPlannedStep[task_j] == last_task_step)  // don't need to consider the offset if continue carrying
			{
				agent_earliest_move = agent_earliest_move - release_offset - pickup_offset;
			}

			// delay
			// dis[agent_i][task_j] = max(0, agent_earliest_move - task_avail_time[task_j]);
			dis[agent_i][task_j] = max(agent_task_dis, (int)(task_avail_time[task_j] - (resultTrack[agent_i].size() - 1)));
			if (print_debug) cout << "agent " << agent_i << " to task " << task_j << " earliest start moving time " << agent_earliest_move << " task_avail_time " << task_avail_time[task_j] << " delay " << dis[agent_i][task_j] << endl;
		}
	}

	// match agents to tasks
	// if (OPTION == 0)
	// {
	auto matcher = Matcher(dis);
	matcher.KMBestMatch(agent_task_match);
	// }
	// else if (OPTION == 1)
	// {
	// 	agent_task_match = GreedyAssign(dis);
	// }
	// else if (OPTION == 2)
	// {
	// 	agent_task_match = GreedyAssignRoundBase(dis);
	// }
	// else if (OPTION == 3)
	// {
	// 	agent_task_match = HungarianRoundBase(dis);
	// }
	// else
	// {
	// 	cout << "Error : OPTION " << OPTION << " not supported" << endl;
	// 	exit(0);
	// }


	matched_agent = 0;
	matched_task = agent_task_match[0];
	for (int agent_i = 1; agent_i < agent_task_match.size(); agent_i++)
	{
		// task estimate start time = available time + estimate delay
		if (agent_task_match[agent_i] != -1 && betterMatch(agent_i, agent_task_match[agent_i], task_avail_time))
		{
			matched_agent = agent_i;
			matched_task = agent_task_match[agent_i];
		}
	}
	
	if (matched_task == -1)
	{
		auto debug_cycles = curr_graph.getAllCycles();
		if (debug_cycles.size() > 0)
		{
			cout << "Error : No matched task found, but there are cycles in the graph" << endl;
			for (auto &cycle : debug_cycles)
			{
				cout << "Cycle: ";
				for (auto &vertex : cycle)
				{
					cout << vertex << " ";
				}
				cout << endl;
			}
		}else
		{
			cout << "graph has cycle : " << curr_graph.hasCycle() << endl;
		}
		
	}
	
	assert(matched_task != -1);
	


	if (print_progress)
	{
		cout << "FOUND BEST MATCH : Agent " << matched_agent << " assigned to task " << matched_task << " task_avail_time " << task_avail_time[matched_task] << " delay " << dis[matched_agent][matched_task] << " task start time " << task_avail_time[matched_task] + dis[matched_agent][matched_task] << endl;
	}

	// if the task is currently assigned to some agent release the agent
	if (task_carryingAgent.count(matched_task)) {
		agents_heap.remove(task_carryingAgent[matched_task]); 
		agent_assignTask[task_carryingAgent[matched_task]] = -1; // reset the task assignment
		if (print_progress) cout << "unassign task " << matched_task << " from current carrying agent " << task_carryingAgent[matched_task] << endl;
	}

	// update the information in the agents_heap
	agents_heap.update({matched_agent, (int)(resultTrack[matched_agent].size() - 1), true, 0}); // use (resultTrack[matched_agent].size() - 1) as a rough estimate of agent start time
	agent_assignTask[matched_agent] = matched_task; // update the task assignment
	if(print_debug) agents_heap.print_heap();

	
}

void AgentAssigner::PlanPaths()
{

	matched_planned = false; // has the matched pair been planned
	// plan paths for non-idle agent (agent that has a task)
	while (!agents_heap.empty() && agents_heap.top().movable != false)
	{
		if (print_debug) agents_heap.print_heap();

		AgentTime replan_agent = agents_heap.top();
		int agentID = replan_agent.agentId;
		int taskID;
		if (agentID != matched_agent){
			taskID = get<1>(resultTrack[agentID].back()); // get the task ID that the agent is carrying
		}
		else{
			taskID = matched_task; // get the task ID that the matched agent is carrying
		}

		// if the end point is already the end of the trajectory; not movable and skip
		if (taskPlannedStep[taskID] >= taskTrajInfo[taskID].size() - 1)
		{
			agents_heap.remove(agentID);
			agent_assignTask[agentID] = -1; // reset the task assignment
			if (print_debug) cout << "BREAK : " << "agent " << agentID << " is carrying task  " << agent_assignTask[agentID] << " to the end " << taskPlannedStep[taskID] << " / " << taskTrajInfo[taskID].size() - 1 << endl;
			continue;
		}

		int failed_count = replan_agent.fail_count;
		int next_loc_type2_sat_time = getType2SatTime(taskID, taskPlannedStep[taskID] + 1);
		int next_loc_avail_start = (next_loc_type2_sat_time == INT_MAX) ? INT_MAX : next_loc_type2_sat_time + t_collision_offset; // the earliest time that can reach the next location, t_collision_offset to wait one more step and avoid the "T" collision

		// if the task is not the newly assigned task; then this task needs to be continue carried; if the next location is available but needs to wait too long, unassign it; if it's not availbe wait till replan / switch to release
		// if the continue carrying this task takes no less time than picking update another task  resultTrack[agentID].size() + pickup_offset = agent current time (resultTrack[agentID].size() - 1) + 1 (move one step to the next location) + pickup_offset
		// e.g. resultTrack[agentID].size() = 10; current agent at timestep 9; it can start a dffierent task at 9 + 1 + pickup_offset = 10 + pickup_offset; if continue carrying, this location should be available at 9 - release_offset + 2 (+ 1 equals just at the next step, then it's taking the same cost the same for moving current shelf and another shelf, + 2 means it cost more than moving another shelf )
		if ((agentID != matched_agent || (agentID == matched_agent && matched_planned)) && (next_loc_avail_start != INT_MAX && next_loc_avail_start >= resultTrack[agentID].size() + pickup_offset + 1))
		{
			if (print_debug) cout << "Uassigned agent " << agentID << " is carrying task " << taskID << " at step " << taskPlannedStep[taskID] << " / " << taskTrajInfo[taskID].size() - 1 << endl;
			agents_heap.remove(agentID); 
			agent_assignTask[agentID] = -1; // reset the task assignment
			continue;
		}

		// IF end point can continue ; end time should available at the time arrived at that location ; "pickup_offset + release_offset" is beucase allowing the task to hold and wait, if it's (pickup_offset + release_offset) timestep we can already relase and pickup a nearby task
		if (next_loc_avail_start != INT_MAX) // check if the next step of the task is reachable
		{
			int succ = SingleAgentPlanPathAdv(agentID, taskID);
			if (succ)
			{
				agents_heap.makeAllMovable();
				if (SWITCH == 0 && TRAJ_PLAN_OPTION == 0){
					agents_heap.update({agentID, (int)resultTrack[agentID].size() - 1, false, failed_count});
				}else{ // if SWITCH > 0 or TRAJ_PLAN_OPTION > 0, then we can probably release the constrained step 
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
				cout << "PlanPaths: not successfully planned path for agent " << agentID << " taskID " << taskID << " at step " << taskPlannedStep[taskID] << endl;
				agents_heap.update({agentID, replan_agent.time, false, failed_count + 1});
			}
		}
		else if (SWITCH > 0 && next_loc_avail_start == INT_MAX && SwitchableMain(taskID, taskPlannedStep[taskID] + 1)){
			int succ = SingleAgentPlanPathAdv(agentID, taskID);
			if (succ)
			{
				agents_heap.makeAllMovable();
				agents_heap.update({agentID, (int)resultTrack[agentID].size() - 1, false, failed_count});
			}
			else
			{
				cout << "PlanPaths: not successfully planned path for agent " << agentID << " taskID " << taskID << " at step " << taskPlannedStep[taskID] << endl;
				agents_heap.update({agentID, replan_agent.time, false, failed_count + 1});
			}
		}
		else
		{ // skip
			if (print_debug) cout << "PlanPaths: BREAK : " << "agent " << agentID << " is carrying task " << agent_assignTask[agentID] << " till step " << taskPlannedStep[taskID] << " / " << taskTrajInfo[taskID].size() - 1 << endl;
			agents_heap.update({agentID, replan_agent.time, false, failed_count + 1});
		}
	}
}

// return the available SYSTEM time of the task at step
int AgentAssigner::getType2SatTime(int taskID, int step)
{
	if (step >= taskTrajInfo[taskID].size())
	{
		cout << "Error : step " << step << " is larger than taskTrajInfo[taskID].size() " << taskTrajInfo[taskID].size() << endl;
		exit(1);
	}

	int dep_sat_time = 0; // the time when the dependency of the task is satisfied
	for (auto dep : taskTrajInfo[taskID][step].deps)
	{
		if (dep.first == taskID)
		{
			continue; // skip the dependency on itself
		}
		dep_sat_time = max(dep_sat_time, trajStep_Sat[make_pair(dep.first, dep.second + 1)]); // the time when the dependency is satisfied
		if (print_debug) cout << "task " << taskID << " at step " << step << " has dep on task " << dep.first << " at step " << dep.second + one_robust_offset << " dep_sat_time " << dep_sat_time << endl;
	}

	if (print_debug) cout << "task " << taskID << " at step " << step << " dep_sat_time " << dep_sat_time << endl;

	return dep_sat_time; // the time when the task is available
}

bool AgentAssigner::SingleAgentPlanPathAdv(int agentID, int taskID)
{
	auto start_time = std::chrono::system_clock::now();
	pair<int, int> agent_curr_loc = getAgentLoc(agentID);
	bool matched_agent_first_plan = (agentID == matched_agent && !matched_planned); // if the agent is the matched agent and not planned yet
	bool continue_carrying = (taskID == get<1>(resultTrack[agentID].back()) && get<0>(resultTrack[agentID].back()) == taskTrajInfo[taskID][taskPlannedStep[taskID]].loc && get<3>(resultTrack[agentID].back()) == taskPlannedStep[taskID]);		// if the agent is carrying the same task as the matched task and already planned
	int agent_start_time = resultTrack[agentID].size() - 1;							// the time when the agent starts to plan the path
	if (continue_carrying)
	{
		agent_start_time -= release_offset;
	}
	cout << "## plan path for agent " << agentID << " continue_carrying " << continue_carrying << " at (" << agent_curr_loc.first << ", " << agent_curr_loc.second << ") to task " << taskID << " at (" << taskTrajInfo[taskID][taskPlannedStep[taskID]].loc.first << ", " << taskTrajInfo[taskID][taskPlannedStep[taskID]].loc.second << " ) step " << taskPlannedStep[taskID] << " agent start time " << agent_start_time << endl;
	if (print_debug) printTrajTillPark();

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

	if (print_debug){
		cout << "task " << taskID << " at step " << taskPlannedStep[taskID] << " end step " << task_end_step << " earliest start time " << task_earliest_start << " futureShelfTraj size " << futureShelfTraj.size() << endl;
		cout << " futureShelfTraj : ";
		for (auto loc : futureShelfTraj)
		{
			cout << "(" << loc.first << ", " << loc.second << ")  --> ";
		}
		cout << endl;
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
	SIPP path_planner(agent_obstacle_map, agent_curr_loc, futureShelfTraj.front(), pickup_offset);
	PathTable path_table(path_planner.map_size, path_planner.map_size);
	for (int agent_i = 0; agent_i < agentNum; ++agent_i)
	{
		if (agent_i == agentID)
		{
			continue; // skip the current agent and idle agents
		}
		path_table.insertPathAllowAfterTuplePath(agent_i, resultTrack[agent_i], agent_obstacle_map[0].size(), agent_start_time, 0);			 // insert the current location to the path
		int dummy_start_idx = max(0, agent_start_time - (int)(resultTrack[agent_i].size() - 1));
		if (dummy_start_idx <= agentDummyPaths[agent_i].size() - 1){ // no need to avoid if the timestep passed 
			path_table.insertPathAllowAfter(agent_i, agentDummyPaths[agent_i], agent_obstacle_map[0].size(), 0, dummy_start_idx, resultTrack[agent_i].size()); // insert the current location to the path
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
		if (print_debug) cout << "matched agent first planned failed, plan again" << endl;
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
		cout << "Error : can not find path for agent " << agentID << " taskID " << taskID << " at step " << taskPlannedStep[taskID] << endl;
		if (continue_carrying)
		{
			cout << "continue carrying the same task failed, try to release the shelf first" << endl;
		}
		else
		{
			cout << "try to pickup the shelf again" << endl;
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
				
				if (trajStep_Sat[make_pair(taskID, trajStep)] == INT_MAX){
					trajStep_Sat[make_pair(taskID, trajStep)] = resultTrack[agentID].size() - 1; // update the trajStep_Sat for the task at the carrying step
					if (print_debug) cout << "update trajStep_Sat for task " << taskID << " at step " << trajStep << " to " << resultTrack[agentID].size() - 1 << endl;
				}
			}
		}
		agentDummyPaths[agentID] = dummyPath;		 // update the dummy path for the agent
		taskPlannedStep[taskID] = futureShelfTrajStep.back(); // update the task planned step to the last step of the carrying path
		if (taskPlannedStep[taskID] == taskTrajInfo[taskID].size() - 1) finished_shelves.insert(taskID); // add the task to the finished shelves
	}

	if (print_debug)
	{
		cout << "agent " << agentID << " pickupPath : ";
		for (auto loc : pickupPath)
		{
			cout << "(" << loc.first << ", " << loc.second << ")  --> ";
		}
		cout << endl;

		cout << "agent " << agentID << " carryPath : ";
		for (auto loc : carryPath)
		{
			cout << "(" << loc.first << ", " << loc.second << ")  --> ";
		}
		cout << endl;

		cout << "agent " << agentID << " trajSteps : ";
		for (auto step : carrySteps)
		{
			cout << futureShelfTrajStep[step] << " --> ";
		}
		cout << endl;

		cout << "agent " << agentID << " dummyPath : ";
		for (auto loc : dummyPath)
		{
			cout << "(" << loc.first << ", " << loc.second << ")  --> ";
		}
		cout << endl;



		cout << "agent " << agentID << " resultTrack : " ;
		for (int i = 0; i < resultTrack[agentID].size(); ++i)
		{
			cout << "t " << i <<  "("<< get<0>(resultTrack[agentID][i]).first << ", " << get<0>(resultTrack[agentID][i]).second << " state " << get<1>(resultTrack[agentID][i]) << " taskID " << get<2>(resultTrack[agentID][i]) << " step " << get<3>(resultTrack[agentID][i]) << ") -- >";
		}
		cout << endl;

		cout << "agent " << agentID << " taskPlannedStep[taskID] : " << taskPlannedStep[taskID] << endl;
		cout << "agent " << agentID << " resultTrack size : " << resultTrack[agentID].size() << endl;
	}

	return succ;
}

std::pair<int, int> AgentAssigner::getFinishTimeAdv(int agentID, int taskID, int agent_start_time, bool continue_carrying) // return {task_finish_step, the earliest time can move to the NEXT STEP of taskID}
{
	int agent_earlist_carry_est = agent_start_time + abs(getAgentLoc(agentID).first - getTaskLoc(taskID).first) + abs(getAgentLoc(agentID).second - getTaskLoc(taskID).second);
	int preStep_type2_sat_time = getType2SatTime(taskID, taskPlannedStep[taskID] + 1);
	assert (preStep_type2_sat_time != INT_MAX); // the preStep_type2_sat_time should not be INT_MAX, otherwise the task is not available
	int preStep_available_time = max(preStep_type2_sat_time + t_collision_offset, trajStep_Sat[make_pair(taskID, taskPlannedStep[taskID])] + 1); // use the agent start time as a uppper estimate of the available time
	int task_earlist_start_time = max(preStep_type2_sat_time + t_collision_offset - 1, trajStep_Sat[make_pair(taskID, taskPlannedStep[taskID])] + 1 - (int)continue_carrying); // if continue carrying can pickup the task at trajStep_Sat[make_pair(taskID, taskPlannedStep[taskID])]
	for (int j = taskPlannedStep[taskID] + 2; j <= taskTrajInfo[taskID].size() - 1; j++)
	{	
		int next_loc_type2_sat_time = getType2SatTime(taskID, j);
		int next_loc_avail = (next_loc_type2_sat_time == INT_MAX) ? INT_MAX : max(preStep_available_time + 1, next_loc_type2_sat_time + t_collision_offset); // the earliest time that can reach the next location, t_collision_offset to wait one more step and avoid the "T" collision
		// time to wait at step taskPlannedStep[taskID]
		int taskWaitTime = next_loc_avail - (j - taskPlannedStep[taskID]) - task_earlist_start_time;
		if (next_loc_type2_sat_time == INT_MAX || taskWaitTime >= pickup_offset + release_offset + 1)
		{
			if (print_debug) cout << "stop adding future steps : " << " next_loc_avail " << next_loc_avail << " preStep_available_time " << preStep_available_time << " release_offset " << release_offset << " pickup_offset " << pickup_offset << " j " << j << " taskPlannedStep[taskID] " << taskPlannedStep[taskID] << endl;
			return {max(j - 1, taskPlannedStep[taskID] + 1), max(0, (int)(preStep_available_time - ((j-1) - (taskPlannedStep[taskID] + 1) )))}; // return the last step and the available time
		}
		preStep_available_time = next_loc_avail; // update the pre available time
	}
	if (print_debug) cout << "carry till the end : " << " taskID " << taskID << " preStep_available_time " << preStep_available_time << " taskPlannedStep[taskID] " << taskPlannedStep[taskID] << " taskTrajInfo[taskID].size() " << taskTrajInfo[taskID].size() << endl;
	return {taskTrajInfo[taskID].size() - 1, max(0, (int)(preStep_available_time - ((taskTrajInfo[taskID].size() - 1) - (taskPlannedStep[taskID] + 1))))}; // return the last step and the available time
}

void AgentAssigner::UpdateDepGraph()
{
	bool all_agent_updated = true;
	int min_start_t = INT_MAX;
	for (int agentID = 0; agentID < agentNum; ++agentID)
	{
		if (resultTrack[agentID].size() <= graph_start_t + 1)
		{
			all_agent_updated = false;
			break;
		}
		min_start_t = min(min_start_t, (int)resultTrack[agentID].size() - 1); // find the minimum start time of all agents
	}

	// update the dependency graph
	if (all_agent_updated)
	{
		graph_start_t = min_start_t;
		// remove all the passed nodes
		for (int taskID = 0; taskID < taskNum; ++taskID)
		{
			for (int step = pre_taskPlannedStep[taskID]; step < taskPlannedStep[taskID]; ++step)
			{
				if (print_debug) cout << "remove node " << taskStep2id[make_tuple(taskID, step)] << " for task " << taskID << " at step " << step << endl;
				curr_graph.removeNode(taskStep2id[make_tuple(taskID, step)]);
			}
			// remove the type2 edges from taskPlannedStep[taskID]
			int fromNode = taskStep2id[make_tuple(taskID, taskPlannedStep[taskID])];
			auto toNodes = curr_graph.fromTo[fromNode];
			for (auto toNode : toNodes)
			{
				int to_taskID = get<0>(id2taskStep[toNode]);
				if (to_taskID != taskID)
				{
					if (print_debug) cout << "remove type 2 edge from " << fromNode << " to " << toNode << " for task " << taskID << endl;
					curr_graph.removeEdge(fromNode, toNode);
				}
			}
		}
		pre_taskPlannedStep = taskPlannedStep; // update the pre_taskPlannedStep to the current taskPlannedStep
	}
}




bool AgentAssigner::betterMatch(int agentID, int taskID, vector<int> & task_avail_time)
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
	return curr_task_earliest_move < best_task_earliest_move;

}


bool AgentAssigner::SwitchableMain(int taskID, int taskStep)
{

	auto switch_start = std::chrono::system_clock::now();
	bool switch_succ = false;
	switch_count++;
	cout << "########## SWITCH " << SWITCH << " ########## " << endl;

	vector<pair<int, int>> removed_edges; // list of (from_vID, to_vID) edges that are removed
	vector<pair<pair<int, int>, pair<int, int>>> updated_task_step;
	auto start_switchable = std::chrono::system_clock::now();
	std::unordered_set<std::pair<int, int>, pair_hash_map> created_edges;
	bool succ = AdvSwitchable(curr_graph, -1, -1, taskID, taskStep, 0, updated_task_step, created_edges);
	debug_time["SWITCH -- AdvSwitchable"] += std::chrono::duration<double>(std::chrono::system_clock::now() - start_switchable).count();

	if (!succ)
	{
		cout << "AdvSwitchable Finish: non-switchable" << endl;
		switch_succ = false;
	}
	else
	{
		if (print_debug)
		{
			cout << "--- update dep based on updated_task_step, current size : " << updated_task_step.size() << endl;
			for (auto one_task_step : updated_task_step)
			{
				cout << "from_taskID " << one_task_step.first.first << " from_taskStep " << one_task_step.first.second << " to_taskID " << one_task_step.second.first << " to_taskStep " << one_task_step.second.second << endl;
			}


		}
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
		debug_time["SWITCH -- update result"] += std::chrono::duration<double>(std::chrono::system_clock::now() - start_update).count();

		if (print_debug){
			cout << "remaining dep for task " << taskID << " at step " << taskStep << " size " << taskTrajInfo[taskID][taskStep].deps.size() << endl;
			for (auto one_dep : taskTrajInfo[taskID][taskStep].deps)
			{
				cout << "( task " << one_dep.first << " at step " << one_dep.second << ") ";
			}
			cout << endl;

			if (curr_graph.hasCycle())
			{
				cout << "DOUBLE CHECK Error !! : AdvSwitchable Finish: cycle detected" << endl;
				auto cycles = curr_graph.getAllCycles();
				for (auto one_cycle : cycles)
				{
					cout << "cycle : ";
					for (auto node : one_cycle)
					{
						cout << node << " ";
					}
					cout << endl;
				}
			}
			else
			{
				cout << "DOUBLE CHECK VALID : AdvSwitchable Finish: no cycle detected" << endl;
			}
		}
		switch_succ = true;
	}


	if (switch_succ)
	{
		switch_succ_count++;
	}
	debug_time["SWITCH -- total"] += std::chrono::duration<double>(std::chrono::system_clock::now() - switch_start).count();

	return switch_succ;
}



bool AgentAssigner::AdvSwitchable(DirectedGraph & graph, int fromTask, int fromTaskStep, int taskID, int taskStep, int depth, vector<pair<pair<int, int>, pair<int, int>>> &updated_task_step, std::unordered_set<std::pair<int, int>, pair_hash_map> & created_edges)
{

	vector<pair<int,int>> added_fromTo_edge;
	vector<pair<int,int>> removed_fromTo_edge;
	// debug_time["SWITCH -- AdvSwitchable -- copyGraph"] += graph.debug_build_time;
	auto part1_start_time = std::chrono::system_clock::now();
	if (print_debug) cout << "AdvSwitchable : tying to swtich for task " << taskID << " at step " << taskStep << " depth " << depth << endl;

	if (print_debug)
	{
		cout << "## Analysis ---- depth " << depth << " : tying to swtich for task " << taskID << " at step " << taskStep << " num_dep " << taskTrajInfo[taskID][taskStep].deps.size() << endl;
		// get some information for switchbale analysis
		int num_task_remaining_deps = 0;
		for (int i = taskPlannedStep[taskID] + 1; i < taskTrajInfo[taskID].size(); ++i)
		{
			if (taskTrajInfo[taskID][i].deps.size() > 0)
			{
				num_task_remaining_deps += taskTrajInfo[taskID][i].deps.size();
			}
		}
		cout << " num_task_remaining_deps " << num_task_remaining_deps;
		cout << " currStep_deps : ";
		for (auto one_dep : taskTrajInfo[taskID][taskStep].deps)
		{
			cout << "( " << one_dep.first << " " << one_dep.second << " curr " << taskPlannedStep[one_dep.first] << " / " << taskTrajInfo[one_dep.first].size() - 1 << " ) ; ";
		}
		cout << endl;
	}

	if (taskStep == taskTrajInfo[taskID].size() - 1)
	{ // all other task must pass it's end location first
		if (print_debug)
			cout << "switch FAIL : AdvSwitchable: task " << taskID << " at step " << taskStep << " is finished" << endl;
		return false;
	}

	vector<int> cycle;

	if (print_debug) cout << "updated_task_step size is " << updated_task_step.size() << " push_back taskID " << taskID << " taskStep " << taskStep << endl;
	bool succ;
	if  (fromTask != -1 && fromTaskStep != -1)
	{
		auto start_time = std::chrono::system_clock::now();
		succ = SwitchEdge(graph, cycle, fromTask, fromTaskStep, taskID, taskStep, added_fromTo_edge, removed_fromTo_edge);
		debug_time["SWITCH -- switch edge total "] +=  std::chrono::duration<double>(std::chrono::system_clock::now() - start_time).count();
	}
	else
	{
		auto start_time = std::chrono::system_clock::now();
		succ = SwitchVertex(graph, cycle, taskID, taskStep, added_fromTo_edge, removed_fromTo_edge); // returns true if there's no cycle OR only one cycle
		debug_time["SWITCH -- switch vertex total "] +=  std::chrono::duration<double>(std::chrono::system_clock::now() - start_time).count();
	}
	updated_task_step.push_back(make_pair(make_pair(fromTask, fromTaskStep), make_pair(taskID, taskStep))); // push back the current task step
	debug_time["SWITCH -- AdvSwitchable -- part1"] += std::chrono::duration<double>(std::chrono::system_clock::now() - part1_start_time).count();
	
	if (succ && cycle.size() == 0)
	{
		auto part2_start_time = std::chrono::system_clock::now();
		cout << "no cycle detected ~ depth " << depth << endl;
		if (print_debug)
		{
			auto debug_cycles = graph.getAllCycles();
			cout << "debug_cycles size : " << debug_cycles.size() << endl;
			for (auto one_cycle : debug_cycles)
			{
				cout << "debug cycle : ";
				for (auto node : one_cycle)
				{
					cout << node << " ";
				}
				cout << endl;
			}
			cout << "debug has cycle : " << graph.hasCycle() << endl;
		}
		debug_time["SWITCH -- AdvSwitchable -- part2"] += std::chrono::duration<double>(std::chrono::system_clock::now() - part2_start_time).count();
		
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
			if (print_debug) cout << "SUCC SWITCH : new estimate makespan " << new_estimate_makespan << " < current estimate makespan " << estimate_makespan << " ori_est_sum_of_cost " << ori_est_sum_of_cost << " new_est_sum_of_cost " << new_est_sum_of_cost << endl;
			estimate_makespan = new_estimate_makespan;
			vertex_time = new_est_vertex_time; // update the vertex time
			return true;
		}
		else{
			if (print_debug) cout << "switch FAIL : new estimate makespan " << new_estimate_makespan << " >= current estimate makespan " << estimate_makespan << " ori_est_sum_of_cost " << ori_est_sum_of_cost << " new_est_sum_of_cost " << new_est_sum_of_cost << endl;
			updated_task_step.pop_back();
			for (auto one_edge : added_fromTo_edge)
			{
				graph.removeEdge(one_edge.first, one_edge.second);
				if (print_debug) cout << "remove edge " << one_edge.first << " to " << one_edge.second << endl;
			}
			for (auto one_edge : removed_fromTo_edge)
			{
				graph.addEdge(one_edge.first, one_edge.second);
				if (print_debug) cout << "add edge " << one_edge.first << " to " << one_edge.second << endl;
			}
			return false; // if the new estimate makespan is not smaller, return false
		}
	}
	else if (succ && cycle.size() > 1) // try to break the cycle
	{ 	
		// sort the cycle by estimate new to_node complication time & only keep the type 2 edges 
		if (print_debug) cout << "### AdvSwitchable: one cycle detected, try to break edges " << endl;
		auto sorted_cycle_edges = sortCycleEdges(cycle);
		for (auto [fromNode, toNode] : sorted_cycle_edges)
		{ 	// start from 1 to skip the newly added edge
			auto part3_start_time = std::chrono::system_clock::now();
			if (created_edges.find({fromNode, toNode}) != created_edges.end())
			{
				if (print_debug) cout << "AdvSwitchable: edge " << fromNode << " to " << toNode << " already created, skip" << endl;
				continue;
			}
			int to_taskID = get<0>(id2taskStep[toNode]);
			int to_taskStep = get<1>(id2taskStep[toNode]);
			int from_taskID = get<0>(id2taskStep[fromNode]);
			int from_taskStep = get<1>(id2taskStep[fromNode]);

			if (print_debug) cout << "AdvSwitchable: try to break cycle from edge " << fromNode << " ( task " << from_taskID << " step " << from_taskStep << " ) to " << toNode << " ( task " << to_taskID << " step " << to_taskStep << " ) fromNode estimate makespan " << vertex_time[fromNode] << " toNode estimate makespan " << vertex_time[toNode] << endl;

			created_edges.insert(make_pair(fromNode, toNode));
			if (depth < switch_depth_threshold)
			{
				debug_time["SWITCH -- AdvSwitchable -- part3"] += std::chrono::duration<double>(std::chrono::system_clock::now() - part3_start_time).count();
				bool succ = AdvSwitchable(graph, from_taskID, from_taskStep, to_taskID, to_taskStep, depth + 1, updated_task_step, created_edges);
				if (succ)
				{
					return true;
				}
			}else{
				debug_time["SWITCH -- AdvSwitchable -- part3"] += std::chrono::duration<double>(std::chrono::system_clock::now() - part3_start_time).count();
			}
			created_edges.erase(std::make_pair(fromNode, toNode));
		}
	}

	if (print_debug) cout << "pop updated_task_step " << updated_task_step.size() << " taskID " << get<0>(updated_task_step.back().second) << " taskStep " << get<1>(updated_task_step.back().second) << endl;

	updated_task_step.pop_back();
	for (auto one_edge : added_fromTo_edge)
	{
		graph.removeEdge(one_edge.first, one_edge.second);
		if (print_debug) cout << "remove edge " << one_edge.first << " to " << one_edge.second << endl;
	}
	for (auto one_edge : removed_fromTo_edge)
	{
		graph.addEdge(one_edge.first, one_edge.second);
		if (print_debug) cout << "add edge " << one_edge.first << " to " << one_edge.second << endl;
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
	cout << "switch vertex " << ori_to_vID << " for task " << taskID << " at step " << taskStep << endl;
	
	auto from_nodes_vID = graph.toFrom.at(ori_to_vID);
	bool succ = true;
	int num_of_cycle = 0;
	int num_type1_edge = 0;

	if (print_debug){
		cout << "from_nodes_vID :";
		for (auto vID : from_nodes_vID)
		{
			cout << vID << "(task " << get<0>(id2taskStep[vID]) << " step " << get<1>(id2taskStep[vID]) << ") ";
		}
		cout << "deps : ";
		for (auto dep : taskTrajInfo[taskID][taskStep].deps)
		{
			cout << "(task " << dep.first << " step " << dep.second << " SAT " << trajStep_Sat[make_pair(dep.first ,dep.second)] << ") ";
		}
		cout << endl;
	}

	for (auto ori_from_vID : from_nodes_vID)
	{
		if (print_debug)
			cout << "from node " << ori_from_vID << endl;
		int ori_from_TaskID = get<0>(id2taskStep[ori_from_vID]);
		int ori_from_TaskStep = get<1>(id2taskStep[ori_from_vID]);



		if (ori_from_TaskID == ori_to_TaskID)
		{ // same task skip type-1 edge
			num_type1_edge++;
			continue;
		}


		if (ori_from_TaskStep - 1 <= taskPlannedStep[ori_from_TaskID]){ 
			cout << "switch FAIL : ori_from_TaskStep - 1 = " << ori_from_TaskStep - 1 << " <= taskPlannedStep " << taskPlannedStep[ori_from_TaskID] << endl;
			return false;
		}

		if (ori_from_TaskStep <= taskPlannedStep[ori_from_TaskID]) // when from task reach ori_from_TaskStep; the  type-2 edge should be removed
		{
			cout << "Error : " << " ori_from_TaskStep " << ori_from_TaskStep << " taskPlannedStep[ori_from_TaskID] " << taskPlannedStep[ori_from_TaskID] << endl;
		}


		int new_from_vertexID = taskStep2id[make_tuple(ori_to_TaskID, ori_to_TaskStep + one_robust_offset)];
		int new_to_vertexID = taskStep2id[make_tuple(ori_from_TaskID, ori_from_TaskStep - one_robust_offset)];


		graph.removeEdge(ori_from_vID, ori_to_vID);
		graph.addEdge(new_from_vertexID, new_to_vertexID);
		added_fromTo_edge.push_back(make_pair(new_from_vertexID, new_to_vertexID));
		removed_fromTo_edge.push_back(make_pair(ori_from_vID, ori_to_vID));
		auto get_cycle_start = std::chrono::system_clock::now();
		auto cycles = graph.getCycleInGraph(new_from_vertexID);
		debug_time["SWITCH -- switch vertex -- getCycle "] += std::chrono::duration<double>(std::chrono::system_clock::now() - get_cycle_start).count();
		if (cycles.size() > 0 && num_of_cycle == 0)
		{
			if (cycles.size() > 1)
			{
				cout << " switch FAIL : more than one cycle detected : " << cycles.size() << endl;
				if (print_debug)
				{
					for (auto one_cycle : cycles)
					{
						cout << "cycle : ";
						for (auto node : one_cycle)
						{
							cout << node << " ";
						}
						cout << endl;
					}
				}
				return false;
			}
			else if (cycles.size() == 1)
			{ // get the cycle and try to break it later on
				cycle = cycles[0];

				if (print_debug)
				{ 
					auto debug_cycles = graph.getAllCycles();
					cout << "debug_cycles size : " << debug_cycles.size() << endl;
					for (auto one_cycle : debug_cycles)
					{
						cout << "debug cycle : ";
						for (auto node : one_cycle)
						{
							cout << node << " ";
						}
						cout << endl;
					}
					cout << " found the first cycle : ";
				for (auto node : cycle)
				{
					cout << node << " ";
				}
				cout << endl;

				if (cycle.size() <= 2)
				{
					cout << " Warning : cycle size is less than 2 : " << cycle.size() << endl;
					cycle.push_back(cycle[0]); // add the first node to the end of the cycle
					if (print_debug)
					{
						cout << " add the first node to the end of the cycle : ";
						for (auto node : cycle)
						{
							cout << node << " ";
						}
						cout << endl;
					}
				}
				}

				
			}
			num_of_cycle++;
		}
		else if (cycles.size() > 0 && num_of_cycle >= 1)
		{
			cout << " switch FAIL : another cycle detected" << endl;
			return false;
		}

		cout << "original dependency : " << "( " << ori_from_TaskID << " step " << ori_from_TaskStep << " ) --> " << " ( task " << ori_to_TaskID << " step " << ori_to_TaskStep << " ) "
			 << "can switch to " << " ( task " << ori_to_TaskID << " step " << ori_to_TaskStep + 1 << " ) --> " << " ( task " << ori_from_TaskID << " step " << ori_from_TaskStep - 1 << " ) " << endl;
	}

	if (from_nodes_vID.size() == num_type1_edge)
	{
		cout << "switch FAIL : no type 2 edge" << endl;
		return false;
	}

	return succ;
}

// returns true if there's no cycle or only one cycle
bool AgentAssigner::SwitchEdge(DirectedGraph &graph, vector<int> &cycle, int ori_from_TaskID, int ori_from_TaskStep, int ori_to_TaskID, int ori_to_TaskStep, vector<pair<int,int>> & added_fromTo_edge, vector<pair<int,int>> & removed_fromTo_edge)
{
	int ori_to_vID = taskStep2id[make_tuple(ori_to_TaskID, ori_to_TaskStep)];
	int ori_from_vID = taskStep2id[make_tuple(ori_from_TaskID, ori_from_TaskStep)];
	cout << "switch edge " << ori_from_vID << " (" << ori_from_TaskID << " step " << ori_from_TaskStep << ") --> " << ori_to_vID << " ( " << ori_to_TaskID << " step " << ori_to_TaskStep << ")" << endl;

	if (ori_from_TaskID == ori_to_TaskID)
	{
		// type-1 edge can not be switched
		return false;
	}


	if (ori_from_TaskStep - 1 <= taskPlannedStep[ori_from_TaskID]){ 
		cout << "switch FAIL : ori_from_TaskStep - 1 = " << ori_from_TaskStep - 1 << " <= taskPlannedStep " << taskPlannedStep[ori_from_TaskID] << endl;
		return false;
	}

	cout << "new precedent (ori_from_TaskID) task " << ori_from_TaskID << " at step " << ori_from_TaskStep - 1 << "( now reach step " << taskPlannedStep[ori_from_TaskID] << " )" << endl;
	if (ori_from_TaskStep <= taskPlannedStep[ori_from_TaskID]) // when from task reach ori_from_TaskStep; the  type-2 edge should be removed
	{
		cout << "Error : " << " ori_from_TaskStep " << ori_from_TaskStep << " taskPlannedStep[ori_from_TaskID] " << taskPlannedStep[ori_from_TaskID] << endl;
	}

	int new_from_vertexID = taskStep2id[make_tuple(ori_to_TaskID, ori_to_TaskStep + one_robust_offset)];
	int new_to_vertexID = taskStep2id[make_tuple(ori_from_TaskID, ori_from_TaskStep - one_robust_offset)];

	graph.removeEdge(ori_from_vID, ori_to_vID);
	graph.addEdge(new_from_vertexID, new_to_vertexID);
	added_fromTo_edge.push_back(make_pair(new_from_vertexID, new_to_vertexID));
	removed_fromTo_edge.push_back(make_pair(ori_from_vID, ori_to_vID));
	auto start_time = std::chrono::system_clock::now();
	auto cycles = graph.getCycleInGraph(new_from_vertexID);
	debug_time["SWITCH -- switch edge -- getCycle"] +=  std::chrono::duration<double>(std::chrono::system_clock::now() - start_time).count();
	bool succ = false;
	if (cycles.size() > 1)
	{
		cout << " switch FAIL : more than one cycle detected : " << cycles.size() << endl;
		if (print_debug)
		{
			for (auto one_cycle : cycles)
			{
				cout << "cycle : ";
				for (auto node : one_cycle)
				{
					cout << node << " ";
				}
				cout << endl;
			}
		}
		succ = false;
	}
	else if (cycles.size() == 1)
	{ // get the cycle and try to break it later on
		cycle = cycles[0];
		if (cycle.size() <= 2)
		{
			cout << " Warning : cycle size is less than 2 : " << cycle.size() << endl;
			cycle.push_back(cycle[0]); // add the first node to the end of the cycle
			if (print_debug)
			{
				cout << " add the first node to the end of the cycle : ";
				for (auto node : cycle)
				{
					cout << node << " ";
				}
				cout << endl;
			}
		}
		succ = true;
	}
	else if (cycles.size() == 0)
	{
		
		succ = true;
	}

	cout << "original dependency : " << "( " << ori_from_TaskID << " step " << ori_from_TaskStep << " ) --> " << " ( task " << ori_to_TaskID << " step " << ori_to_TaskStep << " ) "
		 << "can switch to " << " ( task " << ori_to_TaskID << " step " << ori_to_TaskStep + 1 << " ) --> " << " ( task " << ori_from_TaskID << " step " << ori_from_TaskStep - 1 << " ) " << endl;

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
			if (print_debug)
			{
				cout << "remove node dep from task " << ori_to_TaskID << " step " << ori_to_TaskStep << " original dep task " << dep.first << " step " << dep.second << endl;
				cout << "add dep from task " << dep.first << " step " << dep.second << " current dep task " << ori_to_TaskID << " step " << ori_to_TaskStep << endl;
			}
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
		if (print_debug)
		{
			cout << "remove edge dep from task " << ori_to_TaskID << " step " << ori_to_TaskStep << " original dep task " << dep.first << " step " << dep.second << endl;
			cout << "add dep from task " << dep.first << " step " << dep.second << " current dep task " << ori_to_TaskID << " step " << ori_to_TaskStep << endl;
		}
	}
}



void AgentAssigner::updateVertexTime(std::unordered_map<int, int> & estimate_vertex_time, int & est_makespan){
	curr_graph.id2taskStep = id2taskStep; // TODO del
	 
	std::unordered_map<int, int> fixed_node_time;
	for (int task_i = 0; task_i < taskNum; ++task_i)
	{
		for (int step = pre_taskPlannedStep[task_i]; step <= taskPlannedStep[task_i]; ++step)
		{
			if (print_debug) cout << "update vertex time for task " << task_i << " at step " << step << endl;
			int vID = taskStep2id[make_tuple(task_i, step)];
			fixed_node_time[vID] = trajStep_Sat[make_pair(task_i, step)];
		}
	}
	auto result = curr_graph.computeNodeTimesWithMax(fixed_node_time);
	estimate_vertex_time = std::move(result.first);  // Move for efficiency if result.first is no longer needed
	est_makespan = result.second;


	if (print_debug){
		cout << "updated estimate vertex time : " << endl;
		for (int task_i = 0; task_i < taskNum; ++task_i)
		{
			for (int step = pre_taskPlannedStep[task_i]; step <= taskTrajInfo[task_i].size() - 1; ++step)
			{
				int vID = taskStep2id[make_tuple(task_i, step)];
				cout << "vID " << vID << " ( task " << get<0>(id2taskStep[vID]) << " step " << get<1>(id2taskStep[vID]) << " ) time " << estimate_vertex_time[vID] << endl;
				for (auto from_node : curr_graph.toFrom[vID])
				{
					cout << "fromNode " << from_node << " ( task " << get<0>(id2taskStep[from_node]) << " step " << get<1>(id2taskStep[from_node]) << " ) time " << estimate_vertex_time[from_node] << endl;
				}
			}
			
		}
		cout << "updated estimate makespan : " << est_makespan << endl;
	}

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