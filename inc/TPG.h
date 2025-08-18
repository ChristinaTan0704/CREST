#pragma once

#include <iostream>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>
#include <stack>
#include <algorithm> // for std::remove, std::find
#include <fstream>
#include "common.h"
#include "CBSHelper.h"
#include "directGraph.h"
#include<chrono>


struct tuple_hash {
	std::size_t operator()(const std::tuple<int, int>& t) const {
		return std::hash<int>()(std::get<0>(t)) ^ (std::hash<int>()(std::get<1>(t)) << 1);
	}
};


struct pair_hash {
	template <class T1, class T2>
	std::size_t operator() (const std::pair<T1, T2>& p) const {
		auto h1 = std::hash<T1>{}(p.first);
		auto h2 = std::hash<T2>{}(p.second);
		return h1 ^ (h2 << 1);
	}
};

struct pair_pair_hash {
	template <class T1, class T2, class T3, class T4>
	std::size_t operator() (const std::pair<std::pair<T1, T2>, std::pair<T3, T4>>& p) const {
		auto h1 = std::hash<T1>{}(p.first.first);
		auto h2 = std::hash<T2>{}(p.first.second);
		auto h3 = std::hash<T3>{}(p.second.first);
		auto h4 = std::hash<T4>{}(p.second.second);
		return h1 ^ (h2 << 1) ^ (h3 << 2) ^ (h4 << 3);
	}
};

class TPG
{
public:
	vector<vector<pair<int, int>>> mapf;
	vector<vector<int>> mapf_oriStep;
	int earlist_agent_avail_mapfT = 10000; // the earliest time that an agent can be available
	map<int, int> shelf_constrain_mapfStep; // task_i is carried by agent task_carryAgent[task_i]
	TPG() = default;
	std::map<std::string, double> debug_time; // debug time for each step
	
	
	// return shelf_constrain_mapfStep mapf mapf_oriStep
	void build_TPG(int graph_start_t,
		vector<vector<tuple<pair<int,int>, int, int, int>>> & resultTrack,
		vector<vector<PointInfo>> & taskTrajInfo,
		vector<int> taskCurrStep, // task step at graph_start_t
		vector<int> taskPlannedStep,
		DirectedGraph curr_graph,
		std::unordered_map<std::tuple<int, int>, int, tuple_hash> & taskStep2id,
		std::unordered_map<int, std::tuple<int, int>> & id2taskStep)
	{

		cout << "################# TPG constructor called #################" << endl;
		curr_graph.print_debug = print_debug;
		int taskNum = taskTrajInfo.size();
		mapf.clear();
		mapf.resize(taskNum);
		mapf_oriStep.clear();
		mapf_oriStep.resize(taskNum);
		shelf_constrain_mapfStep.clear();
		debug_time.clear();
		int mapf_t = 0;


		auto [task_mapfEnd_t, taskT_step] = get_planned_task_step(graph_start_t, resultTrack, taskTrajInfo, taskCurrStep);
		// mapf mapf_oriStep shelf_constrain_mapfStep
		// build up the mapf before one agent become available
		mapf_t = 0;
		int finished_num = 0;
		while (finished_num < taskNum)
		{

			if (mapf_t > 1000){
				int debug = 1;
			}

			if (print_debug) cout << "finished_num " << finished_num << " / " << taskNum << endl;
			// record the current step information
			finished_num = 0;
			for (int task_i = 0; task_i < taskNum; task_i++)
			{
				if (taskCurrStep[task_i] >= taskTrajInfo[task_i].size() - 1)
				{
					finished_num += 1;
				}
				else if (print_debug)
				{
					cout << "unfinished task " << task_i << " curr " << taskCurrStep[task_i]  << " / " << taskTrajInfo[task_i].size() - 1 <<  " next step " << taskCurrStep[task_i] + 1 <<  " from tasks : ";
					auto next_step_node = taskStep2id[std::make_tuple(task_i, taskCurrStep[task_i] + 1)];
					for (auto toNode : curr_graph.toFrom[next_step_node])
					{
						cout << "( task " << get<0>(id2taskStep[toNode]) << " step " << get<1>(id2taskStep[toNode]) << " current step " << taskCurrStep[get<0>(id2taskStep[toNode])] << " ) ";
					}
					cout << endl;

				}

				mapf[task_i].push_back(taskTrajInfo[task_i][taskCurrStep[task_i]].loc); 
				mapf_oriStep[task_i].push_back(taskCurrStep[task_i]);
				if (taskCurrStep[task_i] == taskPlannedStep[task_i])
				{
					shelf_constrain_mapfStep[task_i] = mapf_t; // the step that the shelf is carried
					if (print_debug) cout << "task " << task_i << " curr_step " << taskCurrStep[task_i] << " planned step " <<  taskPlannedStep[task_i] <<  " mapf_t " << mapf_t << endl;
				}
			}
			mapf_t++;

			// update taskCurrStep AND curr_graph for next step by removing passed_step
			for (int task_i = 0; task_i < taskNum; task_i++)
			{
				if (mapf_t <= task_mapfEnd_t[task_i]) // update the task according to resultTrack
				{
					int passed_step = taskCurrStep[task_i];
					taskCurrStep[task_i] = taskT_step[{task_i, mapf_t}]; // update the current step
					if (passed_step != taskCurrStep[task_i]) // if proceed update graph 
					{
						if (print_debug && taskCurrStep[task_i] != passed_step + 1)
						{
							cout << "task " <<  task_i << " curr_step " << taskCurrStep[task_i] << " passed_step " << passed_step << endl;
						}
						assert(taskCurrStep[task_i] == passed_step + 1);
						// remove passed node
						curr_graph.removeNode(taskStep2id[std::make_tuple(task_i, passed_step)]); // remove the node from the graph
						// remove type 2 edge
						auto toNodes = curr_graph.fromTo[taskStep2id[std::make_tuple(task_i, passed_step + 1)]];
						for (auto toNode : toNodes)
						{
							if (get<0>(id2taskStep[toNode]) != task_i)
							{
								curr_graph.removeEdge(taskStep2id[std::make_tuple(task_i, passed_step + 1)], toNode);
							}
						}
					}
					
				}
				else if (mapf_t + graph_start_t >= earlist_agent_avail_mapfT && taskCurrStep[task_i] + 1 <= taskTrajInfo[task_i].size() - 1) 
				{
					int new_step_node = taskStep2id[std::make_tuple(task_i, taskCurrStep[task_i] + 1)];
					if (curr_graph.toFrom[new_step_node].size() == 1)
					{
						int passed_step = taskCurrStep[task_i];
						assert(std::find(curr_graph.toFrom[new_step_node].begin(), curr_graph.toFrom[new_step_node].end(), taskStep2id[std::make_tuple(task_i, passed_step)]) != curr_graph.toFrom[new_step_node].end());
						// remove passed node
						curr_graph.removeNode(taskStep2id[std::make_tuple(task_i, passed_step)]); // remove the node from the graph
						// remove type 2 edge
						auto toNodes = curr_graph.fromTo[taskStep2id[std::make_tuple(task_i, passed_step + 1)]];
						for (auto toNode : toNodes)
						{
							if (get<0>(id2taskStep[toNode]) != task_i)
							{
								curr_graph.removeEdge(taskStep2id[std::make_tuple(task_i, passed_step + 1)], toNode);
							}
						}
						taskCurrStep[task_i] += 1;
					}
				}
			}
			
		}
		
		
		
		if (print_debug)
		{
			for (int task_i = 0; task_i < taskNum; task_i++)
			{
				cout << "task " << task_i << " constrained step " << shelf_constrain_mapfStep[task_i] << endl;
			}
			print_mapf(graph_start_t);
			mapf_collision_check(mapf);
		}
		
		


		cout << "################# TPG constructor finished #################" << endl;

	}
	
	std::tuple<vector<int>, std::map<pair<int,int>, int>> get_planned_task_step(int graph_start_t,
		vector<vector<tuple<pair<int,int>, int, int, int>>> & resultTrack,
		vector<vector<PointInfo>> & taskTrajInfo,
		vector<int> taskCurrStep)
	{
		// extract the task step information from resultTrack
		std::map<int,vector<pair<int,int>>> task_step_t;
		for (auto one_agent_path : resultTrack)
		{
			earlist_agent_avail_mapfT = min(earlist_agent_avail_mapfT, (int)one_agent_path.size() - 1);
			for (int t = graph_start_t; t < one_agent_path.size(); ++t)
			{
				int carry_taskID = get<2>(one_agent_path[t]);
				int state = get<1>(one_agent_path[t]);
				if (state == carry_taskID)
				{
					int carry_Step = get<3>(one_agent_path[t]);
					task_step_t[carry_taskID].emplace_back(carry_Step, t);
				}
			}
		}
		
		vector<int> task_mapfEnd_t;
		task_mapfEnd_t.resize(taskTrajInfo.size(), -1); // initialize the task mapfEnd_t with -1; by default it just end before start
		std::map<pair<int,int>, int> taskT_step; // map the task mapfStep back to original carry step
		for (auto& [taskID, carryStep_t] : task_step_t) 
		{
			// sort the carryStep_t by carryStep
			std::sort(carryStep_t.begin(), carryStep_t.end(), [](const pair<int, int>& a, const pair<int, int>& b) {
				return a.second < b.second;
			});
			
			if (print_debug) // TODO del here
			{
				cout << "task " << taskID << " planned carryStep_t: ";
				for (const auto& step : carryStep_t)
				{
					cout << "( t " << step.second << ", step " << step.first << ") --> ";
				}
				cout << endl;
			}

			
			vector<int> carryStep_list;
			for (const auto& step : carryStep_t)
			{
				carryStep_list.push_back(step.first);
			}

			int pre_carryStep = taskCurrStep[taskID];
			int mapf_t = 0;
			// expand the carryStep_t for every mapfStep
			for(int i=0; i < carryStep_t.size(); i++)
			{
				if (find(carryStep_list.begin() + i + 1, carryStep_list.end(), pre_carryStep) != carryStep_list.end())
				{
					continue;
				}
				
				while(mapf_t + graph_start_t < carryStep_t[i].second)
				{
					taskT_step[{taskID, mapf_t}] = pre_carryStep;
					mapf_t++;
				}
				pre_carryStep = carryStep_t[i].first;
			}
			taskT_step[{taskID, mapf_t}] = pre_carryStep;
			task_mapfEnd_t[taskID] = mapf_t;

			if (print_debug) // TODO del here
			{
				cout << "task " << taskID << " currStep: " << taskCurrStep[taskID]  << " planned taskT_step: ";
				for (const auto& [key, value] : taskT_step)
				{
					if (key.first == taskID)
					{
						cout << "( mapf_t " << key.second << " sys_t " << key.second + graph_start_t << ", step " << value << " ) --> ";
					}
				}
				cout << endl;
			}
			
		}
		
		return {task_mapfEnd_t, taskT_step};
	}
	
	
	vector<vector<pair<int, int>>> get_normalized_mapf(int start_step)
	{
		vector<vector<pair<int, int>>> norm_mapf;
		norm_mapf.resize(mapf.size());
		for (int i = 0; i < mapf.size(); i++)
		{
			// result should start from start_time
			norm_mapf[i].assign(mapf[i].begin() + start_step, mapf[i].end());
		}
		return norm_mapf;
	}

	bool mapf_collision_check(vector<vector<pair<int, int>>> paths) {
		// Find the maximum time step across all agents
		size_t max_time = 0;
		for (const auto& path : paths) {
			if (path.size() > max_time) {
				max_time = path.size();
			}
		}
	
		// Check for vertex collisions
		for (size_t t = 0; t < max_time; t++) {
			std::unordered_map<std::pair<int, int>, int, pair_hash> vertex_occupancy;
			
			for (size_t agent_i = 0; agent_i < paths.size(); agent_i++) {
				if (paths[agent_i].empty()) continue;
				
				// Get the position at time t (if path is shorter than t, use the last position)
				size_t effective_t = std::min(t, paths[agent_i].size() - 1);
				const auto& pos = paths[agent_i][effective_t];
				
				// Check if this position is already occupied at this time
				if (vertex_occupancy.find(pos) != vertex_occupancy.end()) {
					// Vertex collision found between agent_i and vertex_occupancy[pos]
					if (print_debug) {
						std::cout << "Error : Vertex collision at time " << t 
								  << " between agent " << agent_i 
								  << " and agent " << vertex_occupancy[pos] 
								  << " at position (" << pos.first << "," << pos.second << ")" << std::endl;
					}
					return false;
				}
				vertex_occupancy[pos] = agent_i;
			}
		}
	
		// Check for edge collisions
		for (size_t t = 0; t < max_time - 1; t++) {
			std::unordered_map<std::pair<std::pair<int, int>, std::pair<int, int>>, int, pair_pair_hash> edge_usage;
			
			for (size_t agent_i = 0; agent_i < paths.size(); agent_i++) {
				if (paths[agent_i].size() <= 1) continue;
				
				// Get positions at time t and t+1
				size_t effective_t1 = std::min(t, paths[agent_i].size() - 1);
				size_t effective_t2 = std::min(t + 1, paths[agent_i].size() - 1);
				
				const auto& pos1 = paths[agent_i][effective_t1];
				const auto& pos2 = paths[agent_i][effective_t2];
				
				// Only check if the agent actually moved
				if (pos1 != pos2) {
					// Check if another agent is moving in the opposite direction
					auto reverse_edge = std::make_pair(pos2, pos1);
					if (edge_usage.find(reverse_edge) != edge_usage.end()) {
						// Edge collision found between agent_i and edge_usage[reverse_edge]
						if (print_debug) {
							std::cout << "Error : Edge collision at time " << t 
									  << " between agent " << agent_i 
									  << " and agent " << edge_usage[reverse_edge]
									  << " on edge (" << pos1.first << "," << pos1.second << ")-(" 
									  << pos2.first << "," << pos2.second << ")" << std::endl;
						}
						return false;
					}
					
					// Record this edge usage
					edge_usage[std::make_pair(pos1, pos2)] = agent_i;
				}
			}
		}
		cout << "mapf_collision_check: great ! no collision found" << endl;
		return true; // No collisions found
	}


	bool mapf_collision_check_one_robust(vector<vector<pair<int, int>>> paths) {
		// Find the maximum time step across all agents
		size_t max_time = 0;
		for (const auto& path : paths) {
			if (path.size() > max_time) {
				max_time = path.size();
			}
		}
	
		// Check for vertex collisions
		for (size_t t = 0; t < max_time; t++) {
			std::unordered_map<std::pair<int, int>, int, pair_hash> vertex_occupancy;
			
			for (size_t agent_i = 0; agent_i < paths.size(); agent_i++) {
				if (paths[agent_i].empty()) continue;
				
				// Get the position at time t (if path is shorter than t, use the last position)
				size_t effective_t = std::min(t, paths[agent_i].size() - 1);
				const auto& pos = paths[agent_i][effective_t];
				
				// Check if this position is already occupied at this time
				if (vertex_occupancy.find(pos) != vertex_occupancy.end()) {
					// Vertex collision found between agent_i and vertex_occupancy[pos]
					if (print_debug) {
						std::cout << "Error : One robust check Vertex collision at time " << t 
								  << " between agent " << agent_i 
								  << " and agent " << vertex_occupancy[pos] 
								  << " at position (" << pos.first << "," << pos.second << ")" << std::endl;
					}
					return false;
				}
				vertex_occupancy[pos] = agent_i;

				// Check if the position is occupied by another agent at the previous time step
				if (t > 0) {
					size_t previous_t = t - 1;
					size_t effective_previous_t = std::min(previous_t, paths[agent_i].size() - 1);
					const auto& previous_pos = paths[agent_i][effective_previous_t];
					
					if (vertex_occupancy.find(previous_pos) != vertex_occupancy.end() && vertex_occupancy[previous_pos] != agent_i) {
						// One robust condition: if the position was occupied by another agent at the previous time step
						if (print_debug) {
							std::cout << "Error : One robust condition failed at time " << t 
									  << " for agent " << agent_i 
									  << " at position (" << pos.first << "," << pos.second << ")" 
									  << " previously occupied by agent " << vertex_occupancy[previous_pos] 
									  << " at time " << previous_t << std::endl;
						}
						return false;
					}
					vertex_occupancy[previous_pos] = agent_i; // Update occupancy for the previous position
				}
				


				
			}
		}
	
		// Check for edge collisions
		for (size_t t = 0; t < max_time - 1; t++) {
			std::unordered_map<std::pair<std::pair<int, int>, std::pair<int, int>>, int, pair_pair_hash> edge_usage;
			
			for (size_t agent_i = 0; agent_i < paths.size(); agent_i++) {
				if (paths[agent_i].size() <= 1) continue;
				
				// Get positions at time t and t+1
				size_t effective_t1 = std::min(t, paths[agent_i].size() - 1);
				size_t effective_t2 = std::min(t + 1, paths[agent_i].size() - 1);
				
				const auto& pos1 = paths[agent_i][effective_t1];
				const auto& pos2 = paths[agent_i][effective_t2];
				
				// Only check if the agent actually moved
				if (pos1 != pos2) {
					// Check if another agent is moving in the opposite direction
					auto reverse_edge = std::make_pair(pos2, pos1);
					if (edge_usage.find(reverse_edge) != edge_usage.end()) {
						// Edge collision found between agent_i and edge_usage[reverse_edge]
						if (print_debug) {
							std::cout << "Edge collision at time " << t 
									  << " between agent " << agent_i 
									  << " and agent " << edge_usage[reverse_edge]
									  << " on edge (" << pos1.first << "," << pos1.second << ")-(" 
									  << pos2.first << "," << pos2.second << ")" << std::endl;
						}
						return false;
					}
					
					// Record this edge usage
					edge_usage[std::make_pair(pos1, pos2)] = agent_i;
				}
			}
		}
		cout << "mapf_collision_check: great ! one robust no collision found" << endl;
		return true; // No collisions found
	}


	void print_mapf(int offset)
	{
		
		cout << "mapf: " <<  " offset " << offset << endl;
		for (int i = 0; i < mapf.size(); i++)
		{
			cout << "shelf " << i <<  " constraint_t " << shelf_constrain_mapfStep[i] << " : ";
			for (int j = 0; j < mapf[i].size(); j++)
			{
				cout << "( t " << j << " "  << " ori_t " << offset + j  << " @ " << mapf[i][j].first << "," << mapf[i][j].second << " oriStep " << mapf_oriStep[i][j] <<  " ) --> ";
			}
			cout << endl;
		}

		cout << "mapf_oriStep: " << endl;
		for (int i = 0; i < mapf_oriStep.size(); i++)
		{
			cout << "shelf " << i << ": ";
			for (int j = 0; j < mapf_oriStep[i].size(); j++)
			{
				cout << "( t " << j << " " << mapf_oriStep[i][j] << ") --> ";
			}
			cout << endl;
		}
		
	}
	bool print_debug = false; // TODO false

private:
	
	std::map<pair<int, int>, int> shelf_traj_time;



	bool mapf_collision_check() {
		// Find the maximum time step across all agents
		size_t max_time = 0;
		for (const auto& path : mapf) {
			if (path.size() > max_time) {
				max_time = path.size();
			}
		}
	
		// Check for vertex collisions
		for (size_t t = 0; t < max_time; t++) {
			std::unordered_map<std::pair<int, int>, int, pair_hash> vertex_occupancy;
			
			for (size_t agent_i = 0; agent_i < mapf.size(); agent_i++) {
				if (mapf[agent_i].empty()) continue;
				
				// Get the position at time t (if path is shorter than t, use the last position)
				size_t effective_t = std::min(t, mapf[agent_i].size() - 1);
				const auto& pos = mapf[agent_i][effective_t];
				
				// Check if this position is already occupied at this time
				if (vertex_occupancy.find(pos) != vertex_occupancy.end()) {
					// Vertex collision found between agent_i and vertex_occupancy[pos]
					if (print_debug) {
						std::cout << "Vertex collision at time " << t 
								  << " between agent " << agent_i 
								  << " and agent " << vertex_occupancy[pos] 
								  << " at position (" << pos.first << "," << pos.second << ")" << std::endl;
					}
					return false;
				}
				vertex_occupancy[pos] = agent_i;
			}
		}
	
		// Check for edge collisions
		for (size_t t = 0; t < max_time - 1; t++) {
			std::unordered_map<std::pair<std::pair<int, int>, std::pair<int, int>>, int, pair_pair_hash> edge_usage;
			
			for (size_t agent_i = 0; agent_i < mapf.size(); agent_i++) {
				if (mapf[agent_i].size() <= 1) continue;
				
				// Get positions at time t and t+1
				size_t effective_t1 = std::min(t, mapf[agent_i].size() - 1);
				size_t effective_t2 = std::min(t + 1, mapf[agent_i].size() - 1);
				
				const auto& pos1 = mapf[agent_i][effective_t1];
				const auto& pos2 = mapf[agent_i][effective_t2];
				
				// Only check if the agent actually moved
				if (pos1 != pos2) {
					// Check if another agent is moving in the opposite direction
					auto reverse_edge = std::make_pair(pos2, pos1);
					if (edge_usage.find(reverse_edge) != edge_usage.end()) {
						// Edge collision found between agent_i and edge_usage[reverse_edge]
						if (print_debug) {
							std::cout << "Edge collision at time " << t 
									  << " between agent " << agent_i 
									  << " and agent " << edge_usage[reverse_edge]
									  << " on edge (" << pos1.first << "," << pos1.second << ")-(" 
									  << pos2.first << "," << pos2.second << ")" << std::endl;
						}
						return false;
					}
					
					// Record this edge usage
					edge_usage[std::make_pair(pos1, pos2)] = agent_i;
				}
			}
		}
	
		return true; // No collisions found
	}

	bool is_one_robust(int pre_t, int curr_shelf, pair<int, int> loc)
	{
		return true; // TODO ignore one robust
		if (pre_t < 0){
			return true; // no previous time step, always robust
		}

		for(int shelf_i = 0; shelf_i < mapf.size(); shelf_i++)
		{
			if (mapf[shelf_i][pre_t] == loc && shelf_i != curr_shelf)
			{
				if (print_debug) cout << "shelf " << curr_shelf << " try to move to loc (" << loc.first << "," << loc.second << ") is not 1-robust, repeat with mapf time " << pre_t << " because shelf " << shelf_i << " is also at the same location" << endl;
				return false; // not one robust, another shelf is at the same location
			}
		}
		return true; // one robust, no other shelf is at the same location
		
	}

	bool check_pass_all_locs(vector<vector<PointInfo>> & taskTrajInfo, vector<int> taskLoc)
	{
		bool all_pass = true;
		for (int shelf_i = 0; shelf_i < taskTrajInfo.size(); shelf_i++)
		{
			vector<pair<int, int>> ori_loc_list;
			for (int j = taskLoc[shelf_i]; j < taskTrajInfo[shelf_i].size(); j++)
			{
				if (ori_loc_list.size() == 0 || ori_loc_list.back() != taskTrajInfo[shelf_i][j].loc)
				{
					ori_loc_list.push_back(taskTrajInfo[shelf_i][j].loc);
				}
			}
			   
			vector<pair<int, int>> mapf_loc_list;
			for (int j = 0; j < mapf[shelf_i].size(); j++)
			{
				if (mapf_loc_list.size() == 0 || mapf_loc_list.back() != mapf[shelf_i][j])
				{
					mapf_loc_list.push_back(mapf[shelf_i][j]);
				}
			}

			if (ori_loc_list != mapf_loc_list)
			{
				all_pass = false;
				cout << "shelf " << shelf_i << " ori_loc_list : ";
				for (int j = 0; j < ori_loc_list.size(); j++)
				{
					cout << "(" << ori_loc_list[j].first << "," << ori_loc_list[j].second << ") --> ";
				}
				cout << endl;

				cout << "shelf " << shelf_i << " mapf_loc_list: ";
				for (int j = 0; j < mapf_loc_list.size(); j++)
				{
					cout << "(" << mapf_loc_list[j].first << "," << mapf_loc_list[j].second << ") --> ";
				}
				cout << endl;
			}
		}

		if (all_pass)
		{
			cout << "all shelves pass all locs" << endl;
		}
		else
		{
			cout << "some shelves do not pass all locs" << endl;
		}
		return all_pass;
	}
};