#pragma once

#include <iostream>
#include <unordered_map>
#include <unordered_set>
#include <vector>
#include <stack>
#include <algorithm> // for std::remove, std::find
#include <fstream>
#include "common.h"
#include "CBSHelper.h"
#include "directGraph.h"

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

    TPG() = default;
    TPG(vector<vector<pair<int, int>>> agent_Paths,
        vector<vector<PointInfo>> taskTrajInfo,
        vector<int> agentPickupLen,
        vector<int> agentCarryLen,
        vector<vector<int>> agentCarryingStep,
        vector<int> agent_assignTask,
        DirectedGraph curr_graph,
        vector<int> taskLoc,
        std::map<int, int> task_carryAgent,
        std::map<std::tuple<int, int>, int> taskStep2id,
        std::map<int, std::tuple<int, int>> id2taskStep)
    {
        int earlist_agent_avail_time = 10000; // the earliest time that an agent can be available
        int max_planned_time = 0;             // the max time that the agent have been planned
        int mapf_t = 0;
        mapf.resize(taskLoc.size());
        shelf_avail_mapfTime.resize(taskLoc.size()); // shelf can change path >= shelf_avail_mapfTime[shelf_i]
        shelf_avail_oriStep.resize(taskLoc.size()); // shelf can change start from step >= shelf_avail_oriStep[shelf_i] ; if shelf_avail_oriStep[shelf_i] == -1, shelf is finished and not replannable
        auto taskLocCopy = taskLoc;

        for (int i = 0; i < agent_Paths.size(); i++)
        {
            if (agent_assignTask[i] == -1)
                continue;
            earlist_agent_avail_time = min(earlist_agent_avail_time, agentPickupLen[i] + agentCarryLen[i]);
            max_planned_time = max(max_planned_time, agentPickupLen[i] + agentCarryLen[i]);
            shelf_avail_mapfTime[agent_assignTask[i]] = agentPickupLen[i] + agentCarryLen[i];
            if (agentCarryingStep[i].back() < taskTrajInfo[agent_assignTask[i]].size() - 1)
            {
                shelf_avail_oriStep[agent_assignTask[i]] = agentCarryingStep[i].back() + 1;
            }
            else
            {
                shelf_avail_oriStep[agent_assignTask[i]] = -1;
            }
        }

        // make sure the type 2 edge for the current vertex is not in the graph
        for (int shelf_i = 0; shelf_i < taskLoc.size(); shelf_i++)
        {
            auto toNodes = curr_graph.fromTo[taskStep2id[std::make_tuple(shelf_i, taskLoc[shelf_i])]];
            for (auto toNode : toNodes)
            {
                if (get<0>(id2taskStep[toNode]) != shelf_i)
                {
                    curr_graph.removeEdge(taskStep2id[std::make_tuple(shelf_i, taskLoc[shelf_i])], toNode);
                }
            }
            if (print_debug) cout << "shelf " << shelf_i << " taskLoc " << taskLoc[shelf_i] << endl;
        }


        for (int i = 0; i < taskLoc.size(); i++)
        {
            if (find(agent_assignTask.begin(), agent_assignTask.end(), i) == agent_assignTask.end()){
                shelf_avail_mapfTime[i] = earlist_agent_avail_time;
                if (taskLoc[i] < taskTrajInfo[i].size() - 1)
                {
                    shelf_avail_oriStep[i] = -1;
                }
                else
                {
                    shelf_avail_oriStep[i] = taskLoc[i] + 1;
                }
            }
        }


        cout << " earlist_agent_avail_time " << earlist_agent_avail_time << " max_planned_time " << max_planned_time << endl;

        while (curr_graph.fromTo.size() > 0 || curr_graph.toFrom.size() > 0)
        {
            if (print_debug)
            {
                cout << "####### mapf_t " << mapf_t << " curr_graph fromTo size " << curr_graph.fromTo.size() << " toFrom size " << curr_graph.toFrom.size() << endl;
            }

            set<int> updated_shelf;
            updated_shelf.clear();
            if (mapf_t < earlist_agent_avail_time) // all uncarrying shelves stay still
            {
                for (int shelf_i = 0; shelf_i < taskLoc.size(); shelf_i++)
                {
                    if (find(agent_assignTask.begin(), agent_assignTask.end(), shelf_i) != agent_assignTask.end())
                    {
                        // if the shelf is carrying
                        int agent_i = task_carryAgent[shelf_i];
                        // update the graph & taskLoc; current task is at step mapf_t
                        if (mapf_t >= agentPickupLen[agent_i]){
                            // update the mapf
                            mapf[shelf_i].push_back(agent_Paths[agent_i][mapf_t]);
                            int shelf_curr_step = agentCarryingStep[agent_i][mapf_t - agentPickupLen[agent_i]];
                            // remove all type 2 out edges
                            int vID = taskStep2id[std::make_tuple(shelf_i, shelf_curr_step)];
                            auto out_nodes = curr_graph.fromTo[vID];
                            for (auto out_node : out_nodes)
                            {
                                if (get<0>(id2taskStep[out_node]) != shelf_i)
                                {
                                    curr_graph.removeEdge(vID, out_node);
                                }
                                
                            }
                            if (shelf_curr_step != taskLoc[shelf_i]){
                                // remove the passed node
                                int passed_vID = taskStep2id[std::make_tuple(shelf_i, taskLoc[shelf_i])];
                                curr_graph.removeNode(passed_vID);
                                cout << "carrying shelf remove passed node " << passed_vID << " task " << shelf_i << " step " << taskLoc[shelf_i] << " shelf_curr_step " << shelf_curr_step << endl;
                                if (print_debug)
                                {
                                    cout << " agent_i " << agent_i << " task " << agent_assignTask[agent_i]  << " pickupLen " << agentPickupLen[agent_i] << " carryLen " << agentCarryLen[agent_i] << " mapf_t " << mapf_t  << " agentCarryingStep :  " ;
                                    for (int j = 0; j < agentCarryingStep[agent_i].size(); j++)
                                    {
                                        cout << " (" << j << " " << agentCarryingStep[agent_i][j] << ") ; ";
                                    }
                                    cout << endl;

                                }
                                taskLoc[shelf_i] = shelf_curr_step;
                            }

                        }
                        else{
                            mapf[shelf_i].push_back(taskTrajInfo[shelf_i][taskLoc[shelf_i]].loc); // uncarrying shelf should stay still
                        }
                        
                        }
                    else
                    {
                        mapf[shelf_i].push_back(taskTrajInfo[shelf_i][taskLoc[shelf_i]].loc); // uncarrying shelf should stay still
                    }
                }
            }
            else
            {

                if (mapf_t < max_planned_time)
                {
                    // first move the carrying shelfves
                    for (int agent_i = 0; agent_i < agent_Paths.size(); agent_i++)
                    {
                        if (agent_assignTask[agent_i] == -1 || mapf_t >= agentPickupLen[agent_i] + agentCarryLen[agent_i]) continue;
                            
                        int shelf_i = agent_assignTask[agent_i];
                        updated_shelf.insert(shelf_i);
                        // update the graph & taskLoc; current task is at step mapf_t
                        if (mapf_t >= agentPickupLen[agent_i]){
                            mapf[shelf_i].push_back(agent_Paths[agent_i][mapf_t]);
                            int shelf_curr_step = agentCarryingStep[agent_i][mapf_t - agentPickupLen[agent_i]];
                            // remove all type 2 out edges
                            int vID = taskStep2id[std::make_tuple(shelf_i, shelf_curr_step)];
                            auto out_nodes = curr_graph.fromTo[vID];
                            for (auto out_node : out_nodes)
                            {
                                if (get<0>(id2taskStep[out_node]) != shelf_i)
                                {
                                    curr_graph.removeEdge(vID, out_node);
                                }
                                
                            }
                            if (shelf_curr_step != taskLoc[shelf_i]){
                                // remove the passed node
                                int passed_vID = taskStep2id[std::make_tuple(shelf_i, taskLoc[shelf_i])];
                                curr_graph.removeNode(passed_vID);
                                cout << "carrying shelf remove passed node " << passed_vID << " task " << shelf_i << " step " << taskLoc[shelf_i] <<  " shelf_curr_step " << shelf_curr_step << endl;

                                if (print_debug)
                                {
                                    cout << " agent_i " << agent_i << " task " << agent_assignTask[agent_i] << " pickupLen " << agentPickupLen[agent_i] << " carryLen " << agentCarryLen[agent_i] << " mapf_t " << mapf_t  << " agentCarryingStep :  " ;
                                    for (int j = 0; j < agentCarryingStep[agent_i].size(); j++)
                                    {
                                        cout << " (" << j << " " << agentCarryingStep[agent_i][j] << ") ; ";
                                    }
                                    cout << endl;

                                }
                                if (print_debug) cout << " update taskLoc " << shelf_i << " from " << taskLoc[shelf_i] << " to " << shelf_curr_step << endl;
                                taskLoc[shelf_i] = shelf_curr_step;
                            }

                        }else{
                            mapf[shelf_i].push_back(taskTrajInfo[shelf_i][taskLoc[shelf_i]].loc); // uncarrying shelf should stay still
                        }
                        
                    }
                }

                int num_zero_degree_nodes = 0;
                for (int shelf_i = 0; shelf_i < taskLoc.size(); shelf_i++)
                {
                    if (updated_shelf.find(shelf_i) == updated_shelf.end())
                    {
                        updated_shelf.insert(shelf_i);
                        if (taskLoc[shelf_i] == taskTrajInfo[shelf_i].size() - 1)
                        {

                            mapf[shelf_i].push_back(taskTrajInfo[shelf_i][taskLoc[shelf_i]].loc); // finished shelf stay still
                            curr_graph.removeNode(taskStep2id[std::make_tuple(shelf_i, taskLoc[shelf_i])]);
                            continue;
                        }

                        int next_shelf_vID = taskStep2id[std::make_tuple(shelf_i, taskLoc[shelf_i] + 1)];
                        int curr_shelf_vID = taskStep2id[std::make_tuple(shelf_i, taskLoc[shelf_i])];

                        // if inDegree == 0, remove the node
                        if (curr_graph.toFrom[next_shelf_vID].size() == 1 && curr_graph.toFrom[next_shelf_vID].find(curr_shelf_vID) != curr_graph.toFrom[next_shelf_vID].end())
                        {
                            num_zero_degree_nodes += 1;
                            mapf[shelf_i].push_back(taskTrajInfo[shelf_i][taskLoc[shelf_i] + 1].loc);
                            auto out_nodes = curr_graph.fromTo[next_shelf_vID];

                            if (print_debug)
                            {
                                cout << " curr_graph.toFrom[next_shelf_vID].size() " << curr_graph.toFrom[next_shelf_vID].size() << " curr_graph.toFrom[next_shelf_vID].find(curr_shelf_vID) != curr_graph.toFrom[next_shelf_vID].end() " << (curr_graph.toFrom[next_shelf_vID].find(curr_shelf_vID) != curr_graph.toFrom[next_shelf_vID].end()) << endl;
                                cout << "next_shelf_vID " << next_shelf_vID <<  " task " << shelf_i << " step " << taskLoc[shelf_i] + 1 << " type 2 inDegree == 0: remove dep ";
                                for (auto out_node : out_nodes)
                                {
                                    cout << out_node << " ( task " << get<0>(id2taskStep[out_node]) << " step " << get<1>(id2taskStep[out_node]) << " ) ";
                                }
                                cout << endl;

                                cout << " curr_shelf_vID " << curr_shelf_vID << " to nodes : ";
                                for (auto to_node : curr_graph.fromTo[curr_shelf_vID])
                                {
                                    cout << to_node << " ( task " << get<0>(id2taskStep[to_node]) << " step " << get<1>(id2taskStep[to_node]) << " ) ";
                                }
                                cout << endl;


                            }
                            
                            for (auto out_node : out_nodes)
                            {
                                if (get<0>(id2taskStep[out_node]) != shelf_i)
                                {
                                    curr_graph.removeEdge(next_shelf_vID, out_node);
                                }
                            }
                            curr_graph.removeNode(curr_shelf_vID);
                            if (print_debug) cout << " increment taskLoc " << shelf_i << " from " << taskLoc[shelf_i] << " to " << taskLoc[shelf_i] + 1 << endl;
                            taskLoc[shelf_i] += 1;
                        }
                        else
                        {
                            if (print_debug)
                            {
                                cout << " curr_graph.toFrom[next_shelf_vID].size() " << curr_graph.toFrom[next_shelf_vID].size() << " curr_graph.toFrom[next_shelf_vID].find(curr_shelf_vID) != curr_graph.toFrom[next_shelf_vID].end() " << (curr_graph.toFrom[next_shelf_vID].find(curr_shelf_vID) != curr_graph.toFrom[next_shelf_vID].end()) << endl;
                                cout << " curr_shelf_vID " << curr_shelf_vID << " to nodes : ";
                                for (auto to_node : curr_graph.fromTo[curr_shelf_vID])
                                {
                                    cout << to_node << " ( task " << get<0>(id2taskStep[to_node]) << " step " << get<1>(id2taskStep[to_node]) << " ) ";
                                }
                                cout << endl;

                                cout << " next_shelf_vID " << next_shelf_vID <<   " task " << shelf_i << " step " << taskLoc[shelf_i] + 1 << " type 2 inDegree != 0: curr_graph.toFrom[next_shelf_vID].size() " << curr_graph.toFrom[next_shelf_vID].size() << " from nodes : " ;
                                int type2_num = 0;
                                for (auto from_node : curr_graph.toFrom[next_shelf_vID])
                                {
                                    if (get<0>(id2taskStep[from_node]) != shelf_i)
                                    {
                                        type2_num++;
                                    }
                                    cout << from_node << " ( task " << get<0>(id2taskStep[from_node]) << " step " << get<1>(id2taskStep[from_node]) << " ) ";
                                }
                                cout << endl;
                                if (type2_num == 0)
                                {
                                    cout << "Error:  type 2 inDegree == 0" << endl;
                                    exit(0);
                                }

                            }
                            mapf[shelf_i].push_back(taskTrajInfo[shelf_i][taskLoc[shelf_i]].loc);
                        }
                    }
                }
                cout << "########### num_zero_degree_nodes " << num_zero_degree_nodes << endl;
                if (num_zero_degree_nodes == 0)
                {
                    cout << "curr_graph.fromTo.size() " << curr_graph.fromTo.size() << " curr_graph.toFrom.size() " << curr_graph.toFrom.size() << endl;

                    if (print_debug){
                        for (auto from_node : curr_graph.fromTo)
                        {
                            cout << "from node " << from_node.first << " to nodes : ";
                            for (auto to_node : from_node.second)
                            {
                                cout << to_node << " ( task " << get<0>(id2taskStep[to_node]) << " step " << get<1>(id2taskStep[to_node]) << " ) ";
                            }
                            cout << endl;
                        }

                        for (auto to_node : curr_graph.toFrom)
                        {
                            cout << "to node " << to_node.first << " from nodes : ";
                            for (auto from_node : to_node.second)
                            {
                                cout << from_node << " ( task " << get<0>(id2taskStep[from_node]) << " step " << get<1>(id2taskStep[from_node]) << " ) ";
                            }
                            cout << endl;
                        }
                    }

//                    exit(0);
                }
            }
            mapf_t++;
        }

        // print_mapf(); // TODO delete later
        // mapf_collision_check(); // TODO delete later
        // check_pass_all_locs(taskTrajInfo, taskLocCopy); // TODO delete later
//        exit(0); // TODO del later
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


private:
    
    vector<int> shelf_avail_mapfTime;
    vector<int> shelf_avail_oriStep;
    std::map<pair<int, int>, int> shelf_traj_time;
    int print_debug = 1;

    void print_mapf()
    {
        cout << "mapf: " << endl;
        for (int i = 0; i < mapf.size(); i++)
        {
            cout << "shelf " << i << ": ";
            for (int j = 0; j < mapf[i].size(); j++)
            {
                cout << "(" << mapf[i][j].first << "," << mapf[i][j].second << ") ";
            }
            cout << endl;
        }
    }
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

    bool check_pass_all_locs(vector<vector<PointInfo>> taskTrajInfo, vector<int> taskLoc)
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