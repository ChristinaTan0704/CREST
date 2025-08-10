#pragma once

#include <iostream>
#include <unordered_map>
#include <unordered_set>
#include <vector>
#include <stack>
#include <algorithm> // for std::remove, std::find
#include <fstream>
#include "common.h"
// using namespace std;


 

class DirectedGraph
{
public:
    double debug_build_time = 0; // debug flagi
    DirectedGraph() = default;

    DirectedGraph(const DirectedGraph &other)
    {
        // Deep copy of adjacency lists
        auto build_start = std::chrono::system_clock::now();
        fromTo.reserve(other.fromTo.size());
        toFrom.reserve(other.toFrom.size());
        fromTo = other.fromTo;
        toFrom = other.toFrom;
        debug_build_time = std::chrono::duration<double>(std::chrono::system_clock::now() - build_start).count();
    }

    // Adjacency list to represent the graph (from -> to)
    std::unordered_map<int, std::unordered_set<int>> fromTo;

    // Reverse adjacency list to represent incoming edges (to -> from)
    std::unordered_map<int, std::unordered_set<int>> toFrom;

	std::unordered_map<int, std::tuple<int, int>> id2taskStep; // TODO del
    bool print_debug = false; // debug flag


    std::pair<std::unordered_map<int, int>, int> computeNodeTimesWithMax(
    const std::unordered_map<int, int>& input_node_time)
    {
        std::unordered_map<int, int> node_time = input_node_time;
        std::unordered_map<int, int> in_degree;

        // Step 1: Compute in-degrees (number of incoming edges)
        for (const auto& [from, to_set] : fromTo) {
            for (int to : to_set) {
                in_degree[to]++;
            }
        }

        std::queue<int> q;

        // Step 2: Initialize queue with nodes from input_node_time
        for (const auto& [node, time] : input_node_time) {
            q.push(node);
        }

        int max_time = 0;
        for (const auto& [node, time] : input_node_time) {
            max_time = std::max(max_time, time);
        }

        // Step 3: Propagate times forward in topological order
        while (!q.empty()) {
            int curr = q.front();
            q.pop();

            int curr_time = node_time[curr];

            for (int parent : fromTo[curr]) {
                int new_time = curr_time + 1;

                if (node_time.find(parent) == node_time.end()) {
                    node_time[parent] = new_time;
                } else {
                    node_time[parent] = std::max(node_time[parent], new_time);
                }

                max_time = std::max(max_time, node_time[parent]);

                in_degree[parent]--;
                if (in_degree[parent] == 0) {
                    q.push(parent);
                }
                // cout << "current node " << curr << "( task " << get<0>(id2taskStep[curr]) << " step " << get<1>(id2taskStep[curr]) << " )" 
                // << " parent node " << parent << "( task " << get<0>(id2taskStep[parent]) << " step " << get<1>(id2taskStep[parent]) << " )"
                // << " curr_time " << curr_time << " parent time " << node_time[parent]
                // << " new_time " << new_time << " in_degree[parent] " << in_degree[parent] << std::endl;
            }

            
        }

        return {node_time, max_time};
    }
    
        

int getEdgeCount()
    {
        int count = 0;
        for (const auto &pair : fromTo)
        {
            count += pair.second.size();
        }
        return count;
    }


    void print_graph(){
        for (const auto &pair : fromTo)
        {
            if (print_debug) cout << pair.first << " -> ";
            for (int to : pair.second)
            {
                if (print_debug) cout << to << " ";
            }
            if (print_debug) cout << std::endl;
        }

        for (const auto &pair : toFrom)
        {
            if (print_debug) cout << pair.first << " <- ";
            for (int from : pair.second)
            {
                if (print_debug) cout << from << " ";
            }
            if (print_debug) cout << std::endl;
        }
    }

    // Add an edge from 'from' to 'to'
    void addEdge(int from, int to)
    {
        if (print_debug) cout << "addEdge " << from << " --> " << to << endl; // debug TODO del
        fromTo[from].insert(to);
        toFrom[to].insert(from);
    }

    bool NodeInGraph(int node)
    {
        return fromTo.find(node) != fromTo.end() || toFrom.find(node) != toFrom.end();
    }

    bool EdgeInGraph(int from, int to)
    {
        return fromTo.find(from) != fromTo.end() && fromTo.at(from).find(to) != fromTo.at(from).end(); // don't need to check toFrom
    }

    // Remove a node by its ID
    bool removeNode(int node)
    {
        if (print_debug) cout << "## removeNode " << node << endl; // debug TODO del
        // Check if the node exists
        if (print_debug && (fromTo.find(node) == fromTo.end() && toFrom.find(node) == toFrom.end()))
        {
            if (print_debug) cout << "removeNode Error: " << node << " not in the graph fromTo.find(node) == fromTo.end() && toFrom.find(node) == toFrom.end()" << endl;
            return false;
        }

        // Remove all outgoing edges from the node
        if (fromTo.find(node) != fromTo.end())
        {
            for (int to : fromTo.at(node))
            {
                // Remove the corresponding incoming edge in toFrom
                // auto& fromList = toFrom[to];
                // if (print_debug) cout << "remove " << node << " from " << to << " in toFrom[] " << std::endl;
                // fromList.erase(node);
                toFrom.at(to).erase(node);
                if (print_debug) cout << "remove node " << node << " in toFrom[to] of to_node " << to << " in toFrom[] " << std::endl;
            }

            fromTo.erase(node);
            if (print_debug) cout << "remove node " << node << " in fromTo[] " << std::endl;
        }

        if (toFrom.find(node) != toFrom.end())
        {
            for (int from : toFrom.at(node))
            {
                fromTo.at(from).erase(node);
                if (print_debug) cout << "remove node " << node << " in fromTo[from] of from_node " << from << " in fromTo[] " << std::endl;
            }
            toFrom.erase(node);
            if (print_debug) cout << "remove node " << node << " in toFrom[] " << std::endl;
        }

        if (print_debug && (fromTo.find(node) != fromTo.end() || toFrom.find(node) != toFrom.end()))
        {
            if (print_debug) cout << "removeNode Error: " << node << " still in the graph after removal from fromTo and toFrom" << endl;
        }

        return true;
    }

    void updateIndegree(vector<int> &in_degree)
    {
        for (const auto &pair : toFrom)
        {
            in_degree[pair.first] = pair.second.size();
        }
        return;
    }

    // Remove an edge from 'from' to 'to'
    void removeEdge(int from, int to)
    {
        // Check if the edge exists in fromTo
        if (print_debug && fromTo.find(from) == fromTo.end())
        {
            if (print_debug) cout << "removeEdge Error: fromTo.find(from) == fromTo.end()" << endl;
            return;
        }

        // Remove the edge from fromTo
        fromTo.at(from).erase(to);
        toFrom.at(to).erase(from);

        if (print_debug) cout << "removeEdge " << from << " --> " << to << endl;
        if (print_debug) cout << "after removal : fromTo[from].size() " << fromTo.at(from).size() << " toFrom[from].size() " << toFrom.at(from).size() << endl;

        return;
    }

    // Detect if there is a cycle in the graph
    bool hasCycle()
    {
        std::unordered_set<int> visited;
        std::unordered_set<int> inStack;
        for (const auto &pair : fromTo)
        {
            if (hasCycleUtil(pair.first, visited, inStack))
            {
                return true;
            }
        }
        return false;
    }

    // Check if there is a cycle starting from a given node
    bool hasCycleFromNode(int start)
    {
        std::unordered_set<int> visited;
        std::unordered_set<int> inStack;
        bool has_cycle_util = hasCycleUtil(start, visited, inStack);
        // // TODO debug del
        // int count = 0;
        // for (int v : visited) {
        //     if (v > 0) ++count;
        // }
        // cout << "hasCycleFromNode " << " visited count " << count << endl;
        return has_cycle_util;
    }

    // Function to export the graph as a DOT file
    void exportToDOT(const std::string &filename)
    {
        std::ofstream file(filename);
        if (!file)
        {
            std::cerr << "Error opening file!\n";
            return;
        }

        file << "digraph G {\n";
        for (const auto &pair : fromTo)
        {
            int from = pair.first;
            for (int to : pair.second)
            {
                file << "    " << from << " -> " << to << ";\n";
            }
        }
        file << "}\n";

        file.close();
        if (print_debug) cout << "DOT file generated: " << filename << std::endl;
    }

    void check_graph(std::vector<int> &in_degree)
    {
        return;
        for (const auto &pair : toFrom)
        {
            if (pair.second.size() != in_degree[pair.first])
            {
                if (print_debug) cout << "Error: " << pair.first << " in_degree " << in_degree[pair.first] << " toFrom size " << pair.second.size() << std::endl;
            }

            for (int one_from : pair.second)
            {
                // std::find(fromTo.begin(), fromTo.end(), one_from) == fromTo.end()
                if (fromTo.find(one_from) == fromTo.end())
                {
                    if (print_debug) cout << "Error: Node " << one_from << " --> " << pair.first << " in toFrom not in fromTo List (fromNode) " << pair.first << endl;
                    if (print_debug) cout << std::endl;
                }
                else if (std::find(fromTo.at(one_from).begin(), fromTo.at(one_from).end(), pair.first) == fromTo.at(one_from).end())
                {
                    if (print_debug) cout << "Error: Edge " << pair.first << " --> " << one_from << " in toFrom not in fromTo one_from = " << one_from << "Current fromTo[one_from] List :";
                    for (int one_to : fromTo.at(one_from))
                    {
                        if (print_debug) cout << one_to << " ";
                    }
                    if (print_debug) cout << std::endl;
                }
            }
        }

        for (const auto &pair : fromTo)
        {

            for (int one_to : pair.second)
            {
                if (toFrom.find(one_to) == toFrom.end())
                {
                    if (print_debug) cout << "Error: Node " << pair.first << " --> " << one_to << " in fromTo not in toFrom List (toNode) " << pair.first << endl;
                    if (print_debug) cout << std::endl;
                }
                else if (std::find(toFrom.at(one_to).begin(), toFrom.at(one_to).end(), pair.first) == toFrom.at(one_to).end())
                {
                    if (print_debug) cout << "Error: Edge " << one_to << " --> " << pair.first << " in fromTo not in toFrom one_to = " << one_to << "Current toFrom[one_to] List :";
                    for (int one_from : toFrom.at(one_to))
                    {
                        if (print_debug) cout << one_from << " ";
                    }
                    if (print_debug) cout << std::endl;
                }
            }
        }
        if (print_debug) cout << "check_graph() : check done" << endl;
        return;
    }

    void topologicalSort(std::unordered_map<int, std::tuple<int, int>> id2taskStep, set<int> finished_tasks, vector<int> taskLoc)
    {
        // Calculate in-degree for each node
        std::unordered_map<int, int> inDegree;

        // Initialize in-degree for all nodes that have outgoing edges
        for (const auto &pair : fromTo)
        {
            inDegree[pair.first]; // Ensure node exists in map (default 0)
            for (int neighbor : pair.second)
            {
                inDegree[neighbor]++;
            }
        }

        // Also include nodes that only have incoming edges
        for (const auto &pair : toFrom)
        {
            if (fromTo.find(pair.first) == fromTo.end())
            {
                inDegree[pair.first]; // Ensure node exists in map (default 0)
            }
        }

        // Queue for nodes with zero in-degree
        std::queue<int> zeroInDegreeQueue;
        for (const auto &pair : inDegree)
        {
            if (pair.second == 0)
            {
                zeroInDegreeQueue.push(pair.first);
            }
        }

        std::vector<int> topologicalOrder;
        int visitedCount = 0;

        while (!zeroInDegreeQueue.empty())
        {
            int node = zeroInDegreeQueue.front();
            zeroInDegreeQueue.pop();
            topologicalOrder.push_back(node);
            visitedCount++;

            // Reduce in-degree of all neighbors
            if (fromTo.find(node) != fromTo.end())
            {
                for (int neighbor : fromTo.at(node))
                {
                    inDegree[neighbor]--;
                    if (inDegree[neighbor] == 0)
                    {
                        zeroInDegreeQueue.push(neighbor);
                    }
                }
            }
        }

        // Check if topological sort is possible (no cycle)
        if (visitedCount != inDegree.size())
        {
            if (print_debug) cout << "Graph has a cycle! Topological sort not possible.\n";
            return;
        }

        // Print the topological order
        if (print_debug) cout << "Topological order:\n";
        for (int node : topologicalOrder)
        {
            auto taskStep = id2taskStep[node];
            int taskID = std::get<0>(taskStep);
            int step = std::get<1>(taskStep);

            int type2_dep_num;
            if (toFrom.find(node) == toFrom.end())
            {
                type2_dep_num = 0;
                if (print_debug) cout << "Vertex " << node << " ( inDegree 0 type2_dep_num " << type2_dep_num << " task " << std::get<0>(id2taskStep[node]) << " step " << std::get<1>(id2taskStep[node]) << " currentStep " << taskLoc[taskID] << " lastStep " << (taskLoc[taskID] == std::get<1>(id2taskStep[node])) << " finished " << (std::find(finished_tasks.begin(), finished_tasks.end(), taskID) != finished_tasks.end()) << " from nodes : ";
            }
            else
            {
                type2_dep_num = toFrom.at(node).size();
                for (int oneFrom : toFrom.at(node))
                {
                    if (get<0>(id2taskStep[oneFrom]) == taskID)
                    {
                        type2_dep_num--;
                    }
                }
                if (print_debug) cout << "Vertex " << node << " ( inDegree " << toFrom.at(node).size() << " type2_dep_num " << type2_dep_num << " task " << std::get<0>(id2taskStep[node]) << " step " << std::get<1>(id2taskStep[node]) << " currentStep " << taskLoc[taskID] << " lastStep " << (taskLoc[taskID] == std::get<1>(id2taskStep[node])) << " finished " << (std::find(finished_tasks.begin(), finished_tasks.end(), taskID) != finished_tasks.end()) << " from nodes : ";
            }
            

            
            if (toFrom.find(node) != toFrom.end())
            {
                for (int oneFrom : toFrom.at(node))
                {
                    if (print_debug) cout << " fromNode " << oneFrom << " task " << std::get<0>(id2taskStep[oneFrom]) << " step " << std::get<1>(id2taskStep[oneFrom]) << " / " << taskLoc[std::get<0>(id2taskStep[oneFrom])] << " ; ";
                }
                if (print_debug) cout << " )" << endl;
            }
            
            
        }
    }

    std::vector<std::vector<int>> getCycleInGraph(int start, int cycle_limit = 1)
    {
        std::vector<std::vector<int>> cycles;
        std::vector<int> path;
        std::unordered_map<int, bool> blocked;
        std::unordered_map<int, std::unordered_set<int>> B;
        std::unordered_set<std::string> seen_signatures;
    
        auto pathToSignature = [](const std::vector<int>& path) -> std::string {
            std::vector<int> normalized = path;
            auto min_it = std::min_element(normalized.begin(), normalized.end());
            std::rotate(normalized.begin(), min_it, normalized.end());
            std::string sig;
            for (int n : normalized) sig += std::to_string(n) + ",";
            return sig;
        };
    
        auto unblock = [&](int u) {
            std::stack<int> s;
            s.push(u);
            while (!s.empty()) {
                int node = s.top(); s.pop();
                if (blocked[node]) {
                    blocked[node] = false;
                    for (int w : B[node]) {
                        s.push(w);
                    }
                    B[node].clear();
                }
            }
        };
    
        std::function<bool(int)> circuit;
        circuit = [&](int v) -> bool {
            bool foundCycle = false;
            path.push_back(v);
            blocked[v] = true;
    
            if (fromTo.find(v) != fromTo.end()) {
                for (int w : fromTo.at(v)) {
                    if (w == start) {
                        path.push_back(start);
                        std::string sig = pathToSignature(path);
                        if (seen_signatures.count(sig) == 0) {
                            seen_signatures.insert(sig);
                            cycles.push_back(path);
                            if (cycles.size() > cycle_limit) return true; // early stop
                        }
                        path.pop_back();
                        foundCycle = true;
                    } else if (!blocked[w]) {
                        if (circuit(w)) {
                            return true;  // early stop
                        }
                        foundCycle = true;
                    }
                }
            }
    
            if (foundCycle) {
                unblock(v);
            } else {
                if (fromTo.find(v) != fromTo.end()) {
                    for (int w : fromTo.at(v)) {
                        B[w].insert(v);
                    }
                }
            }
    
            path.pop_back();
            return false;
        };
    
        // Initialization
        if (fromTo.find(start) != fromTo.end()) {
            for (const auto& pair : fromTo) {
                blocked[pair.first] = false;
                B[pair.first].clear();
            }
            circuit(start);
            if (cycles.size() > cycle_limit) {
                return cycles; // early return if limit reached
            }
        }
    
        return cycles;
    }
    

    // std::vector<std::vector<int>> getCycleInGraph(int start, int cycle_limit=1)
    // {
    //     std::vector<std::vector<int>> cycles;
    //     std::vector<int> path;
    //     std::unordered_map<int, bool> blocked;
    //     std::unordered_map<int, std::unordered_set<int>> B;

    //     // Unblock helper
    //     auto unblock = [&](int u,
    //                        std::unordered_map<int, bool> &blocked,
    //                        std::unordered_map<int, std::unordered_set<int>> &B)
    //     {
    //         std::stack<int> s;
    //         s.push(u);
    //         while (!s.empty())
    //         {
    //             int node = s.top();
    //             s.pop();
    //             if (blocked[node])
    //             {
    //                 blocked[node] = false;
    //                 for (int w : B[node])
    //                 {
    //                     s.push(w);
    //                 }
    //                 B[node].clear();
    //             }
    //         }
    //     };

    //     // Main recursive function
    //     std::function<bool(int)> circuit;
    //     circuit = [&](int v) -> bool
    //     {
    //         bool foundCycle = false;
    //         path.push_back(v);
    //         blocked[v] = true;

    //         if (fromTo.find(v) != fromTo.end())
    //         {
    //             for (int w : fromTo.at(v))
    //             {
    //             if (w == start)
    //             {
    //                 path.push_back(start);
    //                 cycles.push_back(path);
    //                 removeDuplicateCycles(cycles);
    //                 if (cycles.size() > cycle_limit) // limit the number of cycles
    //                 {
    //                     return true; // stop searching for more cycles
    //                 }
    //                 path.pop_back();
    //                 foundCycle = true;
    //             }
    //             else if (!blocked[w])
    //             {
    //                 if (circuit(w))
    //                 {
    //                     foundCycle = true;
    //                 }
    //             }
    //             }
    //         }
            

    //         if (foundCycle)
    //         {
    //             unblock(v, blocked, B);
    //         }
    //         else
    //         {
    //             if (fromTo.find(v) != fromTo.end())
    //             {
    //                 for (int w : fromTo.at(v))
    //                 {
    //                     B[w].insert(v);
    //                 }
    //             }
                
    //         }

    //         path.pop_back();
    //         return foundCycle;
    //     };

    //     // Initialize and run
    //     if (fromTo.find(start) != fromTo.end())
    //     {
    //         for (const auto &pair : fromTo)
    //         {
    //             blocked[pair.first] = false;
    //             B[pair.first].clear();
    //         }
    //         circuit(start);
    //         removeDuplicateCycles(cycles);
    //         if (cycles.size() > cycle_limit)
    //         {
    //             return cycles;
    //         }
    //     }

    //     removeDuplicateCycles(cycles);
    //     return cycles;
    // }

    void getCycleUtil(int node, unordered_set<int> &visited,
                      unordered_set<int> &recursionStack,
                      vector<int> &currentPath,
                      vector<vector<int>> &cycles)
    {
        // Mark the current node as visited and add to recursion stack
        visited.insert(node);
        recursionStack.insert(node);
        currentPath.push_back(node);

        // Recur for all neighbors
        if (fromTo.find(node) != fromTo.end())
        {
            for (int neighbor : fromTo.at(node))
            {
                if (visited.find(neighbor) == visited.end())
                {
                    getCycleUtil(neighbor, visited, recursionStack, currentPath, cycles);
                }
                else if (recursionStack.find(neighbor) != recursionStack.end())
                {
                    // Found a cycle
                    vector<int> cycle;
                    // Find the start of the cycle in currentPath
                    auto it = find(currentPath.begin(), currentPath.end(), neighbor);
                    if (it != currentPath.end())
                    {
                        cycle.assign(it, currentPath.end());
                        cycles.push_back(cycle);
                    }
                }
            }
        }

        // Backtrack: remove node from recursion stack and current path
        recursionStack.erase(node);
        currentPath.pop_back();
    }

    vector<vector<int>> getAllCycles()
    {
        vector<vector<int>> allCycles;
        unordered_map<int, int> visited;
        vector<int> path;

        // We need to check all nodes in case the graph is disconnected
        for (const auto &pair : fromTo)
        {
            int node = pair.first;
            if (visited[node] != 2)
            { // 0 = unvisited, 1 = on stack, 2 = finished
                getAllCyclesExhaustiveUtil(node, visited, path, allCycles);
            }
        }

        // Also check nodes that only have incoming edges
        for (const auto &pair : toFrom)
        {
            int node = pair.first;
            if (fromTo.find(node) == fromTo.end() && visited[node] != 2)
            {
                getAllCyclesExhaustiveUtil(node, visited, path, allCycles);
            }
        }

        // Remove duplicate cycles that are just rotations of each other
        removeDuplicateCycles(allCycles);

        return allCycles;
    }

    std::vector<std::vector<int>> getAllCyclesInGraph(const std::vector<std::vector<int>> &graph)
    {
        std::vector<std::vector<int>> allCycles;
        int n = graph.size();
        std::vector<bool> visited(n, false);
        std::vector<int> path;
        std::unordered_set<std::string> uniqueCycles; // avoid duplicates

        std::function<void(int, int)> dfs = [&](int u, int start)
        {
            visited[u] = true;
            path.push_back(u);

            for (int v : graph[u])
            {
                if (v == start && path.size() > 1)
                {
                    // Cycle found, normalize to avoid duplicates
                    std::vector<int> cycle = path;
                    std::rotate(cycle.begin(), std::min_element(cycle.begin(), cycle.end()), cycle.end());
                    std::string key;
                    for (int node : cycle)
                        key += std::to_string(node) + ",";
                    if (uniqueCycles.find(key) == uniqueCycles.end())
                    {
                        uniqueCycles.insert(key);
                        allCycles.push_back(cycle);
                    }
                }
                else if (!visited[v])
                {
                    dfs(v, start);
                }
            }

            visited[u] = false;
            path.pop_back();
        };

        for (int i = 0; i < n; ++i)
        {
            dfs(i, i);
        }

        return allCycles;
    }

    std::vector<std::vector<int>> getAllCyclesComplete()
    {
        std::vector<std::vector<int>> allCycles;

        for (const auto &pair : fromTo)
        {
            int node = pair.first;
            std::unordered_set<int> visited;
            std::vector<int> path;
            getAllCyclesExhaustiveUtilComplete(node, visited, path, allCycles, node);
        }

        removeDuplicateCycles(allCycles);
        return allCycles;
    }

    // Helper function to remove duplicate cycles (same cycle but different starting points)
    void removeDuplicateCycles(vector<vector<int>> &cycles)
    {
        auto isRotation = [](const vector<int> &a, const vector<int> &b)
        {
            if (a.size() != b.size())
                return false;

            // Find the starting point of b in a
            auto it = find(a.begin(), a.end(), b[0]);
            if (it == a.end())
                return false;

            // Check if b is a rotation of a starting at it
            int n = a.size();
            for (int i = 0; i < n; i++)
            {
                if (b[i] != a[(it - a.begin() + i) % n])
                {
                    return false;
                }
            }
            return true;
        };

        vector<vector<int>> uniqueCycles;
        for (const auto &cycle : cycles)
        {
            bool isDuplicate = false;
            for (const auto &uniqueCycle : uniqueCycles)
            {
                if (isRotation(cycle, uniqueCycle))
                {
                    isDuplicate = true;
                    break;
                }
            }
            if (!isDuplicate)
            {
                uniqueCycles.push_back(cycle);
            }
        }

        cycles = uniqueCycles;
    }
    
    bool doesCycleExist(const std::vector<int>& cycle) {
        // A valid cycle must have at least 2 nodes and start/end at same node
        if (cycle.size() < 2 || cycle.front() != cycle.back()) {
            // if (print_debug) cout << "Invalid cycle: must have at least 2 nodes and start/end at same node." << std::endl;
            return false;
        }
    
        // Check if all nodes in cycle exist in the graph
        for (int node : cycle) {
            if (!NodeInGraph(node)) {
                // if (print_debug) cout << "Node " << node << " not found in the graph." << std::endl;
                return false;
            }
        }
    
        // Verify each consecutive edge in the cycle exists
        for (size_t i = 0; i < cycle.size() - 1; i++) {
            int from = cycle[i];
            int to = cycle[i+1];
            
            if (!EdgeInGraph(from, to)) {
                // if (print_debug) cout << "Edge " << from << " --> " << to << " not found in the graph." << std::endl;
                return false;
            }
        }
    
        return true;
    }

private:
    void getAllCyclesExhaustiveUtilComplete(int node,
                                            std::unordered_set<int> &visited,
                                            std::vector<int> &path,
                                            std::vector<std::vector<int>> &allCycles,
                                            int start)
    {
        path.push_back(node);
        visited.insert(node);

        if (fromTo.find(node) != fromTo.end())
        {
            for (int neighbor : fromTo.at(node))
            {
            if (neighbor == start)
            {
                std::vector<int> cycle = path;
                cycle.push_back(start);
                allCycles.push_back(cycle);
            }
            else if (visited.find(neighbor) == visited.end())
            {
                getAllCyclesExhaustiveUtilComplete(neighbor, visited, path, allCycles, start);
            }
            }
        }
        

        visited.erase(node);
        path.pop_back();
    }

    // Utility function to check for cycles using DFS
    bool hasCycleUtil(int node, std::unordered_set<int> &visited, std::unordered_set<int> &inStack)
    {
        // If the node is currently in the recursion stack, we have a cycle
        if (inStack.find(node) != inStack.end())
        {
            return true;
        }

        // If already visited, no need to visit again
        if (visited.find(node) != visited.end())
        {
            return false;
        }

        // Mark the node as visited and add to the recursion stack
        visited.insert(node);
        inStack.insert(node);

        // Visit all the neighbors of the node
        if (fromTo.find(node) != fromTo.end())
        {
            for (int neighbor : fromTo.at(node))
            {
                if (hasCycleUtil(neighbor, visited, inStack))
                {
                    return true;
                }
            }
        }

        // Remove the node from the recursion stack once done
        inStack.erase(node);
        return false;
    }

    void getCycleUtil(int node, unordered_map<int, bool> &visited,
                      unordered_map<int, bool> &recursionStack,
                      vector<int> &currentPath,
                      vector<vector<int>> &cycles)
    {
        // Mark the current node as visited and add to recursion stack
        visited[node] = true;
        recursionStack[node] = true;
        currentPath.push_back(node);

        // Recur for all neighbors
        if (fromTo.find(node) != fromTo.end())
        {
            for (int neighbor : fromTo.at(node))
            {
                if (!visited[neighbor])
                {
                    getCycleUtil(neighbor, visited, recursionStack, currentPath, cycles);
                }
                else if (recursionStack[neighbor])
                {
                    // Found a cycle
                    vector<int> cycle;
                    // Find the start of the cycle in currentPath
                    auto it = find(currentPath.begin(), currentPath.end(), neighbor);
                    if (it != currentPath.end())
                    {
                        cycle.assign(it, currentPath.end());
                        cycle.push_back(neighbor); // Complete the cycle
                        cycles.push_back(cycle);
                    }
                }
            }
        }

        // Backtrack: remove node from recursion stack and current path
        recursionStack[node] = false;
        currentPath.pop_back();
    }
    // Utility function to find all cycles using DFS
    void getAllCyclesUtil(int node, unordered_set<int> &visited,
                          unordered_set<int> &recursionStack,
                          vector<int> &currentPath,
                          vector<vector<int>> &allCycles)
    {
        // Mark the current node as visited and add to recursion stack
        visited.insert(node);
        recursionStack.insert(node);
        currentPath.push_back(node);

        // Recur for all neighbors
        if (fromTo.find(node) != fromTo.end())
        {
            for (int neighbor : fromTo.at(node))
            {
                if (visited.find(neighbor) == visited.end())
                {
                    getAllCyclesUtil(neighbor, visited, recursionStack, currentPath, allCycles);
                }
                else if (recursionStack.find(neighbor) != recursionStack.end())
                {
                    // Found a cycle
                    vector<int> cycle;
                    // Find the start of the cycle in currentPath
                    auto it = find(currentPath.begin(), currentPath.end(), neighbor);
                    if (it != currentPath.end())
                    {
                        cycle.assign(it, currentPath.end());
                        allCycles.push_back(cycle);
                    }
                }
            }
        }

        // Backtrack: remove node from recursion stack and current path
        recursionStack.erase(node);
        currentPath.pop_back();
    }

    // Utility function to find cycles starting from a specific node
    void getCycleInGraphUtil(int node, unordered_set<int> &visited,
                             unordered_set<int> &recursionStack,
                             vector<int> &currentPath,
                             vector<vector<int>> &cycles)
    {
        // Mark the current node as visited and add to recursion stack
        visited.insert(node);
        recursionStack.insert(node);
        currentPath.push_back(node);

        // Recur for all neighbors
        if (fromTo.find(node) != fromTo.end())
        {
            for (int neighbor : fromTo.at(node))
            {
                if (visited.find(neighbor) == visited.end())
                {
                    getCycleInGraphUtil(neighbor, visited, recursionStack, currentPath, cycles);
                }
                else if (recursionStack.find(neighbor) != recursionStack.end())
                {
                    // Found a cycle
                    vector<int> cycle;
                    // Find the start of the cycle in currentPath
                    auto it = find(currentPath.begin(), currentPath.end(), neighbor);
                    if (it != currentPath.end())
                    {
                        cycle.assign(it, currentPath.end());
                        cycles.push_back(cycle);
                    }
                }
            }
        }

        // Backtrack: remove node from recursion stack and current path
        recursionStack.erase(node);
        currentPath.pop_back();
    }

    void getAllCyclesExhaustiveUtil(int node,
                                    unordered_map<int, int> &visited,
                                    vector<int> &path,
                                    vector<vector<int>> &allCycles)
    {
        if (visited[node] == 1)
        {
            // Found a cycle
            auto it = find(path.begin(), path.end(), node);
            if (it != path.end())
            {
                vector<int> cycle(it, path.end());
                allCycles.push_back(cycle);
            }
            return;
        }

        if (visited[node] == 2)
        {
            return;
        }

        // Mark node as being on current path
        visited[node] = 1;
        path.push_back(node);

        // Recur for all neighbors
        if (fromTo.find(node) != fromTo.end())
        {
            for (int neighbor : fromTo.at(node))
            {
                getAllCyclesExhaustiveUtil(neighbor, visited, path, allCycles);
            }
        }

        // Backtrack - mark as finished and remove from path
        visited[node] = 2;
        path.pop_back();
    }

    void getCycleInGraphExhaustiveUtil(int node,
                                       std::unordered_set<int> &visited,
                                       std::vector<int> &path,
                                       std::vector<std::vector<int>> &cycles,
                                       int start)
    {
        path.push_back(node);
        visited.insert(node);

        for (int neighbor : fromTo.at(node))
        {
            if (neighbor == start)
            {
                std::vector<int> cycle = path;
                cycle.push_back(start);
                cycles.push_back(cycle);
            }
            else if (visited.find(neighbor) == visited.end())
            {
                getCycleInGraphExhaustiveUtil(neighbor, visited, path, cycles, start);
            }
        }

        visited.erase(node);
        path.pop_back();
    }
};