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
    DirectedGraph() = default;

    DirectedGraph(const DirectedGraph &other)
    {
        // Deep copy of adjacency lists
        fromTo = other.fromTo;
        toFrom = other.toFrom;
    }

    // Adjacency list to represent the graph (from -> to)
    std::unordered_map<int, std::unordered_set<int>> fromTo;

    // Reverse adjacency list to represent incoming edges (to -> from)
    std::unordered_map<int, std::unordered_set<int>> toFrom;

    // Add an edge from 'from' to 'to'
    void addEdge(int from, int to)
    {
        cout << "addEdge " << from << " --> " << to << endl; // debug TODO del
        fromTo[from].insert(to);
        toFrom[to].insert(from);
    }

    bool NodeInGraph(int node)
    {
        return fromTo.find(node) != fromTo.end() || toFrom.find(node) != toFrom.end();
    }

    bool EdgeInGraph(int from, int to)
    {
        return fromTo.find(from) != fromTo.end() && fromTo[from].find(to) != fromTo[from].end(); // don't need to check toFrom
    }

    // Remove a node by its ID
    bool removeNode(int node)
    {
        // Check if the node exists
        if (fromTo.find(node) == fromTo.end() && toFrom.find(node) == toFrom.end())
        {
            cout << "removeNode Error: " << node << " not in the graph fromTo.find(node) == fromTo.end() && toFrom.find(node) == toFrom.end()" << endl;
            return false;
        }

        // Remove all outgoing edges from the node
        if (fromTo.find(node) != fromTo.end())
        {
            for (int to : fromTo[node])
            {
                // Remove the corresponding incoming edge in toFrom
                // auto& fromList = toFrom[to];
                // std::cout << "remove " << node << " from " << to << " in toFrom[] " << std::endl;
                // fromList.erase(node);
                toFrom[to].erase(node);
                cout << "remove node " << node << " in toFrom[to], to node " << to << " in toFrom[] " << std::endl;
            }

            fromTo.erase(node);
        }

        if (toFrom.find(node) != toFrom.end())
        {
            for (int from : toFrom[node])
            {
                // Remove the corresponding outgoing edge in fromTo
                // auto& toList = fromTo[from];
                // std::cout << "remove " << node << " from " << from << " in fromTo[] " << std::endl;
                // toList.erase(node);
                fromTo[from].erase(node);
                cout << "remove node " << node << " in fromTo[from], from node " << from << " in fromTo[] " << std::endl;
            }
            toFrom.erase(node);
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
        if (fromTo.find(from) == fromTo.end())
        {
            cout << "removeEdge Error: fromTo.find(from) == fromTo.end()" << endl;
            return;
        }

        // Remove the edge from fromTo
        fromTo[from].erase(to);
        toFrom[to].erase(from);

        cout << "removeEdge " << from << " --> " << to << endl;
        cout << "after removal : fromTo[from].size() " << fromTo[from].size() << " toFrom[from].size() " << toFrom[from].size() << endl;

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
        return hasCycleUtil(start, visited, inStack);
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
        std::cout << "DOT file generated: " << filename << std::endl;
    }

    void check_graph(std::vector<int> &in_degree)
    {
        return;
        for (const auto &pair : toFrom)
        {
            if (pair.second.size() != in_degree[pair.first])
            {
                std::cout << "Error: " << pair.first << " in_degree " << in_degree[pair.first] << " toFrom size " << pair.second.size() << std::endl;
            }

            for (int one_from : pair.second)
            {
                // std::find(fromTo.begin(), fromTo.end(), one_from) == fromTo.end()
                if (fromTo.find(one_from) == fromTo.end())
                {
                    std::cout << "Error: Node " << one_from << " --> " << pair.first << " in toFrom not in fromTo List (fromNode) " << pair.first << endl;
                    std::cout << std::endl;
                }
                else if (std::find(fromTo[one_from].begin(), fromTo[one_from].end(), pair.first) == fromTo[one_from].end())
                {
                    std::cout << "Error: Edge " << pair.first << " --> " << one_from << " in toFrom not in fromTo one_from = " << one_from << "Current fromTo[one_from] List :";
                    for (int one_to : fromTo[one_from])
                    {
                        std::cout << one_to << " ";
                    }
                    std::cout << std::endl;
                }
            }
        }

        for (const auto &pair : fromTo)
        {

            for (int one_to : pair.second)
            {
                if (toFrom.find(one_to) == toFrom.end())
                {
                    std::cout << "Error: Node " << pair.first << " --> " << one_to << " in fromTo not in toFrom List (toNode) " << pair.first << endl;
                    std::cout << std::endl;
                }
                else if (std::find(toFrom[one_to].begin(), toFrom[one_to].end(), pair.first) == toFrom[one_to].end())
                {
                    std::cout << "Error: Edge " << one_to << " --> " << pair.first << " in fromTo not in toFrom one_to = " << one_to << "Current toFrom[one_to] List :";
                    for (int one_from : toFrom[one_to])
                    {
                        std::cout << one_from << " ";
                    }
                    std::cout << std::endl;
                }
            }
        }
        cout << "check_graph() : check done" << endl;
        return;
    }

    void topologicalSort(std::map<int, std::tuple<int, int>> id2taskStep, set<int> finished_tasks, vector<int> taskLoc)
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
                for (int neighbor : fromTo[node])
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
            std::cout << "Graph has a cycle! Topological sort not possible.\n";
            return;
        }

        // Print the topological order
        std::cout << "Topological order:\n";
        for (int node : topologicalOrder)
        {
            auto taskStep = id2taskStep[node];
            int taskID = std::get<0>(taskStep);
            int step = std::get<1>(taskStep);
            int type2_dep_num = toFrom[node].size();
            for (int oneFrom : toFrom[node])
            {
                if (get<0>(id2taskStep[oneFrom]) == taskID)
                {
                    type2_dep_num--;
                }
            }

            std::cout << "Vertex " << node << " ( inDegree " << toFrom[node].size() << " type2_dep_num " << type2_dep_num << " task " << std::get<0>(id2taskStep[node]) << " step " << std::get<1>(id2taskStep[node]) << " currentStep " << taskLoc[taskID] << " lastStep " << (taskLoc[taskID] == std::get<1>(id2taskStep[node])) << " finished " << (std::find(finished_tasks.begin(), finished_tasks.end(), taskID) != finished_tasks.end()) << " from nodes : ";
            for (int oneFrom : toFrom[node])
            {
                std::cout << " fromNode " << oneFrom << " task " << std::get<0>(id2taskStep[oneFrom]) << " step " << std::get<1>(id2taskStep[oneFrom]) << " / " << taskLoc[std::get<0>(id2taskStep[oneFrom])] << " ; ";
            }
            std::cout << " )" << endl;
        }
    }

    std::vector<std::vector<int>> getCycleInGraph(int start)
    {
        std::vector<std::vector<int>> cycles;
        std::vector<int> path;
        std::unordered_map<int, bool> blocked;
        std::unordered_map<int, std::unordered_set<int>> B;

        // Unblock helper
        auto unblock = [&](int u,
                           std::unordered_map<int, bool> &blocked,
                           std::unordered_map<int, std::unordered_set<int>> &B)
        {
            std::stack<int> s;
            s.push(u);
            while (!s.empty())
            {
                int node = s.top();
                s.pop();
                if (blocked[node])
                {
                    blocked[node] = false;
                    for (int w : B[node])
                    {
                        s.push(w);
                    }
                    B[node].clear();
                }
            }
        };

        // Main recursive function
        std::function<bool(int)> circuit;
        circuit = [&](int v) -> bool
        {
            bool foundCycle = false;
            path.push_back(v);
            blocked[v] = true;

            for (int w : fromTo[v])
            {
                if (w == start)
                {
                    path.push_back(start);
                    cycles.push_back(path);
                    path.pop_back();
                    foundCycle = true;
                }
                else if (!blocked[w])
                {
                    if (circuit(w))
                    {
                        foundCycle = true;
                    }
                }
            }

            if (foundCycle)
            {
                unblock(v, blocked, B);
            }
            else
            {
                for (int w : fromTo[v])
                {
                    B[w].insert(v);
                }
            }

            path.pop_back();
            return foundCycle;
        };

        // Initialize and run
        if (fromTo.find(start) != fromTo.end())
        {
            for (const auto &pair : fromTo)
            {
                blocked[pair.first] = false;
                B[pair.first].clear();
            }
            circuit(start);
        }

        removeDuplicateCycles(cycles);
        return cycles;
    }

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
            for (int neighbor : fromTo[node])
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
            // cout << "Invalid cycle: must have at least 2 nodes and start/end at same node." << std::endl;
            return false;
        }
    
        // Check if all nodes in cycle exist in the graph
        for (int node : cycle) {
            if (!NodeInGraph(node)) {
                // cout << "Node " << node << " not found in the graph." << std::endl;
                return false;
            }
        }
    
        // Verify each consecutive edge in the cycle exists
        for (size_t i = 0; i < cycle.size() - 1; i++) {
            int from = cycle[i];
            int to = cycle[i+1];
            
            if (!EdgeInGraph(from, to)) {
                // cout << "Edge " << from << " --> " << to << " not found in the graph." << std::endl;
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

        for (int neighbor : fromTo[node])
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
            for (int neighbor : fromTo[node])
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
            for (int neighbor : fromTo[node])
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
            for (int neighbor : fromTo[node])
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
            for (int neighbor : fromTo[node])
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
            for (int neighbor : fromTo[node])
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

        for (int neighbor : fromTo[node])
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