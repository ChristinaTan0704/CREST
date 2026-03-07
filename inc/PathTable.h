#pragma once
#include "common.h"

#define NO_AGENT -1

class PathTable
{
public:
    int max_step = 100;
    int makespan = 0;
    int one_robust = 0;
    bool record_loc_time = false;
    vector< vector<int> > table; // this stores the collision-free paths, the value is the id of the agent
    vector<int> goals; // this stores the goal locatons of the paths: key is the location, while value is the timestep when the agent reaches the goal
    vector<int> loc_earliestT; // the earliest time when an agent arrives at this location
    void reset() { auto map_size = table.size(); table.clear(); table.resize(map_size); goals.assign(map_size, MAX_COST); makespan = 0; }
    void insertPath(int agent_id, const Path& path);
    void insertPathAllowBefore(int agent_id, vector<pair<int,int>> & path, int num_of_cols, int hold_end_time, int one_robust=1); // time after the path step will be considered as occupied
    void insertPathXY(int agent_id, vector<pair<int,int>> & path, int num_of_cols); // time after the path step will be considered as occupied
    void insertPathAllowAfter(int agent_id, vector<pair<int,int>> & path, int num_of_cols, int hold_end_time, int pathStart_idx=0, int contrained_startTime_offset=0, bool set_goal=true); // time after the path step will be considered as occupied
    void insertPathAllowAfterTuplePath(int agent_id, vector<tuple<pair<int,int>, int, int, int>> & path, int num_of_cols, int path_start_step, int contrained_startTime_offset); // time after the path step will be considered as occupied
    void deletePath(int agent_id, const Path& path);
    bool constrained(int from, int to, int to_time) const;

    void get_agents(set<int>& conflicting_agents, int loc) const;
    void get_agents(set<int>& conflicting_agents, int neighbor_size, int loc) const;
    void getConflictingAgents(int agent_id, set<int>& conflicting_agents, int from, int to, int to_time) const;;
    int getHoldingTime(int location, int earliest_timestep) const;
    explicit PathTable(int map_size) : table(map_size), goals(map_size, MAX_COST) {}
    explicit PathTable(int map_size, bool record_loc_time) : table(map_size), goals(map_size, MAX_COST), loc_earliestT(map_size, MAX_COST), record_loc_time(record_loc_time) {}
    explicit PathTable(int map_size, int max_step) : table(map_size), goals(map_size, MAX_COST), max_step(max_step) {}
};

class PathTableWC // with collisions
{
public:
    int makespan = 0;
    int max_step = 100;
    vector< vector< list<int> > > table; // this stores the paths, the value is the id of the agent
    vector<int> goals; // this stores the goal locatons of the paths: key is the location, while value is the timestep when the agent reaches the goal
    void reset() { auto map_size = table.size(); table.clear(); table.resize(map_size); goals.assign(map_size, MAX_COST); makespan = 0; }
    void insertPath(int agent_id, const Path& path);
    void insertPath(int agent_id);
    void deletePath(int agent_id);
    const Path* getPath(int agent_id) const {return paths[agent_id]; }
    int getFutureNumOfCollisions(int loc, int time) const; // return #collisions when the agent waiting at loc starting from time forever
    int getNumOfCollisions(int from, int to, int to_time) const;
    bool hasCollisions(int from, int to, int to_time) const;
    bool hasEdgeCollisions(int from, int to, int to_time) const;
    int getLastCollisionTimestep(int location) const;
    // return the agent who reaches its target target_location before timestep earliest_timestep
    int getAgentWithTarget(int target_location, int latest_timestep) const;
    void clear();
    explicit PathTableWC(int map_size = 0, int num_of_agents = 0) : table(map_size), goals(map_size, MAX_COST),
        paths(num_of_agents, nullptr) {}
private:
    vector<const Path*> paths;
};