#include "PathTable.h"



void PathTable::insertPath(int agent_id, const Path& path)
{
    if (path.empty())
        return;
    for (int t = 0; t < (int)path.size(); t++)
    {
        if (table[path[t].location].size() <= t)
            table[path[t].location].resize(t + 1, NO_AGENT);
        // assert(table[path[t].location][t] == NO_AGENT);
        table[path[t].location][t] = agent_id;
    }
    assert(goals[path.back().location] == MAX_TIMESTEP);
    goals[path.back().location] = (int) path.size() - 1;
    makespan = max(makespan, (int) path.size() - 1);
}

void PathTable::insertPathXY(int agent_id, vector<pair<int,int>> & path, int num_of_cols)
{
    if (path.empty())
        return;
    for (int t = 0; t < (int)path.size(); t++)
    {   
        int loc = num_of_cols * path[t].first + path[t].second; // convert (row, col) to linear location
        if (table[loc].size() <= t)
            table[loc].resize(t + 1, NO_AGENT);
        table[loc][t] = agent_id;

    }
    assert(goals[path.back().first * num_of_cols + path.back().second] == MAX_TIMESTEP);
    int path_end_loc = path.back().first * num_of_cols + path.back().second;
    goals[path_end_loc] = (int) path.size() - 1;
    makespan = max(makespan, (int) path.size() - 1);
}



void PathTable::insertPathAllowAfterTuplePath(int agent_id, vector<tuple<pair<int,int>, int, int, int>> & path, int num_of_cols, int path_start_step, int contrained_startTime_offset)
{
    if (path.empty())
        return;
    for (int t = path_start_step; t < (int)path.size(); t++)
    {   
        int loc = num_of_cols * get<0>(path[t]).first + get<0>(path[t]).second; // convert (row, col) to linear location
        if (table[loc].size() <= t + contrained_startTime_offset){
            table[loc].resize(t + 1 + contrained_startTime_offset, NO_AGENT);
        }
        table[loc][t + contrained_startTime_offset] = agent_id; 
        // cout << "insertPathAllowAfterTuplePath: loc = " << loc << " @ ( " << loc / num_of_cols << "," << loc % num_of_cols << " ) at time " << t + contrained_startTime_offset << " for agent " << agent_id << endl;
    }

}






void PathTable::insertPathAllowAfter(int agent_id, vector<pair<int,int>> & path, int num_of_cols, int hold_end_time, int pathStart_idx, int contrained_startTime_offset, bool set_goal)
{
    bool print_debug = false; // TODO false
    if (path.empty())
        return;
    for (int t = pathStart_idx; t < (int)path.size(); t++)
    {   
        int loc = num_of_cols * path[t].first + path[t].second; // convert (row, col) to linear location
        if (table[loc].size() <= t + contrained_startTime_offset){
            table[loc].resize(t + 1 + contrained_startTime_offset , NO_AGENT);
        }

    
            
        if (t <= hold_end_time){
            for (int t_occ = 0; t_occ <= t ; t_occ++) // mark all time steps after t as occupied / till t + 1 if one robust
            {
                table[loc][t_occ + contrained_startTime_offset] = agent_id;
                if (print_debug) cout << "insertPathAllowAfter: loc = " << loc << " @ ( " << loc / num_of_cols << "," << loc % num_of_cols << " ) at time " << t_occ + contrained_startTime_offset << " for agent " << agent_id << endl;
            }
            if (record_loc_time) loc_earlistT[loc] = contrained_startTime_offset;
        }
        else{
            table[loc][t + contrained_startTime_offset] = agent_id; 
            if (record_loc_time) loc_earlistT[loc] = min(loc_earlistT[loc], contrained_startTime_offset + t);
            if (print_debug) cout << "insertPathAllowAfter: loc = " << loc << " @ ( " << loc / num_of_cols << "," << loc % num_of_cols << " ) at time " << t + contrained_startTime_offset << " for agent " << agent_id << endl;
        }
        
    }

    if (set_goal){
        if (goals[path.back().first * num_of_cols + path.back().second] != MAX_TIMESTEP){
        cout << "loc : " << "(" << path.back().first << "," << path.back().second << ") " << path.back().first * num_of_cols + path.back().second << " already has a goal time of " << goals[path.back().first * num_of_cols + path.back().second] << endl;
        cout << "path size: " << path.size() << " path : ";
        for (auto p : path)
            cout << "(" << p.first << "," << p.second << ") --> ";
        cout << endl;
        }
        assert(goals[path.back().first * num_of_cols + path.back().second] == MAX_TIMESTEP);
        int path_end_loc = path.back().first * num_of_cols + path.back().second;
        goals[path_end_loc] = contrained_startTime_offset + (int) path.size() - 1;
        makespan = max(makespan, contrained_startTime_offset + (int) path.size() - 1);
    }

}


void PathTable::insertPathAllowBefore(int agent_id, vector<pair<int,int>> & path, int num_of_cols, int hold_end_time, int one_robust)
{
    if (path.empty())
        return;
    for (int t = 0; t < (int)path.size(); t++)
    {   
        int loc = num_of_cols * path[t].first + path[t].second; // convert (row, col) to linear location
        if (table[loc].size() < max_step)
            table[loc].resize(max_step);

        if (t <= hold_end_time){
            for (int t_occ = max(0, t - one_robust); t_occ < max_step; t_occ++) // mark all time steps after t as occupied // from t - 1 if one robust 
            {
                table[loc][t_occ] = agent_id;
                // cout << "insertPathAllowBefore: loc = " << loc << " @ ( " << loc / num_of_cols << "," << loc % num_of_cols << " ) at time " << t_occ << " for agent " << agent_id << endl;
            }
        }else{
            table[loc][t] = agent_id; 
            table[loc][t + one_robust] = agent_id; 
            if (t - one_robust >= 0){
                table[loc][t - one_robust] = agent_id; 
            }

            // cout << "insertPathAllowBefore: loc = " << loc << " @ ( " << loc / num_of_cols << "," << loc % num_of_cols << " ) at time " << t << " for agent " << agent_id << endl;
        }
        
    }
    assert(goals[path.back().first * num_of_cols + path.back().second] == MAX_TIMESTEP);
    int path_end_loc = path.back().first * num_of_cols + path.back().second;
    goals[path_end_loc] = (int) path.size() - 1;
    makespan = max(makespan, (int) path.size() - 1);
}

void PathTable::deletePath(int agent_id, const Path& path)
{
    if (path.empty())
        return;
    for (int t = 0; t < (int)path.size(); t++)
    {
        assert(table[path[t].location].size() > t && table[path[t].location][t] == agent_id);
        table[path[t].location][t] = NO_AGENT;
    }
    goals[path.back().location] = MAX_TIMESTEP;
    if (makespan == (int) path.size() - 1) // re-compute makespan
    {
        makespan = 0;
        for (int time : goals)
        {
            if (time < MAX_TIMESTEP && time > makespan)
                makespan = time;
        }

    }
}

bool PathTable::constrained(int from, int to, int to_time) const
{
    if (!table.empty())
    {
        if (table[to].size() > to_time && table[to][to_time] != NO_AGENT)
            return true;  // vertex conflict with agent table[to][to_time]
        else if (table[to].size() >= to_time && table[from].size() > to_time && !table[to].empty() &&
                 table[to][to_time - 1] != NO_AGENT && table[from][to_time] == table[to][to_time - 1])
            return true;  // edge conflict with agent table[to][to_time - 1]
    }
    if (!goals.empty())
    {
        if (goals[to] <= to_time)
            return true; // target conflict
    }
    return false;
}

void PathTable::getConflictingAgents(int agent_id, set<int>& conflicting_agents, int from, int to, int to_time) const
{
    if (table.empty())
        return;
    if (table[to].size() > to_time && table[to][to_time] != NO_AGENT)
        conflicting_agents.insert(table[to][to_time]); // vertex conflict
    if (table[to].size() >= to_time && table[from].size() > to_time &&
        table[to][to_time - 1] != NO_AGENT && table[from][to_time] == table[to][to_time - 1])
        conflicting_agents.insert(table[from][to_time]); // edge conflict
    // TODO: collect target conflicts as well.
}

void PathTable::get_agents(set<int>& conflicting_agents, int loc) const
{
    if (loc < 0)
        return;
    for (auto agent : table[loc])
    {
        if (agent >= 0)
            conflicting_agents.insert(agent);
    }
}

void PathTable::get_agents(set<int>& conflicting_agents, int neighbor_size, int loc) const
{
    if (loc < 0 || table[loc].empty())
        return;
    int t_max = (int) table[loc].size() - 1;
    while (table[loc][t_max] == NO_AGENT && t_max > 0)
        t_max--;
    if (t_max == 0)
        return;
    int t0 = rand() % t_max;
    if (table[loc][t0] != NO_AGENT)
        conflicting_agents.insert(table[loc][t0]);
    int delta = 1;
    while (t0 - delta >= 0 || t0 + delta <= t_max)
    {
        if (t0 - delta >= 0 && table[loc][t0 - delta] != NO_AGENT)
        {
            conflicting_agents.insert(table[loc][t0 - delta]);
            if((int) conflicting_agents.size() == neighbor_size)
                return;
        }
        if (t0 + delta <= t_max && table[loc][t0 + delta] != NO_AGENT)
        {
            conflicting_agents.insert(table[loc][t0 + delta]);
            if((int) conflicting_agents.size() == neighbor_size)
                return;
        }
        delta++;
    }
}

// get the holding time after the earliest_timestep for a location
int PathTable::getHoldingTime(int location, int earliest_timestep = 0) const
{
    if (table.empty() or (int) table[location].size() <= earliest_timestep)
        return earliest_timestep;
    int rst = (int) table[location].size();
    while (rst > earliest_timestep and table[location][rst - 1] == NO_AGENT)
        rst--;
    return rst;
}







void PathTableWC::insertPath(int agent_id, const Path& path)
{
    paths[agent_id] = &path;
    if (path.empty())
        return;
    for (int t = 0; t < (int)path.size(); t++)
    {
        if (table[path[t].location].size() <= t)
            table[path[t].location].resize(t + 1);
        table[path[t].location][t].push_back(agent_id);
    }
    assert(goals[path.back().location] == MAX_TIMESTEP);
    goals[path.back().location] = (int) path.size() - 1;
    makespan = max(makespan, (int) path.size() - 1);
}
void PathTableWC::insertPath(int agent_id)
{
    assert(paths[agent_id] != nullptr);
    insertPath(agent_id, *paths[agent_id]);
}
void PathTableWC::deletePath(int agent_id)
{
    const Path & path = *paths[agent_id];
    if (path.empty())
        return;
    for (int t = 0; t < (int)path.size(); t++)
    {
        assert(table[path[t].location].size() > t &&
               std::find (table[path[t].location][t].begin(), table[path[t].location][t].end(), agent_id)
               != table[path[t].location][t].end());
        table[path[t].location][t].remove(agent_id);
    }
    goals[path.back().location] = MAX_TIMESTEP;
    if (makespan == (int) path.size() - 1) // re-compute makespan
    {
        makespan = 0;
        for (int time : goals)
        {
            if (time < MAX_TIMESTEP && time > makespan)
                makespan = time;
        }

    }
}

int PathTableWC::getFutureNumOfCollisions(int loc, int time) const
{
    assert(goals[loc] == MAX_TIMESTEP);
    int rst = 0;
    if (!table.empty() && (int)table[loc].size() > time)
    {
        for (int t = time + 1; t < (int)table[loc].size(); t++)
            rst += (int)table[loc][t].size();  // vertex conflict
    }
    return rst;
}

int PathTableWC::getNumOfCollisions(int from, int to, int to_time) const
{
    int rst = 0;
    if (!table.empty())
    {
        if ((int)table[to].size() > to_time)
            rst += (int)table[to][to_time].size();  // vertex conflict
        if (from != to && table[to].size() >= to_time && table[from].size() > to_time)
        {
            for (auto a1 : table[to][to_time - 1])
            {
                for (auto a2: table[from][to_time])
                {
                    if (a1 == a2)
                        rst++; // edge conflict
                }
            }
        }
    }
    if (!goals.empty())
    {
        if (goals[to] < to_time)
            rst++; // target conflict
    }
    return rst;
}

bool PathTableWC::hasCollisions(int from, int to, int to_time) const
{
    if (!table.empty())
    {
        if ((int)table[to].size() > to_time and !table[to][to_time].empty())
            return true; // vertex conflict
        if (from != to && table[to].size() >= to_time && table[from].size() > to_time)
        {
            for (auto a1 : table[to][to_time - 1])
            {
                for (auto a2: table[from][to_time])
                {
                    if (a1 == a2)
                        return true; // edge conflict
                }
            }
        }
    }
    if (!goals.empty())
    {
        if (goals[to] < to_time)
            return true; // target conflict
    }
    return false;
}
bool PathTableWC::hasEdgeCollisions(int from, int to, int to_time) const
{
    if (!table.empty() && from != to && table[to].size() >= to_time && table[from].size() > to_time)
    {
        for (auto a1 : table[to][to_time - 1])
        {
            for (auto a2: table[from][to_time])
            {
                if (a1 == a2)
                    return true; // edge conflict
            }
        }
    }
    return false;
}

int PathTableWC::getAgentWithTarget(int target_location, int latest_timestep) const
{
    if (table.empty() or goals.empty() or goals[target_location] > latest_timestep)
        return -1;
    for (auto id : table[target_location][goals[target_location]]) // look at all agents at the goal time
    {
        if (paths[id]->back().location == target_location) // if agent id's goal is to, then this is the agent we want
        {
            return id;
        }
    }
    assert(false); // this should never happen
    return -1;
}

int PathTableWC::getLastCollisionTimestep(int location) const
{
    if (table.empty())
        return -1;
    for (int t = (int)table[location].size() - 1; t >= 0; t--)
    {
        if (!table[location][t].empty())
            return t;
    }
    return -1;
}

void PathTableWC::clear()
{
    table.clear();
    goals.clear();
    paths.clear();
}