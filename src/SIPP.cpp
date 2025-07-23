#include "SIPP.h"

void SIPP::updatePath(const LLNode *goal, vector<PathEntry> &path)
{
    num_collisions = goal->num_of_conflicts;
    path.resize(goal->timestep + 1);
    // num_of_conflicts = goal->num_of_conflicts;

    const auto *curr = goal;
    while (curr->parent != nullptr) // non-root node
    {
        const auto *prev = curr->parent;
        int t = prev->timestep + 1;
        while (t < curr->timestep)
        {
            path[t].location = prev->location; // wait at prev location
            t++;
        }
        path[curr->timestep].location = curr->location; // move to curr location
        curr = prev;
    }
    assert(curr->timestep == 0);
    path[0].location = curr->location;
}

Path SIPP::findPathTraj(const ConstraintTable &constraint_table, int start_time_step)
{
    reset();
    // Path path = findNoCollisionPath(constraint_table);
    // if (!path.empty())
    //     return path;
    ReservationTable reservation_table(constraint_table, goal_location);
    Path path;
    Interval interval = reservation_table.get_first_safe_interval(start_location);
    if (get<0>(interval) > 0)
        return path;
    auto holding_time = constraint_table.getHoldingTime(goal_location, constraint_table.length_min);
    cout << "Holding time: " << holding_time << endl;
    auto last_target_collision_time = constraint_table.getLastCollisionTimestep(goal_location);
    // generate start and add it to the OPEN & FOCAL list
    auto h = max(max(my_heuristic[start_location], holding_time), last_target_collision_time + 1);
    auto start = new SIPPNode(start_location, start_time_step, h, nullptr, 0, get<1>(interval), get<1>(interval),
                              get<2>(interval), get<2>(interval));
    pushNodeToFocal(start);


    while (!focal_list.empty())
    {
        auto *curr = focal_list.top();
        focal_list.pop();
        curr->in_openlist = false;
        num_expanded++;
        assert(curr->location >= 0);
        // check if the popped node is a goal
        if (curr->is_goal)
        {
            updatePath(curr, path);
            break;
        }
        else if (curr->location == goal_location && // arrive at the goal location
                 !curr->wait_at_goal &&             // not wait at the goal location
                 curr->timestep >= holding_time)    // the agent can hold the goal location afterward
        {
            int future_collisions = constraint_table.getFutureNumOfCollisions(curr->location, curr->timestep);
            if (future_collisions == 0)
            {
                updatePath(curr, path);
                break;
            }
            // generate a goal node
            auto goal = new SIPPNode(*curr);
            goal->is_goal = true;
            goal->h_val = 0;
            goal->num_of_conflicts += future_collisions;
            // try to retrieve it from the hash table
            if (dominanceCheck(goal))
                pushNodeToFocal(goal);
            else
                delete goal;
        }

        for (int next_location : getNeighbors(curr->location)) // move to neighboring locations
        {
            for (auto &i : reservation_table.get_safe_intervals(
                     curr->location, next_location, curr->timestep + 1, curr->high_expansion + 1))
            {
                int next_high_generation, next_timestep, next_high_expansion;
                bool next_v_collision, next_e_collision;
                tie(next_high_generation, next_timestep, next_high_expansion, next_v_collision, next_e_collision) = i;
                if (next_timestep + my_heuristic[next_location] > constraint_table.length_max)
                    break;
                auto next_collisions = curr->num_of_conflicts +
                                       // (int)curr->collision_v * max(next_timestep - curr->timestep - 1, 0) + // wait time
                                       (int)next_v_collision + (int)next_e_collision;
                auto next_h_val = max(my_heuristic[next_location], (next_collisions > 0 ? holding_time : curr->getFVal()) - next_timestep); // path max
                // generate (maybe temporary) node
                auto next = new SIPPNode(next_location, next_timestep, next_h_val, curr, next_timestep,
                                         next_high_generation, next_high_expansion, next_v_collision, next_collisions);
                // try to retrieve it from the hash table
                if (dominanceCheck(next))
                    pushNodeToFocal(next);
                else
                    delete next;
            }
        } // end for loop that generates successors
        // wait at the current location
        
        if (curr->high_expansion == curr->high_generation and
            reservation_table.find_safe_interval(interval, curr->location, curr->high_expansion) and
            get<0>(interval) + curr->h_val <= reservation_table.constraint_table.length_max)
        {
            auto next_timestep = get<0>(interval);
            auto next_h_val = max(my_heuristic[curr->location], (get<2>(interval) ? holding_time : curr->getFVal()) - next_timestep); // path max
            auto next_collisions = curr->num_of_conflicts +
                                   // (int)curr->collision_v * max(next_timestep - curr->timestep - 1, 0) +
                                   (int)get<2>(interval);
            auto next = new SIPPNode(curr->location, next_timestep, next_h_val, curr, next_timestep,
                                     get<1>(interval), get<1>(interval), get<2>(interval),
                                     next_collisions);
            next->wait_at_goal = (curr->location == goal_location);
            if (dominanceCheck(next))
                pushNodeToFocal(next);
            else
                delete next;
        }
    } // end while loop

    if (path.empty())
    {
        printSearchTree();
    }
    releaseNodes();
    return path;
}

Path SIPP::findTrajColFrist(const ConstraintTable &constraint_table, int start_time_step)
{
    reset();
    // Path path = findNoCollisionPath(constraint_table);
    // if (!path.empty())
    //     return path;
    ReservationTable reservation_table(constraint_table, goal_location);
    Path path;
    Interval interval = reservation_table.get_first_safe_interval(start_location);
    if (get<0>(interval) > 0)
        return path;
    auto holding_time = constraint_table.getHoldingTime(goal_location, constraint_table.length_min);
    cout << "Holding time: " << holding_time << endl;
    auto last_target_collision_time = constraint_table.getLastCollisionTimestep(goal_location);
    // generate start and add it to the OPEN & FOCAL list
    auto h = max(max(my_heuristic[start_location], holding_time), last_target_collision_time + 1);
    auto start = new SIPPNode(start_location, start_time_step, h, nullptr, 0, get<1>(interval), get<1>(interval),
                              get<2>(interval), get<2>(interval));
    pushNodeToFocal(start);

    while (!focal_list.empty())
    {
        auto *curr = focal_list.top();
        focal_list.pop();
        curr->in_openlist = false;
        num_expanded++;
        assert(curr->location >= 0);
        // check if the popped node is a goal
        if (curr->is_goal)
        {
            updatePath(curr, path);
            break;
        }
        else if (curr->location == goal_location && // arrive at the goal location
                 !curr->wait_at_goal &&             // not wait at the goal location
                 curr->timestep >= holding_time)    // the agent can hold the goal location afterward
        {
            int future_collision_timestep = constraint_table.getFutureNumOfCollisions(curr->location, curr->timestep); // TODO update this to get the earlist soft collision time step
            if (future_collision_timestep == 0)
            {
                updatePath(curr, path);
                break;
            }
            // generate a goal node
            // auto goal = new SIPPNode(*curr);
            // goal->is_goal = true;
            // goal->h_val = 0;
            // goal->num_of_conflicts = 0; // TODO change this to the value in the soft-collision table
            // // try to retrieve it from the hash table
            // if (dominanceCheck(goal))
            //     pushNodeToFocal(goal);
            // else
            //     delete goal;
        }

        for (int next_location : getNeighbors(curr->location)) // move to neighboring locations
        {
            for (auto &i : reservation_table.get_safe_intervals(
                     curr->location, next_location, curr->timestep + 1, curr->high_expansion + 1))
            {
                int next_high_generation, next_timestep, next_high_expansion;
                bool next_v_collision, next_e_collision;
                tie(next_high_generation, next_timestep, next_high_expansion, next_v_collision, next_e_collision) = i;
                if (next_timestep + my_heuristic[next_location] > constraint_table.length_max)
                    break;

                if (next_v_collision == 0 && next_e_collision == 0)
                {
                    auto next_h_val = max(my_heuristic[next_location], curr->getFVal() - next_timestep); // path max
                    // generate (maybe temporary) node
                    auto next = new SIPPNode(next_location, next_timestep, next_h_val, curr, next_timestep,
                                             next_high_generation, next_high_expansion, 0, 0);
                    // try to retrieve it from the hash table
                    if (dominanceCheck(next))
                        pushNodeToFocal(next);
                    else
                        delete next;
                }
            }
        } // end for loop that generates successors
        // wait at the current location
        if (curr->high_expansion == curr->high_generation and
            reservation_table.find_safe_interval(interval, curr->location, curr->high_expansion) and
            get<0>(interval) + curr->h_val <= reservation_table.constraint_table.length_max)
        {
            auto next_timestep = get<0>(interval);
            auto next_h_val = max(my_heuristic[curr->location], (get<2>(interval) ? holding_time : curr->getFVal()) - next_timestep); // path max
            auto next_collisions = curr->num_of_conflicts + (int)get<2>(interval);
            // (int)curr->collision_v * max(next_timestep - curr->timestep - 1, 0) +

            if (next_collisions == 0)
            {
                auto next = new SIPPNode(curr->location, next_timestep, next_h_val, curr, next_timestep,
                                         get<1>(interval), get<1>(interval), get<2>(interval),
                                         next_collisions);
                next->wait_at_goal = (curr->location == goal_location);
                if (dominanceCheck(next))
                    pushNodeToFocal(next);
                else
                    delete next;
            }
        }
    } // end while loop

    if (path.empty())
    {
        printSearchTree();
    }
    releaseNodes();
    return path;
}

bool SIPP::MultiLabelPathFinding(const ConstraintTable &constraint_table, int agent_start_time, int task_earlist_start_time_norm, bool is_carrying, pair<int, int> first_goal_loc, vector<pair<int, int>> &futureShelfTraj, const pair<int, int> agentParkLoc, vector<pair<int, int>> &pickupPath, vector<pair<int, int>> &carryPath, vector<int> &carrySteps, vector<pair<int, int>> &dummyPath)
{

    reset();
    bool print_debug = false;                                  // TODO change to false
    ReservationTable reservation_table(constraint_table, -1); // -1 means no goal location
    Path path;
    // find_safe_interval(Interval& interval, size_t location, int t_min)
    // Interval interval = reservation_table.get_first_safe_interval(start_location);
    Interval interval;
    reservation_table.find_safe_interval(interval, start_location, agent_start_time);
    if (get<0>(interval) > agent_start_time){
        cout << "No safe interval found for the start location: " << start_location << " lower bound: " << get<0>(interval) << endl;
        return false;
    }
        
    auto last_target_collision_time = constraint_table.getLastCollisionTimestep(goal_location);
    // generate start and add it to the OPEN & FOCAL list
    int h;
    int init_label;
    int init_traj_step = 0;
    int dis_to_park;
    if (futureShelfTraj.size() > 0){
        dis_to_park = getManhattanDistanceXY(futureShelfTraj.back(), agentParkLoc);
    }
    else{
        dis_to_park = getManhattanDistanceXY(make_pair(getRowCoordinate(start_location), getColCoordinate(start_location)), agentParkLoc);
    }

    if (is_carrying)
    {   
        // carrying the shelf
        h = futureShelfTraj.size() + dis_to_park;
        init_label = 1;
    }
    else if (futureShelfTraj.size() == 0)
    {   
        // only to park
        h = dis_to_park;
        init_label = 2;
    }
    else
    {   
        // to the shelf pickup, then carry the shelf, then to park
        h = max(my_heuristic[start_location], task_earlist_start_time_norm) + futureShelfTraj.size() + getManhattanDistanceXY(futureShelfTraj.back(), agentParkLoc);
        init_label = 0;
    }

    auto start = new SIPPNode(start_location, agent_start_time, h, nullptr, agent_start_time, get<1>(interval), get<1>(interval), init_label, 0);
    pushNodeToFocal(start);
    int agent_park_linear = linearizeCoordinate(agentParkLoc.first, agentParkLoc.second);

    vector<int> linear_traj;
    for (auto &p : futureShelfTraj)
    {
        linear_traj.push_back(linearizeCoordinate(p.first, p.second));
    }



    if (print_debug) {
        cout << "MLSIPP start node: " << start->location << "(" << getRowCoordinate(start->location) << "," << getColCoordinate(start->location) << ")" << " at timestep " << start->timestep << " with label " << start->label << " h_val " << start->h_val << " traj_step " << start->traj_step << " agent_start_time " << agent_start_time
        << " task_earlist_start_time_norm " << task_earlist_start_time_norm << " dis_to_park " << dis_to_park
        << " high_generation " << get<1>(interval) << " high_expansion " << get<1>(interval) << " init_label " << init_label << " futureShelfTraj size " << futureShelfTraj.size() << " futureShelfTraj : ";
       for (auto &p : futureShelfTraj)
       {
           cout << "(" << p.first << "," << p.second << ") --> ";
       }
       cout << endl;
    }
    
    
    if (is_carrying){ // TODO del
        cout <<" is_carrying = true, futureShelfTraj size = " << futureShelfTraj.size() << endl;
    }

    if (agent_start_time > 0){
        int debug = 1;
    }

     
    while (!focal_list.empty())
    {
        auto *curr = focal_list.top();
        focal_list.pop();
        curr->in_openlist = false;
        num_expanded++;
        assert(curr->location >= 0);
        if (print_debug) cout << "MLSIPP expanded node: " << curr->location << "(" << getRowCoordinate(curr->location) << "," << getColCoordinate(curr->location) << ")" << " at timestep " << curr->timestep << " with label " << curr->label << " h_val " << curr->h_val << " traj_step " << curr->traj_step << " num_of_conflicts " << curr->num_of_conflicts << " next_high_generation " << curr->high_generation
             << " next_high_expansion " << curr->high_expansion << endl;

        // check if the popped node is a goal
        if (curr->location == agent_park_linear && curr->label == 2) // arrive at the parking location
        {
            path.resize(curr->timestep + 1);
            LLNode *curr_node = curr;
            while (curr_node->parent != nullptr) // non-root node
            {
                auto prev_node = curr_node->parent;
                int t = prev_node->timestep + 1;
                while (t < curr_node->timestep)
                {
                    path[t].location = prev_node->location; // wait at prev_node location
                    path[t].label = prev_node->label;
                    path[t].traj_step = prev_node->traj_step; // wait at prev_node traj_step
                    // if (print_debug) cout << " t " << t << " location " << getRowCoordinate(path[t].location) << "," << getColCoordinate(path[t].location) << " label " << path[t].label << " traj_step " << path[t].traj_step << " --> ";
                    t++;
                }
                path[curr_node->timestep].location = curr_node->location; // move to curr_node location
                path[curr_node->timestep].label = curr_node->label;       // move to curr_node label
                path[curr_node->timestep].traj_step = curr_node->traj_step; // move to curr_node traj_step
                // if (print_debug) cout << " t " << curr_node->timestep << " location " << getRowCoordinate(curr_node->location) << "," << getColCoordinate(curr_node->location) << " label " << curr_node->label << " traj_step " << curr_node->traj_step << " --> ";
                curr_node = prev_node;
            }
            assert(curr_node->timestep == agent_start_time);
            path[0].location = curr_node->location;
            path[0].label = curr_node->label; // move to curr_node label
            path[0].traj_step = curr_node->traj_step; // move to curr_node traj_step


            for (int remove_count = 0; remove_count <= agent_start_time; remove_count++) // previous agent_start_time timesteps are already stored in the agent's path
            {
                if (path.size() > 0)
                {
                    path.erase(path.begin()); // remove the first step, which is the start location
                }
                else{
                    cout << "Error: path size is 0, but trying to remove the first step. remove_count " << remove_count << endl;
                }
            }

            if (path.size() > 0){
                if (print_debug) {
                    cout << "before removal : MLSIPP found a path with " << path.size() << " steps, " << curr->num_of_conflicts << " collisions, and h_val = " << curr->h_val << endl;
                    for (auto one_path : path)
                    {
                        cout << "( " << getRowCoordinate(one_path.location) << "," << getColCoordinate(one_path.location) << " label " << one_path.label << ") --> ";
                    }
                }
                // path.erase(path.begin()); // remove the first step, which is the start location
            }

            if (print_debug) cout << "MLSIPP found a path with " << path.size() << " steps, " << curr->num_of_conflicts << " collisions, and h_val = " << curr->h_val << endl;
            for (auto one_path : path)
            {
                if (print_debug) cout << "( " << getRowCoordinate(one_path.location) << "," << getColCoordinate(one_path.location) << " label " << one_path.label << ") --> ";
                if (one_path.label == 0) // to shelf
                {
                    pickupPath.push_back({getRowCoordinate(one_path.location), getColCoordinate(one_path.location)});
                }
                else if (one_path.label == 1) // carrying shelf
                {
                    carryPath.push_back({getRowCoordinate(one_path.location), getColCoordinate(one_path.location)});
                    carrySteps.push_back(one_path.traj_step);
                }
                else if (one_path.label == 2) // carrying shelf
                {
                    dummyPath.push_back({getRowCoordinate(one_path.location), getColCoordinate(one_path.location)});
                }
            }
            if (print_debug) cout << endl;

            break;
        }


        for (auto next_location_info : getNeighborsShelfCarrying(curr->location, curr->label, linear_traj, curr->traj_step, agent_park_linear, task_earlist_start_time_norm, curr->timestep)) // move to neighboring locations
        {
            auto next_location = get<0>(next_location_info);
            int next_traj_step = get<1>(next_location_info);
            int next_label = get<2>(next_location_info);
            int next_h_val;
            if (next_label == 0)
            {
                next_h_val = max(my_heuristic[next_location], task_earlist_start_time_norm - curr->timestep - 1) + linear_traj.size() + dis_to_park; // path max
            }
            else if (next_label == 1)
            {
                next_h_val = linear_traj.size() - 1 - next_traj_step + dis_to_park; // path max
            }
            else
            {                                                                        // next_label == 2
                next_h_val = getManhattanDistance(next_location, agent_park_linear); // path max
            }
            
            // if (next_label == curr->label){
            if (next_location != curr->location || next_traj_step != curr->traj_step || next_label != curr->label) 
            {
                int earliest_arrive_time;
                if (next_label == 1){
                    earliest_arrive_time = max(task_earlist_start_time_norm, curr->timestep + 1);
                }
                else{
                    earliest_arrive_time = curr->timestep + 1;
                }
                 
                for (auto &i : reservation_table.get_safe_intervals(
                        curr->location, next_location, earliest_arrive_time, curr->high_expansion + 1))
                {
                    
                    int next_high_generation, next_timestep, next_high_expansion;
                    bool next_v_collision, next_e_collision;
                    tie(next_high_generation, next_timestep, next_high_expansion, next_v_collision, next_e_collision) = i;
                    if (next_timestep + my_heuristic[next_location] > constraint_table.length_max)
                        break;

                    if (next_v_collision == 0 && next_e_collision == 0)
                    {
                        // generate (maybe temporary) node
                        auto next = new SIPPNode(next_location, next_timestep, next_h_val, curr, next_timestep,
                                                next_high_generation, next_high_expansion, next_label, next_traj_step);
                        // try to retrieve it from the hash table
                        if (dominanceCheck(next)){
                            pushNodeToFocal(next);
                            if (print_debug) 
                            {
                                cout << "MLSIPP pushing node: " << next->location << "(" << getRowCoordinate(next->location) << "," << getColCoordinate(next->location) << ")" 
                                    << " at timestep " << next->timestep << " with label " << next->label 
                                    << " h_val " << next->h_val << " traj_step " << next->traj_step 
                                    << " num_of_conflicts " << next->num_of_conflicts << " next_high_generation " << next->high_generation
                                    << " next_high_expansion " << next->high_expansion
                                    << endl;
                                
                            }
                        }
                        else
                            delete next;
                    }
                }
            }
            else if (next_location == curr->location and next_traj_step == curr->traj_step and next_label == curr->label and
                curr->high_expansion == curr->high_generation  and //curr->label != 1 and 
                reservation_table.find_safe_interval(interval, curr->location, curr->high_expansion) and
                get<0>(interval) + curr->h_val <= reservation_table.constraint_table.length_max)
            {
            auto next_timestep = get<0>(interval);
            auto next_collisions = curr->num_of_conflicts +
                                // (int)curr->collision_v * max(next_timestep - curr->timestep - 1, 0) +
                                (int)get<2>(interval);
            auto next = new SIPPNode(next_location, next_timestep, next_h_val, curr, next_timestep,
                                    get<1>(interval), get<1>(interval), next_label, next_traj_step);
            next->wait_at_goal = (curr->location == goal_location);
            if (dominanceCheck(next)){
                pushNodeToFocal(next);
                if (print_debug) 
                {
                    cout << "MLSIPP pushing node: " << next->location << "(" << getRowCoordinate(next->location) << "," << getColCoordinate(next->location) << ")" 
                            << " at timestep " << next->timestep << " with label " << next->label 
                            << " h_val " << next->h_val << " traj_step " << next->traj_step 
                            << " num_of_conflicts " << next->num_of_conflicts 
                            << endl;
                }
            }
            else
                delete next;
            }
                // else if (curr->label == 1  and curr->high_expansion == curr->high_generation  and
                //     reservation_table.find_safe_interval(interval, curr->location, curr->timestep + 1) and
                //     get<0>(interval) + curr->h_val <= reservation_table.constraint_table.length_max and get<0>(interval) <= curr->high_expansion )
                // {
                // auto next_timestep = get<0>(interval);
                // auto next_collisions = curr->num_of_conflicts +
                //                     // (int)curr->collision_v * max(next_timestep - curr->timestep - 1, 0) +
                //                     (int)get<2>(interval);
                // auto next = new SIPPNode(next_location, next_timestep, next_h_val, curr, next_timestep,
                //                         get<1>(interval), get<1>(interval), next_label, next_traj_step);
                // next->wait_at_goal = (curr->location == goal_location);
                // if (dominanceCheck(next)){
                //     pushNodeToFocal(next);
                //     if (print_debug) 
                //     {
                //         cout << "MLSIPP pushing node: " << next->location << "(" << getRowCoordinate(next->location) << "," << getColCoordinate(next->location) << ")" 
                //              << " at timestep " << next->timestep << " with label " << next->label 
                //              << " h_val " << next->h_val << " traj_step " << next->traj_step 
                //              << " num_of_conflicts " << next->num_of_conflicts 
                //              << endl;
                //     }
                // }
                // else
                //     delete next;
                // }

            // }
            // else if (next_label == 1 && curr->label == 0){ // change to carrying shelf 
            //     int earliest_arrive_time = max(task_earlist_start_time_norm, curr->timestep + 1);
            //     if (next_location != curr->location)
            //     {
            //         for (auto &i : reservation_table.get_safe_intervals(
            //                 curr->location, next_location, earliest_arrive_time, curr->high_expansion + 1))
            //         {
            //             int next_high_generation, next_timestep, next_high_expansion;
            //             bool next_v_collision, next_e_collision;
            //             tie(next_high_generation, next_timestep, next_high_expansion, next_v_collision, next_e_collision) = i;
            //             if (next_timestep + my_heuristic[next_location] > constraint_table.length_max)
            //                 break;

            //             if (next_v_collision == 0 && next_e_collision == 0)
            //             {
            //                 // generate (maybe temporary) node
            //                 auto next = new SIPPNode(next_location, next_timestep, next_h_val, curr, next_timestep,
            //                                         next_high_generation, next_high_expansion, next_label, next_traj_step);
            //                 // try to retrieve it from the hash table
            //                 if (dominanceCheck(next)){
            //                     pushNodeToFocal(next);
            //                     if (print_debug) 
            //                     {
            //                         cout << "MLSIPP pushing node: " << next->location << "(" << getRowCoordinate(next->location) << "," << getColCoordinate(next->location) << ")" 
            //                             << " at timestep " << next->timestep << " with label " << next->label 
            //                             << " h_val " << next->h_val << " traj_step " << next->traj_step 
            //                             << " num_of_conflicts " << next->num_of_conflicts << " next_high_generation " << next->high_generation
            //                             << " next_high_expansion " << next->high_expansion
            //                             << endl;
            //                     }
            //                 }
            //                 else
            //                     delete next;
            //             }
            //         }
            //     }
            //     else if (curr->high_expansion == curr->high_generation  and
            //         reservation_table.find_safe_interval(interval, curr->location, earliest_arrive_time) and
            //         get<0>(interval) + curr->h_val <= reservation_table.constraint_table.length_max and get<0>(interval) <= curr->high_expansion ) // get<0>(interval) <= curr->high_expansion to make sure the next node is reachable
            //     {
            //     auto next_timestep = get<0>(interval);
            //     auto next_collisions = curr->num_of_conflicts +
            //                         // (int)curr->collision_v * max(next_timestep - curr->timestep - 1, 0) +
            //                         (int)get<2>(interval);
            //     auto next = new SIPPNode(next_location, next_timestep, next_h_val, curr, next_timestep,
            //                             get<1>(interval), get<1>(interval), next_label, next_traj_step);
            //     next->wait_at_goal = (curr->location == goal_location);
            //     if (dominanceCheck(next)){
            //         pushNodeToFocal(next);
            //         if (print_debug) 
            //         {
            //             cout << "MLSIPP pushing node: " << next->location << "(" << getRowCoordinate(next->location) << "," << getColCoordinate(next->location) << ")" 
            //                  << " at timestep " << next->timestep << " with label " << next->label 
            //                  << " h_val " << next->h_val << " traj_step " << next->traj_step 
            //                  << " num_of_conflicts " << next->num_of_conflicts 
            //                  << endl;
            //         }
            //     }
            //     else
            //         delete next;
            // }
            
            // }
            // else if (next_label == 2 && curr->label == 1){ // change to carrying shelf 
            //     if (next_location != curr->location)
            //     {
            //         for (auto &i : reservation_table.get_safe_intervals(
            //                 curr->location, next_location, curr->timestep + 1, curr->high_expansion + 1))
            //         {
            //             int next_high_generation, next_timestep, next_high_expansion;
            //             bool next_v_collision, next_e_collision;
            //             tie(next_high_generation, next_timestep, next_high_expansion, next_v_collision, next_e_collision) = i;
            //             if (next_timestep + my_heuristic[next_location] > constraint_table.length_max)
            //                 break;

            //             if (next_v_collision == 0 && next_e_collision == 0)
            //             {
            //                 // generate (maybe temporary) node
            //                 auto next = new SIPPNode(next_location, next_timestep, next_h_val, curr, next_timestep,
            //                                         next_high_generation, next_high_expansion, next_label, next_traj_step);
            //                 // try to retrieve it from the hash table
            //                 if (dominanceCheck(next)){
            //                     pushNodeToFocal(next);
            //                     if (print_debug) 
            //                     {
            //                         cout << "MLSIPP pushing node: " << next->location << "(" << getRowCoordinate(next->location) << "," << getColCoordinate(next->location) << ")" 
            //                             << " at timestep " << next->timestep << " with label " << next->label 
            //                             << " h_val " << next->h_val << " traj_step " << next->traj_step 
            //                             << " num_of_conflicts " << next->num_of_conflicts << " next_high_generation " << next->high_generation
            //                             << " next_high_expansion " << next->high_expansion
            //                             << endl;
            //                     }
            //                 }
            //                 else
            //                     delete next;
            //             }
            //         }
            //     }
            //     else if (curr->high_expansion == curr->high_generation  and
            //         reservation_table.find_safe_interval(interval, curr->location, curr->timestep + 1) and
            //         get<0>(interval) + curr->h_val <= reservation_table.constraint_table.length_max and get<0>(interval) <= curr->high_expansion)
            //     {
            //     auto next_timestep = get<0>(interval);
            //     auto next_collisions = curr->num_of_conflicts +
            //                         // (int)curr->collision_v * max(next_timestep - curr->timestep - 1, 0) +
            //                         (int)get<2>(interval);
            //     auto next = new SIPPNode(next_location, next_timestep, next_h_val, curr, next_timestep,
            //                             get<1>(interval), get<1>(interval), next_label, next_traj_step);
            //     next->wait_at_goal = (curr->location == goal_location);
            //     if (dominanceCheck(next)){
            //         pushNodeToFocal(next);
            //         if (print_debug) 
            //         {
            //             cout << "MLSIPP pushing node: " << next->location << "(" << getRowCoordinate(next->location) << "," << getColCoordinate(next->location) << ")" 
            //                  << " at timestep " << next->timestep << " with label " << next->label 
            //                  << " h_val " << next->h_val << " traj_step " << next->traj_step 
            //                  << " num_of_conflicts " << next->num_of_conflicts 
            //                  << endl;
            //         }
            //     }
            //     else
            //         delete next;
            // }
            
            // }
            
            
            
            
            
            
            // else if (curr->high_expansion == curr->high_generation and (curr->label != next_label or curr->traj_step != next_traj_step) and
            //     reservation_table.find_safe_interval(interval, curr->location, curr->timestep + 1) and
            //     get<0>(interval) + curr->h_val <= reservation_table.constraint_table.length_max )
            // {
            // auto next_timestep = get<0>(interval);
            // auto next_collisions = curr->num_of_conflicts +
            //                     // (int)curr->collision_v * max(next_timestep - curr->timestep - 1, 0) +
            //                     (int)get<2>(interval);
            // auto next = new SIPPNode(next_location, next_timestep, next_h_val, curr, next_timestep,
            //                         get<1>(interval), get<1>(interval), next_label, next_traj_step);
            // next->wait_at_goal = (curr->location == goal_location);
            // if (dominanceCheck(next)){
            //     pushNodeToFocal(next);
            //     if (print_debug) 
            //     {
            //         cout << "MLSIPP pushing node: " << next->location << "(" << getRowCoordinate(next->location) << "," << getColCoordinate(next->location) << ")" 
            //                 << " at timestep " << next->timestep << " with label " << next->label 
            //                 << " h_val " << next->h_val << " traj_step " << next->traj_step 
            //                 << " num_of_conflicts " << next->num_of_conflicts 
            //                 << endl;
            //     }
            // }
            // else
            //     delete next;
            // }


        } // end for loop that generates successors

    } // end while loop

    bool succ = false;
    if (path.empty())
    {
        printSearchTree();
    }
    else
    {
        succ = true;
    }
    releaseNodes();

    if (print_debug)
    {
        cout << "MLSIPP pickupPath: ";
        for (auto &p : pickupPath)
        {
            cout << "(" << p.first << "," << p.second << ") ";
        }
        cout << endl;

        cout << "MLSIPP futureShelfTraj: ";
        for (auto &p : futureShelfTraj)
        {
            cout << "(" << p.first << "," << p.second << ") ";
        }
        cout << endl;

        if (futureShelfTraj.size() > 0 && futureShelfTraj != carryPath)
        {
            cout << "MLSIPP carryPath: ";
            for (auto &p : carryPath)
            {
                cout << "(" << p.first << "," << p.second << ") ";
            }
            cout << endl;
        }
        cout << "MLSIPP carrySteps: ";
        for (auto &s : carrySteps)
        {
            cout << s << " ";
        }
        cout << endl;
        cout << "MLSIPP dummyPath: ";
        for (auto &p : dummyPath)
        {
            cout << "(" << p.first << "," << p.second << ") ";
        }
        cout << endl;
    }
    

    return succ;
}

// find path by A*
// Returns a path that minimizes the collisions with the paths in the path table, breaking ties by the length
Path SIPP::findPath(const ConstraintTable &constraint_table)
{
    reset();
    // Path path = findNoCollisionPath(constraint_table);
    // if (!path.empty())
    //     return path;
    ReservationTable reservation_table(constraint_table, goal_location);
    Path path;
    Interval interval = reservation_table.get_first_safe_interval(start_location);
    if (get<0>(interval) > 0)
        return path;
    auto holding_time = constraint_table.getHoldingTime(goal_location, constraint_table.length_min);
    auto last_target_collision_time = constraint_table.getLastCollisionTimestep(goal_location);
    // generate start and add it to the OPEN & FOCAL list
    auto h = max(max(my_heuristic[start_location], holding_time), last_target_collision_time + 1);
    auto start = new SIPPNode(start_location, 0, h, nullptr, 0, get<1>(interval), get<1>(interval),
                              get<2>(interval), get<2>(interval));
    pushNodeToFocal(start);

    while (!focal_list.empty())
    {
        auto *curr = focal_list.top();
        focal_list.pop();
        curr->in_openlist = false;
        num_expanded++;
        assert(curr->location >= 0);
        // check if the popped node is a goal
        if (curr->is_goal)
        {
            updatePath(curr, path);
            break;
        }
        else if (curr->location == goal_location && // arrive at the goal location
                 !curr->wait_at_goal &&             // not wait at the goal location
                 curr->timestep >= holding_time)    // the agent can hold the goal location afterward
        {
            int future_collisions = constraint_table.getFutureNumOfCollisions(curr->location, curr->timestep);
            if (future_collisions == 0)
            {
                updatePath(curr, path);
                break;
            }
            // generate a goal node
            auto goal = new SIPPNode(*curr);
            goal->is_goal = true;
            goal->h_val = 0;
            goal->num_of_conflicts += future_collisions;
            // try to retrieve it from the hash table
            if (dominanceCheck(goal))
                pushNodeToFocal(goal);
            else
                delete goal;
        }

        for (int next_location : instance.getNeighbors(curr->location)) // move to neighboring locations
        {
            for (auto &i : reservation_table.get_safe_intervals(
                     curr->location, next_location, curr->timestep + 1, curr->high_expansion + 1))
            {
                int next_high_generation, next_timestep, next_high_expansion;
                bool next_v_collision, next_e_collision;
                tie(next_high_generation, next_timestep, next_high_expansion, next_v_collision, next_e_collision) = i;
                if (next_timestep + my_heuristic[next_location] > constraint_table.length_max)
                    break;
                auto next_collisions = curr->num_of_conflicts +
                                       // (int)curr->collision_v * max(next_timestep - curr->timestep - 1, 0) + // wait time
                                       (int)next_v_collision + (int)next_e_collision;
                auto next_h_val = max(my_heuristic[next_location], (next_collisions > 0 ? holding_time : curr->getFVal()) - next_timestep); // path max
                // generate (maybe temporary) node
                auto next = new SIPPNode(next_location, next_timestep, next_h_val, curr, next_timestep,
                                         next_high_generation, next_high_expansion, next_v_collision, next_collisions);
                // try to retrieve it from the hash table
                if (dominanceCheck(next))
                    pushNodeToFocal(next);
                else
                    delete next;
            }
        } // end for loop that generates successors
        // wait at the current location
        if (curr->high_expansion == curr->high_generation and
            reservation_table.find_safe_interval(interval, curr->location, curr->high_expansion) and
            get<0>(interval) + curr->h_val <= reservation_table.constraint_table.length_max)
        {
            auto next_timestep = get<0>(interval);
            auto next_h_val = max(my_heuristic[curr->location], (get<2>(interval) ? holding_time : curr->getFVal()) - next_timestep); // path max
            auto next_collisions = curr->num_of_conflicts +
                                   // (int)curr->collision_v * max(next_timestep - curr->timestep - 1, 0) +
                                   (int)get<2>(interval);
            auto next = new SIPPNode(curr->location, next_timestep, next_h_val, curr, next_timestep,
                                     get<1>(interval), get<1>(interval), get<2>(interval),
                                     next_collisions);
            next->wait_at_goal = (curr->location == goal_location);
            if (dominanceCheck(next))
                pushNodeToFocal(next);
            else
                delete next;
        }
    } // end while loop

    // if (path.empty())
    //{
    //     printSearchTree();
    // }
    releaseNodes();
    return path;
}

Path SIPP::findOptimalPath(const HLNode &node, const ConstraintTable &initial_constraints,
                           const vector<Path *> &paths, int agent, int lowerbound)
{
    return findSuboptimalPath(node, initial_constraints, paths, agent, lowerbound, 1).first;
}
// find path by SIPP
// Returns a shortest path that satisfies the constraints of the give node  while
// minimizing the number of internal conflicts (that is conflicts with known_paths for other agents found so far).
// lowerbound is an underestimation of the length of the path in order to speed up the search.
pair<Path, int> SIPP::findSuboptimalPath(const HLNode &node, const ConstraintTable &initial_constraints,
                                         const vector<Path *> &paths, int agent, int lowerbound, double w)
{
    reset();
    this->w = w;

    // build constraint table
    auto t = clock();
    ConstraintTable constraint_table(initial_constraints);
    constraint_table.insert2CT(node, agent);
    runtime_build_CT = (double)(clock() - t) / CLOCKS_PER_SEC;
    int holding_time = constraint_table.getHoldingTime(goal_location, constraint_table.length_min);
    t = clock();
    constraint_table.insert2CAT(agent, paths);
    runtime_build_CAT = (double)(clock() - t) / CLOCKS_PER_SEC;

    // build reservation table
    ReservationTable reservation_table(constraint_table, goal_location);

    Path path;
    num_expanded = 0;
    num_generated = 0;
    Interval interval = reservation_table.get_first_safe_interval(start_location);
    if (get<0>(interval) > 0)
        return {path, 0};

    // generate start and add it to the OPEN list
    auto start = new SIPPNode(start_location, 0, max(my_heuristic[start_location], holding_time), nullptr, 0,
                              get<1>(interval), get<1>(interval), get<2>(interval), get<2>(interval));
    min_f_val = max(holding_time, max((int)start->getFVal(), lowerbound));
    pushNodeToOpenAndFocal(start);

    while (!open_list.empty())
    {
        updateFocalList(); // update FOCAL if min f-val increased
        SIPPNode *curr = focal_list.top();
        focal_list.pop();
        open_list.erase(curr->open_handle);
        curr->in_openlist = false;
        num_expanded++;

        // check if the popped node is a goal node
        if (curr->location == goal_location && // arrive at the goal location
            !curr->wait_at_goal &&             // not wait at the goal location
            curr->timestep >= holding_time)    // the agent can hold the goal location afterward
        {
            updatePath(curr, path);
            break;
        }

        for (int next_location : instance.getNeighbors(curr->location)) // move to neighboring locations
        {
            for (auto &i : reservation_table.get_safe_intervals(
                     curr->location, next_location, curr->timestep + 1, curr->high_expansion + 1))
            {
                int next_high_generation, next_timestep, next_high_expansion;
                bool next_v_collision, next_e_collision;
                tie(next_high_generation, next_timestep, next_high_expansion, next_v_collision, next_e_collision) = i;
                // compute cost to next_id via curr node
                int next_g_val = next_timestep;
                int next_h_val = max(my_heuristic[next_location], curr->getFVal() - next_g_val); // path max
                if (next_g_val + next_h_val > reservation_table.constraint_table.length_max)
                    continue;
                int next_conflicts = curr->num_of_conflicts +
                                     //(int)curr->collision_v * max(next_timestep - curr->timestep - 1, 0) +
                                     (int)next_v_collision + (int)next_e_collision;
                auto next = new SIPPNode(next_location, next_g_val, next_h_val, curr, next_timestep,
                                         next_high_generation, next_high_expansion, next_v_collision, next_conflicts);
                if (dominanceCheck(next))
                    pushNodeToOpenAndFocal(next);
                else
                    delete next;
            }
        } // end for loop that generates successors

        // wait at the current location
        if (curr->high_expansion == curr->high_generation and
            reservation_table.find_safe_interval(interval, curr->location, curr->high_expansion) and
            get<0>(interval) + curr->h_val <= reservation_table.constraint_table.length_max)
        {
            auto next_timestep = get<0>(interval);
            int next_h_val = max(my_heuristic[curr->location], curr->getFVal() - next_timestep); // path max
            auto next_collisions = curr->num_of_conflicts +
                                   //(int)curr->collision_v * max(next_timestep - curr->timestep - 1, 0) + // wait time
                                   (int)get<2>(interval);
            auto next = new SIPPNode(curr->location, next_timestep, next_h_val, curr, next_timestep,
                                     get<1>(interval), get<1>(interval), get<2>(interval), next_collisions);
            if (curr->location == goal_location)
                next->wait_at_goal = true;
            if (dominanceCheck(next))
                pushNodeToOpenAndFocal(next);
            else
                delete next;
        }
    } // end while loop

    // no path found
    releaseNodes();
    return {path, min_f_val};
}

int SIPP::getTravelTime(int start, int end, const ConstraintTable &constraint_table, int upper_bound)
{
    reset();
    min_f_val = -1; // this disables focal list
    int length = MAX_TIMESTEP;
    auto root = new SIPPNode(start, 0, compute_heuristic(start, end), nullptr, 0, 1, 1, 0, 0);
    pushNodeToOpenAndFocal(root);
    auto static_timestep = constraint_table.getMaxTimestep(); // everything is static after this timestep
    while (!open_list.empty())
    {
        auto curr = open_list.top();
        open_list.pop();
        if (curr->location == end)
        {
            length = curr->g_val;
            break;
        }
        list<int> next_locations = instance.getNeighbors(curr->location);
        next_locations.emplace_back(curr->location);
        for (int next_location : next_locations)
        {
            int next_timestep = curr->timestep + 1;
            int next_g_val = curr->g_val + 1;
            if (static_timestep <= curr->timestep)
            {
                if (curr->location == next_location)
                {
                    continue;
                }
                next_timestep--;
            }
            if (!constraint_table.constrained(next_location, next_timestep) &&
                !constraint_table.constrained(curr->location, next_location, next_timestep))
            { // if that grid is not blocked
                int next_h_val = compute_heuristic(next_location, end);
                if (next_g_val + next_h_val >= upper_bound) // the cost of the path is larger than the upper bound
                    continue;
                auto next = new SIPPNode(next_location, next_g_val, next_h_val, nullptr, next_timestep,
                                         next_timestep + 1, next_timestep + 1, 0, 0);
                if (dominanceCheck(next))
                    pushNodeToOpenAndFocal(next);
                else
                    delete next;
            }
        }
    }
    releaseNodes();
    num_expanded = 0;
    num_generated = 0;
    num_reopened = 0;
    return length;
}

void SIPP::updateFocalList()
{
    auto open_head = open_list.top();
    if (open_head->getFVal() > min_f_val)
    {
        int new_min_f_val = (int)open_head->getFVal();
        for (auto n : open_list)
        {
            if (n->getFVal() > w * min_f_val && n->getFVal() <= w * new_min_f_val)
                n->focal_handle = focal_list.push(n);
        }
        min_f_val = new_min_f_val;
    }
}

inline void SIPP::pushNodeToOpenAndFocal(SIPPNode *node)
{
    num_generated++;
    node->open_handle = open_list.push(node);
    node->in_openlist = true;
    if (node->getFVal() <= w * min_f_val)
        node->focal_handle = focal_list.push(node);
    allNodes_table[node].push_back(node);
}
inline void SIPP::pushNodeToFocal(SIPPNode *node)
{
    num_generated++;
    allNodes_table[node].push_back(node);
    node->in_openlist = true;
    node->focal_handle = focal_list.push(node); // we only use focal list; no open list is used
}
inline void SIPP::eraseNodeFromLists(SIPPNode *node)
{
    if (open_list.empty())
    { // we only have focal list
        focal_list.erase(node->focal_handle);
    }
    else if (focal_list.empty())
    { // we only have open list
        open_list.erase(node->open_handle);
    }
    else
    { // we have both open and focal
        open_list.erase(node->open_handle);
        if (node->getFVal() <= w * min_f_val)
            focal_list.erase(node->focal_handle);
    }
}
void SIPP::releaseNodes()
{
    open_list.clear();
    focal_list.clear();
    for (auto &node_list : allNodes_table)
        for (auto n : node_list.second)
            delete n;
    allNodes_table.clear();
    for (auto n : useless_nodes)
        delete n;
    useless_nodes.clear();
}

void SIPP::printSearchTree() const
{
    vector<list<SIPPNode *>> nodes;
    for (const auto &node_list : allNodes_table)
    {
        for (const auto &n : node_list.second)
        {
            if (nodes.size() <= n->timestep)
                nodes.resize(n->timestep + 1);
            nodes[n->timestep].emplace_back(n);
        }
    }
    cout << "Search Tree" << endl;
    for (int t = 0; t < nodes.size(); t++)
    {
        cout << "t=" << t << ":\t";
        for (const auto &n : nodes[t])
            cout << *n << "[" << n->timestep << "," << n->high_expansion << "),c=" << n->num_of_conflicts  << ", label= " << n->label << ", traj_step= " << n->traj_step << " loc = " << n->location << "(" << getRowCoordinate(n->location) << "," << getColCoordinate(n->location) << ") \t";
        cout << endl;
    }
}

// return true iff we the new node is not dominated by any old node
bool SIPP::dominanceCheck(SIPPNode *new_node)
{
    auto ptr = allNodes_table.find(new_node);
    if (ptr == allNodes_table.end())
        return true;
    for (auto &old_node : ptr->second)
    {
        if (old_node->timestep <= new_node->timestep and
            old_node->num_of_conflicts <= new_node->num_of_conflicts and old_node->label == new_node->label and old_node->traj_step == new_node->traj_step) // the old node is not dominated by the new node
        { // the new node is dominated by the old node
            return false;
        }
        else if (old_node->timestep >= new_node->timestep and
                 old_node->num_of_conflicts >= new_node->num_of_conflicts  and old_node->label == new_node->label and old_node->traj_step == new_node->traj_step) // the old node is dominated by the new node
        {                                                                  // delete the old node
            if (old_node->in_openlist)                                     // the old node has not been expanded yet
                eraseNodeFromLists(old_node);                              // delete it from open and/or focal lists
            else                                                           // the old node has been expanded already
                num_reopened++;                                            // re-expand it
            useless_nodes.push_back(old_node);
            ptr->second.remove(old_node);
            num_generated--; // this is because we later will increase num_generated when we insert the new node into lists.
            return true;
        }
        else if (old_node->timestep < new_node->high_expansion and new_node->timestep < old_node->high_expansion and old_node->label == new_node->label and old_node->traj_step == new_node->traj_step)
        { // intervals overlap --> we need to split the node to make them disjoint
            if (old_node->timestep <= new_node->timestep)
            {
                assert(old_node->num_of_conflicts > new_node->num_of_conflicts);
                old_node->high_expansion = new_node->timestep;
            }
            else // i.e., old_node->timestep > new_node->timestep
            {
                assert(old_node->num_of_conflicts <= new_node->num_of_conflicts);
                new_node->high_expansion = old_node->timestep;
            }
        }
    }
    return true;
}

void SIPP::compute_heuristics_sipp(int map_size, int goal_location)
{
    struct Node
    {
        int location;
        int value;

        Node() = default;
        Node(int location, int value) : location(location), value(value) {}
        // the following is used to compare nodes in the OPEN list
        struct compare_node
        {
            // returns true if n1 > n2 (note -- this gives us *min*-heap).
            bool operator()(const Node &n1, const Node &n2) const
            {
                return n1.value >= n2.value;
            }
        }; // used by OPEN (heap) to compare nodes (top of the heap has min f-val, and then highest g-val)
    };

    my_heuristic.resize(map_size, MAX_TIMESTEP);

    // generate a heap that can save nodes (and a open_handle)
    boost::heap::pairing_heap<Node, boost::heap::compare<Node::compare_node>> heap;

    Node root(goal_location, 0);
    my_heuristic[goal_location] = 0;
    heap.push(root); // add root to heap
    while (!heap.empty())
    {
        Node curr = heap.top();
        heap.pop();
        for (int next_location : getNeighbors(curr.location))
        {
            if (my_heuristic[next_location] > curr.value + 1)
            {
                my_heuristic[next_location] = curr.value + 1;
                Node next(next_location, curr.value + 1);
                heap.push(next);
            }
        }
    }
}

vector<pair<int, int>> SIPP::formatPath(Path &path, bool printPath)
{
    vector<pair<int, int>> formatted_path;
    formatted_path.reserve(path.size());
    for (const auto &p : path)
    {
        formatted_path.emplace_back(make_pair(getRowCoordinate(p.location), getColCoordinate(p.location)));
    }

    if (printPath)
    {
        cout << "SIPP planned path: ";
        int t = 0;
        for (const auto &p : formatted_path)
        {
            cout << "( t " << t << "; " << p.first << "," << p.second << ") --> ";
            t++;
        }
        cout << endl;
    }
    return formatted_path;
}
