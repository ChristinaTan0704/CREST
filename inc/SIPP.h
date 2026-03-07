#pragma once
#include <boost/functional/hash.hpp>
#include "SingleAgentSolver.h"
#include "ReservationTable.h"

class SIPPNode: public LLNode
{
public:
	// map representation
	
	// define a typedefs for handles to the heaps (allow up to quickly update a node in the heap)
	typedef boost::heap::pairing_heap< SIPPNode*, compare<SIPPNode::compare_node> >::handle_type open_handle_t;
	typedef boost::heap::pairing_heap< SIPPNode*, compare<SIPPNode::secondary_compare_node> >::handle_type focal_handle_t;
	open_handle_t open_handle;
	focal_handle_t focal_handle;
	int high_generation; // the upper bound with respect to generation
    int high_expansion; // the upper bound with respect to expansion
	bool collision_v;
    SIPPNode() : LLNode() {}
	SIPPNode(int loc, int g_val, int h_val, SIPPNode* parent, int timestep, int high_generation, int high_expansion,
	        bool collision_v, int num_of_conflicts) :
            LLNode(loc, g_val, h_val, parent, timestep, num_of_conflicts), high_generation(high_generation),
            high_expansion(high_expansion), collision_v(collision_v) {}
	SIPPNode(int loc, int g_val, int h_val, SIPPNode* parent, int timestep, int high_generation, int high_expansion, int label, int traj_step) :
		LLNode(loc, g_val, h_val, parent, timestep, label, traj_step), high_generation(high_generation),
		high_expansion(high_expansion) {}

	// SIPPNode(const SIPPNode& other): LLNode(other), high_generation(other.high_generation), high_expansion(other.high_expansion),
        //                              collision_v(other.collision_v) {}
	~SIPPNode() {}

	void copy(const SIPPNode& other) // copy everything except for handles
    {
	    LLNode::copy(other);
        high_generation = other.high_generation;
        high_expansion = other.high_expansion;
        collision_v = other.collision_v;
    }
	// The following is used by for generating the hash value of a nodes
	struct NodeHasher
	{
		std::size_t operator()(const SIPPNode* n) const
		{
            size_t seed = 0;
            // boost::hash_combine(seed, n->location);
            // boost::hash_combine(seed, n->high_generation);
            return seed;
		}
	};

	// The following is used for checking whether two nodes are equal
	// we say that two nodes, s1 and s2, are equal if
	// both are non-NULL and agree on the id and timestep
	struct eqnode
	{
		bool operator()(const SIPPNode* n1, const SIPPNode* n2) const
		{
			return (n1 == n2) ||
			            (n1 && n2 && n1->location == n2->location &&
				        n1->wait_at_goal == n2->wait_at_goal &&
				        n1->is_goal == n2->is_goal &&
                         n1->high_generation == n2->high_generation);
                        //max(n1->timestep, n2->timestep) <
                        //min(get<1>(n1->interval), get<1>(n2->interval))); //overlapping time intervals
		}
	};
};


class SIPP: public SingleAgentSolver
{
public:

vector<bool> my_map;
	int num_of_cols;
	int num_of_rows;
	int map_size;
	int pickup_offset;
	inline int linearizeCoordinate(int row, int col) const { return ( this->num_of_cols * row + col); }
	inline int getRowCoordinate(int id) const { return id / this->num_of_cols; }
    inline int getColCoordinate(int id) const { return id % this->num_of_cols; }
	list<int> getNeighbors(int curr) const
	{
		list<int> neighbors;
		int candidates[4] = {curr + 1, curr - 1, curr + num_of_cols, curr - num_of_cols};
		for (int next : candidates)
		{
			if (validMove(curr, next))
				neighbors.emplace_back(next);
		}
		return neighbors;
	}


	list<tuple<int,int,int>> getNeighborsShelfCarrying(int curr, int label, vector<int> trajectory, int curr_traj_step, int agent_park_linear, int task_newStep_earliest_start_time, int curr_time, bool continue_carrying) const
	{

		// cout << "curr " << curr << " label " << label << " curr_traj_step " << curr_traj_step << " traj size " << trajectory.size() << " agent_park_linear " << agent_park_linear << " task_newStep_earliest_start_time " << task_newStep_earliest_start_time << " curr_time " << curr_time << " continue_carrying " << continue_carrying << " pickup_offset " << pickup_offset << endl;
		list<tuple<int,int,int>> neighbors;
		if (label == 0){
			int candidates[5] = {curr, curr + 1, curr - 1, curr + num_of_cols, curr - num_of_cols};
			for (int next : candidates) // next can be pickup location
			{
				if (next == trajectory[0]){
					neighbors.emplace_back(make_tuple(next, curr_traj_step, 1));
					break;
				}
			}

			for (int next : candidates) // next location with label 0
			{
				if (validMove(curr, next)){
					neighbors.emplace_back(make_tuple(next, curr_traj_step, 0));
				}
			}
		}
		else if (label == 1){
			int new_carry_step_idx;
			if (continue_carrying){
				new_carry_step_idx = 1;
			}
			else{
				new_carry_step_idx = 1 + pickup_offset; // the next step is the first step of carrying the shelf
			}

			if (curr_traj_step <= trajectory.size() - 1){ 
				if (SIPP_OPTION == 0){
					// stay at the current location
					neighbors.emplace_back(make_tuple(curr, curr_traj_step, 1)); 
					// move to the previous trajectory location; only allow to move back to new_carry_step_idx or later idx
					if (curr_traj_step >= new_carry_step_idx + 1){
						neighbors.emplace_back(make_tuple(trajectory[curr_traj_step - 1], curr_traj_step - 1, 1)); // add the previous trajectory location
					}
				}
				// move to the next trajectory location; only allow to move to new_carry_step_idx after task_newStep_earliest_start_time
				if (curr_traj_step + 1 <= trajectory.size() - 1 ){
					neighbors.emplace_back(make_tuple(trajectory[curr_traj_step + 1], curr_traj_step + 1, 1)); // add the next trajectory location
				}
				
			}

			if (curr_traj_step == trajectory.size() - 1 && curr == trajectory.back()){ // switch to moving to the parking location
				int candidates[5] = {curr, curr + 1, curr - 1, curr + num_of_cols, curr - num_of_cols};
				for (int next : candidates)
				{
					if (validMove(curr, next)){
						neighbors.emplace_back(make_tuple(next, curr_traj_step, 2)); // switch to parking
					}
				}
			}
		}
		else if (label == 2){
			int candidates[5] = {curr, curr + 1, curr - 1, curr + num_of_cols, curr - num_of_cols};
			for (int next : candidates)
			{
				if (validMove(curr, next)){
					neighbors.emplace_back(make_tuple(next, curr_traj_step, 2));
				}
			}
		}
		
		return neighbors;
	}

	inline bool validMove(int curr, int next) const
    {
        if (next < 0 || next >= map_size)
            return false;
        if (my_map[next])
            return false;
        return getManhattanDistance(curr, next) < 2;
    }
	inline int getManhattanDistance(int loc1, int loc2) const
    {
        int loc1_x = getRowCoordinate(loc1);
        int loc1_y = getColCoordinate(loc1);
        int loc2_x = getRowCoordinate(loc2);
        int loc2_y = getColCoordinate(loc2);
        return abs(loc1_x - loc2_x) + abs(loc1_y - loc2_y);
    }

	inline int getManhattanDistanceXY(pair<int,int> loc1, pair<int,int> loc2) const
    {
        return abs(loc1.first - loc2.first) + abs(loc1.second - loc2.second);
    }
    // find path by SIPP
	// Returns a shortest path that satisfies the constraints of the give node  while
	// minimizing the number of internal conflicts (that is conflicts with known_paths for other agents found so far).
	// lowerbound is an underestimation of the length of the path in order to speed up the search.
    //Path findOptimalPath(const PathTable& path_table) {return Path(); } // TODO: To implement
    //Path findOptimalPath(const ConstraintTable& constraint_table, const PathTableWC& path_table);
	Path findOptimalPath(const HLNode& node, const ConstraintTable& initial_constraints,
		const vector<Path*>& paths, int agent, int lowerbound);
	pair<Path, int> findSuboptimalPath(const HLNode& node, const ConstraintTable& initial_constraints,
		const vector<Path*>& paths, int agent, int lowerbound, double w);  // return the path and the lowerbound
    Path findPath(const ConstraintTable& constraint_table); // return A path that minimizes collisions, breaking ties by cost
    Path findPathTraj(const ConstraintTable& constraint_table, int start_time = 0); // return A path that minimizes collisions, breaking ties by cost
    Path findTrajColFrist(const ConstraintTable& constraint_table, int start_time = 0); // return A path that minimizes collisions, breaking ties by cost
    bool MultiLabelPathFinding(const ConstraintTable& constraint_table, int agent_start_time, int task_newStep_earliest_start_time, bool is_carrying, pair<int, int> first_goal_loc, vector<pair<int,int>> &futureShelfTraj, const pair<int,int> agentParkLoc, vector<pair<int,int>> &pickupPath, vector<pair<int, int>> &carryPath, vector<int> &carrySteps, vector<pair<int,int>> &dummyPath); // return A path that minimizes collisions, breaking ties by cost
    int getTravelTime(int start, int end, const ConstraintTable& constraint_table, int upper_bound);
	void compute_heuristics_sipp(int map_size, int goal_location);
	string getName() const { return "SIPP"; }
	int SIPP_OPTION = 0;


	SIPP(vector<vector<bool>>& map, pair<int,int> start_xy, pair<int,int> goal_xy, int pickup_offset, int sipp_option): 
		SingleAgentSolver(map, start_xy, goal_xy, pickup_offset), pickup_offset(pickup_offset){
		// add safe locations 
		for (int i = 0; i < map.size(); i++)
		{
			for (int j = 0; j < map[i].size(); j++)
			{
				if (!map[i][j])
					my_map.push_back(false);
				else
					my_map.push_back(true);
			}
		}
		SIPP_OPTION = sipp_option;
		map_size = my_map.size();
		num_of_rows = map.size();
		num_of_cols = map[0].size();
		goal_location = linearizeCoordinate(goal_xy.first, goal_xy.second);
		start_location = linearizeCoordinate(start_xy.first, start_xy.second);
		// cout << "SIPP: map size = " << map_size << ", start = " << start_location << " ( " << start_xy.first << "," << start_xy.second << ")"
		//      << ", goal = " << goal_location << " ( " << goal_xy.first << "," << goal_xy.second << ")" << " pickup_offset = " << pickup_offset << endl;
		compute_heuristics_sipp(map_size, goal_location);
	}

	SIPP(vector<vector<bool>>& map, pair<int,int> start_xy, pair<int,int> goal_xy, int pickup_offset): 
		SingleAgentSolver(map, start_xy, goal_xy, pickup_offset), pickup_offset(pickup_offset){
		// add safe locations 
		for (int i = 0; i < map.size(); i++)
		{
			for (int j = 0; j < map[i].size(); j++)
			{
				if (!map[i][j])
					my_map.push_back(false);
				else
					my_map.push_back(true);
			}
		}
		map_size = my_map.size();
		num_of_rows = map.size();
		num_of_cols = map[0].size();
		goal_location = linearizeCoordinate(goal_xy.first, goal_xy.second);
		start_location = linearizeCoordinate(start_xy.first, start_xy.second);
		// cout << "SIPP: map size = " << map_size << ", start = " << start_location << " ( " << start_xy.first << "," << start_xy.second << ")"
		//      << ", goal = " << goal_location << " ( " << goal_xy.first << "," << goal_xy.second << ")" << " pickup_offset = " << pickup_offset << endl;
		compute_heuristics_sipp(map_size, goal_location);
	}


	SIPP(vector<vector<bool>>& map, pair<int,int> start_xy, pair<int,int> goal_xy, bool compute_heuristic): 
	SingleAgentSolver(map, start_xy, goal_xy, 0){
	// add safe locations 
	for (int i = 0; i < map.size(); i++)
	{
		for (int j = 0; j < map[i].size(); j++)
		{
			if (!map[i][j])
				my_map.push_back(false);
			else
				my_map.push_back(true);
		}
	}
	map_size = my_map.size();
	num_of_rows = map.size();
	num_of_cols = map[0].size();

	goal_location = linearizeCoordinate(goal_xy.first, goal_xy.second);
	start_location = linearizeCoordinate(start_xy.first, start_xy.second);
	// cout << "SIPP: map size = " << map_size << ", start = " << start_location << " ( " << start_xy.first << "," << start_xy.second << ")"
	// 	 << ", goal = " << goal_location << " ( " << goal_xy.first << "," << goal_xy.second << ")" << endl;
	if (compute_heuristic) compute_heuristics_sipp(map_size, goal_location);
	}
	SIPP(const Instance& instance, int agent):
		SingleAgentSolver(instance, agent) {}
	vector<pair<int,int>> formatPath(Path &path, bool printPath = false); // convert path to (row, col) format


	void update_config(pair<int,int> start_xy, pair<int,int> goal_xy, int max_step = -1){
		start_location = linearizeCoordinate(start_xy.first, start_xy.second);
		goal_location = linearizeCoordinate(goal_xy.first, goal_xy.second);
		// cout << "SIPP: start = " << start_location << " ( " << start_xy.first << "," << start_xy.second << ")"
		//      << ", goal = " << goal_location << " ( " << goal_xy.first << "," << goal_xy.second << ")" << endl;
		compute_heuristics_sipp(map_size, goal_location);
		if (max_step == -1){
			max_step = map_size; // default max step
		}else{
			max_step = max_step;
		}
	};

private:
	// define typedefs and handles for heap
	typedef boost::heap::pairing_heap< SIPPNode*, boost::heap::compare<LLNode::compare_node> > heap_open_t;
	typedef boost::heap::pairing_heap< SIPPNode*, boost::heap::compare<LLNode::secondary_compare_node> > heap_focal_t;
	heap_open_t open_list;
	heap_focal_t focal_list;

	// define typedef for hash_map
	typedef boost::unordered_map<SIPPNode*, list<SIPPNode*>, SIPPNode::NodeHasher, SIPPNode::eqnode> hashtable_t;
    hashtable_t allNodes_table;
    list<SIPPNode*> useless_nodes;
    // Path findNoCollisionPath(const ConstraintTable& constraint_table);

    void updatePath(const LLNode* goal, std::vector<PathEntry> &path);

	inline void pushNodeToOpenAndFocal(SIPPNode* node);
    inline void pushNodeToFocal(SIPPNode* node);
    inline void eraseNodeFromLists(SIPPNode* node);
	void updateFocalList();
	void releaseNodes();
    bool dominanceCheck(SIPPNode* new_node);
	void printSearchTree() const;
};

