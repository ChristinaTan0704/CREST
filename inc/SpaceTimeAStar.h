#pragma once
#include "SingleAgentSolver.h"


class AStarNode: public LLNode
{
public:
	// define a typedefs for handles to the heaps (allow up to quickly update a node in the heap)
	typedef pairing_heap< AStarNode*, compare<LLNode::compare_node> >::handle_type open_handle_t;
	typedef pairing_heap< AStarNode*, compare<LLNode::secondary_compare_node> >::handle_type focal_handle_t;
	typedef pairing_heap< AStarNode*, compare<LLNode::secondary_compare_node_contiLen> >::handle_type heap_focal_t_contiLen;
	open_handle_t open_handle;
	focal_handle_t focal_handle;
	heap_focal_t_contiLen focal_handle_contiLen;

	AStarNode() : LLNode() {}
    AStarNode(const AStarNode& other) : LLNode(other) {} // copy everything except for handles
	AStarNode(int loc, int g_val, int h_val, 
		
		LLNode* parent, int timestep, int num_of_conflicts) :
		LLNode(loc, g_val, h_val, parent, timestep, num_of_conflicts) {}
	AStarNode(int location, int g_val, int h_val, LLNode* parent, int timestep, int num_of_conflicts, int simp_g_val, int conti_len, bool continue_move) :
		LLNode(location, g_val, h_val, parent, timestep, num_of_conflicts, simp_g_val, conti_len, continue_move) {}
		// location(location), g_val(g_val), h_val(h_val), parent(parent), timestep(timestep), num_of_conflicts(num_of_conflicts), simp_g_val(simp_g_val), conti_len(conti_len),
		// continue_move(continue_move) {}

	

	~AStarNode() {}

	// The following is used by for generating the hash value of a nodes
	struct NodeHasher
	{
		size_t operator()(const AStarNode* n) const
		{
			size_t loc_hash = std::hash<int>()(n->location);
			size_t timestep_hash = std::hash<int>()(n->timestep);
			return (loc_hash ^ (timestep_hash << 1));
		}
	};

	// The following is used for checking whether two nodes are equal
	// we say that two nodes, s1 and s2, are equal if
	// both are non-NULL and agree on the id and timestep
	struct eqnode
	{
		bool operator()(const AStarNode* s1, const AStarNode* s2) const
		{
			return (s1 == s2) || (s1 && s2 &&
                        s1->location == s2->location &&
                        s1->timestep == s2->timestep &&
						s1->wait_at_goal == s2->wait_at_goal &&
						s1->is_goal == s2->is_goal);
		}
	};
};


class SpaceTimeAStar: public SingleAgentSolver
{
public:
    // find path by time-space A* search
    // Returns a shortest path that does not collide with paths in the path table
    //Path findOptimalPath(const PathTable& path_table);
    //Path findOptimalPath(const ConstraintTable& constraint_table, const PathTableWC& path_table);
	// find path by time-space A* search
	// Returns a shortest path that satisfies the constraints of the give node  while
	// minimizing the number of internal conflicts (that is conflicts with known_paths for other agents found so far).
	// lowerbound is an underestimation of the length of the path in order to speed up the search.
	Path findOptimalPath(const HLNode& node, const ConstraintTable& initial_constraints,
						const vector<Path*>& paths, int agent, int lower_bound);

    // find path by time-space A* search
    // Returns a path that satisfies the constraint_table while
    // minimizing the number of conflicts with constraint_table, breaking ties by the path length.
    Path findPath(const ConstraintTable& constraint_table);
    Path findPathMinCost(const ConstraintTable& constraint_table, vector<int>& loc_earlistT, int start_timestep=0, int min_carry=0);
    Path findPathMaxCarry(const ConstraintTable& constraint_table, vector<int>& loc_earlistT, int start_timestep=0, int min_carry=0, int max_cost=0, int max_cost_simp=0);

	pair<Path, int> findSuboptimalPath(const HLNode& node, const ConstraintTable& initial_constraints,
		const vector<Path*>& paths, int agent, int lowerbound, double w);  // return the path and the lowerbound


    int getTravelTime(int start, int end, const ConstraintTable& constraint_table, int upper_bound);

	string getName() const { return "AStar"; }

	SpaceTimeAStar(const Instance& instance, int agent):
		SingleAgentSolver(instance, agent) {}

	SpaceTimeAStar(vector<vector<bool>>& map, pair<int,int> start_xy, pair<int,int> goal_xy, int pickup_offset): 
		SingleAgentSolver(map, start_xy, goal_xy, pickup_offset){
			// add safe locations 
			this->num_of_rows = map.size();
			this->num_of_cols = map[0].size();
			this->map_size = num_of_rows*num_of_cols;
		}


private:
	inline int linearizeCoordinate(int row, int col) const { return (this->num_of_cols * row + col); }
	// define typedefs and handles for heap
	typedef pairing_heap< AStarNode*, compare<AStarNode::compare_node> > heap_open_t;
	typedef pairing_heap< AStarNode*, compare<AStarNode::secondary_compare_node> > heap_focal_t;
	typedef pairing_heap< AStarNode*, compare<AStarNode::secondary_compare_node_contiLen> > heap_focal_t_contiLen;
	heap_open_t open_list;
	heap_focal_t focal_list;
	heap_focal_t_contiLen focal_list_contiLen;
	int num_of_cols;
	int num_of_rows;
	int map_size;
	int pickup_offset;
	bool continue_move = true;
	int conti_len = -1;
	int simp_g_val = 0; // the g value of the simplified trajectory

	// define typedef for hash_map
	typedef unordered_set<AStarNode*, AStarNode::NodeHasher, AStarNode::eqnode> hashtable_t;
	hashtable_t allNodes_table;

	// Updates the path datamember
	void updatePath(const LLNode* goal, vector<PathEntry> &path);
	void updateFocalList();
	inline AStarNode* popNode();
	inline void pushNode(AStarNode* node);
	void releaseNodes();

};
