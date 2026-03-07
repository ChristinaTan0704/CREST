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
	AStarNode(int location, int g_val, int h_val, LLNode* parent, int timestep, int num_of_conflicts, int simp_g_val, int conti_len, int fut_conti_len, bool continue_move):
		LLNode(location, g_val, h_val, parent, timestep, num_of_conflicts, simp_g_val, conti_len, fut_conti_len, continue_move) {}


	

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
						s1->is_goal == s2->is_goal &&
						s1->continue_move == s2->continue_move &&
						s1->simp_g_val == s2->simp_g_val &&
						s1->conti_len == s2->conti_len &&
						s1->fut_conti_len == s2->fut_conti_len
					);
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
	vector<bool> my_map;
	int map_size;
	Path findOptimalPath(const HLNode& node, const ConstraintTable& initial_constraints,
						const vector<Path*>& paths, int agent, int lower_bound);

    // find path by time-space A* search
    // Returns a path that satisfies the constraint_table while
    // minimizing the number of conflicts with constraint_table, breaking ties by the path length.
    Path findPath(const ConstraintTable& constraint_table);
    Path findPathMinCost(const ConstraintTable& constraint_table, vector<int>& loc_earliestT, int start_timestep=0, int min_carry=0, int max_cost=0, int max_cost_simp=0);
    Path findPathMaxCarry(const ConstraintTable& constraint_table, vector<int>& loc_earliestT, int start_timestep=0, int min_carry=0, int max_cost=0, int max_cost_simp=0);

	pair<Path, int> findSuboptimalPath(const HLNode& node, const ConstraintTable& initial_constraints,
		const vector<Path*>& paths, int agent, int lowerbound, double w);  // return the path and the lowerbound


    int getTravelTime(int start, int end, const ConstraintTable& constraint_table, int upper_bound);

	string getName() const { return "AStar"; }

	SpaceTimeAStar(const Instance& instance, int agent):
		SingleAgentSolver(instance, agent) {}
	SpaceTimeAStar(vector<vector<bool>>& map, pair<int,int> start_xy, pair<int,int> goal_xy, int pickup_offset):
	SingleAgentSolver(map, start_xy, goal_xy, pickup_offset){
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
			compute_heuristicsAstar();
	}


private:
	// define typedefs and handles for heap
	typedef pairing_heap< AStarNode*, compare<AStarNode::compare_node> > heap_open_t;
	typedef pairing_heap< AStarNode*, compare<AStarNode::secondary_compare_node> > heap_focal_t;
	typedef pairing_heap< AStarNode*, compare<AStarNode::secondary_compare_node_contiLen> > heap_focal_t_contiLen;
	heap_open_t open_list;
	heap_focal_t focal_list;
	heap_focal_t_contiLen focal_list_contiLen;
	
	int pickup_offset;
	bool continue_move = true;
	int conti_len = -1;
	int simp_g_val = 0; // the g value of the simplified trajectory
	int fut_conti_len = 0; // the future carrying length

	// define typedef for hash_map
	typedef unordered_set<AStarNode*, AStarNode::NodeHasher, AStarNode::eqnode> hashtable_t;
	hashtable_t allNodes_table;

	// Updates the path datamember
	void updatePath(const LLNode* goal, vector<PathEntry> &path);
	void updateFocalList();
	inline AStarNode* popNode();
	inline void pushNode(AStarNode* node);
	void releaseNodes();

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


	inline int linearizeCoordinate(int row, int col) const { return ( num_of_cols * row + col); }
	inline int getRowCoordinate(int id) const { return id / num_of_cols; }
    inline int getColCoordinate(int id) const { return id % num_of_cols; }

	inline int getManhattanDistanceXY(pair<int,int> loc1, pair<int,int> loc2) const
    {
        return abs(loc1.first - loc2.first) + abs(loc1.second - loc2.second);
    }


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

	void compute_heuristicsAstar()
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


};
