#pragma once
#include "Instance.h"
#include "ConstraintTable.h"

class LLNode // low-level node
{
public:
	int location = 0;
	int g_val = 0;
	int h_val = 0;
	LLNode* parent = nullptr;
	int timestep = 0;
	int num_of_conflicts = 0;
	bool in_openlist = false;
	bool wait_at_goal = false; // the action is to wait at the goal vertex or not. This is used for >lenghth constraints
    bool is_goal = false;
	int traj_step = -1;
	bool continue_move = true;
	int simp_g_val = 0; // the g value of the simplified trajectory
	int conti_len = -1;
	int fut_conti_len = 0; // estimate future continue carrying length
	int label = -1;
	int conflict_step = 0; // the number of soft conflicts that this node has, i.e., the number of soft constraints that this node violates
	// the following is used to comapre nodes in the OPEN list
	struct compare_node
	{
		// returns true if n1 > n2 (note -- this gives us *min*-heap).
		bool operator()(const LLNode* n1, const LLNode* n2) const
		{
            if (n1->g_val + n1->h_val == n2->g_val + n2->h_val)
            {
                if (n1->h_val == n2->h_val)
                {
                    return rand() % 2 == 0;   // break ties randomly
                }
                return n1->h_val >= n2->h_val;  // break ties towards smaller h_vals (closer to goal location)
            }
			return n1->g_val + n1->h_val >= n2->g_val + n2->h_val;
		}
	};  // used by OPEN (heap) to compare nodes (top of the heap has min f-val, and then highest g-val)

		// the following is used to compare nodes in the FOCAL list
	struct secondary_compare_node
	{
		bool operator()(const LLNode* n1, const LLNode* n2) const // returns true if n1 > n2
		{
			
			if (n1->label == n2->label){
				if (n1->num_of_conflicts == n2->num_of_conflicts)
				{
					if (n1->g_val + n1->h_val == n2->g_val + n2->h_val)
					{
						if (n1->h_val == n2->h_val)
						{
							if (n1->simp_g_val == n2->simp_g_val){
								if (n1->conti_len + n1->fut_conti_len == n2->conti_len + n2-> fut_conti_len)
								{
									if (n1->conti_len == n2->conti_len){
										if (n1->conflict_step == n2->conflict_step)
										{
											return rand() % 2 == 0;   // break ties randomly
										}
										return n1->conflict_step <= n2->conflict_step;  // break ties towards larger conflict_step (occupied the trajectory location later on)
									}
									else{
										return n1->conti_len < n2->conti_len;  // break ties towards larger conti_len
									}
								}
								else{
									return n1->conti_len + n1->fut_conti_len < n2->conti_len + n2->fut_conti_len;  // break ties towards larger conti_len
								}
							}
							else{
								return n1->simp_g_val < n2->simp_g_val;  // break ties towards larger simp_g_val
							}
						}
						return n1->h_val >= n2->h_val;  // break ties towards smaller h_vals (closer to goal location)
					}
					return n1->g_val+n1->h_val >= n2->g_val+n2->h_val;  // break ties towards smaller f_vals (prefer shorter solutions)
				}
				return n1->num_of_conflicts >= n2->num_of_conflicts;  // n1 > n2 if it has more conflicts
			}
			return n1->label <= n2->label; // n1 > n2 if it has a larger label (i.e., higher priority)
			
		}
	};  // used by FOCAL (heap) to compare nodes (top of the heap has min number-of-conflicts)


		// the following is used to compare nodes in the FOCAL list
	struct secondary_compare_node_contiLen
	{
		bool operator()(const LLNode* n1, const LLNode* n2) const // returns true if n1 > n2
		{
			if (n1->conti_len + n1->fut_conti_len == n2->conti_len + n2->fut_conti_len)
			{
				if (n1->conti_len == n2->conti_len){
					
					if (n1->g_val + n1->h_val == n2->g_val + n2->h_val)
					{
						if (n1->h_val == n2->h_val)
						{
							if (n1->simp_g_val == n2->simp_g_val){
								return rand() % 2 == 0;   // break ties randomly
							}
							return n1->simp_g_val < n2->simp_g_val;  // break ties towards larger simp_g_val
						}
						return n1->h_val >= n2->h_val;  // break ties towards smaller h_vals (closer to goal location)
					}
					return n1->g_val+n1->h_val >= n2->g_val+n2->h_val;  // break ties towards smaller f_vals (prefer shorter solutions)
				}
				return n1->conti_len < n2->conti_len;  // break ties towards larger conti_len
			}
			else{
				return n1->conti_len + n1->fut_conti_len < n2->conti_len + n2->fut_conti_len;  // break ties towards larger conti_len
			}
		}
	};  // used by FOCAL (heap) to compare nodes (top of the heap has min number-of-conflicts)
	

	LLNode() {}
	LLNode(int location, int g_val, int h_val, LLNode* parent, int timestep, int num_of_conflicts) :
		location(location), g_val(g_val), h_val(h_val), parent(parent), timestep(timestep),
		num_of_conflicts(num_of_conflicts) {}
	LLNode(int location, int g_val, int h_val, LLNode* parent, int timestep, int label, int traj_step) :
		location(location), g_val(g_val), h_val(h_val), parent(parent), timestep(timestep), traj_step(traj_step),
		label(label) {}
	LLNode(int location, int g_val, int h_val, LLNode* parent, int timestep, int num_of_conflicts, int simp_g_val, int conti_len, int fut_conti_len, bool continue_move) :
		location(location), g_val(g_val), h_val(h_val), parent(parent), timestep(timestep), num_of_conflicts(num_of_conflicts), simp_g_val(simp_g_val), conti_len(conti_len), fut_conti_len(fut_conti_len),
		continue_move(continue_move) {}
	
	LLNode(const LLNode& other) { copy(other); }
    ~LLNode()= default;

	void copy(const LLNode& other)
	{
		location = other.location;
		g_val = other.g_val;
		h_val = other.h_val;
		parent = other.parent;
		timestep = other.timestep;
		num_of_conflicts = other.num_of_conflicts;
		wait_at_goal = other.wait_at_goal;
		is_goal = other.is_goal;
		traj_step = other.traj_step;
		label = other.label;
		conflict_step = other.conflict_step;
		continue_move = other.continue_move;
		simp_g_val = other.simp_g_val;
		fut_conti_len = other.fut_conti_len;
		conti_len = other.conti_len;
	}
    inline int getFVal() const { return g_val + h_val; }
};

std::ostream& operator<<(std::ostream& os, const LLNode& node);

class SingleAgentSolver
{
public:
    uint64_t accumulated_num_expanded = 0;
    uint64_t accumulated_num_generated = 0;
    uint64_t accumulated_num_reopened = 0;
    uint64_t num_runs = 0;

    int num_collisions = -1;
	double runtime_build_CT = 0; // runtimr of building constraint table
	double runtime_build_CAT = 0; // runtime of building conflict avoidance table

	int start_location;
	int goal_location;
	int pickup_offset;
	int num_of_cols;
	int num_of_rows;
	int simp_g_val = 0; // the g value of the simplified trajectory
	vector<int> my_heuristic;  // this is the precomputed heuristic for this agent
	int compute_heuristic(int from, int to) const  // compute admissible heuristic between two locations
	{
		return max(get_DH_heuristic(from, to), instance.getManhattanDistance(from, to));
	}
	const Instance instance;

    //virtual Path findOptimalPath(const PathTable& path_table) = 0;
    //virtual Path findOptimalPath(const ConstraintTable& constraint_table, const PathTableWC& path_table) = 0;
	virtual Path findOptimalPath(const HLNode& node, const ConstraintTable& initial_constraints,
		const vector<Path*>& paths, int agent, int lower_bound) = 0;
	virtual pair<Path, int> findSuboptimalPath(const HLNode& node, const ConstraintTable& initial_constraints,
		const vector<Path*>& paths, int agent, int lowerbound, double w) = 0;  // return the path and the lowerbound
    virtual Path findPath(const ConstraintTable& constraint_table) = 0;  // return the path
    void findMinimumSetofColldingTargets(vector<int>& goal_table,set<int>& A_target);
    virtual int getTravelTime(int start, int end, const ConstraintTable& constraint_table, int upper_bound) = 0;
	virtual string getName() const = 0;

	list<int> getNextLocations(int curr) const; // including itself and its neighbors
	list<int> getNeighbors(int curr) const { return instance.getNeighbors(curr); }
    uint64_t getNumExpanded() const { return num_expanded; }

	// int getStartLocation() const {return instance.start_locations[agent]; }
	// int getGoalLocation() const {return instance.goal_locations[agent]; }
	SingleAgentSolver(vector<vector<bool>>& map, pair<int,int> start_xy, pair<int,int> goal_xy, int pickup_offset){
		num_of_cols = map[0].size();
		num_of_rows = map.size();
		pickup_offset = pickup_offset;
		goal_location = linearizeCoordinate(goal_xy.first, goal_xy.second);
		start_location = linearizeCoordinate(start_xy.first, start_xy.second);
		// cout << "SIPP: start = " << start_location << " ( " << start_xy.first << "," << start_xy.second << ")"
		//      << ", goal = " << goal_location << " ( " << goal_xy.first << "," << goal_xy.second << ")" << " pickup_offset = " << pickup_offset << endl;
	}

	SingleAgentSolver(const Instance& instance, int agent) :
		instance(instance), //agent(agent), 
		start_location(instance.start_locations[agent]),
		goal_location(instance.goal_locations[agent])
	{
		compute_heuristics();
	}
	virtual ~SingleAgentSolver()= default;
    void reset()
    {
        if (num_generated > 0)
        {
            accumulated_num_expanded += num_expanded;
            accumulated_num_generated += num_generated;
            accumulated_num_reopened += num_reopened;
            num_runs++;
        }
        num_expanded = 0;
        num_generated = 0;
        num_reopened = 0;
    }
protected:
    uint64_t num_expanded = 0;
    uint64_t num_generated = 0;
    uint64_t num_reopened = 0;


	int min_f_val; // minimal f value in OPEN
	// int lower_bound; // Threshold for FOCAL
	double w = 1; // suboptimal bound
    inline int linearizeCoordinate(int row, int col) const { return (this->num_of_cols * row + col); }
	void compute_heuristics();
	int get_DH_heuristic(int from, int to) const { return abs(my_heuristic[from] - my_heuristic[to]); }
};

