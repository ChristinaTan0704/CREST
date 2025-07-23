#pragma once

#include<string>
#include<vector>
#include<cstdio>
#include<queue>
#include<iostream>
#include<set>
#include<stack>
#include<chrono>
#include<random>
#include"CBSHelper.h"
#include "directGraph.h"


#include <vector>
#include <unordered_map>
#include <algorithm>
#include "TPG.h"


struct pair_hash_map {
    size_t operator()(const std::pair<int, int>& p) const {
        return std::hash<int>()(p.first) ^ (std::hash<int>()(p.second) << 1);
    }
};


struct AgentTime {
    int agentId;
    int time;
    bool movable;
    int fail_count = 0; // (1) added fail_count

    // For easy comparison in debug
    bool operator==(const AgentTime& other) const {
        return agentId == other.agentId &&
               time == other.time &&
               movable == other.movable &&
               fail_count == other.fail_count;
    }
};

struct CompareAgentTime {
    bool operator()(const AgentTime& a, const AgentTime& b) {
        if (a.movable != b.movable) {
            return !a.movable; // Movable items have higher priority
        }
        return a.time > b.time; // Lower time has higher priority
    }
};

class UpdatableAgentHeap {

private:
    std::vector<AgentTime> heap;
    std::unordered_map<int, size_t> agentToIndex;
    CompareAgentTime comparator;
    const int fail_threshold = 3;  // (2) example threshold, change as needed

    void heapifyUp(size_t index) {
        while (index > 0) {
            size_t parent = (index - 1) / 2;
            if (!comparator(heap[parent], heap[index])) {
                break;
            }
            std::swap(heap[parent], heap[index]);
            agentToIndex[heap[parent].agentId] = parent;
            agentToIndex[heap[index].agentId] = index;
            index = parent;
        }
    }

    void heapifyDown(size_t index) {
        size_t left, right, largest;
        while (true) {
            left = 2 * index + 1;
            right = 2 * index + 2;
            largest = index;

            if (left < heap.size() && comparator(heap[largest], heap[left])) {
                largest = left;
            }
            if (right < heap.size() && comparator(heap[largest], heap[right])) {
                largest = right;
            }
            if (largest == index) {
                break;
            }

            std::swap(heap[index], heap[largest]);
            agentToIndex[heap[index].agentId] = index;
            agentToIndex[heap[largest].agentId] = largest;
            index = largest;
        }
    }

public:
    UpdatableAgentHeap(int threshold) : fail_threshold(threshold) {}
    void print_heap() {
        std::cout << "Heap contents: ";
        for (const auto& agent : heap) {
            std::cout << "[Agent ID: " << agent.agentId
                      << ", Time: " << agent.time
                      << ", Movable: " << agent.movable
                      << ", Fail Count: " << agent.fail_count << "] ";
        }
        std::cout << std::endl;
    }

    void makeAllMovable(set<int> finished_agents) {
        for (auto& agent : heap) {
            if (finished_agents.find(agent.agentId) == finished_agents.end() && agent.fail_count < fail_threshold) {
                agent.movable = true;
            }
        }

        for (size_t i = 0; i < heap.size(); ++i) {
            agentToIndex[heap[i].agentId] = i;
        }

        for (int i = static_cast<int>(heap.size() / 2) - 1; i >= 0; --i) {
            heapifyDown(i);
        }
    }

    bool empty() const {
        return heap.empty();
    }

    const AgentTime& top() const {
        return heap.front();
    }

    void push(const AgentTime& agent) {
        if (agentToIndex.count(agent.agentId)) {
            update(agent);
            return;
        }

        heap.push_back(agent);
        size_t index = heap.size() - 1;
        agentToIndex[agent.agentId] = index;
        heapifyUp(index);
    }

    void pop() {
        if (heap.empty()) return;

        agentToIndex.erase(heap.front().agentId);
        if (heap.size() > 1) {
            heap[0] = heap.back();
            agentToIndex[heap[0].agentId] = 0;
        }
        heap.pop_back();

        if (!heap.empty()) {
            heapifyDown(0);
        }
    }

    void update(const AgentTime& agent) {

        if (!agentToIndex.count(agent.agentId)) {
            push(agent);
            return;
        }

        size_t index = agentToIndex[agent.agentId];
        AgentTime old = heap[index];

        heap[index] = agent;

        if (comparator(old, agent)) {
            heapifyUp(index);
        } else if (comparator(agent, old)) {
            heapifyDown(index);
        }
    }

    bool contains(int agentId) const {
        return agentToIndex.count(agentId);
    }

    bool getAgentTime(int agentId, AgentTime& result) const {
        auto it = agentToIndex.find(agentId);
        if (it == agentToIndex.end()) {
            return false;
        }
        result = heap[it->second];
        return true;
    }

    bool remove(int agentId) {
        if (!agentToIndex.count(agentId)) return false;

        size_t index = agentToIndex[agentId];
        agentToIndex.erase(agentId);

        if (index == heap.size() - 1) {
            heap.pop_back();
        } else {
            heap[index] = heap.back();
            agentToIndex[heap[index].agentId] = index;
            heap.pop_back();
            heapifyDown(index);
        }

        return true;
    }
};


// struct AgentTime {
//     int agentId;
//     int time;
//     bool movable;
    
//     // For easy comparison in debug
//     bool operator==(const AgentTime& other) const {
//         return agentId == other.agentId && time == other.time && movable == other.movable;
//     }
// };

// struct CompareAgentTime {
//     bool operator()(const AgentTime& a, const AgentTime& b) {
//         if (a.movable != b.movable) {
//             return !a.movable; // Movable items have higher priority
//         }
//         return a.time > b.time; // Lower time has higher priority
//     }
// };

// class UpdatableAgentHeap {
// private:
//     std::vector<AgentTime> heap;
//     std::unordered_map<int, size_t> agentToIndex; // Maps agentId to heap index
//     CompareAgentTime comparator;


//     // Heap helper functions
//     void heapifyUp(size_t index) {
//         while (index > 0) {
//             size_t parent = (index - 1) / 2;
//             if (!comparator(heap[parent], heap[index])) {
//                 break;
//             }
//             std::swap(heap[parent], heap[index]);
//             agentToIndex[heap[parent].agentId] = parent;
//             agentToIndex[heap[index].agentId] = index;
//             index = parent;
//         }
//     }

//     void heapifyDown(size_t index) {
//         size_t left, right, largest;
//         while (true) {
//             left = 2 * index + 1;
//             right = 2 * index + 2;
//             largest = index;

//             if (left < heap.size() && comparator(heap[largest], heap[left])) {
//                 largest = left;
//             }
//             if (right < heap.size() && comparator(heap[largest], heap[right])) {
//                 largest = right;
//             }
//             if (largest == index) {
//                 break;
//             }

//             std::swap(heap[index], heap[largest]);
//             agentToIndex[heap[index].agentId] = index;
//             agentToIndex[heap[largest].agentId] = largest;
//             index = largest;
//         }
//     }

// public:
//     void print_heap(){
//         std::cout << "Heap contents: " ;
//         for (const auto& agent : heap) {
//             std::cout << "[Agent ID: " << agent.agentId << ", Time: " << agent.time << ", Movable: " << agent.movable <<  " ] ";
//         }
//         std::cout << std::endl;
//     }

//     void makeAllMovable(set<int> finished_agents) {
//         // Update all elements
//         for (auto& agent : heap) {
//             if (finished_agents.find(agent.agentId) == finished_agents.end()){
//                 agent.movable = true;
//             }
//         }

//         // Rebuild the heap to restore the heap property
//         // Re-map agent IDs to new indices
//         for (size_t i = 0; i < heap.size(); ++i) {
//             agentToIndex[heap[i].agentId] = i;
//         }

//         // Heapify all elements (Floyd's algorithm)
//         for (int i = static_cast<int>(heap.size() / 2) - 1; i >= 0; --i) {
//             heapifyDown(i);
//         }
//     }
//     // Check if heap is empty
//     bool empty() const {
//         return heap.empty();
//     }

//     // Get the top element
//     const AgentTime& top() const {
//         return heap.front();
//     }

//     // Push a new element into the heap
//     void push(const AgentTime& agent) {
//         if (agentToIndex.count(agent.agentId)) {
//             // Agent already exists, use update instead
//             update(agent);
//             return;
//         }
        
//         heap.push_back(agent);
//         size_t index = heap.size() - 1;
//         agentToIndex[agent.agentId] = index;
//         heapifyUp(index);
//     }

//     // Remove the top element
//     void pop() {
//         if (heap.empty()) return;
        
//         agentToIndex.erase(heap.front().agentId);
//         if (heap.size() > 1) {
//             heap[0] = heap.back();
//             agentToIndex[heap[0].agentId] = 0;
//         }
//         heap.pop_back();
        
//         if (!heap.empty()) {
//             heapifyDown(0);
//         }
//     }

//     // Update an existing element
//     void update(const AgentTime& agent) {
//         if (!agentToIndex.count(agent.agentId)) {
//             push(agent);
//             return;
//         }
        
//         size_t index = agentToIndex[agent.agentId];
//         AgentTime old = heap[index];
//         heap[index] = agent;
        
//         if (comparator(old, agent)) {
//             // New value has higher priority (should move up)
//             heapifyUp(index);
//         } else if (comparator(agent, old)) {
//             // New value has lower priority (should move down)
//             heapifyDown(index);
//         }
//         // Else priority is same, no need to move
//     }

//     // Check if an agent exists in the heap
//     bool contains(int agentId) const {
//         return agentToIndex.count(agentId);
//     }

//     // Get the current agent time (if exists)
//     bool getAgentTime(int agentId, AgentTime& result) const {
//         auto it = agentToIndex.find(agentId);
//         if (it == agentToIndex.end()) {
//             return false;
//         }
//         result = heap[it->second];
//         return true;
//     }

//     // Remove a specific agent
//     bool remove(int agentId) {
//         if (!agentToIndex.count(agentId)) {
//             return false;
//         }
        
//         size_t index = agentToIndex[agentId];
//         agentToIndex.erase(agentId);
        
//         if (index == heap.size() - 1) {
//             heap.pop_back();
//         } else {
//             heap[index] = heap.back();
//             agentToIndex[heap[index].agentId] = index;
//             heap.pop_back();
//             heapifyDown(index);
//         }
        
//         return true;
//     }
// };



class Matcher {
public:
    Matcher(const vector<vector<int>>& dis) {
		nx = dis.size(); // number of agents
		ny = dis[0].size(); // number of tasks
		w = vector<vector<int>>(nx, vector<int>(ny));
		for (int i = 0; i < nx; ++i) {
			//reverse to count minimum dis match(-inf for no link) with best match
			for (int j = 0; j < ny; ++j) {
				w[i][j] = (dis[i][j] == -1) ? -inf : -dis[i][j];
			}
		}
	}
    void BestMatch(vector<int>& result) {
			KMBestMatch(result);
		}
    void KMBestMatch(vector<int>& result);
private:
    bool KMDFS(int x);
    

    vector<vector<int>> w;
    vector<int> link, lx, ly, slack;
    vector<bool> vitx, vity;
    int nx, ny;
    const int nolink = 1;
    const int inf = 1e9;
};

class Grapher {
public:
    Grapher(vector<vector<int>>& _e) {
		e = _e;
		n = e.size();
	}
    void SCC(vector<int>& _clr, vector<vector<int>>& _newG);
    void CC(vector<int>& _clr, vector<vector<int>>& _cs);
private:
    void tarjan(int u);
    int fin(int x);
    void uni(int x, int y);

    vector<vector<int>> e;
    int n;

    vector<int> dfn;
    vector<int> low;
    vector<int> vis;
    vector<int> clr;
    vector<int> p;
    std::stack<int> st;
    int dfsNum, clrNum;
};

class AgentAssigner {
public:
    // AgentAssigner(std::string _m, std::string _a, int _k, bool _bal, bool _skp, int _fut, bool _usepp, bool _priorpp, 
    //     bool _nocycle, bool _mlapp, CBSHelper& _c, std::mt19937 _g);
    AgentAssigner(std::string _m, std::string _a, int _k, bool _bal, bool _skp, int _fut, bool _usepp, bool _priorpp, 
        bool _nocycle, bool _mlapp, CBSHelper& _c, std::mt19937 _g, bool initR, bool logAll);
    
    ~AgentAssigner(){};
    
    bool ori_Run();
    bool Run();
    
    void planAndMove(vector<int> mainTaskForAgent);
    vector<bool> agentIdle; // only used for option 2
    int fail();
    
    int estAgentNumNeed(vector<vector<pair<int,int>>>& cyclesLoc);
    void outputData();
    int maxCycleMainTrack();
    void printResult();
    void dfsCycle(int now, vector<int>& e, vector<int>& cycleStart, vector<bool>& nonCycle);
    vector<vector<int>> checkNonCycle(vector<int>& e, vector<int>& runs, vector<int>& suspends);
    vector<int> checkMinCC(vector<vector<int>>& e);
    bool checkPath();
    void estimateFinishTime(vector<int>& res, const vector<int>& mainTaskForAgent);
    void cntDisFull(vector<vector<int>>& dis, const int longestTime, const vector<int>& mainTaskForAgent,
        const vector<vector<unordered_set<int>>>& constraintMap, const vector<int>& estFinTime);
    void cntDisWOT(vector<vector<int>>& dis, const int longestTime, const vector<int>& mainTaskForAgent, const vector<int>& estFinTime);
    struct Node {
		Node(int _x, int _y, int _t, int _f) :x(_x), y(_y), t(_t), f(_f) {}
		int x, y, t;
		int f;
		friend bool operator < (Node l, Node r) {
			return l.f > r.f;
		}
	};
    int simpleH(int px, int py, int qx, int qy);
    void cntDisFullAStar(vector<vector<int>>& dis, const int longestTime, const vector<int>& mainTaskForAgent,
        const vector<vector<unordered_set<int>>>& constraintMap, const vector<int>& estFinTime);
    void cntDisSimpleH(vector<vector<int>>& dis, const vector<int>& mainTaskForAgent, const vector<int>& estFinTime);
    void cntDisMatch(string matchType, vector<vector<int>>& dis, const int longestTime, const vector<int>& mainTaskForAgent, 
        const vector<vector<unordered_set<int>>>& constraintMap, const vector<int>& estFinTime, vector<int>& match, vector<int>& priority);
    void updateDisWithSimuWait(vector<vector<int>>& dis);
    void roundBasedMatch(vector<vector<int>>& dis, vector<int>& match, const vector<int>& mainTaskForAgent,
        const vector<int>& estFinTime, vector<int>& priority);


	// get current loc of a task
	pair<int, int>getTaskLoc(int taskId) {
		return taskTrajInfo[taskId][taskLoc[taskId]].loc;
	}

	// get nxt loc of a task, (-1,taskLoc[taskId]) if no next
	pair<int, int>getTaskNxtLoc(int taskId) {
		if (taskTrajInfo[taskId].size() <= taskLoc[taskId] + 1) {
			return make_pair(-1, taskLoc[taskId]);
		}
		return taskTrajInfo[taskId][taskLoc[taskId] + 1].loc;
	}
    void incTaskLoc(int taskId);
    bool isTaskRunning(int taskId);
    bool isTaskFinished(int taskId);
    int numTaskFinished();
    int numTaskRunning();
    // get current loc of an agent
	pair<int, int>getAgentLoc(int agentId) {
        return std::get<0>(resultTrack[agentId].back());
	}

    bool taskHasDep(int taskId);
    bool curTaskHasDep(int taskId, const vector<int>& curTaskLoc);
    int taskOnlyDirectDep(int taskId);
    int curTaskOnlyDirectDep(int taskId, const vector<int>& curTaskLoc);
    // bool runCBS(std::vector<std::vector<bool>> _map, std::vector<std::pair<std::pair<int, int>, std::pair<int, int>>> _agent,
    //     const vector<vector<pair<pair<XY, XY>, int>>>& constraints,
    //     vector<vector<pair<int, int>>>& solution, bool chain_conflict = false);
    // bool runCBS(std::vector<std::vector<bool>> _map, std::vector<std::pair<std::pair<int, int>, std::pair<int, int>>> _agent,
    //     const vector<vector<pair<pair<XY, XY>, int>>>& constraints,
    //     vector<vector<pair<int, int>>>& solution, vector<vector<pair<int, int>>>& futureTrack);
    // bool runCBS(std::vector<std::vector<bool>> _map, std::vector<std::pair<std::pair<int, int>, std::pair<int, int>>> _agent,
    //     const vector<vector<pair<pair<XY, XY>, int>>>& constraints,
    //     vector<vector<pair<int, int>>>& solution, vector<int>& priority);

    bool initR;
    bool logAll;
	
	bool runCBS(std::vector<std::vector<bool>>_map, std::vector<std::pair<std::pair<int,int>,std::pair<int,int>>> _agent,
		const vector<vector<pair<pair<XY, XY>, int>>>& constraints,
		vector<vector<pair<int,int>>>& solution, bool chain_conflict=false) {
		return cbs.GetCBSSolution(_map, _agent, _agent.size(), constraints, solution, chain_conflict);
	}

	bool runCBS(std::vector<std::vector<bool>>_map, std::vector<std::pair<std::pair<int, int>, std::pair<int, int>>> _agent,
		const vector<vector<pair<pair<XY, XY>, int>>>& constraints,
		vector<vector<pair<int, int>>>& solution, vector<vector<pair<int, int>>>& futureTrack) {
		return cbs.GetCBSSolution(_map, _agent, _agent.size(), constraints, solution, futureTrack, false);
	}

	bool runCBS(std::vector<std::vector<bool>>_map, std::vector<std::pair<std::pair<int, int>, std::pair<int, int>>> _agent,
		const vector<vector<pair<pair<XY, XY>, int>>>& constraints,
		vector<vector<pair<int, int>>>& solution, vector<int>& priority) {
		return cbs.GetCBSSolutionRound(_map, _agent, _agent.size(), constraints, solution, priority);
	}
    bool readMapFile(std::string& file, std::vector<std::vector<int>>& map);
    bool writeMapFile(std::string& file, std::vector<std::vector<bool>>& map);
    bool readTaskFile(std::string& file, std::vector<std::pair<std::pair<int, int>, std::pair<int, int>>>& task,
        std::vector<std::pair<int, int>>& agent);
    bool writeAgentFile(std::string& file, std::vector<std::pair<std::pair<int, int>, std::pair<int, int>>>& agent);
    void printInfo(std::vector<std::vector<bool>>& map,
        std::vector<std::pair<std::pair<int, int>, std::pair<int, int>>>& task,
        std::vector<std::pair<int, int>>& agent);

    CBSHelper cbs;
    std::string rawMapFile, rawAgentFile;
    int agentNum;
    int taskNum;
    int rowNum, colNum;
    char buff[255];

    std::vector<std::vector<int>> rawMap;
    std::vector<std::pair<std::pair<int, int>, std::pair<int, int>>> rawTask;
    std::vector<std::vector<bool>> lowMap;
    
    vector<vector<PointInfo>> taskTrajInfo;
    vector<pair<int, int>> agent;
    vector<int> taskLoc;
    vector<int> agentForTask;
    vector<pair<int, int>> reservedLoc;
    vector<XY> parkLoc;
    bool SwitchableMain(int taskID, int taskStep); // switch taskID AT taskStep
    bool BasicSwitchable(DirectedGraph copiedGraph, int taskID, int taskStep); // switch taskID AT taskStep
    bool AdvSwitchable(DirectedGraph & copiedGraph, int fromTask, int fromTaslStep, int taskID, int taskStep, int depth, vector<pair<pair<int, int>, pair<int, int>>> & updated_task_step, std::unordered_set<std::pair<int, int>, pair_hash_map> & created_edges); // switch taskID AT taskStep
    bool SwitchableBreakCycles(DirectedGraph & graph, int fromTask, int fromTaslStep, int taskID, int taskStep, int depth, vector<pair<pair<int, int>, pair<int, int>>> & updated_task_step, int & trail); // switch taskID AT taskStep
    bool SwitchVertex(DirectedGraph & copiedGraph, vector<int> & cycle,  int taskID, int taskStep, vector<pair<int,int>> & added_fromTo_edge, vector<pair<int,int>> & removed_fromTo_edge );
    bool SwitchEdge(DirectedGraph & copiedGraph, vector<int> & cycle,  int ori_from_TaskID, int ori_from_TaskStep, int ori_to_TaskID, int ori_to_TaskStep, vector<pair<int,int>> & added_fromTo_edge, vector<pair<int,int>> & removed_fromTo_edge );
    bool SwitchVertexCycles(DirectedGraph & copiedGraph, vector<vector<int>> & cycles,  int taskID, int taskStep, vector<pair<pair<int, int>, pair<int, int>>> & updated_task_step);
    bool SwitchEdgeCycles(DirectedGraph & copiedGraph, vector<vector<int>> &cycles,  int ori_from_TaskID, int ori_from_TaskStep, int ori_to_TaskID, int ori_to_TaskStep, vector<pair<pair<int, int>, pair<int, int>>> & updated_task_step);
    int switch_depth_threshold = 2;
    int switch_edge_threshold = 30;
    int trail_threshold = 50;
    int pickup_offset = 1;
    int release_offset = 1;

    // vector<vector<pair<XY, int>>> resultTrack;
    vector<vector<tuple<XY, int, int, int>>> resultTrack;


    std::chrono::duration<double> initTimef, initTime, runTime, aTime, bTime, cTime, dTime, eTime, fTime, gTime, hTime, tt0, tt1;
    int sumResult, sumPath, timeReplan, timeRes, sumRes, sumIdle, sumConf, minANum, replanNum;

    int failType = 0;
    std::mt19937 g;

    
    vector<pair<int, int>> continueAgentTask;
    vector<int> taskStopStep;
    bool balancedMatch = true;
    bool skipConflict = false;
    bool randomStart = true;
    bool nextMatch = false;
    int futureSteps = 4;
    bool greedyMatch = false;
    bool quickerDis = false;
    bool priorPP;
    bool usePP;
    bool nocycle;
    bool MLAPP;
    bool cbsFuturePath = false;
    bool skipWait = true;
    bool roundedMatch = true;
    bool effiMatch = false;
    bool timeAsDis = false;

    bool printSome = false;
    int printStep = 0;
    bool printAll = true;
    bool needPrintResult = false;

    std::unordered_map<std::tuple<int, int>, int, tuple_hash> taskStep2id;
    std::unordered_map<int, std::tuple<int, int>> id2taskStep;
    DirectedGraph curr_graph;
    
    bool COMPLETE = true;
    bool CONTINUE = false;
    int OPTION;
    bool TRAJ_SIMPLIFY = true;
    int SWITCH = 2;
    bool switch_simp_graph = true;
    int PRIORITY = 0;
    bool ADV_EST = false ; 
    bool REPLAN_ALL = true;  // replan for all agents that's not carring shelves 
    bool print_debug = false;
    bool debug_exit = false; // TODO remove later on

    int sys_time = 0;
    int edge_constraint = 0;

    int pickup_count = 0;
    int pre_dep_num = 0;

    // shelf assignement
    set<int> avail_agents;
    set<int> avail_tasks;
    set<int> idle_agents;
    vector<int> agent_avail_time;
    vector<int> task_avail_time;
    vector<int> agent_assignTask;
    std::unordered_map<int, int> task_carryAgent;
    std::unordered_map<pair<int, int>, int, pair_hash_map> trajStep_Sat;
    vector<vector<XY>> agent_prePaths; // store the previous planned agent paths to save time for re-plan 
    vector<vector<XY>> agent_Paths; // store the agent paths starting from current timestep 
    vector<vector<int>> agentCarryingStep; // store the shelf carrying step of each agent
    vector<int> agentPickupLen; // store the path length of the pickup path
    vector<int> agentCarryLen; // store the path length of the carrying path
    vector<int> agentDummyLen; // store the path length of the dummy path
    int one_robust_offset = 1; // (1) is not 1-robust (2) is 1-robust
    int switch_count = -1; // count the number of switches
    int switch_succ_count = -1; // count the number of successful switches
    int traj_one_robust = 0; // (0) is not 1-robust (1) is 1-robust
    std::map<std::string, double> debug_time;

    int getSatTime(int currTaskID);
    vector<int> GreedyAssign(vector<vector<int>> dis);
    vector<int> GreedyAssignRoundBase(vector<vector<int>> dis);
    vector<int> HungarianRoundBase(vector<vector<int>> dis);
    vector<int> GetPriority();
    void TaskAssignment();
    void PlanPaths();
    int MoveAgents();
    int MoveAgentsByStep(int move_timestep);
    bool SingleAgentPlanPath(int agentID, int taskID);
    bool SingleAgentPlanPathAdv(int agentID, int taskID);
    void printTraj();
    void printTrajTillPark();
    int getFinishTime(int taskID, vector<int> & curTaskLoc);
    std::pair<int, int> getFinishTimeAdv(int agentID, int taskID);
    int getTaskLocAvailTime(int taskID, int step);
    int getTaskLocDepSatTime(int taskID, int step);
    vector<bool> agentRelease;
    vector<pair<pair<XY, XY>, int>> build_constraint_table(int agent_start_time, int agentID);
    bool AgentContinueCarrying(int agentID, int taskID);
    vector<int> taskPlannedStep;
    int getDepSatTime(int dep_taskID, int sameLoc_dep_step);
    bool preSwitchCheck(int ori_from_TaskID, int ori_from_TaskStep, int ori_to_TaskID, int ori_to_TaskStep);
    void updateNodeDep(int ori_to_TaskID, int ori_to_TaskStep);
    void updateEdgeDep(int ori_from_TaskID, int ori_from_TaskStep, int ori_to_TaskID, int ori_to_TaskStep);
    bool trajReplan(int agentID, TPG & TPG);
    void trajReplanMain();
    int getType2DepNum(); // get the num of type 2 dependencies
    int traj_replan_window = 1; // replan for traj_replan_window steps 
    int getTrajStep(vector<pair<int,int>> & traj, int start_step);
    vector<pair<int,int>> getSimpTraj(vector<pair<int,int>> & traj);
    int seed = 1;
    int TRAJ_PLAN_OPTION = 2; // 0 - no replan; 1 - replan single agent; 2 - replan a group of agents; 
    bool trajReplanSingle(int agentID, set<int> & finished_shelves, vector<vector<bool>> mapf_map, vector<vector<pair<int, int>>> & mapf_solution, TPG & TPG);
    bool trajReplanGroup(int agentID, set<int> & finished_shelves, vector<vector<bool>> & mapf_map, vector<vector<pair<int, int>>> & mapf_solution, TPG & TPG);
    bool rebuild_TPG;
    // just for debug
    int TPG_build_count = 0;
    int TPG_update_count = 0;
    int TPG_call_time = 0;
    int heap_threshold = 3;
    double swtich_replan_start = 0; // 0.9
    std::chrono::time_point<std::chrono::system_clock> program_start_time;    
    double agent_path_finding_time;
    double init_sol_time;
    double init_time;

    set<int> finished_shelves;
    std::vector<std::vector<bool>> lowMap_with_shelves; // lowMap with finished shelves as obstacles

};