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
#include "graph.h"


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
    bool Switchable(int taskID);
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
    vector<vector<pair<int, int>>> agentCurrPath; // agent current planned path agentCurrPath[agent_i][0] is the next loc that agent i will go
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

    std::map<std::tuple<int, int>, int> taskStep2id;
    std::map<int, std::tuple<int, int>> id2taskStep;
    DirectedGraph curr_graph;

    bool COMPLETE = true;
    bool CONTINUE = false;
    int OPTION;
    bool TRAJ_SIMPLIFY = true;
    int SWITCH = 1;
    int PRIORITY = 0;
    bool ADV_EST = false ; 
    bool REPLAN_ALL = true;  // replan for all agents that's not carring shelves 
    bool print_debug = false;
    int sys_time = 0;
    int edge_constraint = 0;

    // shelf assignement
    set<int> avail_agents;
    set<int> avail_tasks;
    set<int> idle_agents;
    vector<int> agent_avail_time;
    vector<int> task_avail_time;
    vector<int> agent_assignTask;
    std::map<pair<int, int>, int> trajStep_Sat;
    vector<vector<XY>> agent_prePaths; // store the previous planned agent paths to save time for re-plan 
    vector<vector<XY>> agent_Paths; // store the agent paths starting from current timestep 
    vector<int> agentPickupLen; // store the path length of the pickup path
    vector<int> agentCarryLen; // store the path length of the carrying path
    vector<int> agentDummyLen; // store the path length of the dummy path

    int getSatTime(int currTaskID);
    vector<int> GreedyAssign(vector<vector<int>> dis);
    vector<int> GetPriority();
    vector<int> TaskAssignment();
    void PlanPaths(vector<int> & agent_task_match);
    int MoveAgents();
    bool SingleAgentPlanPath(int agentID, int taskID, vector<XY> & pickupPath, vector<XY> & futureShelfTraj, vector<XY> & dummyPath);
    void printTraj();
    int getFinishTime(int taskID, vector<int> & curTaskLoc);
    int getFinishTimeAdv(int agentID, int taskID, vector<int> & curTaskLoc);
    int getTaskLocAvailTime(int taskID, int step);
    vector<bool> agentRelease;
    vector<pair<pair<XY, XY>, int>> build_constraint_table(int agent_start_time, int agentID);


};
