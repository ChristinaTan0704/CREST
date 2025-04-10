#pragma once

#include <string>
#include <vector>
#include <cstdio>
#include <queue>
#include <iostream>
#include <set>
#include <stack>
#include <chrono>
#include <random>
#include "CBSHelper.h"
#include "AgentAssigner.h"
#include <tuple>

int findLastIndex(const vector<std::tuple<XY, int, int, int>> &vec)
{
    for (int i = vec.size() - 1; i >= 0; --i)
    {
        if (std::get<3>(vec[i]) != -1)
        {
            return i;
        }
    }
    return -1; // Return -1 if no such index is found
}

void Matcher::GreedyMatch(vector<int> &result)
{
    vity = vector<bool>(ny, false);
    result = vector<int>(nx, -1);
    for (int i = 0; i < nx; ++i)
    {
        int cp = -1;
        for (int j = 0; j < ny; ++j)
        {
            if (!vity[j] && (cp == -1 || w[i][j] < w[i][cp]))
            {
                cp = j;
            }
        }
        result[i] = cp;
    }
}
bool Matcher::KMDFS(int x)
{
    vitx[x] = true;
    for (int y = 0; y < ny; y++)
    {
        if (vity[y])
            continue;
        int t = lx[x] + ly[y] - w[x][y];
        if (t == 0)
        {
            vity[y] = true;
            if (link[y] == -1 || KMDFS(link[y]))
            {
                link[y] = x;
                return true;
            }
        }
        else if (slack[y] > t)
            slack[y] = t;
    }
    return false;
}
// match with largest match point, using KM algorithm
void Matcher::KMBestMatch(vector<int> &result)
{
    // cout << "start match"<<endl;
    int i, j;
    link = vector<int>(ny, -1);
    lx = vector<int>(nx, 0);
    ly = vector<int>(ny, 0);
    for (i = 0; i < nx; i++) // get the best match task for each agent
        for (j = 0, lx[i] = -inf; j < ny; j++)
            if (w[i][j] > lx[i])
                lx[i] = w[i][j];

    for (int x = 0; x < nx; x++)
    {
        slack = vector<int>(ny, inf);
        while (1)
        {
            vitx = vector<bool>(nx, false);
            vity = vector<bool>(ny, false);
            if (KMDFS(x))
                break;
            int d = inf;
            for (i = 0; i < ny; i++)
                if (!vity[i] && d > slack[i])
                    d = slack[i];
            for (i = 0; i < nx; i++)
                if (vitx[i])
                    lx[i] -= d;
            for (i = 0; i < ny; i++)
                if (vity[i])
                    ly[i] += d;
                else
                    slack[i] -= d;
        }
    }
    result = vector<int>(nx, -1); // result for each agent
    for (i = 0; i < ny; i++)
        if (link[i] >= 0 && w[link[i]][i] > -inf)
            result[link[i]] = i;
    return;
}

void Grapher::SCC(vector<int> &_clr, vector<vector<int>> &_newG)
{
    // init
    clr = vector<int>(n, 0);
    low = vector<int>(n, 0);
    dfn = vector<int>(n, 0);
    vis = vector<int>(n, 0);
    while (!st.empty())
        st.pop();
    dfsNum = 0;
    clrNum = 0;
    // call tarjan algorithm to cal scc
    for (int u = 0; u < n; ++u)
        if (clr[u] == 0)
        {
            tarjan(u);
        }
    _clr = clr;
    // build new graph
    vector<set<int>> newG(clrNum, set<int>());
    for (int u = 0; u < n; ++u)
    {
        for (auto v : e[u])
        {
            if (clr[u] != clr[v])
            {
                // cout << u << " to " << v << " transto " << clr[u] << " to " << clr[v] << endl;
                newG[clr[u]].insert(clr[v]);
            }
        }
    }
    _newG = vector<vector<int>>(clrNum, vector<int>());
    for (int u = 0; u < clrNum; ++u)
    {
        for (auto v : newG[u])
        {
            _newG[u].push_back(v);
        }
    }
    return;
}
void Grapher::CC(vector<int> &_clr, vector<vector<int>> &_cs)
{
    p = vector<int>(n);
    for (int i = 0; i < n; ++i)
    {
        p[i] = i;
    }
    for (int u = 0; u < n; ++u)
    {
        for (auto v : e[u])
        {
            uni(u, v);
        }
    }
    _cs = vector<vector<int>>(n, vector<int>(0));
    for (int i = 0; i < n; ++i)
    {
        _cs[fin(i)].push_back(i);
    }
    _clr = vector<int>(n, 0);
    clrNum = 0;
    for (int i = 0; i < n; ++i)
        if (_cs[i].size() > 0)
        {
            for (auto u : _cs[i])
            {
                _clr[u] = clrNum;
            }
            ++clrNum;
        }
}

void Grapher::tarjan(int u)
{
    dfn[u] = ++dfsNum;
    low[u] = dfsNum;
    vis[u] = true;
    st.push(u);
    for (auto v : e[u])
    {
        if (!dfn[v])
        {
            tarjan(v);
            low[u] = min(low[u], low[v]);
        }
        else if (vis[v])
        {
            low[u] = min(low[u], low[v]);
        }
    }
    if (dfn[u] == low[u])
    {
        vis[u] = false;
        clr[u] = clrNum;
        while (st.top() != u)
        {
            clr[st.top()] = clrNum;
            vis[st.top()] = false;
            st.pop();
        }
        clrNum++;
        st.pop();
    }
}
int Grapher::fin(int x)
{
    if (p[x] != x)
        p[x] = fin(p[x]);
    return p[x];
}
void Grapher::uni(int x, int y)
{
    x = fin(x);
    y = fin(y);
    p[x] = y;
}

AgentAssigner::AgentAssigner(std::string _m, std::string _a, int _k, bool _bal, bool _skp, int _fut, bool _usepp, bool _priorpp,
                             bool _nocycle, bool _mlapp, CBSHelper &_c, std::mt19937 _g, bool initR, bool logAll) : rawMapFile(_m), rawAgentFile(_a), agentNum(_k), cbs(_c), balancedMatch(_bal), skipConflict(_skp), futureSteps(_fut),
                                                                                                                    usePP(_usepp), priorPP(_priorpp), nocycle(_nocycle), MLAPP(_mlapp), g(_g)
{
    roundedMatch = balancedMatch;
    std::vector<std::vector<int>> map; // 0: empty;1: shelf; 2:obstacle
    std::vector<std::pair<std::pair<int, int>, std::pair<int, int>>> task;
    // read info and init
    bool flagMap = readMapFile(rawMapFile, map);
    bool flagTask = readTaskFile(rawAgentFile, task, agent);
    if (!flagMap || !flagTask)
    {
        if (!flagMap)
        {
            std::cerr << "invalid map" << std::endl;
            exit(1);
        }
        if (!flagTask)
        {
        std:
            cerr << "invalid task" << std::endl;
            exit(2);
        }
    }
    rowNum = map.size();
    colNum = map[0].size();
    rawMap = map;
    rawTask = task;

    // printInfo(map, task, agent);
    vector<vector<pair<int, int>>> rawSolution;
    vector<vector<pair<pair<XY, XY>, int>>> rawConstraints;
    lowMap = vector<vector<bool>>(rowNum, vector<bool>(colNum, false));
    for (int i = 0; i < rowNum; ++i)
    {
        for (int j = 0; j < colNum; ++j)
            if (rawMap[i][j] >= 2)
            {
                lowMap[i][j] = true;
            }
    }
    if (MLAPP)
    {
        // add safe locations
        for (auto oneAgent : agent)
        {
            lowMap[oneAgent.first][oneAgent.second] = true;
            parkLoc.insert(oneAgent);
        }
    }
    // add empty shelves
    set<pair<int, int>> task_loc;
    for (auto &oneTask : task)
    {
        task_loc.insert(oneTask.first);
    }
    for (int i = 0; i < rowNum; ++i)
    {
        for (int j = 0; j < colNum; ++j)
        {
            if (map[i][j] && !task_loc.count(make_pair(i, j)))
            {
                task.push_back(make_pair(make_pair(i, j), make_pair(i, j)));
            }
        }
    }
    // shuffle tasks to add randomness, then robustness
    if (randomStart)
    {
        std::shuffle(task.begin(), task.end(), g);
    }
    if (printAll)
        printInfo(lowMap, task, agent);
    // run for main track
    auto start = std::chrono::system_clock::now();
    bool rawSucc = runCBS(lowMap, task, rawConstraints, rawSolution, initR);
    if (!rawSucc)
    {
        cout << "raw task do not have valid solution" << endl;
        failType = 1;
        return;
    }

    if (MLAPP)
    { // recover map
        for (auto oneAgent : agent)
        {
            lowMap[oneAgent.first][oneAgent.second] = false;
        }
    }
    initTimef = std::chrono::system_clock::now() - start;

    // Start simulation
    sumPath = 0;
    vector<int> solutionIndex;
    int step = 0;
    if (printAll)
        for (auto path : rawSolution)
        {
            if (path.size() >= 2)
            {
                cout << step++ << " ";
                for (auto v : path)
                {
                    cout << v.first << ',' << v.second << "-->";
                }
                cout << endl;
            }
        }
    // set initial point of agents reserved
    reservedLoc = agent;
    taskTrajInfo.clear();
    taskTrajInfo.resize(rawSolution.size());
    vector<vector<vector<pair<int, int>>>> sameLoc(
        rowNum, vector<vector<pair<int, int>>>(
                    colNum, vector<pair<int, int>>(0))); // save when one agent pass a location(vetex) in this solution
    // save path
    taskIndex.clear();
    solutionIndex.clear();
    int vertexID = 0;
    taskLoc = vector<int>(rawSolution.size(), 0);

    std::map<tuple<int, int>, tuple<int, int>> oriTaskStep2simpTaskStep;
    vector<vector<pair<int, int>>> simp_rawSolution;
    vector<vector<PointInfo>> simp_taskTrajInfo;
    if (TRAJ_SIMPLIFY)
    {
        simp_rawSolution = rawSolution;
        // simplify rawSolution
        for (int j = 0; j < simp_rawSolution.size(); j++)
        {
            auto innerVec = simp_rawSolution[j];
            if (innerVec.empty())
                continue;

            std::vector<std::pair<int, int>> simplified;
            simplified.push_back(innerVec[0]);
            oriTaskStep2simpTaskStep[make_pair(j, 0)] = make_tuple(j, simplified.size() - 1);
            cout << " ori " << j << " " << 0 << " new " << j << " " << simplified.size() - 1 << endl;
            for (size_t i = 1; i < innerVec.size(); ++i)
            {
                // If current element is the same as the last one in simplified, skip
                if (innerVec[i] == simplified.back())
                {
                    oriTaskStep2simpTaskStep[make_pair(j, i)] = make_tuple(j, simplified.size() - 1);
                    cout << " ori " << j << " " << i << " new " << j << " " << simplified.size() - 1 << endl;
                    continue;
                }
                else
                {
                    simplified.push_back(innerVec[i]);
                    oriTaskStep2simpTaskStep[make_pair(j, i)] = make_tuple(j, simplified.size() - 1);
                    cout << " ori " << j << " " << i << " new " << j << " " << simplified.size() - 1 << endl;
                }
            }
            simp_rawSolution[j].clear();
            simp_rawSolution[j] = simplified;
        }
        simp_taskTrajInfo.resize(simp_rawSolution.size());
        for (int i = 0; i < simp_rawSolution.size(); ++i)
        {
            simp_taskTrajInfo[i].resize(simp_rawSolution[i].size());
            for (int j = 0; j < simp_rawSolution[i].size(); ++j)
            {
                simp_taskTrajInfo[i][j].loc = simp_rawSolution[i][j];
            }
        }
    }

    for (int i = 0; i < rawSolution.size(); ++i)
    {

        solutionIndex.push_back(i);
        sumPath += rawSolution[i].size();
        taskTrajInfo[i].resize(rawSolution[i].size());
        if (rawSolution[i].size() == 0)
        {
            int debug = 5;
        }

        if (task_loc.count(rawSolution[i][0]))
        {
            taskIndex.push_back(i);
        }
        else
        {
            taskIndex.push_back(-1);
        }
        for (int j = 0; j < rawSolution[i].size(); ++j)
        {
            taskStep2id[make_tuple(i, j)] = vertexID;
            id2taskStep[vertexID] = make_tuple(i, j);
            cout << "vertexID " << vertexID << " task " << i << " step " << j << " loc " << " [ " << rawSolution[i][j].first << ", " << rawSolution[i][j].second << " ] " << endl;
            vertexID += 1;
            taskTrajInfo[i][j].loc = rawSolution[i][j];
            int x = rawSolution[i][j].first;
            int y = rawSolution[i][j].second;
            sameLoc[x][y].push_back(make_pair(-j, i));
        }
    }

    taskNum = taskTrajInfo.size();
    sumConf = 0;
    // add dep
    for (int i = 0; i < rowNum; ++i)
    {
        for (int j = 0; j < colNum; ++j)
            if (sameLoc[i][j].size() > 1)
            {
                sumConf += sameLoc[i][j].size() - 1;
                sort(sameLoc[i][j].begin(), sameLoc[i][j].end());
                for (int l = 0; l < sameLoc[i][j].size() - 1; ++l)
                {
                    int pointLID = sameLoc[i][j][l].second;
                    int pointLTime = -sameLoc[i][j][l].first;
                    for (int r = l + 1; r < sameLoc[i][j].size(); ++r)
                    {
                        int pointRID = sameLoc[i][j][r].second;
                        int pointRTime = -sameLoc[i][j][r].first;
                        if (pointLID != pointRID)
                        {
                            taskTrajInfo[pointLID][pointLTime].deps.emplace_back(make_pair(pointRID, pointRTime));
                            if (TRAJ_SIMPLIFY)
                            {
                                auto simp_pointL = oriTaskStep2simpTaskStep[make_pair(pointLID, pointLTime)];
                                auto simp_pointR = oriTaskStep2simpTaskStep[make_pair(pointRID, pointRTime)];
                                simp_taskTrajInfo[get<0>(simp_pointL)][get<1>(simp_pointL)].deps.emplace_back(make_pair(get<0>(simp_pointR), get<1>(simp_pointR)));
                                cout << "ori dep " << pointLID << " at time " << pointLTime << " to " << pointRID << " at time " << pointRTime << endl;
                                cout << "new dep " << get<0>(simp_pointL) << " at time " << get<1>(simp_pointL) << " to " << get<0>(simp_pointR) << " at time " << get<1>(simp_pointR) << endl;
                                trajStep_Sat[make_pair(get<0>(simp_pointR), get<1>(simp_pointR))] = -1;
                            }
                            else
                            {
                                trajStep_Sat[make_pair(pointRID, pointRTime)] = -1;
                            }
                        }
                    }
                }
            }
    }

    if (TRAJ_SIMPLIFY)
    {
        taskTrajInfo.clear();
        taskTrajInfo.resize(simp_taskTrajInfo.size());
        for (int i = 0; i < taskTrajInfo.size(); ++i)
        {
            taskTrajInfo[i] = simp_taskTrajInfo[i];
        }
    }

    // add type 1 depdencny
    for (int i = 0; i < taskNum; ++i)
    {
        for (int j = 0; j < taskTrajInfo[i].size(); ++j)
        {
            if (j > 0)
            {
                int from_id = taskStep2id[make_tuple(i, j - 1)];
                int to_id = taskStep2id[make_tuple(i, j)];
                curr_graph.addEdge(from_id, to_id);
            }
        }
    }

    int dep_edge_num = 0;
    if (logAll)
    {
        for (int i = 0; i < taskNum; ++i)
        {
            for (int j = 0; j < taskTrajInfo[i].size(); ++j)
                if (taskTrajInfo[i][j].deps.size() > 0)
                {
                    for (auto dep : taskTrajInfo[i][j].deps)
                    {
                        cout << i << " at time " << j << " depends on " << dep.first << " at time" << dep.second << endl;
                        dep_edge_num += 1;
                        if (dep.second + 1 >= taskTrajInfo[dep.first].size())
                        {
                            cout << "Error dep " << i << " at time " << j << " depends on " << dep.first << " at time" << dep.second << " taskTrajInfo[dep.first].size() " << taskTrajInfo[dep.first].size() << endl;
                        }
                        int fromID = taskStep2id[make_tuple(dep.first, dep.second + 1)];
                        int toVertexID = taskStep2id[make_tuple(i, j)];
                        curr_graph.addEdge(fromID, toVertexID);
                    }
                }
        }
    }

    agentCurrPath = vector<vector<pair<int, int>>>(agentNum);
    taskStopStep.resize(taskNum, 0);

    if (curr_graph.hasCycle())
    {
        cout << "Initial graph has cycle" << endl;
        exit(1);
    }
    else
    {
        cout << "Good, initial graph has no cycle" << endl;
    }

    cout << "num of depedency edges " << dep_edge_num << endl;
    cout << "preplan done" << endl;
    initTime = std::chrono::system_clock::now() - start;
}

bool AgentAssigner::Run()
{
    int num_ll_node = 0;
    double a_star_runtime = 0;
    int a_star_time = 0;
    cout << "run start, agentnum " << agentNum << " taskNum " << taskNum << endl;
    // init
    auto start = std::chrono::system_clock::now();
    auto pStart = std::chrono::system_clock::now();
    auto pEnd = std::chrono::system_clock::now();
    aTime = bTime = cTime = dTime = eTime = fTime = gTime = hTime = pEnd - pStart;
    agentForTask = vector<int>(taskNum, -1);

    for (int i = 0; i < agentNum; ++i)
    {
        resultTrack.push_back(vector<std::tuple<XY, int, int, int>>(1, std::make_tuple(agent[i], -2, -1, -1)));
    }
    timeRes = 0;
    sumRes = 0;
    timeReplan = 0;
    sumIdle = 0;
    replanNum = 0;
    int time = 0;
    vector<vector<pair<int, int>>> idlePath_list;
    vector<int> agentID_idleID;
    int idleTime = 0;
    vector<int> mainTaskForAgent(agentNum, -1);
    vector<int> idleTaskForAgent(agentNum, -1);
    vector<int> reservedTaskForAgent(agentNum, -1);
    bool hasDeadLock = false;
    int priorAgent = -1;
    int priorGoal = -1;

    while (numTaskFinished() < taskNum)
    {
        pEnd = std::chrono::system_clock::now();
        hTime += pEnd - pStart;
        pStart = std::chrono::system_clock::now();
        ++time;
        cout << "time: " << time << "=========================" << numTaskFinished() << "/" << taskNum << endl;
        bool hasNewSwitch = false;
        continueAgentTask.clear();
        // check each task
        vector<int> curDep(taskNum, -1); // save the current direct dep of each task
        vector<int> curDepInfo(taskNum, -1);
        for (int i = 0; i < taskNum; ++i)
        {

            // debug TODO del
            int dep_num = 0;
            for (int j = 0; j < taskTrajInfo[i][taskLoc[i]].deps.size(); ++j)
            {
                if (taskTrajInfo[i][taskLoc[i]].deps[j].second >= taskLoc[taskTrajInfo[i][taskLoc[i]].deps[j].first])
                {
                    dep_num += 1;
                }
            }
            if (dep_num > 0)
            {
                int debug = 9;
                cout << "Error task " << i << " at step " << taskLoc[i] << " has deps size " << taskTrajInfo[i][taskLoc[i]].deps.size() << " deps : ";
                for (auto dep : taskTrajInfo[i][taskLoc[i]].deps)
                {
                    cout << "( " << dep.first << " , " << dep.second << " now " << taskLoc[dep.first] << " ) ";
                }
                cout << " taskRunning " << isTaskRunning(i) << " taskFinished " << isTaskFinished(i) << endl;
                cout << endl;
            }
            // if task finished release agent
            if (isTaskFinished(i))
            {
                if (agentForTask[i] != -1)
                {
                    mainTaskForAgent[agentForTask[i]] = -1;
                    agentForTask[i] = -1;
                    hasNewSwitch = true;
                    cout << "agent " << agentForTask[i] << " finish for task " << i << endl;
                }
            }
            else if (isTaskRunning(i) && COMPLETE && taskLoc[i] >= taskStopStep[i])
            {
                hasNewSwitch = true;
                cout << "agent " << agentForTask[i] << " reach finished step for task " << i << " at step " << taskStopStep[i] << endl;
                if (CONTINUE)
                {
                    pair<int, int> info = getSatTime(i);
                    int taskSatTime = info.first;
                    int is_sat = info.second;
                    if (taskSatTime <= time && is_sat)
                    {
                        continueAgentTask.push_back(make_pair(agentForTask[i], i));
                        cout << "continue agent " << agentForTask[i] << " for task " << i << " at time " << taskSatTime << endl;
                    }
                    else if (taskSatTime <= time && !is_sat && Switchable(i, taskLoc))
                    {
                        continueAgentTask.push_back(make_pair(agentForTask[i], i));
                        cout << "SUCC switch task " << i << " at time " << taskLoc[i] << endl;
                    }
                    else
                    {
                        mainTaskForAgent[agentForTask[i]] = -1;
                        agentForTask[i] = -1;
                        cout << " agent stop top for task " << i << " at step " << taskStopStep[i] << endl;
                    }
                }
                else
                {
                    mainTaskForAgent[agentForTask[i]] = -1;
                    agentForTask[i] = -1;
                    cout << " agent stop top for task " << i << " at step " << taskStopStep[i] << endl;
                }
            }
            // if task runnning, check soft constraint
            else if (isTaskRunning(i) && taskHasDep(i, -1, -1)) // check running->suspend
            {
                // suspend task and release agent
                if (taskOnlyDirectDep(i) != -1)
                { // has direct dep, check later for detail
                    curDep[i] = taskOnlyDirectDep(i);
                }
                else
                {
                    if (SWITCH == 1 && Switchable(i, taskLoc))
                    {
                        cout << "SUCC switch task " << i << " at time " << taskLoc[i] << endl;
                    }
                    else
                    {
                        mainTaskForAgent[agentForTask[i]] = -1;
                        agentForTask[i] = -1;
                        hasNewSwitch = true;
                    }
                }
            }
        }
        for (int i = 0; i < taskNum; ++i)
        {
            if (!isTaskFinished(i) && !isTaskRunning(i))
            {
                // check suspend->running
                for (int j = 0; j < agentNum; ++j)
                {
                    if (idleTaskForAgent[j] == i && getAgentLoc(j) == getTaskLoc(i))
                    {
                        if (printAll || (printSome && time >= printStep))
                            cout << "agent " << j << " arrive task " << i << ", step " << taskLoc[i] << "\n";
                        if (!taskHasDep(i, -1, -1))
                        {
                            if (printAll || (printSome && time >= printStep))
                                cout << "agent " << j << " start for task " << i << endl;
                            idleTaskForAgent[j] = -1;
                            mainTaskForAgent[j] = i;
                            agentForTask[i] = j;
                            hasNewSwitch = true;
                            if (CONTINUE)
                            {
                                for (int k = taskLoc[i] + 1; k <= taskStopStep[i]; ++k)
                                {
                                    cout << " depdency task " << i << " at step " << k << " is satisfied at sys_time " << time << endl;
                                    if (trajStep_Sat[make_pair(i, k)] == -1)
                                    {
                                        trajStep_Sat[make_pair(i, k)] = time;
                                    }
                                    else
                                    {
                                        cout << "Error task " << i << " at step " << k << " is already satisfied at sys_time " << trajStep_Sat[make_pair(i, k)] << endl;
                                    }
                                }
                            }
                        }
                        else
                        {
                            if (taskOnlyDirectDep(i) != -1)
                            { // has direct dep, check later for detail
                                if (printAll || (printSome && time >= printStep))
                                    cout << "has direct dep " << taskOnlyDirectDep(i) << "\n";
                                curDep[i] = taskOnlyDirectDep(i);
                                curDepInfo[i] = j;
                            }
                            else
                            {
                                if (printAll || (printSome && time >= printStep))
                                    cout << "has true dep\n";
                            }
                        }
                    }
                }
            }
        }
        pEnd = std::chrono::system_clock::now();
        aTime += pEnd - pStart;
        pStart = std::chrono::system_clock::now();
        // check tasks having direct dep, and suspend ones not in a cycle
        vector<int> otherRunTask, otherSuspendTask;
        checkNonCycle(curDep, otherRunTask, otherSuspendTask);

        if (otherRunTask.size() > 0 || otherSuspendTask.size() > 0)
        {
            int debug = 6;
            cout << "otherRunTask size " << otherRunTask.size() << " otherSuspendTask size " << otherSuspendTask.size() << endl;
        }
        for (auto i : otherSuspendTask)
        {
            if (curDepInfo[i] == -1)
            {
                if (printAll || (printSome && time >= printStep))
                    cout << "agent " << agentForTask[i] << " other stop for task " << i << endl;
                mainTaskForAgent[agentForTask[i]] = -1;
                agentForTask[i] = -1;
                hasNewSwitch = true;
            }
        }
        for (auto i : otherRunTask)
        {
            if (curDepInfo[i] != -1)
            {
                int j = curDepInfo[i];
                if (printAll || (printSome && time >= printStep))
                    cout << "agent " << j << " other start for task " << i << endl;
                idleTaskForAgent[j] = -1;
                mainTaskForAgent[j] = i;
                agentForTask[i] = j;
                hasNewSwitch = true;
            }
        }
        if (otherRunTask.size() + otherRunTask.size() > 0)
        {
            timeRes++;
            sumRes += otherRunTask.size() + otherRunTask.size();
        }

        // check for replan
        // get idle agents
        int idleAgentNum = 0;
        agentID_idleID = vector<int>(agentNum, -1);

        vector<int> idleID2agentID;
        for (int i = 0; i < agentNum; ++i)
        {
            if (mainTaskForAgent[i] == -1)
            {
                agentID_idleID[i] = idleAgentNum++;
                idleID2agentID.push_back(i);
            }
        }

        pEnd = std::chrono::system_clock::now();
        bTime += pEnd - pStart;
        pStart = std::chrono::system_clock::now();
        if ((hasNewSwitch || time == 1 || hasDeadLock) && idleAgentNum > 0)
        {
            cout << "replan start" << endl;
            vector<pair<pair<int, int>, pair<int, int>>> idleAgent_list;

            vector<int> idlePriority_list;
            idleTime = 0;
            timeReplan++;
            // longest time of running task
            int longestTime = (colNum + rowNum) * 4;

            // build contraint by current running task
            vector<vector<pair<pair<XY, XY>, int>>> idleConstraints(idleAgentNum, vector<pair<pair<XY, XY>, int>>()); // for cbs
            vector<vector<unordered_set<int>>> constraintMap(rowNum, vector<unordered_set<int>>(colNum));             //(x,y)->constrainted times
            for (int i = 0; i < taskTrajInfo.size(); ++i)
            {
                if (!isTaskRunning(i))
                    continue;
                longestTime = max(longestTime, (int)taskTrajInfo[i].size() - taskLoc[i]);
                // cout << "idle constraint: task " << i << " agent " << agentForTask[i] << " at step " << 0 << " is " << getTaskLoc(i).first << ", " << getTaskLoc(i).second << "\n";
                for (int j = taskLoc[i] + 1; j < taskTrajInfo[i].size(); ++j)
                {
                    pair<int, int> loc = taskTrajInfo[i][j].loc;
                    // cout << "idle constraint: task " << i << " agent " << agentForTask[i] << " at step " << j - taskLoc[i] << " is " << loc.first << ", " << loc.second << "\n";
                    for (int k = 0; k < idleAgentNum; ++k)
                    {
                        idleConstraints[k].push_back(make_pair(make_pair(taskTrajInfo[i][j].loc, XY(-1, -1)), j - taskLoc[i]));
                        idleConstraints[k].push_back(make_pair(make_pair(taskTrajInfo[i][j - 1].loc, taskTrajInfo[i][j].loc), j - taskLoc[i]));
                        cout << " add future path vertex constraint " << taskTrajInfo[i][j].loc.first << ", " << taskTrajInfo[i][j].loc.second << " of agent " << i << " to agent " << idleID2agentID[k] << " at step " << j - taskLoc[i] << endl;
                        cout << " add future path edge constraint " << taskTrajInfo[i][j - 1].loc.first << ", " << taskTrajInfo[i][j - 1].loc.second << " & " << taskTrajInfo[i][j].loc.first << ", " << taskTrajInfo[i][j].loc.second << " of agent " << i << " to agent " << idleID2agentID[k] << " at step " << j - taskLoc[i] << endl;
                        // cout << " add constraint " << taskTrajInfo[i][j].loc.first << ", " << taskTrajInfo[i][j].loc.second <<
                    }
                    constraintMap[loc.first][loc.second].insert(j - taskLoc[i]);
                }
            }

            // add dummy path as constraint
            if (COMPLETE)
            {
                // debug TODO debug
                // cout << " current path " << endl;
                // for (int f = 0; f < agentCurrPath.size(); f ++ ){
                //     cout << " agent " << f << " path size " << agentCurrPath[f].size() << endl;
                //     for (int j = 0; j < agentCurrPath[f].size(); ++j)
                //     {
                //         cout << agentCurrPath[f][j].first << ", " << agentCurrPath[f][j].second << " --> ";
                //     }
                //     cout << endl;
                // }
                for (int k = 0; k < idleAgentNum; ++k)
                {
                    int idleID = idleID2agentID[k];
                    // include all other agent's planned path to idleConstraints[k]
                    for (int m = 0; m < agentNum; ++m)
                    {
                        if (m == idleID) // exclude the dummy path of the agent itself
                            continue;
                        for (int j = 0; j < agentCurrPath[m].size(); ++j)
                        {
                            idleConstraints[k].push_back(make_pair(make_pair(agentCurrPath[m][j], XY(-1, -1)), j + 1));
                            // cout << " add dummy path vertex constraint from agent " << m << " at " << agentCurrPath[m][j].first << ", " << agentCurrPath[m][j].second << " to agent " << idleID << " at step " << j + 1 << endl;
                            if (j == 0)
                            {
                                idleConstraints[k].push_back(make_pair(make_pair(agentCurrPath[m][j], getAgentLoc(m)), j + 1));
                                // cout << " add dummy path edge constraint from agent " << m << " at " << agentCurrPath[m][j].first << ", " << agentCurrPath[m][j].second << " to agent " << idleID << " at step " << j + 1 << endl;
                            }
                            else
                            {
                                idleConstraints[k].push_back(make_pair(make_pair(agentCurrPath[m][j - 1], agentCurrPath[m][j]), j + 1));
                                // cout << " add dummy path edge constraint from agent " << m << " at " << agentCurrPath[m][j-1].first << ", " << agentCurrPath[m][j-1].second << " & " << agentCurrPath[m][j].first << ", " << agentCurrPath[m][j].second << " to agent " << idleID << " at step " << j + 1 << endl;
                            }
                        }
                    }
                }
            }

            pEnd = std::chrono::system_clock::now();
            cTime += pEnd - pStart;
            pStart = std::chrono::system_clock::now();
            vector<int> estFinTime(agentNum, 0);
            if (futureSteps > 0)
            {
                estimateFinishTime(estFinTime, mainTaskForAgent);
            }
            // cnt dis
            vector<vector<int>> dis;
            vector<int> match;
            vector<int> priority;
            // task assignment
            // Hungarian algorithm
            cntDisMatch("basic", dis, longestTime, mainTaskForAgent, constraintMap, estFinTime, match, priority);

            pEnd = std::chrono::system_clock::now();
            dTime += pEnd - pStart;
            pStart = std::chrono::system_clock::now();
            // assign task for idle agents and update idleTaskForAgent
            vector<int> estLen;
            // find endpoints cannot stay still
            set<XY> busyPoints;
            for (int i = 0; i < agentNum; ++i)
                if (mainTaskForAgent[i] == -1)
                {
                    if (match[i] < 0 || agentForTask[match[i]] != -1)
                    {
                        continue;
                    }
                    else
                    {
                        busyPoints.insert(getTaskLoc(match[i]));
                        // cout << getTaskLoc(match[i]).first << ", " << getTaskLoc(match[i]).second << " is captured\n";
                    }
                }
            for (int i = 0; i < taskTrajInfo.size(); ++i)
            {
                if (!isTaskRunning(i))
                    continue;
                for (int j = taskLoc[i]; j < taskTrajInfo[i].size(); ++j)
                {
                    busyPoints.insert(taskTrajInfo[i][j].loc);
                }
            }
            // NOTE only add the free agents to idleAgent_list; carrying agent_i's mainTaskForAgent[i]!=-1
            for (int i = 0; i < agentNum; ++i)
            {
                if (mainTaskForAgent[i] == -1)
                {
                    if (match[i] < 0 || agentForTask[match[i]] != -1)
                    {
                        // no task to do
                        idleAgent_list.push_back(make_pair(getAgentLoc(i), agent[i]));
                        idlePriority_list.push_back(-999999);
                        estLen.push_back(0);
                    }
                    else
                    {
                        if (printAll || (printSome && time >= printStep))
                        {
                            cout << "idle agent " << i << " has task " << match[i] << " whose step is " << taskLoc[match[i]]
                                 << " " << getTaskLoc(match[i]).first << ", " << getTaskLoc(match[i]).second << endl;
                        }
                        idleAgent_list.push_back(make_pair(getAgentLoc(i), getTaskLoc(match[i])));
                        idleID2agentID.push_back(i);
                        idlePriority_list.push_back(priority[i]);
                        idleTaskForAgent[i] = match[i];
                        estLen.push_back(dis[i][match[i]] + taskTrajInfo[match[i]].size() - taskLoc[match[i]]);
                    }
                }
                else
                {
                    cout << " agent " << i << " at " << agent[i].first << ", " << agent[i].second << " doing main task " << mainTaskForAgent[i] << endl;
                }
            }
            idlePath_list.clear();
            pEnd = std::chrono::system_clock::now();
            eTime += pEnd - pStart;
            pStart = std::chrono::system_clock::now();
            // plan
            bool idleSucc = false;
            if (usePP || MLAPP)
            {
                vector<vector<XY>> idleFuturePath_list(idleAgent_list.size(), vector<XY>(0));
                int ii = -1;
                for (int i = 0; i < agentNum; ++i)
                    if (mainTaskForAgent[i] == -1)
                    {
                        ii++;
                        if (match[i] < 0 || agentForTask[match[i]] != -1)
                        {
                            continue;
                        }
                        int taskId = idleTaskForAgent[i];
                        // for (int j = taskLoc[taskId] + 1; j <= taskTrajInfo[taskId].size() - 1; ++j)
                        // {
                        //     idleFuturePath_list[ii].push_back(taskTrajInfo[taskId][j].loc);
                        // }
                        int finishTimeStep;
                        if (COMPLETE)
                        {
                            finishTimeStep = getFinishTime(taskId, taskLoc);
                            cout << "task " << taskId << " try to reach : " << finishTimeStep << "/" << taskTrajInfo[taskId].size() - 1 << endl;
                            taskStopStep[taskId] = finishTimeStep;
                        }
                        else
                        {
                            finishTimeStep = taskTrajInfo[taskId].size() - 1;
                        }

                        for (int j = taskLoc[taskId] + 1; j <= finishTimeStep; ++j)
                        {
                            idleFuturePath_list[ii].push_back(taskTrajInfo[taskId][j].loc);
                        }
                    }
                if (MLAPP)
                {
                    vector<XY> idleParkLoc(idleAgent_list.size());
                    for (int i = 0; i < agentNum; ++i)
                    {
                        if (mainTaskForAgent[i] == -1)
                        {
                            idleParkLoc[agentID_idleID[i]] = agent[i];
                        }
                    }
                    vector<int> minStartTime(idleAgent_list.size(), 0);
                    vector<vector<pair<int, int>>> idleDummy;
                    clock_t GetPriorityPlanMLAStar_start = clock();
                    idleSucc = cbs.GetPriorityPlanMLAStar(lowMap, idleAgent_list, idlePriority_list, idleAgent_list.size(),
                                                          idleFuturePath_list, idleParkLoc, parkLoc, minStartTime, idleConstraints, idlePath_list, idleDummy);

                    // update agent current_path
                    for (int idx = 0; idx < idleAgent_list.size(); ++idx)
                    {
                        int i = idleID2agentID[idx];
                        if (idleSucc)
                        {
                            cout << "agent " << i << " idle track: ";
                            for (auto loc : idlePath_list[idx])
                            {
                                cout << loc.first << "," << loc.second << "-->";
                            }
                            cout << endl;
                            cout << "agent " << i << " idleFuturePath_list: ";
                            for (auto loc : idleFuturePath_list[idx])
                            {
                                cout << loc.first << "," << loc.second << "-->";
                            }
                            cout << endl;
                            cout << "agent " << i << " idleDummy: ";
                            for (auto loc : idleDummy[idx])
                            {
                                cout << loc.first << "," << loc.second << "-->";
                            }
                            cout << endl;

                            agentCurrPath[i].clear();
                            // set to idlePath_list (current location to pickup location )
                            agentCurrPath[i] = idlePath_list[idx];
                            // add idleFuturePath_list (shelf trajectory)
                            for (int j = 0; j < idleFuturePath_list[idx].size(); ++j)
                            {
                                agentCurrPath[i].push_back(idleFuturePath_list[idx][j]);
                            }
                            // add idleDummy (dummy path)
                            for (int j = 1; j < idleDummy[idx].size(); ++j)
                            {
                                agentCurrPath[i].push_back(idleDummy[idx][j]);
                            }
                        }
                    }

                    a_star_time += 1;
                    num_ll_node += cbs.expand_ll_node;
                    a_star_runtime += (double)(clock() - GetPriorityPlanMLAStar_start) / CLOCKS_PER_SEC;
                    cout << "GetPriorityPlanMLAStar time " << (double)(clock() - GetPriorityPlanMLAStar_start) / CLOCKS_PER_SEC << endl;
                    if (!idleSucc)
                    {
                        cout << "plan for idle failed!\n";
                        cout << "idleAgent_list: \n";
                        for (auto p : idleAgent_list)
                        {
                            cout << p.first.first << "," << p.first.second << "-->" << p.second.first << "," << p.second.second << "\n";
                        }
                        failType = 1;
                        return false;
                    }
                }
            }

            if (printAll || (printSome && time >= printStep))
            {
                for (int i = 0; i < agentNum; ++i)
                    if (mainTaskForAgent[i] == -1)
                    {
                        cout << "idle track for agent " << i << " ";
                        for (auto &loc : idlePath_list[agentID_idleID[i]])
                        {
                            cout << loc.first << "," << loc.second << "-->";
                        }
                        cout << endl;
                    }
                cout << "replan end" << endl;
            }
            pEnd = std::chrono::system_clock::now();
            fTime += pEnd - pStart;
            pStart = std::chrono::system_clock::now();
        }
        // move one step
        ++idleTime;
        // cout << "idletime " << idleTime<<endl;
        int stopAgentNum = 0;
        for (int i = 0; i < agentNum; ++i)
        {
            if (mainTaskForAgent[i] == -1) // if not assigning a  task
            {
                sumIdle++;
                cout << "agent " << i << " at " << agent[i].first << "," << agent[i].second << " idlePath_list[agentID_idleID[i]] " << idlePath_list[agentID_idleID[i]].size() << " idleTime " << idleTime << endl;
                if (idlePath_list[agentID_idleID[i]].size() > idleTime) // if not reaching the end of a planned path
                {
                    if (printAll)
                        cout << "agent " << i << " at " << idlePath_list[agentID_idleID[i]][idleTime].first << "," << idlePath_list[agentID_idleID[i]][idleTime].second << " working idle" << endl;
                    resultTrack[i].push_back(make_tuple(idlePath_list[agentID_idleID[i]][idleTime], -2, -1, -1));
                }
                else
                {
                    if (printAll)
                        cout << "agent " << i << " at " << std::get<0>(resultTrack[i][resultTrack[i].size() - 1]).first << "," << std::get<0>(resultTrack[i][resultTrack[i].size() - 1]).second << " seems idling" << endl;
                    resultTrack[i].push_back(resultTrack[i][resultTrack[i].size() - 1]);
                    ++stopAgentNum;
                }
            }
            else
            {
                int taskId = mainTaskForAgent[i];
                if (!isTaskFinished(taskId))
                {
                    incTaskLoc(taskId);

                    if (printAll)
                        cout << "agent " << i << " at " << getTaskLoc(taskId).first << "," << getTaskLoc(taskId).second << " working active for task " << taskId << endl;
                    resultTrack[i].push_back(make_tuple(getTaskLoc(taskId), taskIndex[taskId], taskId, taskLoc[taskId]));
                    if (skipWait)
                    {
                        while (getTaskNxtLoc(taskId) == getTaskLoc(taskId) && !isTaskFinished(taskId) && !taskHasDep(taskId, -1, -1))
                        {
                            // try to skip waiting steps
                            if (printAll)
                                cout << i << " " << taskLoc[taskId] << " " << taskTrajInfo[taskId][taskLoc[taskId]].loc.first << "," << taskTrajInfo[taskId][taskLoc[taskId]].loc.second << " " << taskTrajInfo[taskId][taskLoc[taskId] + 1].loc.first << "," << taskTrajInfo[taskId][taskLoc[taskId] + 1].loc.second << endl;
                            incTaskLoc(taskId);
                        }
                    }
                }
                else
                {
                    cout << "agent " << i << " meet accident!" << endl;
                }
            }
            // udpate agentCurrPath
            if (agentCurrPath[i].size() > 0)
            {
                // pop the first element
                cout << " agent " << i << " pop the first element " << agentCurrPath[i][0].first << "," << agentCurrPath[i][0].second << endl;
                agentCurrPath[i].erase(agentCurrPath[i].begin());
            }
        }
        if (agentNum > 1 && stopAgentNum == agentNum)
        {
            hasDeadLock = true;
            if (numTaskFinished() < taskNum)
            {

                // debug  TODO del
                for (int i = 0; i < taskNum; ++i)
                {
                    int dep_num = 0;
                    for (int j = 0; j < taskTrajInfo[i][taskLoc[i]].deps.size(); ++j) // check if any passed task location still has deps
                    {
                        if (taskTrajInfo[i][taskLoc[i]].deps[j].second >= taskLoc[taskTrajInfo[i][taskLoc[i]].deps[j].first])
                        {
                            dep_num += 1;
                        }
                    }
                    if (dep_num > 0)
                    {
                        int debug = 9;
                        cout << "Error task " << i << " at step " << taskLoc[i] << " has deps size " << taskTrajInfo[i][taskLoc[i]].deps.size() << " deps : ";
                        for (auto dep : taskTrajInfo[i][taskLoc[i]].deps)
                        {
                            cout << "( " << dep.first << " , " << dep.second << " now " << taskLoc[dep.first] << " ) ";
                        }
                        cout << " taskRunning " << isTaskRunning(i) << " taskFinished " << isTaskFinished(i) << endl;
                        cout << endl;
                    }
                }
                for (int t_id = 0; t_id < taskNum; ++t_id)
                {
                    if (!isTaskFinished(t_id))
                    {
                        cout << "task " << t_id << " at step " << taskLoc[t_id] << " not finished"
                             << " dep.size() " << taskTrajInfo[t_id][taskLoc[t_id] + 1].deps.size() << " deps: ";
                        for (auto dep : taskTrajInfo[t_id][taskLoc[t_id] + 1].deps)
                        {
                            cout << dep.first << " at step " << dep.second << " ";
                        }
                        cout << " ## exist dep ";
                        int dep_sat = !taskHasDep(t_id, -1, -1);
                        cout << " dep_sat " << dep_sat << endl;
                    }
                    else
                    {
                        cout << "task " << t_id << " finished " << endl;
                    }
                }
                cout << "dead lock!";
                cout << " curr_graph.hasCycle() " << curr_graph.hasCycle() << endl;

                // DirectedGraph new_graph;
                // for (int t_id = 0; t_id < taskNum; ++t_id)
                // {
                //     if (!isTaskFinished(t_id))
                //     {
                //         for (int t_step = taskLoc[t_id] ; t_step < taskTrajInfo[t_id].size() - 1; ++t_step)
                //         {
                //             int from_id = taskStep2id[make_tuple(t_id, t_step)];
                //             int to_id = taskStep2id[make_tuple(t_id, t_step + 1)];
                //             new_graph.addEdge(from_id, to_id);
                //             for (auto dep : taskTrajInfo[t_id][t_step + 1].deps)
                //             {
                //                 int fromID = taskStep2id[make_tuple(dep.first, dep.second)];
                //                 new_graph.addEdge(fromID, to_id);
                //             }
                //         }

                //     }
                // }
                // cout << "new_graph cycle " << new_graph.hasCycle() << endl;

                // debug  TODO del
                return false;
            }
        }
        pEnd = std::chrono::system_clock::now();
        gTime += pEnd - pStart;
        pStart = std::chrono::system_clock::now();
    }
    runTime = std::chrono::system_clock::now() - start;
    cout << "result path length " << resultTrack[0].size() << endl;

    cout << "Shelf trajectory: " << endl;
    for (int i = 0; i < taskTrajInfo.size(); ++i)
    {
        cout << "task " << i << " (length " << taskTrajInfo[i].size() << ") : ";
        int traj_t = 0;
        for (auto &loc : taskTrajInfo[i])
        {
            cout << "(t " << traj_t << ")" << loc.loc.first << "," << loc.loc.second << "-->";
            traj_t += 1;
        }
        cout << endl;
    }

    for (int i = 0; i < resultTrack.size(); ++i)
    {
        cout << "result path for agent " << i << " (length " << resultTrack[i].size() << ") : ";
        int sys_t = 0;
        for (auto &loc : resultTrack[i])
        {
            cout << get<0>(loc).first << "," << get<0>(loc).second << "(t " << sys_t << " task " << get<2>(loc) << ", " << get<3>(loc) << ")" << "-->";
            sys_t += 1;
        }
        cout << endl;
    }
    cout << "init time in second: " << initTime.count() << endl;
    cout << "run time in second " << runTime.count() << endl;
    cout << "a part time in second " << aTime.count() << endl;
    cout << "b part time in second " << bTime.count() << endl;
    cout << "c part time in second " << cTime.count() << endl;
    cout << "d part time in second " << dTime.count() << endl;
    cout << "e part time in second " << eTime.count() << endl;
    cout << "f part time in second " << fTime.count() << endl;
    cout << "g part time in second " << gTime.count() << endl;
    cout << "h part time in second " << hTime.count() << endl;
    cout << "a_star time in second " << a_star_runtime << " a_star times " << a_star_time << " num_ll_node " << num_ll_node << endl;
    checkPath();
    // if(needPrintResult)printResult();

    int makespan = 0;
    int sum_of_cost = 0;
    for (int i = 0; i < resultTrack.size(); ++i)
    {
        makespan = max(makespan, (int)resultTrack[i].size());
        int lastIndex = findLastIndex(resultTrack[i]);
        sum_of_cost += lastIndex;
    }
    cout << "makespan: " << makespan << " sum_of_cost: " << sum_of_cost << endl;
    outputData();
    return true;
}

int AgentAssigner::fail()
{
    return failType;
}

int AgentAssigner::estAgentNumNeed(vector<vector<pair<int, int>>> &cyclesLoc)
{
    vector<int> curTaskLoc(taskNum, 0);
    int agentNumNeed = 1;
    bool runned = false;
    do
    {
        runned = false;
        vector<int> curDep(taskNum, -1);
        bool running = false;
        do
        {
            running = false;
            for (int i = 0; i < taskNum; ++i)
            {
                if (curTaskLoc[i] >= taskTrajInfo[i].size() - 1)
                { // finished
                    continue;
                }
                if (!curTaskHasDep(i, -1, -1, curTaskLoc))
                {
                    running = true;
                    runned = true;
                    ++curTaskLoc[i];
                }
            }
        } while (running);
        // stuck deps
        vector<vector<int>> e(taskNum);
        bool stuck = false;
        for (int i = 0; i < taskNum; ++i)
        {
            if (curTaskLoc[i] >= taskTrajInfo[i].size() - 1)
            {
                continue;
            }
            stuck = true;
            for (auto dep : taskTrajInfo[i][curTaskLoc[i] + 1].deps)
            {
                if (curTaskLoc[dep.first] <= dep.second)
                {
                    e[i].push_back(dep.first);
                }
            }
        }
        if (stuck)
        {
            vector<int> cycle = checkMinCC(e);
            agentNumNeed = max(agentNumNeed, (int)cycle.size());
            if (cycle.size() >= 2)
            {
                vector<pair<int, int>> cycleLoc;
                for (auto v : cycle)
                {
                    cycleLoc.push_back(make_pair(v, curTaskLoc[v]));
                }
                cyclesLoc.push_back(cycleLoc);
            }
            for (auto u : cycle)
            {
                ++curTaskLoc[u];
            }
        }
    } while (runned);
    return agentNumNeed;
}

// output to data.xls
// format: initcbstime, runcbstime, othertime, wholeTime, makespan, opt1, opt2
void AgentAssigner::outputData()
{
    sumResult = 0;
    for (auto track : resultTrack)
    {
        sumResult += track.size();
        if (track.size() >= 2)
        {
            for (int i = track.size() - 2; i >= 0; --i)
            {
                if (track[i] == track[i + 1])
                {
                    --sumResult;
                }
                else
                {
                    break;
                }
            }
        }
    }
    printf("%f %f %f %f %f %f\n", initTimef, fTime, dTime, initTime + runTime, tt0, tt1);
    freopen("data.txt", "a", stdout);
    printf("%f\t%f\t%f\t%f\t%d\t%d\t%d\t%d\t%d\t%d\t%d\t%d\t%d\t%d\t%d\t%d\n", initTimef, fTime, dTime, initTime + runTime, resultTrack[0].size(), (int)balancedMatch, (int)skipConflict,
           sumResult, sumPath, timeReplan, timeRes, sumRes, sumIdle, sumConf, minANum, replanNum);
    fclose(stdout);
}

int AgentAssigner::maxCycleMainTrack()
{
    vector<int> dis;
    for (int i = 0; i < taskTrajInfo.size(); ++i)
    {
        for (int j = 0; j < taskTrajInfo[i].size(); ++j)
        {
            for (auto &dep : taskTrajInfo[i][j].deps)
            {
                dis = vector<int>(taskTrajInfo.size(), -1);
                dis[i] = 0;
            }
        }
    }
}

// print result with python script
void AgentAssigner::printResult()
{
    freopen("input.txt", "w", stdout);
    printf("%d %d\n", rowNum, colNum);
    for (int i = 0; i < rowNum; ++i)
    {
        for (int j = 0; j < colNum; ++j)
        {
            printf("%d ", (int)rawMap[i][j]);
        }
        printf("\n");
    }
    printf("%d\n", agentNum);
    for (int i = 0; i < agentNum; ++i)
    {
        printf("%d %d\n", agent[i].first, agent[i].second);
    }
    printf("%d\n", rawTask.size());
    for (auto t : rawTask)
    {
        printf("%d %d %d %d\n", t.first.first, t.first.second, t.second.first, t.second.second);
    }
    for (int i = 0; i < agentNum; ++i)
    {
        printf("%d\n", resultTrack[i].size());
        for (auto t : resultTrack[i])
        {
            printf("%d %d %d\n", std::get<0>(t).first, std::get<0>(t).second, std::get<1>(t));
        }
    }
    fclose(stdout);
    system("python visualize.py");
    system("pause");
}

// the dfs help to check cycle
void AgentAssigner::dfsCycle(int now, vector<int> &e, vector<int> &cycleStart, vector<bool> &nonCycle)
{
    if (cycleStart[now] == -1)
    {
        cycleStart[now] = now;
    }
    if (e[e[now]] == -1)
    { // dep has no direct dep
        if (isTaskRunning(e[now]) && !taskHasDep(e[now], -1, -1))
        {
            nonCycle[now] = false;
            return;
        }
        else
        {
            return;
        }
    }
    else
    { // dep in cycle
        if (cycleStart[e[now]] != -1)
        { // already searched
            if (cycleStart[now] == cycleStart[e[now]])
            { // in same cycle
                nonCycle[now] = false;
                return;
            }
            else
            {
                nonCycle[now] = nonCycle[e[now]];
                return;
            }
        }
        else
        {
            cycleStart[e[now]] = cycleStart[now];
            dfsCycle(e[now], e, cycleStart, nonCycle);
            nonCycle[now] = nonCycle[e[now]];
            return;
        }
    }
}
// find tasks has only one direct dep, but need to suspend
// cases dont need suspend:
// 1. form a cycle of running tasks
// 2. dep is running chain and has no dep for the last task
// return: cycles
vector<vector<int>> AgentAssigner::checkNonCycle(vector<int> &e, vector<int> &runs, vector<int> &suspends)
{
    /*cout << "check non cycle for: ";
    for (int i = 0; i < e.size(); ++i) if (e[i] != -1) {
        cout << i << "(" << e[i] << ")";
    }
    cout << endl;*/

    vector<int> cycleStart(e.size(), -1);
    vector<bool> nonCycle(e.size(), true);
    for (int i = 0; i < e.size(); ++i)
    {
        if (e[i] != -1 && cycleStart[i] == -1)
        {
            dfsCycle(i, e, cycleStart, nonCycle);
        }
    }
    // need to avoid cycle of length 2(which is actually an edge collision)
    vector<int> cycleLen(e.size(), 0);
    vector<int> cycleIdx(e.size(), 0);
    int idx = -1;
    for (int i = 0; i < e.size(); ++i)
    {
        if (e[i] != -1)
        {
            cycleLen[cycleStart[i]]++;
        }
    }
    for (int i = 0; i < e.size(); ++i)
    {
        if (cycleLen[i] > 2)
        {
            cycleIdx[i] = ++idx;
            // cout << i << "?" << cycleLen[i] << " " << cycleIdx[i] << endl;
        }
    }
    vector<vector<int>> cycles(idx + 1, vector<int>(0));
    for (int i = 0; i < e.size(); ++i)
    {
        if (cycleStart[i] != -1 && cycleLen[cycleStart[i]] > 2)
        {
            // cout << i << "??" << cycleStart[i] << " " << cycleLen[cycleStart[i]] << endl;
            cycles[cycleIdx[cycleStart[i]]].push_back(i);
        }
    }
    // check chain
    vector<bool> goodChain(e.size(), false);
    for (int i = 0; i < e.size(); ++i)
    {
        if (e[i] != -1)
        {
            int now = i;
            int cnt = 0;
            while (e[now] != -1 && cnt < e.size())
                now = e[now], cnt++;
            if (cnt < e.size() && isTaskRunning(now) && !taskHasDep(now, -1, -1))
            {
                goodChain[i] = true;
            }
        }
    }

    runs.clear();
    suspends.clear();
    for (int i = 0; i < nonCycle.size(); ++i)
    {
        if (e[i] != -1)
        {
            // cout << i << " in cycle " << cycleStart[i]<<"; ";
            if ((nonCycle[i] || cycleLen[cycleStart[i]] <= 2) && !goodChain[i])
            {
                suspends.push_back(i);
            }
            else
            {
                runs.push_back(i);
            }
        }
    }
    /*cout << "cycle checked suspends are: ";
    for (int i = 0; i < suspends.size(); ++i) {
        cout << suspends[i] << ", ";
    }
    cout << endl;
    cout << "cycle checked runs are: ";
    for (int i = 0; i < runs.size(); ++i) {
        cout << runs[i] << ", ";
    }
    cout << endl;*/
    return cycles;
}

// given directed graph, find the smallest cc inside
vector<int> AgentAssigner::checkMinCC(vector<vector<int>> &e)
{
    vector<int> clr;
    vector<vector<int>> cs;
    Grapher grapher(e);
    grapher.CC(clr, cs);
    int minSz = 9999, c = 0;
    for (int i = 0; i < cs.size(); ++i)
    {
        if (cs[i].size() > 1 && cs[i].size() < minSz)
        {
            minSz = cs[i].size();
            c = i;
        }
    }
    return cs[c];
}

// check if result path having collision
bool AgentAssigner::checkPath()
{
    for (int i = 0; i < resultTrack.size(); ++i)
    {
        if (resultTrack[i].size() != resultTrack[0].size())
        {
            cout << "track length between 0 and " << i << " not equal!" << endl;
            // exit(3);
        }
    }
    for (int i = 0; i < resultTrack[0].size(); ++i)
    {
        for (int j = 0; j < resultTrack.size(); ++j)
        {
            for (int k = j + 1; k < resultTrack.size(); ++k)
            {
                if (resultTrack[j][i] == resultTrack[k][i])
                {
                    cout << "track has vertex collision at time " << i << " between " << j << " and " << k << endl;
                    // exit(4);
                }
                if (i > 0 && resultTrack[j][i] == resultTrack[k][i - 1] && resultTrack[j][i - 1] == resultTrack[k][i])
                {
                    cout << "track has edge collision at time " << i << " between " << j << " and " << k << endl;
                    // exit(5);
                }
            }
        }
    }
    return true;
}

// estimate the finish time of current task for each running agent (until meeting hard constraint )
void AgentAssigner::estimateFinishTime(vector<int> &res, const vector<int> &mainTaskForAgent)
{
    vector<bool> needEst(agentNum, false);
    vector<int> agentForTask(taskNum, -1);
    for (int i = 0; i < agentNum; ++i)
        if (mainTaskForAgent[i] >= 0)
        {
            needEst[i] = true;
            agentForTask[mainTaskForAgent[i]] = i;
        }
    // rough estimate
    for (int i = 0; i < agentNum; ++i)
        if (needEst[i])
        {
            int taskId = mainTaskForAgent[i];
            res[i] = taskTrajInfo[taskId].size() - taskLoc[taskId];
        }
        else
        {
            res[i] = 0;
        }
    // near-precise estimate
    vector<int> curDep(taskNum, -1); // save the current direct dep of each task
    vector<int> curDepInfo(taskNum, -1);
    vector<int> curTaskLoc = taskLoc;
    for (int t = 0; t < futureSteps; ++t)
    {
        for (int i = 0; i < agentNum; ++i)
            if (needEst[i])
            {
                int taskId = mainTaskForAgent[i];
                if (curTaskLoc[taskId] >= taskTrajInfo[taskId].size() - 1)
                { // estimate finish
                    res[i] = min(res[i], t);
                    needEst[i] = false;
                    ;
                }
                else
                {
                    // estimate running
                    if (curTaskHasDep(taskId, -1, -1, curTaskLoc))
                    { // suspend task and release agent
                        if (curTaskOnlyDirectDep(taskId, curTaskLoc) != -1)
                        { // has direct dep, check later for detail
                            curDep[taskId] = curTaskOnlyDirectDep(taskId, curTaskLoc);
                        }
                        else
                        {
                            res[i] = min(res[i], t);
                            needEst[i] = false;
                        }
                    }
                }
            }
        // check tasks having direct dep, and suspend ones not in a cycle
        vector<int> otherRunTask, otherSuspendTask;
        checkNonCycle(curDep, otherRunTask, otherSuspendTask);
        for (auto taskId : otherSuspendTask)
        {
            if (curDepInfo[taskId] == -1)
            {
                int i = agentForTask[taskId];
                res[i] = min(res[i], t);
                needEst[i] = false;
            }
        }
        // estimate move
        for (int i = 0; i < agentNum; ++i)
            if (needEst[i])
            {
                int taskId = mainTaskForAgent[i];
                curTaskLoc[taskId]++;
            }
    }
    /*for (int i = 0; i < res.size(); ++i)if (mainTaskForAgent[i] >= 0) {
        cout << "est fin for agent " << i << ": " << res[i] << endl;
    }*/
}

// count full distance between idle agents and tasks
void AgentAssigner::cntDisFull(vector<vector<int>> &dis, const int longestTime, const vector<int> &mainTaskForAgent,
                               const vector<vector<unordered_set<int>>> &constraintMap, const vector<int> &estFinTime)
{
    vector<vector<bool>> hasTask(rowNum, vector<bool>(colNum, false));
    dis = vector<vector<int>>(agentNum, vector<int>(taskNum, -1));
    int cntTaskNum = 0;
    for (int j = 0; j < taskNum; ++j)
        if (!isTaskFinished(j) && !isTaskRunning(j))
        {
            pair<int, int> targetLoc = getTaskLoc(j);
            cntTaskNum++;
            hasTask[targetLoc.first][targetLoc.second] = true;
        }
    int cnt = 0;
    for (int i = 0; i < agentNum; ++i)
    {
        int dx[4] = {-1, 1, 0, 0};
        int dy[4] = {0, 0, -1, 1};
        // check if agent i can reach some point at some time under constraints
        vector<vector<vector<bool>>> vit(rowNum, vector<vector<bool>>(colNum, vector<bool>(longestTime + 1, false)));
        std::queue<pair<pair<int, int>, int>> q;
        if (mainTaskForAgent[i] == -1)
        {
            pair<int, int> startLoc = getAgentLoc(i);
            q.push(make_pair(startLoc, 0));
            vit[startLoc.first][startLoc.second][0] = true;
        }
        else
        { // consider future agents to go
            if (estFinTime[i] <= futureSteps)
            {
                int curTask = mainTaskForAgent[i];
                pair<int, int> startLoc = taskTrajInfo[curTask][taskLoc[curTask] + estFinTime[i]].loc;
                q.push(make_pair(startLoc, estFinTime[i]));
                vit[startLoc.first][startLoc.second][estFinTime[i]] = true;
            }
            else
            {
                continue;
            }
        }
        ++cnt;
        vector<vector<bool>> unvitTask = hasTask;
        int remainTaskNum = cntTaskNum;
        while (!q.empty())
        {
            pair<int, int> curLoc = q.front().first;
            int curTime = q.front().second;
            // cout << "cur:" << curLoc.first << "," << curLoc.second << ":" << curTime << endl;
            q.pop();
            if (curTime >= longestTime)
            {
                continue;
            }
            // move
            for (int dir = 0; dir < 4; ++dir)
                if (curLoc.first + dx[dir] >= 0 && curLoc.first + dx[dir] < rowNum && curLoc.second + dy[dir] >= 0 && curLoc.second + dy[dir] < colNum)
                {
                    pair<int, int> nxtLoc = make_pair(curLoc.first + dx[dir], curLoc.second + dy[dir]);
                    if (!vit[nxtLoc.first][nxtLoc.second][curTime + 1] && !constraintMap[nxtLoc.first][nxtLoc.second].count(curTime + 1))
                    {
                        vit[nxtLoc.first][nxtLoc.second][curTime + 1] = true;
                        if (unvitTask[nxtLoc.first][nxtLoc.second])
                        {
                            unvitTask[nxtLoc.first][nxtLoc.second] = false;
                            remainTaskNum--;
                        }
                        q.push(make_pair(nxtLoc, curTime + 1));
                    }
                }
            if (remainTaskNum <= 0)
            { // all task are visited
                // cout << "!!\n";
                break;
            }
            // stay
            if (!vit[curLoc.first][curLoc.second][curTime + 1] && !constraintMap[curLoc.first][curLoc.second].count(curTime + 1))
            {
                vit[curLoc.first][curLoc.second][curTime + 1] = true;
                q.push(make_pair(curLoc, curTime + 1));
            }
        }
        // get distance
        for (int j = 0; j < taskNum; ++j)
            if (!isTaskFinished(j) && !isTaskRunning(j))
            {
                pair<int, int> targetLoc = getTaskLoc(j);
                for (int k = 0; k <= longestTime; ++k)
                    if (vit[targetLoc.first][targetLoc.second][k])
                    {
                        dis[i][j] = k;
                        break;
                    }
            }
    }
}

// count full distance between idle agents and tasks without considering constraints
void AgentAssigner::cntDisWOT(vector<vector<int>> &dis, const int longestTime, const vector<int> &mainTaskForAgent, const vector<int> &estFinTime)
{

    // update dis for continueAgentTask

    vector<vector<bool>> hasTask(rowNum, vector<bool>(colNum, false));
    dis = vector<vector<int>>(agentNum, vector<int>(taskNum, -1));
    int cntTaskNum = 0;
    for (int j = 0; j < taskNum; ++j)
        if (!isTaskFinished(j) && !isTaskRunning(j))
        {
            pair<int, int> targetLoc = getTaskLoc(j);
            cntTaskNum++;
            hasTask[targetLoc.first][targetLoc.second] = true;
        }
    int cnt = 0;
    for (int i = 0; i < agentNum; ++i)
    {
        int dx[4] = {-1, 1, 0, 0};
        int dy[4] = {0, 0, -1, 1};
        // check if agent i can reach some point at some time under constraints
        vector<vector<int>> vit(rowNum, vector<int>(colNum, -1));
        std::queue<pair<pair<int, int>, int>> q;
        if (mainTaskForAgent[i] == -1)
        {
            pair<int, int> startLoc = getAgentLoc(i);
            q.push(make_pair(startLoc, 0));
            vit[startLoc.first][startLoc.second] = 0;
        }
        else
        { // consider future agents to go
            if (estFinTime[i] <= futureSteps)
            {
                int curTask = mainTaskForAgent[i];
                pair<int, int> startLoc = taskTrajInfo[curTask][taskLoc[curTask] + estFinTime[i]].loc;
                q.push(make_pair(startLoc, estFinTime[i]));
                vit[startLoc.first][startLoc.second] = estFinTime[i];
            }
            else
            {
                continue;
            }
        }
        ++cnt;
        vector<vector<bool>> unvitTask = hasTask;
        int remainTaskNum = cntTaskNum;
        while (!q.empty())
        {
            pair<int, int> curLoc = q.front().first;
            int curTime = q.front().second;
            // cout << "cur:" << curLoc.first << "," << curLoc.second << ":" << curTime << endl;
            q.pop();
            if (curTime >= longestTime)
            {
                continue;
            }
            // move
            for (int dir = 0; dir < 4; ++dir)
                if (curLoc.first + dx[dir] >= 0 && curLoc.first + dx[dir] < rowNum && curLoc.second + dy[dir] >= 0 && curLoc.second + dy[dir] < colNum)
                {
                    pair<int, int> nxtLoc = make_pair(curLoc.first + dx[dir], curLoc.second + dy[dir]);
                    if (vit[nxtLoc.first][nxtLoc.second] == -1)
                    {
                        vit[nxtLoc.first][nxtLoc.second] = curTime + 1;
                        if (unvitTask[nxtLoc.first][nxtLoc.second])
                        {
                            unvitTask[nxtLoc.first][nxtLoc.second] = false;
                            remainTaskNum--;
                        }
                        q.push(make_pair(nxtLoc, curTime + 1));
                    }
                }
            if (remainTaskNum <= 0)
            {
                // all task are visited
                // cout << "!!\n";
                break;
            }
        }
        // get distance
        for (int j = 0; j < taskNum; ++j)
            if (!isTaskFinished(j) && !isTaskRunning(j))
            {
                pair<int, int> targetLoc = getTaskLoc(j);
                dis[i][j] = vit[targetLoc.first][targetLoc.second];
            }
    }
}

int AgentAssigner::simpleH(int px, int py, int qx, int qy)
{
    return abs(px - qx) + abs(py - qy);
}

void AgentAssigner::cntDisFullAStar(vector<vector<int>> &dis, const int longestTime, const vector<int> &mainTaskForAgent,
                                    const vector<vector<unordered_set<int>>> &constraintMap, const vector<int> &estFinTime)
{
    dis = vector<vector<int>>(agentNum, vector<int>(taskNum, -1));
    vector<pair<int, XY>> tasks;
    for (int j = 0; j < taskNum; ++j)
        if (!isTaskFinished(j) && !isTaskRunning(j))
        {
            tasks.push_back({j, getTaskLoc(j)});
        }
    int cnt = 0;
    for (int i = 0; i < agentNum; ++i)
        if (mainTaskForAgent[i] == -1 || estFinTime[i] <= futureSteps)
        {
            int dx[4] = {-1, 1, 0, 0};
            int dy[4] = {0, 0, -1, 1};
            std::priority_queue<Node> q;
            for (auto task : tasks)
            {
                unordered_set<pair<pair<int, int>, int>> vit;
                int tx = task.second.first;
                int ty = task.second.second;
                if (mainTaskForAgent[i] == -1)
                {
                    pair<int, int> startLoc = getAgentLoc(i);
                    int sx = startLoc.first, sy = startLoc.second;
                    q.push(Node(sx, sy, 0, simpleH(sx, sy, tx, ty)));
                    vit.insert({{sx, sy}, 0});
                }
                else
                {
                    int curTask = mainTaskForAgent[i];
                    pair<int, int> startLoc = taskTrajInfo[curTask][taskLoc[curTask] + estFinTime[i]].loc;
                    int sx = startLoc.first, sy = startLoc.second;
                    q.push(Node(sx, sy, estFinTime[i], estFinTime[i] + simpleH(sx, sy, tx, ty)));
                    vit.insert({{sx, sy}, estFinTime[i]});
                }

                while (!q.empty())
                {
                    Node cur = q.top();
                    q.pop();
                    if (cur.x == tx && cur.y == ty)
                    {
                        dis[i][task.first] = cur.t;
                        break;
                    }
                    // move
                    for (int dir = 0; dir < 4; ++dir)
                        if (cur.x + dx[dir] >= 0 && cur.x + dx[dir] < rowNum && cur.y + dy[dir] >= 0 && cur.y + dy[dir] < colNum)
                        {
                            Node nxt(cur.x + dx[dir], cur.y + dy[dir], cur.t + 1, cur.t + 1 + simpleH(cur.x + dx[dir], cur.y + dy[dir], tx, ty));
                            if (!vit.count({{nxt.x, nxt.y}, nxt.t}) && !constraintMap[nxt.x][nxt.y].count(nxt.t))
                            {
                                q.push(nxt);
                                vit.insert({{nxt.x, nxt.y}, nxt.t});
                            }
                        }
                    Node nxt(cur.x, cur.y, cur.t + 1, cur.t + 1 + simpleH(cur.x, cur.y, tx, ty));
                    if (!vit.count({{cur.x, nxt.y}, nxt.t}) && !constraintMap[nxt.x][nxt.y].count(nxt.t))
                    {
                        q.push(nxt);
                        vit.insert({{nxt.x, nxt.y}, nxt.t});
                    }
                }
            }
        }
}

void AgentAssigner::cntDisSimpleH(vector<vector<int>> &dis, const vector<int> &mainTaskForAgent, const vector<int> &estFinTime)
{
    vector<vector<bool>> hasTask(rowNum, vector<bool>(colNum, false));
    dis = vector<vector<int>>(agentNum, vector<int>(taskNum, -1));
    int cntTaskNum = 0;
    for (int j = 0; j < taskNum; ++j)
        if (!isTaskFinished(j) && !isTaskRunning(j))
        {
            pair<int, int> targetLoc = getTaskLoc(j);
            for (int i = 0; i < agentNum; ++i)
                if (mainTaskForAgent[i] == -1)
                {
                    pair<int, int> startLoc = getAgentLoc(i);
                    dis[i][j] = abs(startLoc.first - targetLoc.first) + abs(startLoc.second - targetLoc.second);
                }
                else if (estFinTime[i] <= futureSteps)
                {
                    pair<int, int> startLoc = getAgentLoc(i);
                    dis[i][j] = abs(startLoc.first - targetLoc.first) + abs(startLoc.second - targetLoc.second) + estFinTime[i];
                }
        }
}

// count distance between idle agents and tasks and match
void AgentAssigner::cntDisMatch(string matchType, vector<vector<int>> &dis, const int longestTime, const vector<int> &mainTaskForAgent,
                                const vector<vector<unordered_set<int>>> &constraintMap, const vector<int> &estFinTime, vector<int> &match, vector<int> &priority)
{
    // count minimum distance between idle agents and tasks(-1 for not reachable)

    priority.clear();
    priority.resize(agentNum, 0);
    auto t0 = std::chrono::system_clock::now();
    cntDisWOT(dis, longestTime, mainTaskForAgent, estFinTime);
    auto t1 = std::chrono::system_clock::now();
    tt0 += t1 - t0;
    if (printSome)
        for (int i = 0; i < agentNum; ++i)
        {
            cout << "dis from" << i << ":";
            for (int j = 0; j < taskNum; ++j)
            {
                cout << "(" << j << " " << dis[i][j] << ") ";
            }
            cout << endl;
        }

    // update distance based on available tasks & agents
    int avail_agent_num;
    int avail_task_num;
    if (HUNGARIAN == 1 || HUNGARIAN == 2)
    {
        vector<int> unavail_Tasks;
        int finish_num = numTaskFinished();
        int running_num = numTaskRunning();
        cout << "cntDisMatch task : ";
        for (int i = 0; i < taskNum; ++i)
        {
            if (isTaskFinished(i) || isTaskRunning(i) || (taskHasDep(i, -1, -1) && HUNGARIAN == 2))
            {
                unavail_Tasks.push_back(i);
            }
            else
            {
                cout << i << " ";
            }
        }
        avail_task_num = taskNum - unavail_Tasks.size();
        cout << endl;
        cout << " taskNum " << taskNum << " finished " << finish_num << " running_num " << running_num << " unavail_Tasks " << unavail_Tasks.size() << endl;
        vector<int> unavail_Agents;
        cout << "cntDisMatch UNAVAIL agent : ";
        for (auto agentTask : continueAgentTask)
        {
            unavail_Agents.push_back(agentTask.first);
            cout << agentTask.first << " ";
        }
        cout << endl;
        avail_agent_num = agentNum - unavail_Agents.size();
        for (int i : unavail_Agents)
        {
            for (int j = 0; j < taskNum; ++j)
            {
                dis[i][j] = -1;
            }
        }
        for (int j : unavail_Tasks)
        {
            for (int i = 0; i < agentNum; ++i)
            {
                dis[i][j] = -1;
            }
        }
    }

    if (HUNGARIAN == 2)
    {
        match.resize(agentNum, -1);
        for (auto agentTask : continueAgentTask)
        {
            match[agentTask.first] = agentTask.second;
            cout << " continue match agent " << agentTask.first << " to task " << agentTask.second << endl;
        }
        int round_num = min(avail_agent_num, avail_task_num);
        for (int i = 0; i < round_num; ++i)
        {
            // get the min valid in dis except -1
            int min_dis = INT_MAX;
            int min_agent = -1;
            int min_task = -1;
            for (int j = 0; j < agentNum; ++j)
            {
                for (int k = 0; k < taskNum; ++k)
                {
                    if (dis[j][k] != -1 && dis[j][k] < min_dis)
                    {
                        min_dis = dis[j][k];
                        min_agent = j;
                        min_task = k;
                    }
                }
            }
            // update match & dis
            for (int j = 0; j < agentNum; ++j)
            {
                dis[j][min_task] = -1;
            }
            for (int k = 0; k < taskNum; ++k)
            {
                dis[min_agent][k] = -1;
            }
            match[min_agent] = min_task;
            cout << "match agent " << min_agent << " to task " << min_task << " isTaskRunning " << isTaskRunning(min_task) << " isTaskFinished " << isTaskFinished(min_task) << " hasDep " << taskHasDep(min_task, -1, -1) << endl;
        }
    }
    else
    {
        roundBasedMatch(dis, match, mainTaskForAgent, estFinTime, priority);
        // for the continue carrying agent task, update the match
        if (HUNGARIAN == 1)
        {
            for (auto agentTask : continueAgentTask)
            {
                match[agentTask.first] = agentTask.second;
            }
        }
        for (int i = 0; i < agentNum; ++i)
        {
            if ( match[i] != -1){
                cout << "match agent " << i << " to task " << match[i] << " isTaskRunning " << isTaskRunning(match[i]) << " isTaskFinished " << isTaskFinished(match[i]) << " hasDep " << taskHasDep(match[i], -1, -1) << endl;
            }
            else{
                cout << "match agent " << i << " to task " << match[i] << endl;
            }
        }
    }

    // if (balancedMatch && !roundedMatch)
    // {
    //     updateDisWithSimuWait(dis);
    //     Matcher matcher(dis);
    //     matcher.BestMatch(match);
    // }
    // else if (roundedMatch)
    // {
    //     roundBasedMatch(dis, match, mainTaskForAgent, estFinTime, priority);
    // }
    // else
    // {

    // }

    auto t2 = std::chrono::system_clock::now();
    tt1 += t2 - t1;
}

// match round by round
void AgentAssigner::roundBasedMatch(vector<vector<int>> &dis, vector<int> &match, const vector<int> &mainTaskForAgent,
                                    const vector<int> &estFinTime, vector<int> &priority)
{
    match.resize(agentNum, -1);
    // vector<bool>needMatch(agentNum, false); // didn't used
    int remainAgent = 0;
    cout << "carrying agent : ";
    for (int i = 0; i < agentNum; ++i)
    {
        if (mainTaskForAgent[i] == -1 || estFinTime[i] <= futureSteps)
        {
            // needMatch[i] = true;
            ++remainAgent;
        }
        if (mainTaskForAgent[i] != -1)
        {
            cout << i << "( carrying " << mainTaskForAgent[i] << " estFinTime[i] " << estFinTime[i] << " ) ";
        }
    }
    cout << endl;
    // if(printSome)cout << "match " << remainAgent << " agents" << endl;
    unordered_set<int> tasks;
    for (int i = 0; i < taskNum; ++i)
    {
        if (!isTaskRunning(i) && !isTaskFinished(i))
        {
            tasks.insert(i);
        }
    }
    vector<int> curTaskLoc = taskLoc;
    int roundNum = 0;
    vector<int> earliestDis(taskNum, -1);

    // debug TODO del
    cout << "## task : ";
    for (auto temp : tasks)
    {
        cout << temp << " ";
    }
    cout << endl;

    while (!tasks.empty() && remainAgent > 0)
    {
        unordered_set<int> curRoundTask;
        for (auto j : tasks)
        { // add tasks without dependency
            if (!curTaskHasDep(j, -1, -1, curTaskLoc))
            {
                curRoundTask.insert(j);
            }
        }

        // debug TODO del
        cout << "### round " << roundNum << " tasks.size() " << tasks.size() << " remainAgent " << remainAgent << " curRoundTask ";
        for (auto temp : curRoundTask)
        {
            cout << temp << " ";
        }
        cout << endl;
        // debug TODO del

        if (curRoundTask.empty()) // simulation 
        {   // push every task to its range
            bool movable = true;
            while (movable)
            {
                movable = false;
                for (int j = 0; j < taskNum; ++j)
                {
                    if (!tasks.count(j))
                    {
                        if (curTaskLoc[j] < taskTrajInfo[j].size() - 1 && !curTaskHasDep(j, -1, -1, curTaskLoc))
                        {
                            ++curTaskLoc[j];
                            movable = true;
                        }
                    }
                }
            }
            for (auto j : tasks)
            { // add tasks without dependency
                if (!curTaskHasDep(j, -1, -1, curTaskLoc))
                {
                    curRoundTask.insert(j);
                }
            }
        }
        if (curRoundTask.empty())
        {   
            // still not exist, then add tasks whose dependency is running/to run
            for (auto j : tasks)
            {
                bool dependCur = false;
                for (auto &dep : taskTrajInfo[j][taskLoc[j] + 1].deps)
                {
                    if (tasks.count(dep.first))
                    {
                        dependCur = true;
                    }
                }
                if (!dependCur)
                {
                    curRoundTask.insert(j);
                }
            }
        }
        // if (printSome)cout << "find will no dep tasks " << curRoundTask.size() << endl;
        if (curRoundTask.empty())
        { // still not exist, add cycles
            for (auto j : tasks)
            {
                if (curTaskOnlyDirectDep(j, curTaskLoc))
                {
                    curRoundTask.insert(j);
                }
            }
        }
        for (auto task : curRoundTask)
        {
            tasks.erase(task);
        }
        // cout << curRoundTask.size() <<" "<<tasks.size()<< endl;
        vector<int> curRoundTaskLoc = curTaskLoc;

        int debug = 0;
        vector<vector<int>> curDis = dis;
        for (int j = 0; j < taskNum; ++j)
        {
            if (!curRoundTask.count(j))
            {
                debug++;
                for (int i = 0; i < agentNum; ++i)
                {
                    curDis[i][j] = -1;
                }
            }
            else
            {
                if (timeAsDis)
                {
                    for (int i = 0; i < agentNum; ++i)
                        if (dis[i][j] >= 0)
                        {
                            curDis[i][j] = max(curDis[i][j], earliestDis[j]);
                        }
                }
                if (effiMatch)
                {
                    for (int i = 0; i < agentNum; ++i)
                        if (dis[i][j] >= 0)
                        {
                            curDis[i][j] = (dis[i][j] * 1000) / (curRoundTaskLoc[j] - taskLoc[j]);
                        }
                }
            }
        }

        // debug TODO del
        cout << "curRoundTask size : " << curRoundTask.size() << " curRoundTask : ";
        for (auto temp : curRoundTask)
        {
            cout << temp << " ";
        }
        cout << endl;
        // debug TODO del

        Matcher matcher(curDis);
        vector<int> curRoundMatch(agentNum, -1);
        matcher.BestMatch(curRoundMatch);
        // debug TODO del

        cout << "### matching result ###" << endl;
        int match_cost = 0;
        for (int i = 0; i < agentNum; ++i)
        {
            cout << "agent " << i << " match task " << curRoundMatch[i] << " running " << isTaskRunning(curRoundMatch[i]) << " finished " << isTaskFinished(curRoundMatch[i]) << endl;
            match_cost += curDis[i][curRoundMatch[i]];
        }
        cout << "match cost " << match_cost << endl;


        for (int i = 0; i < agentNum; ++i)
        {
            if (curRoundMatch[i] >= 0)
            {
                match[i] = curRoundMatch[i];
                priority[i] = -roundNum;
                // cout << "match agent " << i << " with task " << curRoundMatch[i] << endl;
                --remainAgent;
                for (int j = 0; j < taskNum; ++j)
                { // exclude the agent from being matched again
                    dis[i][j] = -1;
                }
            }
        }
        ++roundNum;
        // if(printSome)
        // cout << "match " << curRoundTask.size() << " for round " << roundNum-1 << " remaining task " << tasks.size() << " remaining agent " << remainAgent << endl;
    }
}

// simulate all idle tasks start at the same time, and update dis by their wait time
void AgentAssigner::updateDisWithSimuWait(vector<vector<int>> &dis)
{
    vector<int> simuLoc = taskLoc;
    bool endSimu = false;
    int maxTime = 40;
    int curTime = 0;
    vector<int> nextTask;
    for (int i = 0; i < taskNum; ++i)
        if (agentForTask[i] == -1 && !isTaskFinished(i))
        {
            nextTask.push_back(i);
        }
    set<int> cycleTask;
    vector<vector<int>> taskDis(taskNum, vector<int>(taskNum, 0)); // if task[i][j]>0, then task i shold be earlier than task j for task[i][j] timestamps
    do
    {
        vector<bool> hasDep(taskNum, false);
        vector<int> dirDep(taskNum, -1);
        vector<int> depNum(taskNum, 0);
        for (auto i : nextTask)
        {
            if (simuLoc[i] >= taskTrajInfo[i].size() - 1)
            {
                continue;
            }
            for (auto &dep : taskTrajInfo[i][taskLoc[i] + 1].deps)
                if (agentForTask[dep.first] == -1)
                {
                    if (simuLoc[dep.first] <= dep.second)
                    {
                        if (simuLoc[dep.first] == dep.second)
                        {
                            dirDep[i] = dep.first;
                        }
                        else
                        {
                            hasDep[i] = true;
                            for (int j = 0; j < agentNum; ++j)
                            {
                                taskDis[dep.first][i] = max(taskDis[dep.first][i], dep.second - simuLoc[dep.first] + 1);
                                // cout << dep.first << " to " << i << " add from " << taskDis[dep.first][i] << " to " << dep.second - simuLoc[dep.first] + 1 << "\n";
                                // dis[j][i] = max(dis[j][i], dep.second - simuLoc[dep.first] + dis[j][dep.first] + 1);
                            }
                        }
                        depNum[i]++;
                    }
                }
        }
        // dep num > 1 --> not considered as dir dep
        for (int i = 0; i < taskNum; ++i)
            if (depNum[i] != 1 && dirDep[i] != -1)
                dirDep[i] = -1;
        vector<int> suspends, runs;
        vector<vector<int>> cycles = checkNonCycle(dirDep, runs, suspends);
        for (auto i : suspends)
        {
            hasDep[i] = true;
            for (int j = 0; j < agentNum; ++j)
            {
                taskDis[dirDep[i]][i] = max(taskDis[dirDep[i]][i], 1);
            }
        }
        // delay cycles' start later
        for (auto cycle : cycles)
        {
            for (auto i : cycle)
            {
                cycleTask.insert(i);
            }
        }

        for (int i = 0; i < taskNum; ++i)
            if (agentForTask[i] == -1 && !hasDep[i])
            {
                simuLoc[i]++;
            }
        for (auto i : runs)
        {
            simuLoc[i]++;
        }
        maxTime--;
    } while (!endSimu && maxTime);
    vector<vector<int>> edges;
    vector<vector<int>> newEdges;
    vector<int> clrs;
    vector<vector<int>> revClrs;
    edges.resize(taskNum);
    for (int i = 0; i < taskNum; ++i)
    {
        for (int j = 0; j < taskNum; ++j)
        {
            if (taskDis[i][j] > 0)
            {
                // cout << i << "->"<<j << endl;
                edges[i].push_back(j);
            }
        }
    }
    Grapher grapher(edges);
    grapher.SCC(clrs, newEdges);
    revClrs.resize(newEdges.size());
    /*for (int i = 0; i < newEdges.size(); ++i) {
        for (int j = 0; j < newEdges[i].size(); ++j) {
            cout << i << "!" << newEdges[i][j] << endl;
        }
    }
    for (int i = 0; i < clrs.size(); ++i) {
        cout << i << "!!!" << clrs[i] << endl;
    }
    cout << "???";*/
    for (int i = 0; i < taskNum; ++i)
    {
        revClrs[clrs[i]].push_back(i);
    }
    vector<int> inNum(newEdges.size(), 0); // for toposort
    std::queue<int> q;
    for (int i = 0; i < newEdges.size(); ++i)
    {
        for (int j = 0; j < newEdges[i].size(); ++j)
        {
            ++inNum[newEdges[i][j]];
        }
    }
    for (int i = 0; i < newEdges.size(); ++i)
    {
        if (inNum[i] == 0)
        {
            q.push(i);
        }
    }
    while (!q.empty())
    {
        int cur = q.front();
        q.pop();
        // add dis for cycles
        for (auto u : revClrs[cur])
        {
            if (cycleTask.count(u))
            {
                for (int j = 0; j < agentNum; ++j)
                {
                    dis[j][u] = max(dis[j][u], 999);
                }
            }
        }

        for (auto i : newEdges[cur])
        {
            int curDis = 0;
            for (auto u : revClrs[cur])
            {
                for (auto v : revClrs[i])
                {
                    curDis = max(curDis, taskDis[u][v]);
                }
            }
            if (curDis > 0)
            {
                for (int j = 0; j < agentNum; ++j)
                {
                    for (auto u : revClrs[cur])
                    {
                        for (auto v : revClrs[i])
                            if (dis[j][v] != -1)
                            {
                                dis[j][v] = max(dis[j][v], dis[j][u] + curDis);
                            }
                    }
                }
            }
            --inNum[i];
            if (inNum[i] == 0)
            {
                q.push(i);
            }
        }
    }
}

// increase loc of a task by one step
void AgentAssigner::incTaskLoc(int taskId)
{
    cout << "inc one step for " << taskId << " from step " << taskLoc[taskId] << " to " << taskLoc[taskId] + 1 << endl;
    int passed_vID = taskStep2id[make_tuple(taskId, taskLoc[taskId])];
    int curr_vID = taskStep2id[make_tuple(taskId, taskLoc[taskId] + 1)];
    curr_graph.removeNode(passed_vID); // remove the passed node
    auto to_nodes = curr_graph.fromTo[curr_vID];
    for (auto to_node : to_nodes) // update type 2 edges
    {
        int curr_taskID = get<0>(id2taskStep[to_node]);
        if (curr_taskID == taskId)
        {
            continue;
        }
        curr_graph.removeEdge(curr_vID, to_node);
    }

    ++taskLoc[taskId];
    // cout << " succ"<<endl;
}
// check whethre one task is running by an agent
bool AgentAssigner::isTaskRunning(int taskId)
{
    // cout << "check run for " << taskId;
    // cout << " is " << agentForTask[taskId] << endl;
    return agentForTask[taskId] != -1;
}
// check whether one task has finished
bool AgentAssigner::isTaskFinished(int taskId)
{
    // cout << "check fin for " << taskId << ": " << taskLoc[taskId] << " " << taskTrajInfo[taskId].size() - 1 << endl;
    return taskLoc[taskId] == taskTrajInfo[taskId].size() - 1;
}
// get the number of task finished
int AgentAssigner::numTaskFinished()
{
    int res = 0;
    for (int i = 0; i < taskNum; ++i)
    {
        if (isTaskFinished(i))
        {
            ++res;
        }
    }
    return res;
}

int AgentAssigner::numTaskRunning()
{
    int res = 0;
    for (int i = 0; i < taskNum; ++i)
    {
        if (isTaskRunning(i))
        {
            ++res;
        }
    }
    return res;
}

// check if one task still have unresolved dependency
// priorAgent is guranteed to walk to priorGoal without dep collision
bool AgentAssigner::taskHasDep(int taskId, int priorTask, int priorGoal)
{
    return curTaskHasDep(taskId, priorTask, priorGoal, taskLoc);
}

bool AgentAssigner::curTaskHasDep(int taskId, int priorTask, int priorGoal, const vector<int> &curTaskLoc)
{
    // cout << taskId << " at " << taskLoc[taskId] + 1 << " of " << taskTrajInfo[taskId].size() << endl;
    if (curTaskLoc[taskId] == taskTrajInfo[taskId].size() - 1)
    {
        return false;
    }
    bool hasDep = false;
    for (auto &dep : taskTrajInfo[taskId][curTaskLoc[taskId] + 1].deps)
    {
        if (curTaskLoc[dep.first] <= dep.second)
        {
            if (printAll)
                cout << "(" << taskId << "," << curTaskLoc[taskId] + 1 << ") dep (" << dep.first << "," << dep.second << ")" << endl;
            // cout << taskId << " dep " << dep.first << endl;
            hasDep = true;
        }
    }
    return hasDep;
}

// check if one task has only one dep that is just at the critical location, and return the direct dep id, otherwise -1
int AgentAssigner::taskOnlyDirectDep(int taskId)
{
    return curTaskOnlyDirectDep(taskId, taskLoc);
}

// use to check if the task and it's depending task can move together
int AgentAssigner::curTaskOnlyDirectDep(int taskId, const vector<int> &curTaskLoc)
{
    // return -1; // TODO del
    int depId = -1;
    for (auto &dep : taskTrajInfo[taskId][curTaskLoc[taskId] + 1].deps)
    {
        if (curTaskLoc[dep.first] == dep.second)
        { // if dependent task current location is the same as the dep location
            // cout << taskId << " directly dep " << dep.first << endl;
            depId = dep.first;
        }
        else if (curTaskLoc[dep.first] < dep.second)
        { // dep not direct
            return -1;
        }
    }
    return depId;
}

bool AgentAssigner::readMapFile(std::string &file, std::vector<std::vector<int>> &map)
{
    freopen(file.c_str(), "r", stdin);
    // pass info
    for (int i = 0; i < 4; ++i)
    {
        scanf("%[^\n]", &buff);
        getchar();
    }

    memset(buff, 0, sizeof(buff));
    map.clear();
    // read map
    while (scanf("%s", buff) != EOF)
    {
        getchar();
        int len = strlen(buff);
        if (printAll)
            printf("%d:%s\n", len, buff);
        if (len == 0)
            break;
        std::vector<int> line;
        for (int i = 0; i < len; ++i)
        {
            if (buff[i] == '.')
            {
                line.push_back(0);
            }
            else if (buff[i] == '@')
            {
                line.push_back(1);
            }
            else
            {
                line.push_back(2);
            }
        }
        map.push_back(line);
    }
    fclose(stdin);
    // check size
    rowNum = map.size();
    colNum = map[0].size();
    for (int i = 1; i < rowNum; ++i)
    {
        if (map[i].size() != map[i - 1].size())
        {
            return false;
        }
    }
    if (rowNum == 0 || colNum == 0)
    {
        return false;
    }
    return true;
}

bool AgentAssigner::writeMapFile(std::string &file, std::vector<std::vector<bool>> &map)
{
    freopen(file.c_str(), "w", stdout);
    printf("t o\nh h\nh h\nm\n");
    for (int i = 0; i < rowNum; ++i)
    {
        for (int j = 0; j < map[i].size(); ++j)
        {
            if (map[i][j])
                printf("@");
            else
                printf(".");
        }
    }
    fclose(stdout);
    return true;
}

bool AgentAssigner::readTaskFile(std::string &file, std::vector<std::pair<std::pair<int, int>, std::pair<int, int>>> &task,
                                 std::vector<std::pair<int, int>> &agent)
{
    std::ifstream infile(file);
    if (!infile.is_open())
    {
        std::cerr << "Unable to open file: " << file << std::endl;
        return false;
    }

    std::string line;
    // read task
    std::getline(infile, line);
    taskNum = std::stoi(line);
    if (printAll)
        std::cout << "!" << taskNum << "\n"
                  << file << std::endl;

    for (int i = 0; i < taskNum; ++i)
    {
        std::getline(infile, line);
        std::istringstream iss(line);
        int sx, sy, gx, gy;
        iss >> sx >> sy >> gx >> gy;
        if (printAll)
            std::cout << i << ": " << sx << " " << sy << " " << gx << " " << gy << std::endl;
        task.emplace_back(std::make_pair(std::make_pair(sx, sy), std::make_pair(gx, gy)));
    }

    // read agent
    std::getline(infile, line); // skip the title line
    for (int i = 0; i < agentNum; ++i)
    {
        std::getline(infile, line);
        std::istringstream iss(line);
        std::string temp;
        int sx, sy;
        for (int j = 0; j < 4; ++j)
        {
            iss >> temp; // skip the first 4 items
        }
        iss >> sx >> sy;
        if (printAll)
            std::cout << sx << " " << sy << std::endl;
        agent.emplace_back(std::make_pair(sx, sy));
    }

    infile.close();

    // check size
    if (agentNum == 0 || taskNum == 0)
    {
        return false;
    }
    return true;
}

bool AgentAssigner::writeAgentFile(std::string &file, std::vector<std::pair<std::pair<int, int>, std::pair<int, int>>> &agent)
{
    freopen(file.c_str(), "w", stdout);
    printf("version 1\n");
    for (int i = 0; i < agent.size(); ++i)
    {
        printf("0\tr\t0\t0\t%d\t%d\t%d\t%d\t999.999\t",
               agent[i].first.first, agent[i].first.second,
               agent[i].second.first, agent[i].second.second);
    }
    fclose(stdout);
    return true;
}

void AgentAssigner::printInfo(std::vector<std::vector<bool>> &map,
                              std::vector<std::pair<std::pair<int, int>, std::pair<int, int>>> &task,
                              std::vector<std::pair<int, int>> &agent)
{
    printf("map: %d %d\n", rowNum, colNum);
    for (int i = 0; i < rowNum; ++i)
    {
        for (int j = 0; j < map[i].size(); ++j)
        {
            printf("%d ", map[i][j] == 1);
        }
        printf("\n");
    }
    printf("task: %d\n", taskNum);
    for (int i = 0; i < task.size(); ++i)
    {
        printf("%d %d %d %d\n", task[i].first.first, task[i].first.second,
               task[i].second.first, task[i].second.second);
    }
    printf("agent: %d\n", agentNum);
    for (int i = 0; i < agent.size(); ++i)
    {
        printf("%d %d\n", agent[i].first, agent[i].second);
    }
    return;
}

bool AgentAssigner::Switchable(int taskID, vector<int> curTaskLoc)
{

    cout << " tying to swtich for task " << taskID << " at step " << curTaskLoc[taskID] + 1 << endl;
    if (curTaskLoc[taskID] + 1 == taskTrajInfo[taskID].size() - 1)
    { // all other task must pass it's end location first
        return false;
    }

    DirectedGraph copiedGraph = curr_graph; // Uses the copy constructor
    int ori_to_TaskID = taskID;
    int ori_to_TaskStep = curTaskLoc[taskID] + 1; // try to free the next location
    int ori_to_vID = taskStep2id[make_tuple(taskID, ori_to_TaskStep)];
    auto from_nodes_vID = copiedGraph.toFrom[ori_to_vID];

    for (auto ori_from_vID : from_nodes_vID)
    {
        int ori_from_TaskID = get<0>(id2taskStep[ori_from_vID]);
        int ori_from_TaskStep = get<1>(id2taskStep[ori_from_vID]);

        if (ori_from_TaskID == ori_to_TaskID)
        { // same task skip
            continue;
        }

        cout << "precedent (ori_from_TaskID) task " << ori_from_TaskID << " at step " << ori_from_TaskStep - 1 << "( now reach step " << curTaskLoc[ori_from_TaskID] << " )" << endl;
        if (ori_from_TaskStep <= curTaskLoc[ori_from_TaskID])
        {
            cout << "Error : " << " ori_from_TaskStep " << ori_from_TaskStep << " curTaskLoc[ori_from_TaskID] " << curTaskLoc[ori_from_TaskID] << endl;
        }

        if (ori_from_TaskStep - 1 <= curTaskLoc[ori_from_TaskID] || isTaskRunning(ori_from_TaskID) || isTaskFinished(ori_from_TaskID) || agentForTask[ori_from_TaskID] != -1)
        {
            cout << "switch FAIL: ori_from_TaskStep - 1 " << ori_from_TaskStep - 1 << " curTaskLoc[ori_from_TaskID] " << curTaskLoc[ori_from_TaskID] << " isTaskRunning(ori_from_TaskID) " << isTaskRunning(ori_from_TaskID) << " isTaskFinished(ori_from_TaskID) " << isTaskFinished(ori_from_TaskID) << " agentForTask[ori_from_TaskID] " << agentForTask[ori_from_TaskID] << endl;
            return false;
        }
        int new_from_vertexID = taskStep2id[make_tuple(ori_to_TaskID, ori_to_TaskStep + 1)];
        int new_to_vertexID = taskStep2id[make_tuple(ori_from_TaskID, ori_from_TaskStep - 1)];

        copiedGraph.removeEdge(ori_from_vID, ori_to_vID);
        copiedGraph.addEdge(new_from_vertexID, new_to_vertexID);
        if (copiedGraph.hasCycleFromNode(new_from_vertexID))
        {
            cout << " switch FAIL : cycle detected" << endl;
            return false;
        }
        cout << "original dependency : " << "( " << ori_from_TaskID << " step " << ori_from_TaskStep << " ) --> " << " ( task " << ori_to_TaskID << " step " << ori_to_TaskStep << " ) "
             << "can switch to " << " ( task " << ori_to_TaskID << " step " << ori_to_TaskStep + 1 << " ) --> " << " ( task " << ori_from_TaskID << " step " << ori_from_TaskStep - 1 << " ) " << endl;
    }

    curr_graph = copiedGraph;

    auto deps = taskTrajInfo[taskID][ori_to_TaskStep].deps;

    // udpate the taskTrajInfo
    for (auto dep : deps)
    {
        if (dep.second < curTaskLoc[dep.first])
        { // already passed the dep step
            continue;
        }
        auto it = std::find(taskTrajInfo[taskID][ori_to_TaskStep].deps.begin(), taskTrajInfo[taskID][ori_to_TaskStep].deps.end(), dep);
        taskTrajInfo[taskID][ori_to_TaskStep].deps.erase(it);
        auto new_dep = make_pair(taskID, ori_to_TaskStep);
        if (std::find(taskTrajInfo[dep.first][dep.second].deps.begin(), taskTrajInfo[dep.first][dep.second].deps.end(), new_dep) == taskTrajInfo[dep.first][dep.second].deps.end())
        {
            taskTrajInfo[dep.first][dep.second].deps.emplace_back(new_dep);
        }
    }

    return true;
}

int AgentAssigner::getFinishTime(int taskID, vector<int> &curTaskLoc)
{
    int finishTime;
    for (int j = taskLoc[taskID] + 1; j <= taskTrajInfo[taskID].size() - 1; j++)
    {
        finishTime = j;
        bool hasDep = false;
        for (auto &dep : taskTrajInfo[taskID][j].deps)
        {
            if (curTaskLoc[dep.first] <= dep.second)
            {
                return finishTime - 1;
            }
        }
    }
    return finishTime;
}

pair<int, int> AgentAssigner::getSatTime(int currTaskID)
{

    int satTime = 0;
    int satisfied = 1;
    for (auto one_dep : taskTrajInfo[currTaskID][taskLoc[currTaskID]].deps)
    {
        if (trajStep_Sat[make_pair(one_dep.first, one_dep.second)] == -1)
        { // not yet passed
            satisfied = 0;
        }
        satTime = max(satTime, trajStep_Sat[make_pair(one_dep.first, one_dep.second)]);
    }
    return make_pair(satTime, satisfied);
}