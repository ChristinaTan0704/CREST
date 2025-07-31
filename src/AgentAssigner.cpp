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
#include "TPG.h"
#include <random>
#include <chrono>

int findLastIndex(const vector<std::tuple<XY, int, int, int>> &vec)
{
    for (int i = vec.size() - 1; i >= 0; --i)
    {
        if (std::get<1>(vec[i]) >= 0)
        {
            return i;
        }
    }
    return -1; // Return -1 if no such index is found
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
    program_start_time = std::chrono::system_clock::now();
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
    // add safe locations
    for (auto oneAgent : agent)
    {
        lowMap[oneAgent.first][oneAgent.second] = true;
        parkLoc.push_back(oneAgent);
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
    init_sol_time = std::chrono::duration<double>(std::chrono::system_clock::now() - start).count();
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
    solutionIndex.clear();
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
            if (print_debug) cout << " ori " << j << " " << 0 << " new " << j << " " << simplified.size() - 1 << endl;
            for (size_t i = 1; i < innerVec.size(); ++i)
            {
                // If current element is the same as the last one in simplified, skip
                if (innerVec[i] == simplified.back())
                {
                    oriTaskStep2simpTaskStep[make_pair(j, i)] = make_tuple(j, simplified.size() - 1);
                    if (print_debug) cout << " ori " << j << " " << i << " new " << j << " " << simplified.size() - 1 << endl;
                    continue;
                }
                else
                {
                    simplified.push_back(innerVec[i]);
                    oriTaskStep2simpTaskStep[make_pair(j, i)] = make_tuple(j, simplified.size() - 1);
                    if (print_debug) cout << " ori " << j << " " << i << " new " << j << " " << simplified.size() - 1 << endl;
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

        for (int j = 0; j < rawSolution[i].size(); ++j)
        {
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

                            if (find(taskTrajInfo[pointLID][pointLTime].deps.begin(), taskTrajInfo[pointLID][pointLTime].deps.end(), make_pair(pointRID, pointRTime)) == taskTrajInfo[pointLID][pointLTime].deps.end())
                            {
                                taskTrajInfo[pointLID][pointLTime].deps.emplace_back(make_pair(pointRID, pointRTime));
                            }

                            if (TRAJ_SIMPLIFY)
                            {
                                auto simp_pointL = oriTaskStep2simpTaskStep[make_pair(pointLID, pointLTime)];
                                auto simp_pointR = oriTaskStep2simpTaskStep[make_pair(pointRID, pointRTime)];
                                if (find(simp_taskTrajInfo[get<0>(simp_pointL)][get<1>(simp_pointL)].deps.begin(), simp_taskTrajInfo[get<0>(simp_pointL)][get<1>(simp_pointL)].deps.end(), make_pair(get<0>(simp_pointR), get<1>(simp_pointR))) != simp_taskTrajInfo[get<0>(simp_pointL)][get<1>(simp_pointL)].deps.end())
                                {
                                    if (print_debug) cout << "Already added dep " << get<0>(simp_pointL) << " at time " << get<1>(simp_pointL) << " to " << get<0>(simp_pointR) << " at time " << get<1>(simp_pointR) << endl;
                                    continue;
                                }
                                
                                if (find(simp_taskTrajInfo[get<0>(simp_pointL)][get<1>(simp_pointL)].deps.begin(), simp_taskTrajInfo[get<0>(simp_pointL)][get<1>(simp_pointL)].deps.end(), make_pair(get<0>(simp_pointR), get<1>(simp_pointR))) == simp_taskTrajInfo[get<0>(simp_pointL)][get<1>(simp_pointL)].deps.end())
                                {
                                    simp_taskTrajInfo[get<0>(simp_pointL)][get<1>(simp_pointL)].deps.emplace_back(make_pair(get<0>(simp_pointR), get<1>(simp_pointR)));
                                }
                                if (print_debug) cout << "ori dep " << pointLID << " at time " << pointLTime << " to " << pointRID << " at time " << pointRTime << endl;
                                if (print_debug) cout << "new dep " << get<0>(simp_pointL) << " at time " << get<1>(simp_pointL) << " to " << get<0>(simp_pointR) << " at time " << get<1>(simp_pointR) << endl;
                            }
                            else
                            {
                                trajStep_Sat[make_pair(pointRID, pointRTime)] = INT_MAX;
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

    // initilize trajStep_Sat
    for (int i = 0; i < taskTrajInfo.size(); ++i)
    {
        trajStep_Sat[make_pair(i, 0)] = 0;   // the first step is always satisfied
        for (int j = 1; j < taskTrajInfo[i].size(); ++j)
        {
            trajStep_Sat[make_pair(i, j)] = INT_MAX;
        }
    }

    // initilize graph vertexID
    int vertexID = 0;
    for (int i = 0; i < simp_rawSolution.size(); ++i)
    {
        for (int j = 0; j < simp_rawSolution[i].size(); ++j)
        {
            taskStep2id[make_tuple(i, j)] = vertexID;
            id2taskStep[vertexID] = make_tuple(i, j);
            cout << "vertexID " << vertexID << " task " << i << " step " << j << " loc " << " [ " << simp_rawSolution[i][j].first << ", " << simp_rawSolution[i][j].second << " ] " << endl;
            vertexID += 1;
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
                        if (print_debug) cout << i << " at time " << j << " share same loc with " << dep.first << " at time" << dep.second << endl;
                        dep_edge_num += 1;
                        if (dep.second + 1 >= taskTrajInfo[dep.first].size())
                        {
                            cout << "Error dep " << i << " at time " << j << " depends on " << dep.first << " at time" << dep.second << " taskTrajInfo[dep.first].size() " << taskTrajInfo[dep.first].size() << endl;
                        }
                        int fromID = taskStep2id[make_tuple(dep.first, dep.second + one_robust_offset)];
                        int toVertexID = taskStep2id[make_tuple(i, j)];
                        curr_graph.addEdge(fromID, toVertexID);
                    }
                }
        }
    }

    // if (print_debug)
    // {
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
    // }

    // initilize variables
    agentIdle = vector<bool>(agentNum, false);
    taskStopStep.resize(taskNum, 0);
    agent_avail_time.resize(agentNum, 0);
    task_avail_time.resize(taskNum);
    agent_prePaths.resize(agentNum);
    agent_assignTask.resize(agentNum, -1);
    agentPickupLen.resize(agentNum, 0);
    agentCarryLen.resize(agentNum, 0);
    agentDummyLen.resize(agentNum, 0);
    agent_Paths.resize(agentNum);
    agent_prePaths.resize(agentNum);
    agentCarryingStep.resize(agentNum);
    agentRelease.resize(agentNum, false);
    taskPlannedStep.resize(taskNum, 0);
    for (int i = 0; i < agentNum; ++i)
    {
        avail_agents.insert(i);
    }
    for (int i = 0; i < taskNum; ++i)
    {
        if (!taskHasDep(i) && !isTaskFinished(i))
        {
            task_avail_time[i] = 0;
            avail_tasks.insert(i);
        }
        else
        {
            task_avail_time[i] = INT_MAX;
        }
    }

    if (curr_graph.hasCycle())
    {
        cout << "Error : Initial graph has cycle" << endl;
        exit(1);
    }
    else
    {
        cout << "Good, initial graph has no cycle" << endl;
    }

    for (int i = 0; i < agentNum; ++i)
    {
        resultTrack.push_back(vector<std::tuple<XY, int, int, int>>(1, std::make_tuple(parkLoc[i], -2, -1, -1)));
    }

    lowMap_with_shelves = lowMap; // save the map with shelves
    for (auto oneAgent : agent)
    {
        lowMap_with_shelves[oneAgent.first][oneAgent.second] = true;
    }
    for (int shelf_i = 0; shelf_i < taskNum; ++shelf_i)
    {
        if (isTaskFinished(shelf_i)){
            finished_shelves.insert(shelf_i);
            auto shelf_loc = taskTrajInfo[shelf_i].back().loc;
            lowMap_with_shelves[shelf_loc.first][shelf_loc.second] = true; 
        }
    }

    cout << "num of depedency edges " << dep_edge_num << endl;
    cout << "preplan done" << endl;
    initTime = std::chrono::system_clock::now() - start;
    cout << "initTime " << std::chrono::duration<double>(std::chrono::system_clock::now() - program_start_time).count() << " seconds" << endl;
    init_time = std::chrono::duration<double>(std::chrono::system_clock::now() - start).count();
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
                if (!curTaskHasDep(i, curTaskLoc))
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
        if (isTaskRunning(e[now]) && !taskHasDep(e[now]))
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
            if (cnt < e.size() && isTaskRunning(now) && !taskHasDep(now))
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
                }
                if (i > 0 && resultTrack[j][i] == resultTrack[k][i - 1] && resultTrack[j][i - 1] == resultTrack[k][i])
                {
                    cout << "track has edge collision at time " << i << " between " << j << " and " << k << endl;
                }
            }
        }
    }
    return true;
}

int AgentAssigner::simpleH(int px, int py, int qx, int qy)
{
    return abs(px - qx) + abs(py - qy);
}

// increase loc of a task by one step
void AgentAssigner::incTaskLoc(int taskId)
{
    cout << "inc one step for " << taskId << " from step " << taskLoc[taskId] << " to " << taskLoc[taskId] + 1 << endl;
    int passed_vID = taskStep2id[make_tuple(taskId, taskLoc[taskId])];
    int curr_vID = taskStep2id[make_tuple(taskId, taskLoc[taskId] + 1)];
    curr_graph.removeNode(passed_vID); // remove the passed node
    if (print_debug)
        cout << " remove node of task " << taskId << " step " << taskLoc[taskId] << endl;

    if (taskLoc[taskId] + 1 < taskTrajInfo[taskId].size() - 1) // if not the last step (last step don't have any to nodes)
    {
        auto to_nodes = curr_graph.fromTo.at(curr_vID);
        for (auto to_node : to_nodes) // update type 2 edges
        {
            int curr_taskID = get<0>(id2taskStep[to_node]);
            if (curr_taskID == taskId)
                continue;
            curr_graph.removeEdge(curr_vID, to_node);
            if (print_debug)
                cout << " remove edge  curr_vID  " << curr_vID << " to_node " << to_node << endl;
        }
    }

    taskLoc[taskId]++;

    if (taskLoc[taskId] == taskTrajInfo[taskId].size() - 1) // if task is finished
    {
        curr_graph.removeNode(curr_vID); // remove the last vertex
        if (print_debug)
            cout << " remove last node of task " << taskId << " step " << taskLoc[taskId] << endl;
        finished_shelves.insert(taskId); // add to finished shelves
        lowMap_with_shelves[taskTrajInfo[taskId].back().loc.first][taskTrajInfo[taskId].back().loc.second] = true; // mark the shelf as finished
    }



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
bool AgentAssigner::taskHasDep(int taskId)
{
    return curTaskHasDep(taskId, taskLoc);
}

bool AgentAssigner::curTaskHasDep(int taskId, const vector<int> &curTaskLoc)
{
    if (curTaskLoc[taskId] == taskTrajInfo[taskId].size() - 1)
    {
        return false;
    }
    bool hasDep = false;
    for (auto &dep : taskTrajInfo[taskId][curTaskLoc[taskId] + 1].deps)
    {
        if (dep.second + 1 != taskTrajInfo[dep.first].size() - 1 || curTaskLoc[dep.first] < dep.second + one_robust_offset) 
        {
            if (printAll)
                cout << "(" << taskId << "," << curTaskLoc[taskId] + 1 << ") dep (" << dep.first << "," << dep.second << " / " << curTaskLoc[dep.first] << ")" << endl;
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
            if (buff[i] == '.' || buff[i] == 'R')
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

// returns true if there's no cycle or only one cycle
// SwitchVertex will switch all the type-2 in_edges of (taskID, taskStep); so the original cycle must be broken; but there could be new cycles introduced by other task's dependencies
bool AgentAssigner::SwitchVertex(DirectedGraph &copiedGraph, vector<int> &cycle, int taskID, int taskStep, vector<pair<int,int>> & added_fromTo_edge, vector<pair<int,int>> & removed_fromTo_edge)
{

    int ori_to_TaskID = taskID;
    int ori_to_TaskStep = taskStep; // try to free the next location
    int ori_to_vID = taskStep2id[make_tuple(taskID, ori_to_TaskStep)];
    cout << "switch vertex " << ori_to_vID << " for task " << taskID << " at step " << taskStep << endl;
    
    auto from_nodes_vID = copiedGraph.toFrom.at(ori_to_vID);
    bool succ = true;
    int num_of_cycle = 0;
    int num_type1_edge = 0;

    if (print_debug){
        cout << "from_nodes_vID :";
        for (auto vID : from_nodes_vID)
        {
            cout << vID << "(task " << get<0>(id2taskStep[vID]) << " step " << get<1>(id2taskStep[vID]) << ") ";
        }
        cout << "deps : ";
        for (auto dep : taskTrajInfo[taskID][taskStep].deps)
        {
            cout << "(task " << dep.first << " step " << dep.second << " SAT " << trajStep_Sat[make_pair(dep.first ,dep.second)] << ") ";
        }
        cout << endl;
    }

    for (auto ori_from_vID : from_nodes_vID)
    {
        if (print_debug)
            cout << "from node " << ori_from_vID << endl;
        int ori_from_TaskID = get<0>(id2taskStep[ori_from_vID]);
        int ori_from_TaskStep = get<1>(id2taskStep[ori_from_vID]);

        if (ori_from_TaskID == ori_to_TaskID)
        { // same task skip type-1 edge
            num_type1_edge++;
            continue;
        }

        // cout << "new precedent (ori_from_TaskID) task " << ori_from_TaskID << " at step " << ori_from_TaskStep - 1 << "( now reach step " << taskLoc[ori_from_TaskID] << " )" << endl;
        if (ori_from_TaskStep <= taskLoc[ori_from_TaskID]) // when from task reach ori_from_TaskStep; the  type-2 edge should be removed
        {
            cout << "Error : " << " ori_from_TaskStep " << ori_from_TaskStep << " taskLoc[ori_from_TaskID] " << taskLoc[ori_from_TaskID] << endl;
        }

        if (!preSwitchCheck(ori_from_TaskID, ori_from_TaskStep, ori_to_TaskID, ori_to_TaskStep))
        {
            cout << " preSwitchCheck failed " << endl;
            return false;
        }

        int new_from_vertexID = taskStep2id[make_tuple(ori_to_TaskID, ori_to_TaskStep + one_robust_offset)];
        int new_to_vertexID = taskStep2id[make_tuple(ori_from_TaskID, ori_from_TaskStep - one_robust_offset)];

        copiedGraph.removeEdge(ori_from_vID, ori_to_vID);
        copiedGraph.addEdge(new_from_vertexID, new_to_vertexID);
        added_fromTo_edge.push_back(make_pair(new_from_vertexID, new_to_vertexID));
        removed_fromTo_edge.push_back(make_pair(ori_from_vID, ori_to_vID));
        auto get_cycle_start = std::chrono::system_clock::now();
        auto cycles = copiedGraph.getCycleInGraph(new_from_vertexID);
        debug_time["SWITCH -- switch vertex -- getCycle "] += std::chrono::duration<double>(std::chrono::system_clock::now() - get_cycle_start).count();
        if (cycles.size() > 0 && num_of_cycle == 0)
        {
            // auto cycles = copiedGraph.getCycleInGraph(new_from_vertexID);
            if (cycles.size() > 1)
            {
                cout << " switch FAIL : more than one cycle detected : " << cycles.size() << endl;
                if (print_debug)
                {
                    for (auto one_cycle : cycles)
                    {
                        cout << "cycle : ";
                        for (auto node : one_cycle)
                        {
                            cout << node << " ";
                        }
                        cout << endl;
                    }
                }
                return false;
            }
            else if (cycles.size() == 1)
            { // get the cycle and try to break it later on
                cycle = cycles[0];

                if (print_debug)
                { 
                    auto debug_cycles = copiedGraph.getAllCycles();
                    cout << "debug_cycles size : " << debug_cycles.size() << endl;
                    for (auto one_cycle : debug_cycles)
                    {
                        cout << "debug cycle : ";
                        for (auto node : one_cycle)
                        {
                            cout << node << " ";
                        }
                        cout << endl;
                    }
                    cout << " found the first cycle : ";
                for (auto node : cycle)
                {
                    cout << node << " ";
                }
                cout << endl;

                if (cycle.size() <= 2)
                {
                    cout << " Warning : cycle size is less than 2 : " << cycle.size() << endl;
                    cycle.push_back(cycle[0]); // add the first node to the end of the cycle
                    if (print_debug)
                    {
                        cout << " add the first node to the end of the cycle : ";
                        for (auto node : cycle)
                        {
                            cout << node << " ";
                        }
                        cout << endl;
                    }
                }
                }

                
            }
            num_of_cycle++;
        }
        else if (cycles.size() > 0 && num_of_cycle >= 1)
        {
            cout << " switch FAIL : another cycle detected" << endl;
            return false;
        }

        cout << "original dependency : " << "( " << ori_from_TaskID << " step " << ori_from_TaskStep << " ) --> " << " ( task " << ori_to_TaskID << " step " << ori_to_TaskStep << " ) "
             << "can switch to " << " ( task " << ori_to_TaskID << " step " << ori_to_TaskStep + 1 << " ) --> " << " ( task " << ori_from_TaskID << " step " << ori_from_TaskStep - 1 << " ) " << endl;
    }

    if (from_nodes_vID.size() == num_type1_edge)
    {
        cout << "switch FAIL : no type 2 edge" << endl;
        return false;
    }

    return succ;
}

// returns true if there's no cycle or only one cycle
bool AgentAssigner::SwitchEdge(DirectedGraph &copiedGraph, vector<int> &cycle, int ori_from_TaskID, int ori_from_TaskStep, int ori_to_TaskID, int ori_to_TaskStep, vector<pair<int,int>> & added_fromTo_edge, vector<pair<int,int>> & removed_fromTo_edge)
{
    int ori_to_vID = taskStep2id[make_tuple(ori_to_TaskID, ori_to_TaskStep)];
    int ori_from_vID = taskStep2id[make_tuple(ori_from_TaskID, ori_from_TaskStep)];
    cout << "switch edge " << ori_from_vID << " (" << ori_from_TaskID << " step " << ori_from_TaskStep << ") --> " << ori_to_vID << " ( " << ori_to_TaskID << " step " << ori_to_TaskStep << ")" << endl;

    if (ori_from_TaskID == ori_to_TaskID)
    {
        // type-1 edge can not be switched
        return false;
    }

    cout << "new precedent (ori_from_TaskID) task " << ori_from_TaskID << " at step " << ori_from_TaskStep - 1 << "( now reach step " << taskLoc[ori_from_TaskID] << " )" << endl;
    if (ori_from_TaskStep <= taskLoc[ori_from_TaskID]) // when from task reach ori_from_TaskStep; the  type-2 edge should be removed
    {
        cout << "Error : " << " ori_from_TaskStep " << ori_from_TaskStep << " taskLoc[ori_from_TaskID] " << taskLoc[ori_from_TaskID] << endl;
    }

    if (!preSwitchCheck(ori_from_TaskID, ori_from_TaskStep, ori_to_TaskID, ori_to_TaskStep))
    {
        cout << " preSwitchCheck failed " << endl;
        return false;
    }

    int new_from_vertexID = taskStep2id[make_tuple(ori_to_TaskID, ori_to_TaskStep + one_robust_offset)];
    int new_to_vertexID = taskStep2id[make_tuple(ori_from_TaskID, ori_from_TaskStep - one_robust_offset)];

    copiedGraph.removeEdge(ori_from_vID, ori_to_vID);
    copiedGraph.addEdge(new_from_vertexID, new_to_vertexID);
    added_fromTo_edge.push_back(make_pair(new_from_vertexID, new_to_vertexID));
    removed_fromTo_edge.push_back(make_pair(ori_from_vID, ori_to_vID));
    auto start_time = std::chrono::system_clock::now();
    auto cycles = copiedGraph.getCycleInGraph(new_from_vertexID);
    debug_time["SWITCH -- switch edge -- getCycle"] +=  std::chrono::duration<double>(std::chrono::system_clock::now() - start_time).count();
    bool succ = false;
    if (cycles.size() > 1)
    {
        cout << " switch FAIL : more than one cycle detected : " << cycles.size() << endl;
        if (print_debug)
        {
            for (auto one_cycle : cycles)
            {
                cout << "cycle : ";
                for (auto node : one_cycle)
                {
                    cout << node << " ";
                }
                cout << endl;
            }
        }
        succ = false;
    }
    else if (cycles.size() == 1)
    { // get the cycle and try to break it later on
        cycle = cycles[0];
        if (cycle.size() <= 2)
        {
            cout << " Warning : cycle size is less than 2 : " << cycle.size() << endl;
            cycle.push_back(cycle[0]); // add the first node to the end of the cycle
            if (print_debug)
            {
                cout << " add the first node to the end of the cycle : ";
                for (auto node : cycle)
                {
                    cout << node << " ";
                }
                cout << endl;
            }
        }
        succ = true;
    }
    else if (cycles.size() == 0)
    {
        
        succ = true;
    }

    cout << "original dependency : " << "( " << ori_from_TaskID << " step " << ori_from_TaskStep << " ) --> " << " ( task " << ori_to_TaskID << " step " << ori_to_TaskStep << " ) "
         << "can switch to " << " ( task " << ori_to_TaskID << " step " << ori_to_TaskStep + 1 << " ) --> " << " ( task " << ori_from_TaskID << " step " << ori_from_TaskStep - 1 << " ) " << endl;

    return succ;
}

bool AgentAssigner::AdvSwitchable(DirectedGraph & graph, int fromTask, int fromTaskStep, int taskID, int taskStep, int depth, vector<pair<pair<int, int>, pair<int, int>>> &updated_task_step, std::unordered_set<std::pair<int, int>, pair_hash_map> & created_edges)
{

    vector<pair<int,int>> added_fromTo_edge;
    vector<pair<int,int>> removed_fromTo_edge;
    // debug_time["SWITCH -- AdvSwitchable -- copyGraph"] += graph.debug_build_time;
    auto part1_start_time = std::chrono::system_clock::now();
    if (print_debug) cout << "AdvSwitchable : tying to swtich for task " << taskID << " at step " << taskStep << " depth " << depth << endl;

    if (print_debug)
    {
        cout << "## Analysis ---- depth " << depth << " : tying to swtich for task " << taskID << " at step " << taskStep << " num_dep " << taskTrajInfo[taskID][taskStep].deps.size() << endl;
        // get some information for switchbale analysis
        int num_task_remaining_deps = 0;
        for (int i = taskLoc[taskID] + 1; i < taskTrajInfo[taskID].size(); ++i)
        {
            if (taskTrajInfo[taskID][i].deps.size() > 0)
            {
                num_task_remaining_deps += taskTrajInfo[taskID][i].deps.size();
            }
        }
        cout << " num_task_remaining_deps " << num_task_remaining_deps;
        cout << " currStep_deps : ";
        for (auto one_dep : taskTrajInfo[taskID][taskStep].deps)
        {
            cout << "( " << one_dep.first << " " << one_dep.second << " curr " << taskLoc[one_dep.first] << " / " << taskTrajInfo[one_dep.first].size() - 1 << " ) ; ";
        }
    }

    if (taskStep == taskTrajInfo[taskID].size() - 1)
    { // all other task must pass it's end location first
        if (print_debug)
            cout << "FAIL : AdvSwitchable: task " << taskID << " at step " << taskStep << " is finished" << endl;
        return false;
    }

    vector<int> cycle;

    if (print_debug) cout << "updated_task_step size is " << updated_task_step.size() << " push_back taskID " << taskID << " taskStep " << taskStep << endl;
    bool succ;
    if (SWITCH == 4 && fromTask != -1 && fromTaskStep != -1)
    {
        auto start_time = std::chrono::system_clock::now();
        succ = SwitchEdge(graph, cycle, fromTask, fromTaskStep, taskID, taskStep, added_fromTo_edge, removed_fromTo_edge);
        debug_time["SWITCH -- switch edge total "] +=  std::chrono::duration<double>(std::chrono::system_clock::now() - start_time).count();
    }
    else
    {
        auto start_time = std::chrono::system_clock::now();
        succ = SwitchVertex(graph, cycle, taskID, taskStep, added_fromTo_edge, removed_fromTo_edge); // returns true if there's no cycle OR only one cycle
        debug_time["SWITCH -- switch vertex total "] +=  std::chrono::duration<double>(std::chrono::system_clock::now() - start_time).count();
    }
    updated_task_step.push_back(make_pair(make_pair(fromTask, fromTaskStep), make_pair(taskID, taskStep))); // push back the current task step
    debug_time["SWITCH -- AdvSwitchable -- part1"] += std::chrono::duration<double>(std::chrono::system_clock::now() - part1_start_time).count();
    
    if (succ && cycle.size() == 0)
    {
        auto part2_start_time = std::chrono::system_clock::now();
        cout << "SUCC SWITCH: no cycle detected ~ depth " << depth << endl;
        if (print_debug)
        {
            auto debug_cycles = graph.getAllCycles();
            cout << "debug_cycles size : " << debug_cycles.size() << endl;
            for (auto one_cycle : debug_cycles)
            {
                cout << "debug cycle : ";
                for (auto node : one_cycle)
                {
                    cout << node << " ";
                }
                cout << endl;
            }
            cout << "debug has cycle : " << graph.hasCycle() << endl;
        }
        debug_time["SWITCH -- AdvSwitchable -- part2"] += std::chrono::duration<double>(std::chrono::system_clock::now() - part2_start_time).count();
        return true;
    }
    else if (succ && cycle.size() > 1)
    { // try to break the cycle
        if (print_debug) cout << "### AdvSwitchable: one cycle detected, try to break edges " << endl;
        for (int idx = 1; idx < cycle.size() - 1; ++idx)
        { // start from 1 to skip the newly added edge
            auto part3_start_time = std::chrono::system_clock::now();
            int fromNode = cycle[idx];
            int toNode = cycle[idx + 1];
            if (created_edges.find({fromNode, toNode}) != created_edges.end())
            {
                if (print_debug) cout << "AdvSwitchable: edge " << fromNode << " to " << toNode << " already created, skip" << endl;
                continue;
            }
            int to_taskID = get<0>(id2taskStep[toNode]);
            int to_taskStep = get<1>(id2taskStep[toNode]);
            int from_taskID = get<0>(id2taskStep[fromNode]);
            int from_taskStep = get<1>(id2taskStep[fromNode]);
            if (to_taskID == from_taskID)
            {
                if (print_debug) cout << "AdvSwitchable: edge " << fromNode << " to " << toNode << " is type 1 edge, skip" << endl;
                continue;
            }
            if (print_debug) cout << "AdvSwitchable: try to break cycle from edge " << fromNode << " ( task " << from_taskID << " step " << from_taskStep << " ) to " << toNode << " ( task " << to_taskID << " step " << to_taskStep << " )" << endl;

            created_edges.insert(make_pair(fromNode, toNode));
            if (depth < switch_depth_threshold)
            {
                debug_time["SWITCH -- AdvSwitchable -- part3"] += std::chrono::duration<double>(std::chrono::system_clock::now() - part3_start_time).count();
                bool succ = AdvSwitchable(graph, from_taskID, from_taskStep, to_taskID, to_taskStep, depth + 1, updated_task_step, created_edges);
                if (succ)
                {
                    return true;
                }
            }else{
                debug_time["SWITCH -- AdvSwitchable -- part3"] += std::chrono::duration<double>(std::chrono::system_clock::now() - part3_start_time).count();
            }
            created_edges.erase(std::make_pair(fromNode, toNode));
        }
    }

    if (print_debug) cout << "pop updated_task_step " << updated_task_step.size() << " taskID " << get<0>(updated_task_step.back().second) << " taskStep " << get<1>(updated_task_step.back().second) << endl;

    updated_task_step.pop_back();
    for (auto one_edge : added_fromTo_edge)
    {
        graph.removeEdge(one_edge.first, one_edge.second);
        if (print_debug) cout << "remove edge " << one_edge.first << " to " << one_edge.second << endl;
    }
    for (auto one_edge : removed_fromTo_edge)
    {
        graph.addEdge(one_edge.first, one_edge.second);
        if (print_debug) cout << "add edge " << one_edge.first << " to " << one_edge.second << endl;
    }
    return false;
}

bool AgentAssigner::SwitchableMain(int taskID, int taskStep)
{

    auto switch_start = std::chrono::system_clock::now();
    bool switch_succ = false;
    switch_count++;
    cout << "########## SWITCH " << SWITCH << " ########## " << endl;

    vector<pair<int, int>> removed_edges; // list of (from_vID, to_vID) edges that are removed
    if (switch_simp_graph && SWITCH != 0)
    {
        // update current graph; remove the passed type 2 edge before agent_planned step
        int carrying_agent = task_carryAgent[taskID];
        int carrying_agent_switchStart_normT = agentPickupLen[carrying_agent] + agentCarryLen[carrying_agent] - release_offset; // the time to start switchable for current agent
        for (int agent_i = 0; agent_i < agentNum; ++agent_i)
        {
            int passed_taskID = agent_assignTask[agent_i];
            if (passed_taskID == -1)
            {
                continue; // skip the agent that is not assigned to any task
            }
            int agent_i_carry_start_normT = agentPickupLen[agent_i];                                              // the start timestep from simulation start time
            int agent_i_carry_end_normT = min(agentPickupLen[agent_i] + agentCarryLen[agent_i] , carrying_agent_switchStart_normT); // the end timestep from simulation start time
            int agent_carrying_steps = agent_i_carry_end_normT - agent_i_carry_start_normT; // how long the agent is carrying the item
            if (print_debug) cout << "carrying_agent " << agent_i << " agent_i " << agent_i << " agent_i_carry_start_normT " << agent_i_carry_start_normT << " agent_i_carry_end_normT " << agent_i_carry_end_normT << " agent_carrying_steps " << agent_carrying_steps << " agentPickuplen " << agentPickupLen[agent_i] << " agentCarryLen " << agentCarryLen[agent_i] << endl;
            if (print_debug)
            { 
                cout << "agent_i " << agent_i << " agentCarryingStep : ";
                for (int i = 0; i < agent_carrying_steps; ++i)
                {
                    cout << agentCarryingStep[agent_i][i] << " --> ";
                }
                cout << endl;
            }

            for (int i = 0; i < agent_carrying_steps; ++i)
            {

                if (agentCarryingStep[agent_i][i] == taskTrajInfo[passed_taskID].size() - 1)
                {
                    continue; // skip the end step
                }

                // the location has not been reached yet, not able to remove the edge, continue
                if (find(agentCarryingStep[agent_i].begin() + i + 1, agentCarryingStep[agent_i].end(),agentCarryingStep[agent_i][i]) != agentCarryingStep[agent_i].end())
                {
                    if (print_debug) cout << "agent " << agent_i << " has not reached the end step for task " << passed_taskID << endl;
                    continue; 
                }

                int passed_step = agentCarryingStep[agent_i][i];

                int passed_from_vID = taskStep2id[make_tuple(passed_taskID, passed_step)];

                auto to_vIDs = curr_graph.fromTo.at(passed_from_vID);
                for (auto one_to : to_vIDs)
                {
                    int to_taskID = get<0>(id2taskStep[one_to]);

                    if (to_taskID == passed_taskID)
                    {
                        continue; // skip type 1 edge
                    }
                    if (find(removed_edges.begin(), removed_edges.end(), make_pair(passed_from_vID, one_to)) == removed_edges.end())
                    {
                        curr_graph.removeEdge(passed_from_vID, one_to);
                        removed_edges.push_back(make_pair(passed_from_vID, one_to));
                        if (print_debug)
                        {
                            cout << "remove edge from " << passed_from_vID << " ( task " << passed_taskID << " step " << passed_step << " ) to " << one_to << " ( task " << to_taskID << " step " << get<1>(id2taskStep[one_to]) << " )" << endl;
                        }
                    }
                    
                }
            }
        }
    }

    if (SWITCH == 0) // switchable not enabled
    {
        switch_succ = false;
    }
    else if (SWITCH == 2 || SWITCH == 3 || SWITCH == 4)
    {
        vector<pair<pair<int, int>, pair<int, int>>> updated_task_step;
        auto start_switchable = std::chrono::system_clock::now();
        std::unordered_set<std::pair<int, int>, pair_hash_map> created_edges;
        bool succ = AdvSwitchable(curr_graph, -1, -1, taskID, taskStep, 0, updated_task_step, created_edges);
        debug_time["SWITCH -- AdvSwitchable"] += std::chrono::duration<double>(std::chrono::system_clock::now() - start_switchable).count();

        if (!succ)
        {
            cout << "AdvSwitchable Finish: non-switchable" << endl;
            switch_succ = false;
        }
        else
        {
            if (print_debug)
            {
                cout << "--- update dep based on updated_task_step, current size : " << updated_task_step.size() << endl;
                for (auto one_task_step : updated_task_step)
                {
                    cout << "from_taskID " << one_task_step.first.first << " from_taskStep " << one_task_step.first.second << " to_taskID " << one_task_step.second.first << " to_taskStep " << one_task_step.second.second << endl;
                }


            }

            if (SWITCH == 2 || SWITCH == 3)
            {
                for (auto one_from_to : updated_task_step)
                {
                    updateNodeDep(one_from_to.second.first, one_from_to.second.second);
                }
            }
            else if (SWITCH == 4)
            {
                auto start_update = std::chrono::system_clock::now();
                for (auto one_from_to : updated_task_step)
                {
                    if (one_from_to.first.first == -1 && one_from_to.first.second == -1)
                    {
                        updateNodeDep(one_from_to.second.first, one_from_to.second.second);
                    }
                    else
                    {
                        updateEdgeDep(one_from_to.first.first, one_from_to.first.second, one_from_to.second.first, one_from_to.second.second);
                    }
                }
                if (print_debug){
                    cout << "remaining dep for task " << taskID << " at step " << taskStep << " size " << taskTrajInfo[taskID][taskStep].deps.size() << endl;
                    for (auto one_dep : taskTrajInfo[taskID][taskStep].deps)
                    {
                        cout << "( task " << one_dep.first << " at step " << one_dep.second << ") ";
                    }
                    cout << endl;
                }

                debug_time["SWITCH -- update result"] += std::chrono::duration<double>(std::chrono::system_clock::now() - start_update).count();
            }

            // update task_avail_time
            for (int i = 0; i < taskNum; ++i)
            {
                if (isTaskFinished(i))
                {
                    continue;
                }
                task_avail_time[i] = getSatTime(i);
                if (print_debug)
                    cout << "task_avail_time[" << i << "] = " << task_avail_time[i] << endl;
            }

            if (print_debug)
            {
                if (curr_graph.hasCycle())
                {
                    cout << "DOUBLE CHECK Error !! : AdvSwitchable Finish: cycle detected" << endl;
                    auto cycles = curr_graph.getAllCycles();
                    for (auto one_cycle : cycles)
                    {
                        cout << "cycle : ";
                        for (auto node : one_cycle)
                        {
                            cout << node << " ";
                        }
                        cout << endl;
                    }
                }
                else
                {
                    cout << "DOUBLE CHECK VALID : AdvSwitchable Finish: no cycle detected" << endl;
                }
            }

            switch_succ = true;
        }
    }
    else if (SWITCH == 1)
    {
        switch_succ = BasicSwitchable(curr_graph, taskID, taskStep);
    }
    else if (SWITCH == 5 || SWITCH == 6)
    {
        vector<pair<pair<int, int>, pair<int, int>>> updated_task_step;
        DirectedGraph copied_graph = curr_graph;
        int trail = 0;
        bool succ = SwitchableBreakCycles(copied_graph, -1, -1, taskID, taskStep, 0, updated_task_step, trail);
        if (succ)
        {
            cout << "SUCC : switch after " << trail << " trails" << endl;
            curr_graph = copied_graph;

            if (print_debug)
            {
                cout << "--- update dep based on updated_task_step, current size : " << updated_task_step.size() << endl;
                for (auto one_task_step : updated_task_step)
                {
                    cout << "from_taskID " << one_task_step.first.first << " from_taskStep " << one_task_step.first.second << " to_taskID " << one_task_step.second.first << " to_taskStep " << one_task_step.second.second << endl;
                }
            }

            for (auto one_from_to : updated_task_step)
            {
                updateEdgeDep(one_from_to.first.first, one_from_to.first.second, one_from_to.second.first, one_from_to.second.second);
            }

            // update task_avail_time
            for (int i = 0; i < taskNum; ++i)
            {
                if (isTaskFinished(i))
                {
                    continue;
                }
                task_avail_time[i] = getSatTime(i);
                if (print_debug)
                    cout << "task_avail_time[" << i << "] = " << task_avail_time[i] << endl;
            }

            if (print_debug)
            {
                if (curr_graph.hasCycle())
                {
                    cout << "DOUBLE CHECK Error !! : AdvSwitchable Finish: cycle detected" << endl;
                    auto cycles = curr_graph.getAllCycles();
                    for (auto one_cycle : cycles)
                    {
                        cout << "cycle : ";
                        for (auto node : one_cycle)
                        {
                            cout << node << " ";
                        }
                        cout << endl;
                    }
                }
                else
                {
                    cout << "DOUBLE CHECK VALID : AdvSwitchable Finish: no cycle detected" << endl;
                }
            }

            switch_succ = true;
        }
    }
    else
    {
        cout << "Error : SWITCH " << SWITCH << " not supported" << endl;
        exit(0);
    }

    if (switch_simp_graph && SWITCH != 0)
    {
        // add the removed edges back
        for (auto one_edge : removed_edges)
        {
            curr_graph.addEdge(one_edge.first, one_edge.second);
            if (print_debug)
            {
                cout << "add back edge from " << one_edge.first << " to " << one_edge.second << endl;
            }
        }
        if (print_debug)
        {
            if (curr_graph.hasCycle()){
                cout << "SWITCH switch_simp_graph Error !! : AdvSwitchable Finish: cycle detected" << endl;
                auto cycles = curr_graph.getAllCycles();
                for (auto one_cycle : cycles)
                {
                    cout << "cycle : ";
                    for (auto node : one_cycle)
                    {
                        cout << node << " ";
                    }
                    cout << endl;
                }
                exit(0);
            }
            
        }
    }

    if (switch_succ)
    {
        switch_succ_count++;
    }
    debug_time["SWITCH -- total"] += std::chrono::duration<double>(std::chrono::system_clock::now() - switch_start).count();

    return switch_succ;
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
                return max(taskLoc[taskID] + 1, finishTime - 1);
            }
        }
    }
    return finishTime;
}

std::pair<int, int> AgentAssigner::getFinishTimeAdv(int agentID, int taskID)
{

    int finishTime;
    int task_wait_time = 0;

    if (agentCarryLen[agentID] > 0) // continue carrying the task
    {
        int pre_task_wait = 0;
        int agent_start_time = sys_time + agent_Paths[agentID].size() - agentDummyLen[agentID] - release_offset;
        int pre_available_time = agent_start_time; // the SYSTEM time time when the agent is available
        int step_avail_time;
        for (int j = taskPlannedStep[taskID] + 1; j <= taskTrajInfo[taskID].size() - 1; j++)
        {
            finishTime = j;
            step_avail_time = max(pre_available_time + 1, getTaskLocAvailTime(taskID, j));
            task_wait_time = max(task_wait_time, step_avail_time - agent_start_time - (j - taskPlannedStep[taskID]));
            if (j == taskPlannedStep[taskID] + 1){
                pre_task_wait = task_wait_time; // the first step wait time
            }
            if (print_debug)
                cout << " task_wait_time " << task_wait_time << " ( " << " step_avail_time " << step_avail_time << " agent_start_time " << agent_start_time << " j " << j << " taskPlannedStep[taskID] " << taskPlannedStep[taskID] << " ) " << endl;
            if (step_avail_time == INT_MAX || (task_wait_time > 0 && task_wait_time - release_offset - pickup_offset >= 0))
            { // at the timestep that agent and try to reach another shelf
                if (print_debug)
                    cout << "stop adding future steps : " << " step_avail_time " << step_avail_time << " sys_time " << sys_time << " task_wait_time " << task_wait_time << " pre_task_wait " << pre_task_wait << endl;
                return {max(finishTime - 1, taskLoc[taskID] + 1), pre_task_wait};
            }
            pre_task_wait = task_wait_time;
        }
    }
    else // switch to the new task
    {
        task_wait_time = max(task_wait_time, task_avail_time[taskID] - sys_time);
        int dis = simpleH(getAgentLoc(agentID).first, getAgentLoc(agentID).second, taskTrajInfo[taskID][taskLoc[taskID]].loc.first, taskTrajInfo[taskID][taskLoc[taskID]].loc.second);
        int pre_available_time = sys_time; // the SYSTEM time time when the agent is available
        int step_avail_time;
        for (int j = taskLoc[taskID] + 1; j <= taskTrajInfo[taskID].size() - 1; j++)
        {
            finishTime = j;
            bool hasDep = false;
            step_avail_time = max(pre_available_time + 1, getTaskLocAvailTime(taskID, j));
            pre_available_time = step_avail_time;
            if (print_debug)
                cout << "task " << taskID << " at step " << j << " has step_avail_time " << step_avail_time << " ( avail_time " << getTaskLocAvailTime(taskID, j) << " sys_time " << sys_time << " ) dis " << dis << " j " << j << " dis + j - taskLoc[taskID] " << dis + j - taskLoc[taskID] << " pre_available_time " << pre_available_time << " ) " << endl;
            // (1) not reachable (2) if the relative time larger than the time needed to reach the next step
            if (step_avail_time == INT_MAX || step_avail_time > sys_time + dis + pickup_offset + j - taskLoc[taskID])
            {
                if (print_debug)
                    cout << "stop adding future steps : " << " step_avail_time " << step_avail_time << " sys_time " << sys_time << " sys_time + dis + j - taskLoc[taskID] " << sys_time + dis + j - taskLoc[taskID] << endl;
                return {max(finishTime - 1, taskLoc[taskID] + 1), task_wait_time};
            }
        }
    }

    return {finishTime, task_wait_time};
}

// return the earlist time that task[currTaskID] can reach the next step (taskLoc[currTaskID] + 1)
int AgentAssigner::getSatTime(int currTaskID)
{
    if (print_debug)
        cout << " getSatTime for task " << currTaskID << " at step " << taskLoc[currTaskID] + 1 << endl;
    if (taskLoc[currTaskID] >= taskTrajInfo[currTaskID].size() && taskTrajInfo[currTaskID].size() != 0)
    {
        cout << "Error : task " << currTaskID << " taskLoc[currTaskID] " << taskLoc[currTaskID] << " taskTrajInfo[currTaskID].size() " << taskTrajInfo[currTaskID].size() << endl;
        exit(1);
    }

    int satTime = 0;
    for (auto one_dep : taskTrajInfo[currTaskID][taskLoc[currTaskID] + 1].deps) // check when can move to the next step (taskLoc[currTaskID] + 1) for currTaskID
    {
        // handling error case
        if (one_dep.second + 1 == taskTrajInfo[one_dep.first].size())
        { // dep is at the end of the trajectory
            cout << "Error : dep is at the end of the trajectory; one_dep.first " << one_dep.first << " one_dep.second " << one_dep.second << endl;
            exit(1);
        }
        if (print_debug)
            cout << " one_dep.first " << one_dep.first << " one_dep.second + 1 " << one_dep.second + 1 << " trajStep_Sat " << trajStep_Sat[make_pair(one_dep.first, one_dep.second + 1)] << " ( now dep " << one_dep.first << " is at step " << taskLoc[one_dep.first] << " ) ";

        satTime = max(satTime, getDepSatTime(one_dep.first, one_dep.second));
        if (print_debug)
            cout << " satTime " << satTime << endl;
        if (satTime == INT_MAX)
        {
            return INT_MAX;
        }
    }
    if (print_debug)
        cout << endl;
    return satTime;
}

bool AgentAssigner::Run()
{

    if (print_debug)
    {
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
    }

    vector<int> agent_task_match;

    int TRAJ_PLAN_OPTION_copy = TRAJ_PLAN_OPTION;
    int SWITCH_copy = SWITCH;
    cout << "graph_size : " << "edge size " << curr_graph.getEdgeCount() << " node size " << id2taskStep.size() << endl;
    

    while (finished_shelves.size() < taskNum)
    {

        double finished_shelves_ratio = (1.0 * finished_shelves.size()) / taskNum;
        if ( finished_shelves_ratio < swtich_replan_start){
            TRAJ_PLAN_OPTION = 0; // no traj plan
            SWITCH = 0;           // no switch
        }
        else{
            TRAJ_PLAN_OPTION = TRAJ_PLAN_OPTION_copy; // reset traj plan option
            SWITCH = SWITCH_copy;                     // reset switch option
        }

        debug_time.clear();
        debug_time["SWITCH -- total"] = 0.0;
        debug_time["SWITCH -- update result"] = 0.0;
        debug_time["SWITCH -- switch edge total "] = 0.0;
        debug_time["SWITCH -- switch vertex total "] = 0.0;
        debug_time["SWITCH -- switch vertex -- getCycle "] = 0.0;
        debug_time["SWITCH -- switch edge -- preSwitchCheck"] = 0.0;
        debug_time["SWITCH -- switch edge -- getCycle"] = 0.0;
        debug_time["SWITCH -- AdvSwitchable"] = 0.0;
        // debug_time["SWITCH -- AdvSwitchable -- copyGraph"] = 0.0;
        debug_time["SWITCH -- AdvSwitchable -- part1"] = 0.0;
        debug_time["SWITCH -- AdvSwitchable -- part2"] = 0.0;
        debug_time["SWITCH -- AdvSwitchable -- part3"] = 0.0;
        debug_time["pathFinding -- total"] = 0.0;
        debug_time["pathFinding -- A*"] = 0.0;
        debug_time["continue moving"] = 0.0;
        auto run_time1 = std::chrono::system_clock::now();
        cout << "current sys_time : " << sys_time + 1 << "=========================" << finished_shelves.size() << "/" << taskNum <<  " finished_ratio" << finished_shelves_ratio << endl;
        if (print_debug)
        {
            for (int i = 0; i < taskNum; ++i)
            {
                if (isTaskFinished(i))
                {
                    cout << "task finished " << i << " at step " << taskLoc[i] << " / " << taskTrajInfo[i].size() - 1 << endl;
                }
                else
                {
                    cout << "task NOT finished " << i << " at step " << taskLoc[i] << " / " << taskTrajInfo[i].size() - 1 << endl;
                }
            }
            cout << endl;
        }

        if (avail_agents.size() > 0)
        {
            auto copid_task_plannedStep = taskPlannedStep; // copy the task planned step
            auto start_time2 = std::chrono::system_clock::now();
            TaskAssignment();
            debug_time["TaskAssignment"] = std::chrono::duration<double>(std::chrono::system_clock::now() - start_time2).count();
            auto run_time2 = std::chrono::system_clock::now();
            PlanPaths();
            debug_time["with_switch_simu"] = std::chrono::duration<double>(std::chrono::system_clock::now() - run_time2).count();
            int carrying_num = std::count_if(agent_task_match.begin(), agent_task_match.end(),[](int val) { return val >= 0; });
            if (taskNum - finished_shelves.size() - carrying_num > 0){ // if there are uncarrying tasks to be finished
                auto run_time3 = std::chrono::system_clock::now();
                trajReplanMain();
                debug_time["with_switch_replan_simu"] = std::chrono::duration<double>(std::chrono::system_clock::now() - run_time3).count();
            }

        }
        auto run_time4 = std::chrono::system_clock::now();
        int move_timestep = MoveAgents();
        
        debug_time["MoveAgents"] = std::chrono::duration<double>(std::chrono::system_clock::now() - run_time4).count();

        cout << "check_TPG_times : " << " TPG_build_count " << TPG_build_count << " TPG_update_count " << TPG_update_count << " TPG_call_time " << TPG_call_time << endl;




        sys_time += move_timestep;

        if (print_debug)
        {
            cout << "move agent for move_timestep : " << move_timestep << endl;
            printTraj();
        }

        debug_time["One_round_total"] = std::chrono::duration<double>(std::chrono::system_clock::now() - run_time1).count();

        // if (print_debug){
        cout << "###### check time #### " << endl;
        for (auto &debug_t : debug_time)
        {
            cout << debug_t.first << " : " << debug_t.second << " seconds" << endl;
        }
        std::time_t now = std::time(nullptr); 
        std::cout << "local_time: " << std::ctime(&now); 
        // }
    }

    // print the result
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
    // printTraj();
    printTrajTillPark();

    return true;
}

// udpate matched result stores in global variable --- agent_assignTask
void AgentAssigner::TaskAssignment()
{

    
    if (print_debug)
    {
        cout << "avail_agents : ";
        for (auto agent_i : avail_agents)
        {
            agent_assignTask[agent_i] = -1;
            cout << agent_i << " ";
        }
        cout << endl;
        cout << "avail_tasks : ";
        for (auto task_i : avail_tasks)
        {
            cout << task_i << " ";
        }
        cout << endl;
    }

    // log the current state if no available agents or tasks
    if ((avail_agents.size() <= 0 || avail_tasks.size() <= 0) && (finished_shelves.size() < taskNum)) 
    {
        cout << "Warning : no available agents or tasks! " << "avail_agents : " << avail_agents.size() << " avail_tasks : " << avail_tasks.size() << endl;
        cout << "agent_assignTask : " << endl;
        for (int i = 0; i < agent_assignTask.size(); ++i)
        {
            cout << "agent " << i << " assigned to task " << agent_assignTask[i] << endl;
        }
        if (avail_tasks.size() <= 0)
        {
            for (int i = 0; i < taskNum; ++i)
            {
                if (!isTaskFinished(i))
                { // only check unfinished tasks
                    cout << "## task " << i << " is not finished" << endl;
                    cout << "task at step " << taskLoc[i] << " / " << taskTrajInfo[i].size() - 1 << " taskHasDep " << taskHasDep(i) << "  task_avail_time[task_i] " << task_avail_time[i] << endl;
                    for (auto dep : taskTrajInfo[i][taskLoc[i]].deps)
                    {
                        if (dep.second < taskLoc[dep.first])
                        {
                            cout << "task " << i << " has dep " << dep.first << " at step " << dep.second << " ( now step " << taskLoc[dep.first] << endl;
                        }
                    }
                }
            }
        }
    }

    vector<int> agent_task_match(agentNum, -1);
    vector<vector<int>> dis = vector<vector<int>>(agentNum, vector<int>(taskNum, -1));
    // create distance matrix for avail_agents and avail_tasks
    for (auto agent_i : avail_agents)
    {
        int last_task = get<2>(resultTrack[agent_i].back());
        for (auto task_j : avail_tasks)
        {
            int dis_ij = abs(getAgentLoc(agent_i).first - getTaskLoc(task_j).first) + abs(getAgentLoc(agent_i).second - getTaskLoc(task_j).second);
            if (task_avail_time[task_j] == INT_MAX)
            {
                cout << "Error : task " << task_j << " is not available" << endl;
            }
            if (task_avail_time[task_j] > sys_time)
            {
                cout << "Warning : task " << task_j << " is available at time " << task_avail_time[task_j] << " > sys_time " << sys_time << endl;
            }
            if (ADV_EST)
            {
                dis[agent_i][task_j] = max(dis_ij, max(0, task_avail_time[task_j] - sys_time - pickup_offset));
            }
            else
            {
                dis[agent_i][task_j] = dis_ij;
            }

            if (task_j != last_task)
            {
                if (last_task != -1)
                {
                    dis[agent_i][task_j] += release_offset; // release the last task
                }
                dis[agent_i][task_j] += pickup_offset; // pick up the different task
            }
        }
    }

    // use estimate finished time for carrying agents
    for (int agent_i = 0; agent_i < agentNum; ++agent_i)
    {
        if (avail_agents.find(agent_i) == avail_agents.end())
        {
            int last_task = get<2>(resultTrack[agent_i].back());
            for (auto task_j : avail_tasks)
            {
                // auto agent_loc = agent_prePaths[agent_i][agentPickupLen[agent_i] + agentCarryLen[agent_i] - 1]; // " -1 " indexing
                auto agent_loc = taskTrajInfo[agent_assignTask[agent_i]][taskPlannedStep[agent_assignTask[agent_i]]].loc;
                // auto agent_loc = taskTrajInfo[agent_assignTask[agent_i]].back().loc;
                // pair<int, int> agent_end_loc = taskTrajInfo[agent_assignTask[agent_i]][taskPlannedStep[agent_assignTask[agent_i]]].loc; // the end location of the task that the agent is carrying
                int dis_ij = abs(agent_loc.first - getTaskLoc(task_j).first) + abs(agent_loc.second - getTaskLoc(task_j).second);
                if (task_avail_time[task_j] == INT_MAX)
                {
                    cout << "Error : task " << task_j << " is not available" << endl;
                }

                if (ADV_EST)
                {

                    // dis[agent_i][task_j] = max((int)(dis_ij + taskTrajInfo[agent_assignTask[agent_i]].size() - 1 - taskLoc[agent_assignTask[agent_i]]), task_avail_time[task_j] - sys_time);
                    // dis[agent_i][task_j] = max(dis_ij + agentPickupLen[agent_i] + agentCarryLen[agent_i] + pickup_offset, task_avail_time[task_j] - sys_time);
                    dis[agent_i][task_j] = max(dis_ij , task_avail_time[task_j] - sys_time - agentPickupLen[agent_i] - agentCarryLen[agent_i] - pickup_offset);
                }
                else
                {
                    dis[agent_i][task_j] = dis_ij + agentPickupLen[agent_i] + agentCarryLen[agent_i] + pickup_offset;
                }
            }
            cout << "agent " << agent_i << " is carrying task " << agent_assignTask[agent_i] << " agentCarryLen " << agentCarryLen[agent_i] << endl;
        }
    }

    // match agents to tasks
    if (OPTION == 0)
    {
        auto matcher = Matcher(dis);
        matcher.KMBestMatch(agent_task_match);
    }
    else if (OPTION == 1)
    {
        agent_task_match = GreedyAssign(dis);
    }
    else if (OPTION == 2)
    {
        agent_task_match = GreedyAssignRoundBase(dis);
    }
    else if (OPTION == 3)
    {
        agent_task_match = HungarianRoundBase(dis);
    }
    else
    {
        cout << "Error : OPTION " << OPTION << " not supported" << endl;
        exit(0);
    }

    // update idle_agents
    idle_agents.clear();
    for (int i : avail_agents)
    {
        if (agent_task_match[i] == -1)
        {
            idle_agents.insert(i);
            cout << "agent " << i << " is idle to parking " << endl;
        }
        else
        {
            agent_assignTask[i] = agent_task_match[i];
            task_carryAgent[agent_task_match[i]] = i;
        }
    }

    if (true) // print_debug
    {
        cout << "## matching result : ( sys_time " << sys_time << " )" << endl;
        for (int i = 0; i < agent_task_match.size(); ++i)
        {
            cout << "agent " << i << " match to task " << agent_task_match[i] << endl;
        }

        cout << "Overall assignment : " << endl;
        for (int i = 0; i < agent_assignTask.size(); ++i)
        {
            if (avail_agents.find(i) != avail_agents.end())
            {
                cout << "avail agent " << i << " match to task " << agent_assignTask[i] << endl;
            }
            else
            {
                cout << "carrying agent " << i << " match to task " << agent_task_match[i] << " -- now carrying task " << agent_assignTask[i] << endl;
            }
        }
        cout << endl;
    }
}

vector<int> AgentAssigner::HungarianRoundBase(vector<vector<int>> dis)
{
    auto dis_copy = dis; // copy the distance matrix to avoid modifying the original one
    int round_num = min(avail_agents.size(), avail_tasks.size());
    // first assign for free agents
    for (int i = 0; i < agentNum; ++i)
    {
        if (avail_agents.find(i) == avail_agents.end())
        {
            for (int j = 0; j < taskNum; ++j)
            {
                dis[i][j] = -1; // set the distance to -1 for non-available agents
            }
        }
    }
    vector<int> avail_match(agentNum, -1);
    auto matcher = Matcher(dis);
    matcher.KMBestMatch(avail_match);

    vector<int> est_match(agentNum, -1);
    // second assign for remaining agents
    for (int i = 0; i < agentNum; ++i)
    {
        if (avail_agents.find(i) == avail_agents.end())
        {
            for (int j = 0; j < taskNum; ++j)
            {
                dis[i][j] = dis_copy[i][j]; // restore the distance for non-available agents
            }
        }
    }

    auto est_matcher = Matcher(dis);
    est_matcher.KMBestMatch(est_match);

    vector<int> match(agentNum, -1);
    for (int i = 0; i < agentNum; ++i)
    {
        if (avail_match[i] != -1)
        {
            match[i] = avail_match[i];
        }
        else
        {
            match[i] = est_match[i];
        }
    }
    return match;
}

vector<int> AgentAssigner::GreedyAssignRoundBase(vector<vector<int>> dis)
{
    auto dis_copy = dis; // copy the distance matrix to avoid modifying the original one
    int round_num = min(avail_agents.size(), avail_tasks.size());
    // first assign for free agents
    for (int i = 0; i < agentNum; ++i)
    {
        if (avail_agents.find(i) == avail_agents.end())
        {
            for (int j = 0; j < taskNum; ++j)
            {
                dis[i][j] = -1; // set the distance to -1 for non-available agents
            }
        }
    }
    vector<int> match(agentNum, -1);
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
        if (min_task != -1 && min_agent != -1)
        {
            for (int j = 0; j < agentNum; ++j)
            {
                dis[j][min_task] = -1;
            }
            for (int k = 0; k < taskNum; ++k)
            {
                dis[min_agent][k] = -1;
            }
            match[min_agent] = min_task;
            cout << "greedy round " << i << " match agent " << min_agent << " to task " << min_task << " isTaskFinished " << isTaskFinished(min_task) << " hasDep " << taskHasDep(min_task) << endl;
        }
    }

    round_num = min(avail_agents.size() - round_num, avail_tasks.size() - round_num);
    round_num = max(round_num, 0); // ensure round_num is not negative
    // second assign for remaining agents
    for (int i = 0; i < agentNum; ++i)
    {
        if (avail_agents.find(i) == avail_agents.end())
        {
            for (int j = 0; j < taskNum; ++j)
            {
                dis[i][j] = dis_copy[i][j]; // restore the distance for non-available agents
            }
        }
    }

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
        if (min_task != -1 && min_agent != -1)
        {
            for (int j = 0; j < agentNum; ++j)
            {
                dis[j][min_task] = -1;
            }
            for (int k = 0; k < taskNum; ++k)
            {
                dis[min_agent][k] = -1;
            }
            match[min_agent] = min_task;
            cout << "greedy round " << i << " match agent " << min_agent << " to task " << min_task << " isTaskFinished " << isTaskFinished(min_task) << " hasDep " << taskHasDep(min_task) << endl;
        }
    }

    return match;
}

vector<int> AgentAssigner::GreedyAssign(vector<vector<int>> dis)
{

    int round_num = min(agentNum, (int)(avail_tasks.size()));
    vector<int> match(agentNum, -1);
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
        if (min_task != -1 && min_agent != -1)
        {
            for (int j = 0; j < agentNum; ++j)
            {
                dis[j][min_task] = -1;
            }
            for (int k = 0; k < taskNum; ++k)
            {
                dis[min_agent][k] = -1;
            }
            match[min_agent] = min_task;
            cout << "greedy round " << i << " match agent " << min_agent << " to task " << min_task << " isTaskFinished " << isTaskFinished(min_task) << " hasDep " << taskHasDep(min_task) << endl;
        }
    }
    return match;
}

vector<int> AgentAssigner::GetPriority()
{
    vector<int> priority;
    if (PRIORITY == 0)
    {
        std::copy(avail_agents.begin(), avail_agents.end(), std::back_inserter(priority));
        std::shuffle(priority.begin(), priority.end(), g);
    }
    return priority;
}

void AgentAssigner::PlanPaths()
{

    UpdatableAgentHeap heap(heap_threshold);
    vector<int> heap_agents;
    for (int agent_id = 0; agent_id < agentNum; ++agent_id)
    {
        if (idle_agents.find(agent_id) != idle_agents.end())
        {
            if (print_debug)
                cout << "agent " << agent_id << " is idle to parking " << endl;
            continue;
        }
        // available and assigned agent
        if (avail_agents.find(agent_id) != avail_agents.end())
        {
            heap.push({agent_id, 0, true, 0});
        }
        // previously assigned agent
        else
        {
            heap.push({agent_id, (int)agent_Paths[agent_id].size() - agentDummyLen[agent_id] - release_offset, true, 0});
        }
        heap_agents.push_back(agent_id);
    }

    // plan paths for non-idle agent (agent that has a task)
    set<int> finished_agents;
    while (heap.top().movable != false)
    {
        if (print_debug)
            heap.print_heap();

        AgentTime replan_agent = heap.top();
        int agentID = replan_agent.agentId;
        int taskID = agent_assignTask[agentID];
        int failed_count = replan_agent.fail_count;

        // if the end point is already the end of the trajectory; not movable and skip
        if (taskPlannedStep[taskID] >= taskTrajInfo[taskID].size() - 1)
        {
            heap.update({agentID, replan_agent.time, false, failed_count+1});
            finished_agents.insert(agentID);
            if (print_debug)
                cout << "BREAK : " << "agent " << agentID << " is carrying task  " << agent_assignTask[agentID] << " to the end " << taskPlannedStep[taskID] << " / " << taskTrajInfo[taskID].size() - 1 << endl;
            continue;
        }

        int next_step_avail_time = (int)getTaskLocAvailTime(taskID, taskPlannedStep[taskID] + 1);
        int next_step_earlist_reach_time = (int)(sys_time + agent_Paths[agentID].size() - agentDummyLen[agentID] - release_offset + 1);

        // IF end point can continue ; end time should available at the time arrived at that location ; "pickup_offset + release_offset" is beucase allowing the task to hold and wait, if it's (pickup_offset + release_offset) timestep we can already relase and pickup a nearby task
        if (print_debug)
        {
            cout << "CONTINUE CHECK : agentID " << agentID << " taskID " << taskID << " taskPlannedStep[taskID] " << taskPlannedStep[taskID] << endl;
            cout << "next_step_avail_time " << next_step_avail_time << " next_step_earlist_reach_time " << next_step_earlist_reach_time << "( taskID " << taskID << " sys_time " << sys_time << " agent_Paths[agentID].size()" << agent_Paths[agentID].size() << " agentDummyLen " << agentDummyLen[agentID] << " agentCarryLen " << agentCarryLen[agentID] << " release_offset " << release_offset << " )" << endl;
        }

        if ((agentCarryLen[agentID] > 0 && next_step_avail_time <= next_step_earlist_reach_time) || (avail_agents.find(agentID) != avail_agents.end() && agentCarryLen[agentID] == 0)) // if end point is available OR it's the task assigned to a free agent
        {
            auto start_time_1 = std::chrono::system_clock::now();
            if (print_debug)
                cout << "PlanPaths: TRY  CONTINUE ON END POINT avail " << (avail_agents.find(agentID) != avail_agents.end()) << endl;
            int succ = SingleAgentPlanPathAdv(agentID, taskID);
            if (succ)
            {
                heap.makeAllMovable(finished_agents);
                int agent_time = agent_Paths[agentID].size() - agentDummyLen[agentID] - release_offset;
                heap.update({agentID, agent_time, false, failed_count+1});
            }
            else
            {
                cout << "PlanPaths: not successfully planned path for agent " << agentID << " taskID " << taskID << " at step " << taskPlannedStep[taskID] << endl;
                heap.update({agentID, replan_agent.time, false, failed_count+1});
            }
            debug_time["continue moving"] += std::chrono::duration<double>(std::chrono::system_clock::now() - start_time_1).count();
        }
        // If end point is blocked
        // else if (agentCarryLen[agentID] > 0 && (next_step_avail_time == INT_MAX) && SwitchableMain(taskID, taskPlannedStep[taskID] + 1))
        // {
        //     if (print_debug)
        //         cout << "PlanPaths: TRY  CONTINUE ON SWITCHED POINT " << " agentID " << agentID << " taskID " << taskID << " taskPlannedStep[taskID] " << taskPlannedStep[taskID] << endl;
        //     int succ = SingleAgentPlanPathAdv(agentID, taskID);
        //     if (succ)
        //     {
        //         heap.makeAllMovable(finished_agents);
        //         int agent_time = agent_Paths[agentID].size() - agentDummyLen[agentID] - release_offset;
        //         heap.update({agentID, agent_time, false, failed_count+1});
        //     }
        //     else
        //     {
        //         cout << "PlanPaths: not successfully planned path for agent " << agentID << " taskID " << taskID << " at step " << taskPlannedStep[taskID] << endl;
        //         heap.update({agentID, replan_agent.time, false, failed_count+1});
        //     }
        // }
        else
        {// skip
            if (print_debug)
                cout << "PlanPaths: BREAK : " << "agent " << agentID << " is carrying task " << agent_assignTask[agentID] << " till step " << taskPlannedStep[taskID] << " / " << taskTrajInfo[taskID].size() - 1 << endl;
            heap.update({agentID, replan_agent.time, false, failed_count+1});
        }
    }
    
}

bool AgentAssigner::SingleAgentPlanPath(int agentID, int taskID)
{
    auto start_time = std::chrono::system_clock::now();
    vector<XY> pickupPath;
    vector<XY> futureShelfTraj;
    vector<pair<XY, int>> futureTraj_loc_step;
    vector<XY> dummyPath;
    vector<XY> full_path;

    auto last_info = resultTrack[agentID].back();
    auto last_task_step = make_pair(get<1>(last_info), get<3>(last_info));

    // check if need to release previous task frist
    int AGENT_STATE = 0; // (0) agent to pickup the first task; (1) agent continue pickup
    // agent_start_time_norm need to be consistent with the time in constraint table; A* timestep 0 is the at agent_Paths[agentID][0]; "-1" because the index start from 0
    int agent_start_time_norm = max(0, (int)agent_Paths[agentID].size() - agentDummyLen[agentID] - release_offset - 1);
    XY agent_curr_loc;
    if (agentCarryLen[agentID] > 0)
    {
        AGENT_STATE = 1;
        if (print_debug)
            cout << " AGENT_STATE " << AGENT_STATE << " agent " << agentID << " continue carrying the same task " << taskID << " at step " << taskPlannedStep[taskID] << endl;
        agent_curr_loc = agent_Paths[agentID][agent_start_time_norm];
    }
    else
    {
        if (print_debug)
            cout << " AGENT_STATE " << AGENT_STATE << " agent " << agentID << " start moving to task " << taskID << " at step " << taskPlannedStep[taskID] << endl;
        agent_curr_loc = get<0>(last_info);
    }
    cout << "## plan path for agent " << agentID << " ( AGENT_STATE " << AGENT_STATE << " avail " << (avail_agents.find(agentID) != avail_agents.end()) << " ) at " << agent_curr_loc.first << ", " << agent_curr_loc.second << " to task " << taskID << " at " << taskLoc[taskID] << endl;

    // estimate future path & first_goal_loc
    XY first_goal_loc;
    int trajFinsihTime = 0;
    int carrying_task_wait_time = 0;
    if (taskID != -1)
    {
        auto info = getFinishTimeAdv(agentID, taskID);
        if (print_debug)
            cout << "getFinishTimeAdv : taskID " << taskID << " trajFinsihTime " << info.first << " carrying_task_wait_time " << info.second << endl;
        trajFinsihTime = info.first;
        carrying_task_wait_time = info.second; // for carrying agent will hold the shelf for task_earlist_start_time_norm step; for free agents will start carrying the shelf after task_earlist_start_time_norm
        for (int j = taskPlannedStep[taskID]; j <= trajFinsihTime; ++j)
        {
            futureShelfTraj.push_back(taskTrajInfo[taskID][j].loc);
            futureTraj_loc_step.push_back(make_pair(taskTrajInfo[taskID][j].loc, j));
        }
        if (AGENT_STATE == 0)
        {
            first_goal_loc = getTaskLoc(taskID);
        }
        else
        {
            first_goal_loc = taskTrajInfo[taskID][taskPlannedStep[taskID]].loc;
        }

        if (print_debug)
        { 
            cout << "Init : futureShelfTraj : ";
            for (auto &loc : futureShelfTraj)
            {
                cout << loc.first << "," << loc.second << "-->";
            }
            cout << endl;
        }
    }
    else
    {
        first_goal_loc = parkLoc[agentID];
    }

    if (print_debug && futureShelfTraj.size() <= 1)
    {
        cout << "futureShelfTraj.size() <= 1 taskHasDep " << taskID << " : " << taskHasDep(taskID) << endl;
    }

    if (futureShelfTraj.size() <= 1){
        return false;
    }

    vector<pair<pair<XY, XY>, int>> constraints; // for cbs
    bool succ;

    if (AGENT_STATE == 0) // pickup the first task
    {
        // future trajectory = pickup + shelf + release
        int task_earlist_start_time_norm = max(0, task_avail_time[taskID] - sys_time);
        for (int i = 0; i < pickup_offset; i++)
        {
            futureShelfTraj.insert(futureShelfTraj.begin(), taskTrajInfo[taskID][taskLoc[taskID]].loc);
            futureTraj_loc_step.insert(futureTraj_loc_step.begin(), make_pair(taskTrajInfo[taskID][taskLoc[taskID]].loc, taskLoc[taskID]));
        }
        for (int i = 0; i < release_offset; i++)
        {
            futureShelfTraj.push_back(taskTrajInfo[taskID][trajFinsihTime].loc);
            futureTraj_loc_step.push_back(make_pair(taskTrajInfo[taskID][trajFinsihTime].loc, trajFinsihTime));
        }
        constraints = build_constraint_table(agent_start_time_norm, agentID);
        if (print_debug)
            cout << "agent " << agentID << " agent_start_time_norm " << agent_start_time_norm << " task_earlist_start_time_norm " << task_earlist_start_time_norm << endl;
        auto run_time1 = std::chrono::system_clock::now();
        succ = cbs.SingleAgentMLAStar(lowMap, agent_curr_loc, first_goal_loc, agentID, futureShelfTraj, parkLoc, constraints, pickupPath, dummyPath, task_earlist_start_time_norm, agent_start_time_norm);
        debug_time["pathFinding -- A*"] += std::chrono::duration<double>(std::chrono::system_clock::now() - run_time1).count();
    }
    else if (AGENT_STATE == 1 && carrying_task_wait_time < 2)
    {                                                             // continue carrying the same task
        int task_earlist_start_time_norm = agent_start_time_norm; // for carrying task it just start from the agent start time step
        // future trajectory = holding (for task_earlist_start_time_norm) + shelf + release
        for (int i = 0; i < carrying_task_wait_time; i++)
        {
            if (print_debug)
                cout << "futureShelfTraj instert carrying_task_wait_time : " << taskTrajInfo[taskID][taskPlannedStep[taskID]].loc.first << "," << taskTrajInfo[taskID][taskPlannedStep[taskID]].loc.second << endl;
            futureShelfTraj.insert(futureShelfTraj.begin(), taskTrajInfo[taskID][taskPlannedStep[taskID]].loc);
            futureTraj_loc_step.insert(futureTraj_loc_step.begin(), make_pair(taskTrajInfo[taskID][taskPlannedStep[taskID]].loc, taskPlannedStep[taskID]));
        }
        for (int i = 0; i < release_offset; i++)
        {
            if (print_debug)
                cout << "futureShelfTraj push_back release_offset : " << taskTrajInfo[taskID][trajFinsihTime].loc.first << "," << taskTrajInfo[taskID][trajFinsihTime].loc.second << endl;
            futureShelfTraj.push_back(taskTrajInfo[taskID][trajFinsihTime].loc);
            futureTraj_loc_step.push_back(make_pair(taskTrajInfo[taskID][trajFinsihTime].loc, trajFinsihTime));
        }
        constraints = build_constraint_table(agent_start_time_norm, agentID);
        if (print_debug)
            cout << "agent " << agentID << " agent_start_time_norm " << agent_start_time_norm << " carrying_task_wait_time " << carrying_task_wait_time << endl;
        auto run_time1 = std::chrono::system_clock::now();
        succ = cbs.SingleAgentMLAStar(lowMap, agent_curr_loc, first_goal_loc, agentID, futureShelfTraj, parkLoc, constraints, pickupPath, dummyPath, task_earlist_start_time_norm, agent_start_time_norm);
        debug_time["pathFinding -- A*"] += std::chrono::duration<double>(std::chrono::system_clock::now() - run_time1).count();
    }
    else
    {
        cout << "Error : AGENT_STATE " << AGENT_STATE << " agentID " << agentID << " taskID " << taskID << endl;
        exit(1);
    }

    if (!succ || (AGENT_STATE == 1 && pickupPath.size() > 0)) // path not found Error
    {                                                         // if can't find continuos path release the shelf first then pickup the shelf again
        succ = false;
        cout << "Warning : can not carrying the same task at continoue timestep " << "agentID " << agentID << " taskID " << taskID << " pickupPath.size() " << pickupPath.size() << endl;
        futureShelfTraj.clear();
        if (print_debug)
            cout << "succ " << succ << " pickupPath.size() " << pickupPath.size() << endl;
    }

    if (succ)
    {
        vector<int> futureTraj_step;
        for (auto traj_time : futureTraj_loc_step)
        {
            futureTraj_step.push_back(traj_time.second);
        }
        // get full_path from pickupPath + futureShelfTraj + dummyPath
        full_path = pickupPath;
        if (AGENT_STATE == 0) // pick up task
        {
            full_path.insert(full_path.end(), futureShelfTraj.begin(), futureShelfTraj.end());
        }
        else // continue carrying exclude the first trajectory step
        {
            full_path.insert(full_path.end(), futureShelfTraj.begin() + 1, futureShelfTraj.end()); // skip the first step
            futureTraj_step.erase(futureTraj_step.begin());                                        // skip the first step
        }
        full_path.insert(full_path.end(), dummyPath.begin(), dummyPath.end());

        if (print_debug)
        {
            cout << "agent " << agentID << " pickupPath : ";
            for (auto loc : pickupPath)
            {
                cout << "(" << loc.first << ", " << loc.second << ")  --> ";
            }
            cout << endl;

            cout << "agent " << agentID << " futureShelfTraj : ";
            for (auto loc : futureShelfTraj)
            {
                cout << "(" << loc.first << ", " << loc.second << ")  --> ";
            }
            cout << endl;

            cout << "agent " << agentID << " dummyPath : ";
            for (auto loc : dummyPath)
            {
                cout << "(" << loc.first << ", " << loc.second << ")  --> ";
            }
            cout << endl;

            cout << "agent " << agentID << " full_path : ";
            for (auto loc : full_path)
            {
                cout << "(" << loc.first << ", " << loc.second << ")  --> ";
            }
            cout << endl;

            cout << "agent " << agentID << " correspond futureTraj_step : ";
            for (auto step : futureTraj_step)
            {
                cout << step << " --> ";
            }
            cout << endl;
        }

        int futureTrajStartTime = -1;
        if (AGENT_STATE == 0)
        {
            agent_Paths[agentID].clear();
            agent_prePaths[agentID].clear();
            agent_Paths[agentID] = full_path;
            agent_prePaths[agentID] = full_path;
            agentCarryingStep[agentID].clear();
            agentCarryingStep[agentID].insert(agentCarryingStep[agentID].end(), futureTraj_step.begin(), futureTraj_step.end());

            agentPickupLen[agentID] = pickupPath.size();
            agentCarryLen[agentID] = futureShelfTraj.size();
            agentDummyLen[agentID] = dummyPath.size();

            futureTrajStartTime = sys_time + agentPickupLen[agentID] + 1;
        }
        else
        { // AGENT_STATE == 1; continue carrying the same task
            if (pickupPath.size() > 0)
            {
                cout << " Error : carrying agent has a pick up path! AGENT_STATE " << AGENT_STATE << " agentID " << agentID << " taskID " << taskID << " pickupPath.size() " << pickupPath.size() << endl;
                exit(1);
            }

            agent_Paths[agentID].resize(agent_Paths[agentID].size() - agentDummyLen[agentID] - release_offset); // remove the dummy path and release offset);
            futureTrajStartTime = sys_time + agent_Paths[agentID].size();                                       // " -1 " becuase it's continue carrying the same task the start step of future trajectory is repeat with the previous end
            agent_Paths[agentID].insert(agent_Paths[agentID].end(), full_path.begin(), full_path.end());
            agent_prePaths[agentID] = agent_Paths[agentID];

            agentCarryLen[agentID] = agentCarryLen[agentID] - release_offset + futureShelfTraj.size() - 1;
            agentDummyLen[agentID] = dummyPath.size();                                             // update the dummy length with the new path
            agentCarryingStep[agentID].resize(agentCarryingStep[agentID].size() - release_offset); // remove the release offset
            agentCarryingStep[agentID].insert(agentCarryingStep[agentID].end(), futureTraj_step.begin(), futureTraj_step.end());

            if (print_debug)
            {
                cout << "agent " << agentID << " carrying step : ";
                for (auto step : agentCarryingStep[agentID])
                {
                    cout << step << " --> ";
                }
                cout << endl;
            }
        }

        if (print_debug)
        {
            cout << "agent " << agentID << " plan path : ";
            for (auto loc : agent_Paths[agentID])
            {
                cout << "(" << loc.first << ", " << loc.second << ")  --> ";
            }
            cout << endl;
            cout << "pickupLen " << agentPickupLen[agentID] << " carryLen " << agentCarryLen[agentID] << " dummyLen " << agentDummyLen[agentID] << endl;
        }

        // update the task trajectory satisfied time
        // NOTE only need to update trajStep_Sat, becuase we don't care about the task_avail_time[] for unassigned task, for the assigned task we will get it's available time everytime we call FUN SingleAgentPlanPath
        if (!REPLAN_ALL && ADV_EST && taskID != -1 && futureShelfTraj.size() > 0)
        {
            if (futureTrajStartTime < 0)
            {
                cout << "Error : futureTrajStartTime < 0 " << futureTrajStartTime << " agentID " << agentID << " taskID " << taskID << endl;
                exit(1);
            }
            if (print_debug)
                cout << "UPDATE TASK EST --- futureTrajStartTime " << futureTrajStartTime << " agentID " << agentID << " taskID " << taskID << endl;
            int t = 0;
            for (auto traj_time : futureTraj_loc_step)
            {
                int step_t = traj_time.second;
                if (trajStep_Sat[make_pair(taskID, step_t)] == INT_MAX)
                {
                    trajStep_Sat[make_pair(taskID, step_t)] = futureTrajStartTime + t;
                    if (print_debug)
                        cout << "REPLAN SOME --- Update trajStep_Sat [" << taskID << " , " << step_t << " ] @ " << " (" << traj_time.first.first << ", " << traj_time.first.second << ") "
                             << " : " << trajStep_Sat[make_pair(taskID, step_t)] << endl;
                }
                else if (t > 0 && print_debug)
                {
                    cout << "Warning : trajStep_Sat[ " << taskID << " , " << step_t << " ] @ " << " (" << traj_time.first.first << ", " << traj_time.first.second << ") "
                         << " : " << trajStep_Sat[make_pair(taskID, step_t)] << " != INT_MAX; has been set before. " << endl;
                }
                t += 1;
            }
        }

        taskPlannedStep[taskID] = trajFinsihTime;
    }
    debug_time["pathFinding -- total"] += std::chrono::duration<double>(std::chrono::system_clock::now() - start_time).count();
    
    return succ;
}

int AgentAssigner::MoveAgents()
{

    int move_timestep = 1;
    int free_to_active_step = INT_MAX;
    if (REPLAN_ALL)
    {
        for (int i : avail_agents)
        {
            if (agent_assignTask[i] != -1)
            {
                free_to_active_step = min(free_to_active_step, agentPickupLen[i] + 1 + pickup_offset); // agentPickupLen[i] + 1 to include the first location of the shelf
                if (print_debug)
                {
                    cout << "Getting move_timestep --- free agent " << i << " len : " << agentPickupLen[i] + 1 << " free_to_active_step : " << free_to_active_step << endl;
                }
            }
        }
    }

    int active_to_free_step = INT_MAX;
    for (int i = 0; i < agentNum; i++)
    {
        if ((!REPLAN_ALL && agentCarryLen[i] > 0) || (avail_agents.find(i) == avail_agents.end() && agent_assignTask[i] != -1))
        {                                                                                         // carrying task
            active_to_free_step = min(active_to_free_step, agentPickupLen[i] + agentCarryLen[i]); // don't need to  "- releas_offset" here because during simulation tasks are moved to the end
            if (print_debug)
            {
                cout << "Getting move_timestep --- carrying agent " << i << " carry len : " << agentCarryLen[i] << " pickup len : " << agentPickupLen[i] << " active_to_free_step : " << agentCarryLen[i] + agentPickupLen[i] << " active_to_free_step : " << active_to_free_step << endl;
            }
        }
    }

    if (print_debug){
        cout << "avail_agents ";
        for (auto i : avail_agents)
        {
            cout << i << " ";
        }
        cout << endl;
        cout << "idle_agents ";
        for (auto i : idle_agents)
        {
            cout << i << " ";
        }
        cout << endl;
    }

    if (active_to_free_step != INT_MAX || free_to_active_step != INT_MAX)
    {
        move_timestep = min(active_to_free_step, free_to_active_step);
    }
    else
    {
        cout << "all moving along dummy path" << endl;
        move_timestep = 1;
    }
    cout << "agent can move for " << move_timestep << " steps" << " active_to_free_step : " << active_to_free_step << " free_to_active_step : " << free_to_active_step << endl;

    vector<bool> agent_carrying(agentNum, false);
    // update agent_prePaths and agent_Paths for idle agents
    for (int one_idle : idle_agents)
    {
        XY last_loc;
        if (agent_Paths[one_idle].size() == 0)
        {
            // check if agent is already at the dummy end point
            if (get<0>(resultTrack[one_idle].back()) == get<0>(resultTrack[one_idle].front()))
            {
                last_loc = get<0>(resultTrack[one_idle].back());
            }
            else
            {
                cout << "Error : agent " << one_idle << " has no path" << endl;
                exit(1);
            }
        }
        else
        {
            last_loc = agent_Paths[one_idle].back();
        }

        if (print_debug)
            cout << "agent " << one_idle << " is idle at " << agent_Paths[one_idle].front().first << ", " << agent_Paths[one_idle].front().second << " current len " << agent_Paths[one_idle].size() << endl;
        while (agent_Paths[one_idle].size() <= move_timestep)
        {
            agent_Paths[one_idle].push_back(last_loc);
            agent_prePaths[one_idle].push_back(last_loc);
            agentDummyLen[one_idle] += 1; // increase the dummy length
        }
        if (print_debug)
        {
            cout << "agent " << one_idle << " idle path new len : " << agent_Paths[one_idle].size() << " path : ";
            for (auto loc : agent_Paths[one_idle])
            {
                cout << "(" << loc.first << ", " << loc.second << ")  --> ";
            }
            cout << endl;
        }
    }

    // update agentPickupLen; agentCarryLen; agentDummyLen; agent_prePaths; agent_Paths
    for (int agent_i = 0; agent_i < agentNum; agent_i++)
    {
        int curr_t = 0;
        cout << "agent " << agent_i << " pick up task : ";
        for (int t = 0; t < agentPickupLen[agent_i]; t++)
        {
            if (curr_t == move_timestep)
            {
                break;
            }
            int taskID = agent_assignTask[agent_i];
            if (t == 0 && agentRelease[agent_i])
            { // release the last task
                auto pre_info = resultTrack[agent_i].back();
                resultTrack[agent_i].push_back(pre_info);
            }
            else
            {
                resultTrack[agent_i].push_back(make_tuple(agent_Paths[agent_i][curr_t], -1, taskID, taskLoc[taskID])); // state -1 means heading to the task but not carrying it
            }
            cout << agent_Paths[agent_i][curr_t].first << ", " << agent_Paths[agent_i][curr_t].second << " --> ";
            curr_t++;
        }
        cout << endl;

        // IF REPLAN_ALL update trajStep_Sat only when the agent start carrying
        // if (REPLAN_ALL && ADV_EST && move_timestep > agentPickupLen[agent_i])
        // {
        //     int taskID = agent_assignTask[agent_i];
        //     for (int step_t = 0; step_t < agentCarryLen[agent_i]; step_t++)
        //     {
        //         if (trajStep_Sat[make_pair(taskID, taskLoc[taskID] + step_t)] == INT_MAX)
        //         {
        //             trajStep_Sat[make_pair(taskID, taskLoc[taskID] + step_t)] = sys_time + agentPickupLen[agent_i] + 1 + step_t;
        //             if (print_debug)
        //             {
        //                 cout << "REAPLN ALL -- Update trajStep_Sat " << taskID << " , " << taskLoc[taskID] + step_t << " : " << trajStep_Sat[make_pair(taskID, taskLoc[taskID] + step_t)] << endl;
        //             }
        //         }
        //     }
        // }

        cout << "agent " << agent_i << " carry task " << agent_assignTask[agent_i] << " : ";
        for (int t = 0; t < agentCarryLen[agent_i]; t++)
        {
            if (curr_t == move_timestep)
            {
                break;
            }
            agent_carrying[agent_i] = true;
            int taskID = agent_assignTask[agent_i];
            cout << agent_Paths[agent_i][curr_t].first << ", " << agent_Paths[agent_i][curr_t].second << " --> ";

            int next_step = agentCarryingStep[agent_i][0]; // possible next trajectory step for the task
            if (taskID != -1 && taskLoc[taskID] != next_step && find(agentCarryingStep[agent_i].begin(), agentCarryingStep[agent_i].end(), taskLoc[taskID]) == agentCarryingStep[agent_i].end()) // if won't roll back to previous task location
            {
                incTaskLoc(taskID);
            }

            if (get<1>(resultTrack[agent_i].back()) != taskID)
            {
                pickup_count += 1;
            }

            resultTrack[agent_i].push_back(make_tuple(agent_Paths[agent_i][curr_t], taskID, taskID, agentCarryingStep[agent_i][0]));
            if (print_debug)
            {
                cout << " agentCarryingStep " << agentCarryingStep[agent_i][0] << endl;
            }
            agentCarryingStep[agent_i].erase(agentCarryingStep[agent_i].begin());
            curr_t++;
        }
        cout << endl;

        if (print_debug && agent_assignTask[agent_i] != -1)
        {
            cout << "task " << agent_assignTask[agent_i] << " at step " << taskLoc[agent_assignTask[agent_i]] << " / " << taskTrajInfo[agent_assignTask[agent_i]].size() - 1 << endl;
        }

        cout << "agent " << agent_i << " dummy path : ";
        for (int t = 0; t < agentDummyLen[agent_i]; t++)
        {
            if (curr_t == move_timestep)
            {
                break;
            }
            resultTrack[agent_i].push_back(make_tuple(agent_Paths[agent_i][curr_t], -2, -1, -1)); // state -2 means on dummy path
            cout << agent_Paths[agent_i][curr_t].first << ", " << agent_Paths[agent_i][curr_t].second << " --> ";
            curr_t++;
        }
        cout << endl;

        if (print_debug)
        {
            cout << "agent " << agent_i << " pickup len : " << agentPickupLen[agent_i] << " carry len : " << agentCarryLen[agent_i] << " dummy len : " << agentDummyLen[agent_i] << " move_timestep : " << move_timestep << endl;
        }

        int ori_pickupLen = agentPickupLen[agent_i];
        int ori_carryLen = agentCarryLen[agent_i];
        int ori_dummyLen = agentDummyLen[agent_i];
        if (move_timestep < ori_pickupLen)
        {
            agentPickupLen[agent_i] = max(ori_pickupLen - move_timestep, 0);
        }
        else if (move_timestep < ori_pickupLen + ori_carryLen)
        {
            agentPickupLen[agent_i] = 0;
            agentCarryLen[agent_i] = max(ori_pickupLen + ori_carryLen - move_timestep, 0);
        }
        else
        {
            agentPickupLen[agent_i] = 0;
            agentCarryLen[agent_i] = 0;
            agentDummyLen[agent_i] = max(ori_pickupLen + ori_carryLen + ori_dummyLen - move_timestep, 0);
        }

        if (print_debug)
        {
            cout << "agent " << agent_i << " new pickup len : " << agentPickupLen[agent_i] << " carry len : " << agentCarryLen[agent_i] << " dummy len : " << agentDummyLen[agent_i] << " move_timestep : " << move_timestep << endl;
        }

        if (print_debug)
            cout << "agent " << agent_i << " move_timestep : " << move_timestep << " agent_Paths[agent_i].size() : " << agent_Paths[agent_i].size() << " agent_prePaths[agent_i].size() : " << agent_prePaths[agent_i].size() << endl;
        // remove the first move_timestep elemtes from agent_Paths[agent_i] and agent_prePaths[agent_i]
        if (agent_Paths[agent_i].size() >= move_timestep)
        {
            agent_Paths[agent_i].erase(agent_Paths[agent_i].begin(), agent_Paths[agent_i].begin() + move_timestep);
            agent_prePaths[agent_i].erase(agent_prePaths[agent_i].begin(), agent_prePaths[agent_i].begin() + move_timestep);
        }
        else
        {
            cout << "Error : agent " << agent_i << " move_timestep " << move_timestep << " is larger than agent_Paths[agent_i].size() " << agent_Paths[agent_i].size() << endl;
            // Handle case where size < move_timestep (e.g., clear the entire vector)
            agent_Paths[agent_i].clear();
            agent_prePaths[agent_i].clear();
        }

        if (print_debug)
            cout << "agent " << agent_i << " updated : " << move_timestep << " agent_Paths[agent_i].size() : " << agent_Paths[agent_i].size() << " agent_prePaths[agent_i].size() : " << agent_prePaths[agent_i].size() << endl;
    }

    // update avail_agents ; avail_tasks ; agent_Paths
    avail_agents.clear();
    avail_tasks.clear();
    set<int> unavail_tasks;
    
    for (int agent_i = 0; agent_i < agentNum; agent_i++)
    {
        if (agentCarryLen[agent_i] <= 0)
        {
            avail_agents.insert(agent_i);
            agent_assignTask[agent_i] = -1; // reset the agent_assignTask
        }
        else
        {
            agent_avail_time[agent_i] = agentPickupLen[agent_i] + agentCarryLen[agent_i];
            unavail_tasks.insert(agent_assignTask[agent_i]);
            if (print_debug)
                cout << " agent " << agent_i << " continue carrying task " << agent_assignTask[agent_i] << " at step " << taskLoc[agent_assignTask[agent_i]] << " / " << taskTrajInfo[agent_assignTask[agent_i]].size() - 1 << endl;
        }
    }

    // update task_avail_time
    for (int i = 0; i < taskNum; ++i)
    {
        if (isTaskFinished(i))
        {
            continue;
        }
        task_avail_time[i] = getSatTime(i);
    }

    // get avail_tasks
    for (int task_i = 0; task_i < taskNum; task_i++)
    {
        if ((!ADV_EST && (isTaskFinished(task_i) || taskHasDep(task_i))) || (ADV_EST && (isTaskFinished(task_i) || task_avail_time[task_i] == INT_MAX)))
        { // || task_avail_time[task_i] == INT_MAX
            unavail_tasks.insert(task_i);
            if (print_debug)
            {
                cout << "task " << task_i << " is not available --- " << "ADV_EST " << ADV_EST << " " << " isTaskFinished(task_i) " << isTaskFinished(task_i) << " taskHasDep(task_i) " << taskHasDep(task_i) << " task_avail_time[task_i] " << task_avail_time[task_i] << " sys_time " << sys_time << endl;
            }
        }
        else if (print_debug && ADV_EST)
        { // of available
            auto has_dep = taskHasDep(task_i);
            cout << endl;
            cout << "task " << task_i << " is available --- " << "ADV_EST " << ADV_EST << " " << " isTaskFinished(task_i) " << isTaskFinished(task_i) << " taskHasDep(task_i) " << has_dep;
            if (has_dep)
            {
                for (auto dep : taskTrajInfo[task_i][taskLoc[task_i] + 1].deps)
                {
                    if (dep.second >= taskLoc[dep.first])
                    {
                        cout << " task " << task_i << " dep on task " << dep.first << " at step " << dep.second << " ( now at step " << taskLoc[dep.first] << " dep sat " << trajStep_Sat[make_pair(dep.first, dep.second)] << " ) && ";
                    }
                }
            }
            cout << " task_avail_time[task_i] " << task_avail_time[task_i] << " sys_time " << sys_time << endl;
        }
    }
    avail_tasks.clear();
    for (int task_i = 0; task_i < taskNum; task_i++)
    {
        if (unavail_tasks.find(task_i) == unavail_tasks.end())
        {
            avail_tasks.insert(task_i);
        }
    }

    if (avail_agents.size() == agentNum && avail_tasks.size() == 0 && finished_shelves.size() < taskNum){
        for (int task_i = 0; task_i < taskNum; task_i++)
        {
            if (finished_shelves.find(task_i) == finished_shelves.end() && isTaskFinished(task_i))
            {
                cout << "Wanring : task " << task_i << " start at loc " << taskTrajInfo[task_i][0].loc.first << ", " << taskTrajInfo[task_i][0].loc.second << " is finished but not in finished_shelves!" << endl;
                finished_shelves.insert(task_i);
            }
        }
    }



    // error: when all agent free but still have tasks
    if (print_debug && avail_agents.size() == agentNum && avail_tasks.size() == 0 && finished_shelves.size() < taskNum)
    {

        cout << "Error : all agents are free but still have tasks! " << "avail_agents : " << avail_agents.size() << " avail_tasks : " << avail_tasks.size() << " finished_num : " << finished_shelves.size() << " taskNum : " << taskNum << endl;

        cout << "## current agent paths : " << endl;
        printTraj();

        cout << "unifinished tasks : " << endl;
        for (int task_i = 0; task_i < taskNum; task_i++)
        {
            if (!isTaskFinished(task_i))
            {
                cout << "task " << task_i << " at step " << taskLoc[task_i] << " / " << taskTrajInfo[task_i].size() - 1  << endl;
            }
        }

        // log current assignemt
        cout << "## current assignment : " << endl;
        for (int i = 0; i < agentNum; ++i)
        {
            cout << "agent " << i << " task " << agent_assignTask[i] << endl;
        }

        auto debug_cycles = curr_graph.getAllCyclesComplete();
        cout << "debug_cycles size : " << debug_cycles.size() << endl;
        cout << "## current graph cycles : " << endl;
        for (auto cycle : debug_cycles)
        {
            cout << "cycle : ";
            for (auto taskStep : cycle)
            {
                auto taskID = id2taskStep[taskStep];
                cout << "(" << get<0>(taskID) << "," << get<1>(taskID) << ") ";
            }
            cout << endl;
        }

        // curr_graph
        set<int> finished_tasks;
        cout << "## current graph cycled : " << curr_graph.hasCycle() << endl;
        for (int taskID = 0; taskID < taskNum; ++taskID)
        {
            if (isTaskFinished(taskID))
            {
                finished_tasks.insert(taskID);
                continue;
            }
            int toVertex = taskStep2id[make_pair(taskID, taskLoc[taskID] + 1)];
            cout << "task " << taskID << " next step " << taskLoc[taskID] + 1 << " / " << taskTrajInfo[taskID].size() - 1 << " curr_step " << taskLoc[taskID] << " toVertex " << toVertex << endl;
            int inDegree = curr_graph.toFrom.at(toVertex).size();
            
            if (curr_graph.toFrom.find(toVertex) != curr_graph.toFrom.end())
            {
                for (int fromVertex : curr_graph.toFrom.at(toVertex))
                {
                auto fromTaskStep = id2taskStep[fromVertex];
                int fromTaskID = get<0>(fromTaskStep);
                int fromTaskStepID = get<1>(fromTaskStep);
                if (fromTaskID == taskID)
                {
                    inDegree--;
                }
                cout << "toVertex " << toVertex << " fromVertex " << fromVertex << " fromTaskID " << fromTaskID << " fromTaskStepID " << fromTaskStepID << endl;
                }
            }
            
            cout << "-- task " << taskID << " type 2 inDegree " << inDegree << endl;
        }

        cout << "### topological sort : " << endl;
        curr_graph.topologicalSort(id2taskStep, finished_tasks, taskLoc);

        // log the unfinished task information
        for (int task_i = 0; task_i < taskNum; ++task_i)
        {
            if (!isTaskFinished(task_i))
            {
                cout << "## task " << task_i << " is not finished" << endl;
                cout << "task at step " << taskLoc[task_i] << " / " << taskTrajInfo[task_i].size() - 1 << " taskHasDep " << taskHasDep(task_i) << "  task_avail_time[task_i] " << task_avail_time[task_i] << endl;
                for (auto dep : taskTrajInfo[task_i][taskLoc[task_i] + 1].deps)
                {
                    if (dep.second < taskLoc[dep.first])
                    {
                        cout << "task " << task_i << " has dep " << dep.first << " at step " << dep.second << " ( now step " << taskLoc[dep.first] << endl;
                    }
                }
            }
        }
        exit(1);
    }

    return move_timestep;
}



int AgentAssigner::MoveAgentsByStep(int move_timestep)
{
    cout << "agent move for " << move_timestep << " steps" << endl;

    vector<bool> agent_carrying(agentNum, false);
    // update agent_prePaths and agent_Paths for idle agents
    for (int one_idle =0; one_idle < agentNum; one_idle++)
    {
        XY last_loc;
        if (agent_Paths[one_idle].size() == 0)
        {
            // check if agent is already at the dummy end point
            if (get<0>(resultTrack[one_idle].back()) == get<0>(resultTrack[one_idle].front()))
            {
                last_loc = get<0>(resultTrack[one_idle].back());
            }
            else
            {
                cout << "Error : agent " << one_idle << " has no path" << endl;
                exit(1);
            }
        }
        else
        {
            last_loc = agent_Paths[one_idle].back();
        }

        if (print_debug)
            cout << "agent " << one_idle << " is idle at " << agent_Paths[one_idle].front().first << ", " << agent_Paths[one_idle].front().second << " current len " << agent_Paths[one_idle].size() << endl;
        while (agent_Paths[one_idle].size() <= move_timestep)
        {
            agent_Paths[one_idle].push_back(last_loc);
            agent_prePaths[one_idle].push_back(last_loc);
            agentDummyLen[one_idle] += 1; // increase the dummy length
        }
        if (print_debug)
        {
            cout << "agent " << one_idle << " idle path new len : " << agent_Paths[one_idle].size() << " path : ";
            for (auto loc : agent_Paths[one_idle])
            {
                cout << "(" << loc.first << ", " << loc.second << ")  --> ";
            }
            cout << endl;
        }
    }

    // update agentPickupLen; agentCarryLen; agentDummyLen; agent_prePaths; agent_Paths
    for (int agent_i = 0; agent_i < agentNum; agent_i++)
    {
        int curr_t = 0;
        cout << "agent " << agent_i << " pick up task : ";
        for (int t = 0; t < agentPickupLen[agent_i]; t++)
        {
            if (curr_t == move_timestep)
            {
                break;
            }
            int taskID = agent_assignTask[agent_i];
            if (t == 0 && agentRelease[agent_i])
            { // release the last task
                auto pre_info = resultTrack[agent_i].back();
                resultTrack[agent_i].push_back(pre_info);
            }
            else
            {
                resultTrack[agent_i].push_back(make_tuple(agent_Paths[agent_i][curr_t], -1, taskID, taskLoc[taskID])); // state -1 means heading to the task but not carrying it
            }
            cout << agent_Paths[agent_i][curr_t].first << ", " << agent_Paths[agent_i][curr_t].second << " --> ";
            curr_t++;
        }
        cout << endl;

        // IF REPLAN_ALL update trajStep_Sat only when the agent start carrying
        // if (REPLAN_ALL && ADV_EST && move_timestep > agentPickupLen[agent_i])
        // {
        //     int taskID = agent_assignTask[agent_i];
        //     for (int step_t = 0; step_t < agentCarryLen[agent_i]; step_t++)
        //     {
        //         if (trajStep_Sat[make_pair(taskID, taskLoc[taskID] + step_t)] == INT_MAX)
        //         {
        //             trajStep_Sat[make_pair(taskID, taskLoc[taskID] + step_t)] = sys_time + agentPickupLen[agent_i] + 1 + step_t;
        //             if (print_debug)
        //             {
        //                 cout << "REAPLN ALL -- Update trajStep_Sat " << taskID << " , " << taskLoc[taskID] + step_t << " : " << trajStep_Sat[make_pair(taskID, taskLoc[taskID] + step_t)] << endl;
        //             }
        //         }
        //     }
        // }

        cout << "agent " << agent_i << " carry task " << agent_assignTask[agent_i] << " : ";
        for (int t = 0; t < agentCarryLen[agent_i]; t++)
        {
            if (curr_t == move_timestep)
            {
                break;
            }
            agent_carrying[agent_i] = true;
            int taskID = agent_assignTask[agent_i];
            cout << agent_Paths[agent_i][curr_t].first << ", " << agent_Paths[agent_i][curr_t].second << " --> ";

            int next_step = agentCarryingStep[agent_i][0]; // possible next trajectory step for the task
            if (taskID != -1 && taskLoc[taskID] != next_step && find(agentCarryingStep[agent_i].begin(), agentCarryingStep[agent_i].end(), taskLoc[taskID]) == agentCarryingStep[agent_i].end()) // if won't roll back to previous task location
            {
                incTaskLoc(taskID);
            }

            if (get<1>(resultTrack[agent_i].back()) != taskID)
            {
                pickup_count += 1;
            }

            resultTrack[agent_i].push_back(make_tuple(agent_Paths[agent_i][curr_t], taskID, taskID, agentCarryingStep[agent_i][0]));
            if (print_debug)
            {
                cout << " agentCarryingStep " << agentCarryingStep[agent_i][0] << endl;
            }
            agentCarryingStep[agent_i].erase(agentCarryingStep[agent_i].begin());
            curr_t++;
        }
        cout << endl;

        if (print_debug && agent_assignTask[agent_i] != -1)
        {
            cout << "task " << agent_assignTask[agent_i] << " at step " << taskLoc[agent_assignTask[agent_i]] << " / " << taskTrajInfo[agent_assignTask[agent_i]].size() - 1 << endl;
        }

        cout << "agent " << agent_i << " dummy path : ";
        for (int t = 0; t < agentDummyLen[agent_i]; t++)
        {
            if (curr_t == move_timestep)
            {
                break;
            }
            resultTrack[agent_i].push_back(make_tuple(agent_Paths[agent_i][curr_t], -2, -1, -1)); // state -2 means on dummy path
            cout << agent_Paths[agent_i][curr_t].first << ", " << agent_Paths[agent_i][curr_t].second << " --> ";
            curr_t++;
        }
        cout << endl;

        if (print_debug)
        {
            cout << "agent " << agent_i << " pickup len : " << agentPickupLen[agent_i] << " carry len : " << agentCarryLen[agent_i] << " dummy len : " << agentDummyLen[agent_i] << " move_timestep : " << move_timestep << endl;
        }

        int ori_pickupLen = agentPickupLen[agent_i];
        int ori_carryLen = agentCarryLen[agent_i];
        int ori_dummyLen = agentDummyLen[agent_i];
        if (move_timestep < ori_pickupLen)
        {
            agentPickupLen[agent_i] = max(ori_pickupLen - move_timestep, 0);
        }
        else if (move_timestep < ori_pickupLen + ori_carryLen)
        {
            agentPickupLen[agent_i] = 0;
            agentCarryLen[agent_i] = max(ori_pickupLen + ori_carryLen - move_timestep, 0);
        }
        else
        {
            agentPickupLen[agent_i] = 0;
            agentCarryLen[agent_i] = 0;
            agentDummyLen[agent_i] = max(ori_pickupLen + ori_carryLen + ori_dummyLen - move_timestep, 0);
        }

        if (print_debug)
        {
            cout << "agent " << agent_i << " new pickup len : " << agentPickupLen[agent_i] << " carry len : " << agentCarryLen[agent_i] << " dummy len : " << agentDummyLen[agent_i] << " move_timestep : " << move_timestep << endl;
        }

        if (print_debug)
            cout << "agent " << agent_i << " move_timestep : " << move_timestep << " agent_Paths[agent_i].size() : " << agent_Paths[agent_i].size() << " agent_prePaths[agent_i].size() : " << agent_prePaths[agent_i].size() << endl;
        // remove the first move_timestep elemtes from agent_Paths[agent_i] and agent_prePaths[agent_i]
        if (agent_Paths[agent_i].size() >= move_timestep)
        {
            agent_Paths[agent_i].erase(agent_Paths[agent_i].begin(), agent_Paths[agent_i].begin() + move_timestep);
            agent_prePaths[agent_i].erase(agent_prePaths[agent_i].begin(), agent_prePaths[agent_i].begin() + move_timestep);
        }
        else
        {
            cout << "Error : agent " << agent_i << " move_timestep " << move_timestep << " is larger than agent_Paths[agent_i].size() " << agent_Paths[agent_i].size() << endl;
            // Handle case where size < move_timestep (e.g., clear the entire vector)
            agent_Paths[agent_i].clear();
            agent_prePaths[agent_i].clear();
        }

    }

   

    return move_timestep;
}


void AgentAssigner::printTrajTillPark()
{
    
    int agent_move_step = 0;
    for (int agent_i = 0; agent_i < agentNum; ++agent_i)
    {
        agent_move_step = max(agent_move_step, agentPickupLen[agent_i] + agentCarryLen[agent_i] + agentDummyLen[agent_i]);
    }
    MoveAgentsByStep(agent_move_step);


    int debug_len = resultTrack[0].size();
    for (int i = 0; i < resultTrack.size(); ++i)
    {

        cout << "result path for agent " << i << " (length " << findLastIndex(resultTrack[i]) << " / " << resultTrack[i].size() << ") : ";
        int sys_t = 0;
        for (auto &loc : resultTrack[i])
        {
            cout << get<0>(loc).first << "," << get<0>(loc).second << "(t " << sys_t << " state " << get<1>(loc) << " task " << get<2>(loc) << ", " << get<3>(loc) << ")" << "-->";
            sys_t += 1;
        }
        cout << endl;
        if (debug_len != resultTrack[i].size())
        {
            cout << "Error : agent " << i << " resultTrack size " << resultTrack[i].size() << " is not equal to debug_len " << debug_len << endl;
            cout << "avail_agents : ";
            for (auto agent : avail_agents)
            {
                cout << agent << " ";
            }
            cout << endl;
            cout << "idle_agents : ";
            for (auto agent : idle_agents)
            {
                cout << agent << " ";
            }
            cout << endl;
            cout << "assignment : ";
            for (int j = 0; j < agent_assignTask.size(); ++j)
            {
                cout << " agent " << j << " task " << agent_assignTask[j] << " ";
            }
            cout << endl;
            exit(1);
        }
    }

    int makespan = 0;
    int sum_of_cost = 0;
    for (int i = 0; i < resultTrack.size(); ++i)
    {
        int lastIndex = findLastIndex(resultTrack[i]);
        makespan = max(makespan, (int)resultTrack[i].size());
        sum_of_cost += lastIndex;
    }

    int traj_sum = 0;
    for (int i = 0; i < taskTrajInfo.size(); ++i)
    {
        traj_sum += taskTrajInfo[i].size();
    }
    auto program_time = std::chrono::duration<double>(std::chrono::system_clock::now() - program_start_time).count();
    cout << "makespan: " << makespan << " sum_of_cost: " << sum_of_cost << " pickup_count: " << pickup_count << " succ_rate : " << (float)switch_succ_count / (float)switch_count << " switch_succ_count : " << switch_succ_count << " switch_count : " << switch_count << " traj_sum : " << traj_sum << " travel_dis : " << sum_of_cost - traj_sum << " runtime : " << program_time << " agent_path_finding_time : " << agent_path_finding_time << " init_sol_time : " << init_sol_time << " init_time : " << init_time << endl;

}


void AgentAssigner::printTraj()
{



    int debug_len = resultTrack[0].size();
    for (int i = 0; i < resultTrack.size(); ++i)
    {

        cout << "result path for agent " << i << " (length " << findLastIndex(resultTrack[i]) << " / " << resultTrack[i].size() << ") : ";
        int sys_t = 0;
        for (auto &loc : resultTrack[i])
        {
            cout << get<0>(loc).first << "," << get<0>(loc).second << "(t " << sys_t << " state " << get<1>(loc) << " task " << get<2>(loc) << ", " << get<3>(loc) << ")" << "-->";
            sys_t += 1;
        }
        cout << endl;
        if (debug_len != resultTrack[i].size())
        {
            cout << "Error : agent " << i << " resultTrack size " << resultTrack[i].size() << " is not equal to debug_len " << debug_len << endl;
            cout << "avail_agents : ";
            for (auto agent : avail_agents)
            {
                cout << agent << " ";
            }
            cout << endl;
            cout << "idle_agents : ";
            for (auto agent : idle_agents)
            {
                cout << agent << " ";
            }
            cout << endl;
            cout << "assignment : ";
            for (int j = 0; j < agent_assignTask.size(); ++j)
            {
                cout << " agent " << j << " task " << agent_assignTask[j] << " ";
            }
            cout << endl;
            exit(1);
        }
    }

    int makespan = 0;
    int sum_of_cost = 0;
    for (int i = 0; i < resultTrack.size(); ++i)
    {
        makespan = max(makespan, (int)resultTrack[i].size());
        int lastIndex = findLastIndex(resultTrack[i]);
        sum_of_cost += lastIndex;
    }

    int traj_sum = 0;
    for (int i = 0; i < taskTrajInfo.size(); ++i)
    {
        traj_sum += taskTrajInfo[i].size();
    }
    auto program_time = std::chrono::duration<double>(std::chrono::system_clock::now() - program_start_time).count();
    cout << "makespan: " << makespan << " sum_of_cost: " << sum_of_cost << " pickup_count: " << pickup_count << " succ_rate : " << (float)switch_succ_count / (float)switch_count << " switch_succ_count : " << switch_succ_count << " switch_count : " << switch_count << " traj_sum : " << traj_sum << " travel_dis : " << sum_of_cost - traj_sum << " runtime : " << program_time << " agent_path_finding_time : " << agent_path_finding_time << " init_sol_time : " << init_sol_time << " init_time : " << init_time << endl;

}

// return the available SYSTEM time of the task at step
int AgentAssigner::getTaskLocAvailTime(int taskID, int step)
{
    if (step >= taskTrajInfo[taskID].size())
    {
        cout << "Error : step " << step << " is larger than taskTrajInfo[taskID].size() " << taskTrajInfo[taskID].size() << endl;
        exit(1);
    }

    if (print_debug)
    {
        cout << "getTaskLocAvailTime taskID " << taskID << " step " << step << " task_avail_time[taskID] " << task_avail_time[taskID] << " sys_time " << sys_time << endl;
    }

    int dep_sat_time = 0; // the time when the dependency of the task is satisfied
    for (auto dep : taskTrajInfo[taskID][step].deps)
    {

        if (dep.first == taskID)
        {
            continue; // skip the dependency on itself
        }

        dep_sat_time = max(dep_sat_time, getDepSatTime(dep.first, dep.second)); // the time when the dependency is satisfied
        if (print_debug)
            cout << "task " << taskID << " at step " << step << " has dep on task " << dep.first << " at step " << dep.second + one_robust_offset << " dep_sat_time " << dep_sat_time << " sys_time " << sys_time << endl;
    }

    if (print_debug)
    {
        cout << "task " << taskID << " at step " << step << " dep_sat_time " << dep_sat_time << " (task_avail_time[taskID] + step - taskPlannedStep[taskID]) " << task_avail_time[taskID] + step - taskPlannedStep[taskID] << endl;
    }

    return max(dep_sat_time, task_avail_time[taskID] + step - taskPlannedStep[taskID]); // the time when the task is available
}

// return the available SYSTEM time of the task at step
int AgentAssigner::getTaskLocDepSatTime(int taskID, int step)
{
    if (step >= taskTrajInfo[taskID].size())
    {
        cout << "Error : step " << step << " is larger than taskTrajInfo[taskID].size() " << taskTrajInfo[taskID].size() << endl;
        exit(1);
    }

    if (print_debug)
    {
        cout << "getTaskLocAvailTime taskID " << taskID << " step " << step << " task_avail_time[taskID] " << task_avail_time[taskID] << " sys_time " << sys_time << endl;
    }

    int dep_sat_time = 0; // the time when the dependency of the task is satisfied
    for (auto dep : taskTrajInfo[taskID][step].deps)
    {

        if (dep.first == taskID)
        {
            continue; // skip the dependency on itself
        }

        dep_sat_time = max(dep_sat_time, getDepSatTime(dep.first, dep.second)); // the time when the dependency is satisfied
        if (print_debug)
            cout << "task " << taskID << " at step " << step << " has dep on task " << dep.first << " at step " << dep.second + one_robust_offset << " dep_sat_time " << dep_sat_time << " sys_time " << sys_time << endl;
    }

    if (print_debug)
    {
        cout << "task " << taskID << " at step " << step << " dep_sat_time " << dep_sat_time << " (task_avail_time[taskID] + step - taskPlannedStep[taskID]) " << task_avail_time[taskID] + step - taskPlannedStep[taskID] << endl;
    }

    return dep_sat_time; // the time when the task is available
}

vector<pair<pair<XY, XY>, int>> AgentAssigner::build_constraint_table(int agent_start_time_norm, int agentID)
{
    vector<pair<pair<XY, XY>, int>> constraints; // for cbs
    // add the path of all other agents to constraints
    for (int i = 0; i < agentNum; ++i)
    {
        if (i == agentID)
            continue;
        // agent_prePaths stores the location from timestep 1 (agent_prePaths[i][0] is the path at step 1)
        for (int j = agent_start_time_norm; j < agent_prePaths[i].size(); ++j)
        {
            pair<int, int> loc = agent_prePaths[i][j];
            constraints.push_back(make_pair(make_pair(agent_prePaths[i][j], XY(-1, -1)), j)); // normalize start time to 0
            // if (print_debug)
            //     cout << " add vertex constraint " << agent_prePaths[i][j].first << ", " << agent_prePaths[i][j].second << " of agent " << i << " at normalized timestep " << j << endl;
            if (j >= agent_start_time_norm + 1)
            {
                constraints.push_back(make_pair(make_pair(agent_prePaths[i][j - 1], agent_prePaths[i][j]), j));
                // if (print_debug)
                //     cout << " add edge constraint " << agent_prePaths[i][j - 1].first << ", " << agent_prePaths[i][j - 1].second << " & " << agent_prePaths[i][j].first << ", " << agent_prePaths[i][j].second << " of agent " << i << " at normalized step " << j << endl;
            }
        }
    }
    return constraints;
}

// dep_taskID is the taskID of the dependency; sameLoc_dep_step is the step on the dependency trajectory that has the same location as the current task
int AgentAssigner::getDepSatTime(int dep_taskID, int sameLoc_dep_step)
{
    // if not reached yet
    if (one_robust_offset > 1 && sameLoc_dep_step + one_robust_offset == taskTrajInfo[dep_taskID].size())
    {
        if (print_debug)
            cout << "reach the second end: dep_taskID " << dep_taskID << " at step " << taskTrajInfo[dep_taskID].size() - 1 << " satTime " << trajStep_Sat[make_pair(dep_taskID, taskTrajInfo[dep_taskID].size() - 1)] << endl;
        return trajStep_Sat[make_pair(dep_taskID, taskTrajInfo[dep_taskID].size() - 1)]; // don't need to consider 1-robust if the next step of the same location is the end of the trajectory; won't get into cycle
    }
    else if (trajStep_Sat[make_pair(dep_taskID, sameLoc_dep_step + one_robust_offset)] == INT_MAX)
    {
        if (print_debug)
            cout << "INT_MAX: dep_taskID " << dep_taskID << " at step " << sameLoc_dep_step + one_robust_offset << " satTime " << trajStep_Sat[make_pair(dep_taskID, sameLoc_dep_step + one_robust_offset)] << endl;
        return INT_MAX;
    }
    else if (trajStep_Sat[make_pair(dep_taskID, sameLoc_dep_step + one_robust_offset)] != INT_MAX)
    {
        // "+1" is to make the result 1-robust ; agent can reach after the time dep reach the next step
        // can only move to the next step when the dep is at the next step;
        if (print_debug)
            cout << "valid SAT time: dep_taskID " << dep_taskID << " at step " << sameLoc_dep_step + one_robust_offset << " satTime " << trajStep_Sat[make_pair(dep_taskID, sameLoc_dep_step + one_robust_offset)] << endl;
        return trajStep_Sat[make_pair(dep_taskID, sameLoc_dep_step + one_robust_offset)];
    }
}

bool AgentAssigner::BasicSwitchable(DirectedGraph copiedGraph, int taskID, int taskStep)
{
    cout << "## tying to swtich for task " << taskID << " at step " << taskStep << endl;
    if (taskStep == taskTrajInfo[taskID].size() - 1)
    { // all other task must pass it's end location first
        return false;
    }

    int ori_to_TaskID = taskID;
    int ori_to_TaskStep = taskStep; // try to free the next location
    int ori_to_vID = taskStep2id[make_tuple(taskID, ori_to_TaskStep)];
    auto from_nodes_vID = copiedGraph.toFrom.at(ori_to_vID);

    // get the set of carrying tasks
    vector<int> carrying_tasks;
    if (print_debug)
        cout << "carrying tasks : ";
    for (int i = 0; i < agentNum; i++)
    {
        if (get<2>(resultTrack[i].back()) != -1)
        {
            carrying_tasks.push_back(get<2>(resultTrack[i].back()));
            if (print_debug)
                cout << get<2>(resultTrack[i].back()) << " ";
        }
    }
    if (print_debug)
        cout << endl;

    for (auto ori_from_vID : from_nodes_vID)
    {
        int ori_from_TaskID = get<0>(id2taskStep[ori_from_vID]);
        int ori_from_TaskStep = get<1>(id2taskStep[ori_from_vID]);

        if (ori_from_TaskID == ori_to_TaskID)
        { // same task skip type-1 edge
            continue;
        }

        cout << "precedent (ori_from_TaskID) task " << ori_from_TaskID << " at step " << ori_from_TaskStep - 1 << "( now reach step " << taskLoc[ori_from_TaskID] << " )" << endl;
        if (ori_from_TaskStep <= taskLoc[ori_from_TaskID])
        {
            cout << "Error : " << " ori_from_TaskStep " << ori_from_TaskStep << " taskLoc[ori_from_TaskID] " << taskLoc[ori_from_TaskID] << endl;
        }

        if (!preSwitchCheck(ori_from_TaskID, ori_to_TaskID, ori_to_TaskStep, ori_from_TaskStep))
        {
            cout << " preSwitchCheck failed " << endl;
            return false;
        }

        int new_from_vertexID = taskStep2id[make_tuple(ori_to_TaskID, ori_to_TaskStep + one_robust_offset)];
        int new_to_vertexID = taskStep2id[make_tuple(ori_from_TaskID, ori_from_TaskStep - one_robust_offset)];

        copiedGraph.removeEdge(ori_from_vID, ori_to_vID);
        copiedGraph.addEdge(new_from_vertexID, new_to_vertexID);
        if (copiedGraph.hasCycleFromNode(new_from_vertexID))
        {
            cout << " switch FAIL : cycle detected" << endl;
            return false;
        }

        if (print_debug)
        {
            if (!copiedGraph.hasCycleFromNode(new_from_vertexID) && copiedGraph.hasCycle())
            {
                vector<vector<int>> debug_cycles = copiedGraph.getAllCycles();
                cout << " Error inconsistent : cycle detected in the graph " << endl;
                for (auto one_debug_cycle : debug_cycles)
                {
                    cout << "cycle : ";
                    for (auto one_debug_node : one_debug_cycle)
                    {
                        auto one_debug_taskStep = id2taskStep[one_debug_node];
                        cout << one_debug_node << "(" << get<0>(one_debug_taskStep) << ", " << get<1>(one_debug_taskStep) << ") --> ";
                    }
                    cout << endl;
                }
            }
        }

        cout << "original dependency : " << "( " << ori_from_TaskID << " step " << ori_from_TaskStep << " ) --> " << " ( task " << ori_to_TaskID << " step " << ori_to_TaskStep << " ) "
             << "can switch to " << " ( task " << ori_to_TaskID << " step " << ori_to_TaskStep + 1 << " ) --> " << " ( task " << ori_from_TaskID << " step " << ori_from_TaskStep - 1 << " ) " << endl;
    }

    curr_graph = copiedGraph;

    auto deps = taskTrajInfo[taskID][ori_to_TaskStep].deps;

    // udpate the taskTrajInfo
    for (auto dep : deps)
    {
        if (dep.second < taskLoc[dep.first])
        { // already passed the dep step
            continue;
        }
        // remove dep from current taskID
        auto it = std::find(taskTrajInfo[taskID][ori_to_TaskStep].deps.begin(), taskTrajInfo[taskID][ori_to_TaskStep].deps.end(), dep);
        if (it != deps.end()) {
            taskTrajInfo[taskID][ori_to_TaskStep].deps.erase(it);
        }
        
        // remove child from original dep
        auto new_dep = make_pair(taskID, ori_to_TaskStep);
        if (std::find(taskTrajInfo[dep.first][dep.second].deps.begin(), taskTrajInfo[dep.first][dep.second].deps.end(), new_dep) == taskTrajInfo[dep.first][dep.second].deps.end())
        {
            // add dep to original dep
            taskTrajInfo[dep.first][dep.second].deps.emplace_back(new_dep);
        }
    }

    // update task_avail_time
    for (int i = 0; i < taskNum; ++i)
    {
        if (isTaskFinished(i))
        {
            continue;
        }
        task_avail_time[i] = getSatTime(i);
    }

    cout << "SUCC SWITCH " << endl;

    return true;
}

bool AgentAssigner::preSwitchCheck(int ori_from_TaskID, int ori_from_TaskStep, int ori_to_TaskID, int ori_to_TaskStep)
{
    auto start_time = std::chrono::system_clock::now();
    if (print_debug){
        cout << "preSwitchCheck : ori_from_TaskID " << ori_from_TaskID << " ori_from_TaskStep " << ori_from_TaskStep << " ori_to_TaskID " << ori_to_TaskID << " ori_to_TaskStep " << ori_to_TaskStep << " ori_from_plannedStep " << taskPlannedStep[ori_from_TaskID] << " ori_to_plannedStep " << taskPlannedStep[ori_to_TaskID] << endl;

    }
    // already passed the dep step OR finished OR is currently assigned to other agent
    int from_carrying_agent = task_carryAgent[ori_from_TaskID];
    int to_carrying_agent = task_carryAgent[ori_to_TaskID];
    bool passed = (ori_from_TaskStep - 1 <= taskPlannedStep[ori_from_TaskID]);
    bool assigned = (find(agent_assignTask.begin(), agent_assignTask.end(), ori_from_TaskID) != agent_assignTask.end());
    int nextStepSatTime = getTaskLocDepSatTime(ori_to_TaskID, ori_to_TaskStep + 1); // ori_to_TaskStep + 1 is the new_fromStep
    // shelf ori_to_TaskID should be able to reach step "ori_to_TaskStep + 1" before the that step become availbale (after or At nextStepSatTime)
    bool next_step_reachable = (nextStepSatTime != INT_MAX && (nextStepSatTime <= (sys_time + agentPickupLen[to_carrying_agent] + agentCarryLen[to_carrying_agent] - release_offset) + 2));
    bool to_task_not_relased;
    if (print_debug)
    {
        to_task_not_relased = ((sys_time + agentPickupLen[to_carrying_agent] + agentCarryLen[to_carrying_agent] - release_offset + 1) <= trajStep_Sat[make_pair(ori_from_TaskID, ori_from_TaskStep)]);
        cout << " sys_time " << sys_time << " ori_from_TaskID " << ori_from_TaskID << " ori_from_TaskStep " << ori_from_TaskStep << " ori_from_plannedStep " << taskPlannedStep[ori_from_TaskID] << " ori_from_currStep "
             << taskLoc[ori_from_TaskID] << " SAT(ori_from_TaskStep + 1)  " << trajStep_Sat[make_pair(ori_from_TaskID, ori_from_TaskStep + 1)]
             << " SAT(ori_from_TaskStep)  " << trajStep_Sat[make_pair(ori_from_TaskID, ori_from_TaskStep)]
             << " ori_to_TaskID " << ori_to_TaskID << " ori_to_TaskStep " << ori_to_TaskStep << " ori_to_plannedStep " << taskPlannedStep[ori_to_TaskID] << " ori_to_plannedStep_sysTime " << (sys_time + agentPickupLen[to_carrying_agent] + agentCarryLen[to_carrying_agent] - release_offset) << endl;
    }
    if (passed || assigned || isTaskFinished(ori_from_TaskID))
    {

        if (SWITCH == 2)
        {
            cout << "switch FAIL : passed " << passed << " assigned " << assigned << " isTaskFinished(ori_from_TaskID) " << isTaskFinished(ori_from_TaskID) << endl;
            return false;
        }
        if (assigned && !passed && next_step_reachable)
        {

            int newToTaskTime; // the earlist time that ori_from_TaskID will reach "ori_from_TaskStep - 1"
            // remain_step from task current step to the next step
            int remain_step = ori_from_TaskStep - 1 - taskPlannedStep[ori_from_TaskID];
            if (agentCarryLen[from_carrying_agent] > 0)
            {
                // if carrying
                newToTaskTime = agentPickupLen[from_carrying_agent] + agentCarryLen[from_carrying_agent] + remain_step;
            }
            else
            {
                newToTaskTime = simpleH(getAgentLoc(from_carrying_agent).first, getAgentLoc(from_carrying_agent).second, taskTrajInfo[ori_from_TaskID][taskLoc[ori_from_TaskID]].loc.first, taskTrajInfo[ori_from_TaskID][taskLoc[ori_from_TaskID]].loc.second) + remain_step;
            }

            int newFromTaskTime = agentPickupLen[to_carrying_agent] + agentCarryLen[to_carrying_agent] + 2 - release_offset; // + 1 is the next
            if (newFromTaskTime > newToTaskTime)                                                                             // the newFromTask should passed no later than the newToTask reach the constrained step
            {
                cout << "switch FAIL: ori_from_TaskStep - 1 " << ori_from_TaskStep - 1 << " planned step " << taskPlannedStep[ori_from_TaskID] << " taskLoc[ori_from_TaskID] " << taskLoc[ori_from_TaskID] << " isTaskFinished(ori_from_TaskID) " << isTaskFinished(ori_from_TaskID) << " assigned " << assigned << " passed " << passed << " blockEnd " << (ori_from_TaskStep - 1 == taskPlannedStep[ori_from_TaskID]) << " next_step_reachable " << next_step_reachable << " to_task_not_relased " << to_task_not_relased << endl;
                return false;
            }

            cout << "switch OK: ori_from_TaskStep - 1 " << ori_from_TaskStep - 1 << " planned step " << taskPlannedStep[ori_from_TaskID] << " taskLoc[ori_from_TaskID] " << taskLoc[ori_from_TaskID] << " isTaskFinished(ori_from_TaskID) " << isTaskFinished(ori_from_TaskID) << " assigned " << assigned << " passed " << passed << " blockEnd " << (ori_from_TaskStep - 1 == taskPlannedStep[ori_from_TaskID]) << " next_step_reachable " << next_step_reachable << " newToTaskTime " << newToTaskTime << " newFromTaskTime " << newFromTaskTime << " nextStepSatTime " << nextStepSatTime << " sys_time " << sys_time << " agentPickupLen[to_carrying_agent] " << agentPickupLen[to_carrying_agent] << " agentCarryLen[to_carrying_agent] " << agentCarryLen[to_carrying_agent] << " to_task_not_relased " << to_task_not_relased << endl;
        }
        else if (passed)
        {
            bool overWait = 0;
            if (assigned && passed)
            {
                cout << "switch FAIL debug : ori_from_TaskStep - 1 " << ori_from_TaskStep - 1 << " planned step " << taskPlannedStep[ori_from_TaskID] << " taskLoc[ori_from_TaskID] " << taskLoc[ori_from_TaskID] << " isTaskFinished(ori_from_TaskID) " << isTaskFinished(ori_from_TaskID) << " assigned " << assigned << " passed " << passed << " blockEnd " << (ori_from_TaskStep - 1 == taskPlannedStep[ori_from_TaskID]) << " next_step_reachable " << next_step_reachable << "trajStep_Sat " << trajStep_Sat[make_pair(ori_from_TaskID, ori_from_TaskStep)] << " sys_time " << sys_time << " agentPickupLen[to_carrying_agent] " << agentPickupLen[to_carrying_agent] << " agentCarryLen[to_carrying_agent] " << agentCarryLen[to_carrying_agent] << " ( trajStep_Sat > system + agentPickupLen + agentCarryLen ) " << (trajStep_Sat[make_pair(ori_from_TaskID, ori_from_TaskStep)] > sys_time + agentPickupLen[to_carrying_agent] + agentCarryLen[to_carrying_agent]) << " to_task_not_relased " << to_task_not_relased << endl;
            }
            else
            {
                cout << "switch FAIL: ori_from_TaskStep - 1 " << ori_from_TaskStep - 1 << " planned step " << taskPlannedStep[ori_from_TaskID] << " taskLoc[ori_from_TaskID] " << taskLoc[ori_from_TaskID] << " isTaskFinished(ori_from_TaskID) " << isTaskFinished(ori_from_TaskID) << " assigned " << assigned << " passed " << passed << " blockEnd " << (ori_from_TaskStep - 1 == taskPlannedStep[ori_from_TaskID]) << " next_step_reachable " << next_step_reachable << " to_task_not_relased " << to_task_not_relased << endl;
            }

            return false;
        }
        else
        {
            cout << "switch FAIL: ori_from_TaskStep - 1 " << ori_from_TaskStep - 1 << " planned step " << taskPlannedStep[ori_from_TaskID] << " taskLoc[ori_from_TaskID] " << taskLoc[ori_from_TaskID] << " isTaskFinished(ori_from_TaskID) " << isTaskFinished(ori_from_TaskID) << " assigned " << assigned << " passed " << passed << " blockEnd " << (ori_from_TaskStep - 1 == taskPlannedStep[ori_from_TaskID]) << " next_step_reachable " << next_step_reachable << " to_task_not_relased " << to_task_not_relased << endl;
            return false;
        }
    }
    if (print_debug)
    {
        cout << "preSwitchCheck valid : ori_from_TaskID " << ori_from_TaskID << " ori_from_TaskStep " << ori_from_TaskStep << " ori_to_TaskID " << ori_to_TaskID << " ori_to_TaskStep " << ori_to_TaskStep << endl;
    }

    debug_time["SWITCH -- switch edge -- preSwitchCheck"] += std::chrono::duration<double>(std::chrono::system_clock::now() - start_time).count();


    return true;
}

void AgentAssigner::updateNodeDep(int ori_to_TaskID, int ori_to_TaskStep)
{
    auto deps = taskTrajInfo[ori_to_TaskID][ori_to_TaskStep].deps;

    // udpate the taskTrajInfo
    for (auto dep : deps)
    {
        if (dep.second < taskLoc[dep.first])
        { // already passed the dep step
            continue;
        }
        // remove dep from current ori_to_TaskID
        auto it = std::find(taskTrajInfo[ori_to_TaskID][ori_to_TaskStep].deps.begin(), taskTrajInfo[ori_to_TaskID][ori_to_TaskStep].deps.end(), dep);
        if (it != deps.end())
        {
            taskTrajInfo[ori_to_TaskID][ori_to_TaskStep].deps.erase(it);
        }
        

        auto new_dep = make_pair(ori_to_TaskID, ori_to_TaskStep);
        if (std::find(taskTrajInfo[dep.first][dep.second].deps.begin(), taskTrajInfo[dep.first][dep.second].deps.end(), new_dep) == taskTrajInfo[dep.first][dep.second].deps.end())
        {
            if (taskTrajInfo[ori_to_TaskID][ori_to_TaskStep].loc != taskTrajInfo[dep.first][dep.second].loc)
            {
                cout << "Error : updateNodeDep : ori_to_TaskID " << ori_to_TaskID << " ori_to_TaskStep " << ori_to_TaskStep << " dep.first " << dep.first << " dep.second " << dep.second << endl;
                cout << "taskTrajInfo[ori_to_TaskID][ori_to_TaskStep].loc : (" << taskTrajInfo[ori_to_TaskID][ori_to_TaskStep].loc.first << ", " << taskTrajInfo[ori_to_TaskID][ori_to_TaskStep].loc.second << ")" << endl;
                cout << "taskTrajInfo[dep.first][dep.second].loc : (" << taskTrajInfo[dep.first][dep.second].loc.first << ", " << taskTrajInfo[dep.first][dep.second].loc.second << ")" << endl;
            }

            // add dep to original dep
            taskTrajInfo[dep.first][dep.second].deps.emplace_back(new_dep);
            if (print_debug)
            {
                cout << "remove node dep from task " << ori_to_TaskID << " step " << ori_to_TaskStep << " original dep task " << dep.first << " step " << dep.second << endl;
                cout << "add dep from task " << dep.first << " step " << dep.second << " current dep task " << ori_to_TaskID << " step " << ori_to_TaskStep << endl;
            }
        }
    }
}

void AgentAssigner::updateEdgeDep(int ori_from_TaskID, int ori_from_TaskStep, int ori_to_TaskID, int ori_to_TaskStep)
{

    // udpate the taskTrajInfo
    auto dep = make_pair(ori_from_TaskID, ori_from_TaskStep - 1);
    // remove dep from current ori_to_TaskID
    auto it = std::find(taskTrajInfo[ori_to_TaskID][ori_to_TaskStep].deps.begin(), taskTrajInfo[ori_to_TaskID][ori_to_TaskStep].deps.end(), dep);
    if (it == taskTrajInfo[ori_to_TaskID][ori_to_TaskStep].deps.end())
    {
        cout << "Warning : dep not found in task; ori_from_TaskID " << ori_from_TaskID << " ori_from_TaskStep " << ori_from_TaskStep << " ori_to_TaskID " << ori_to_TaskID << " ori_to_TaskStep " << ori_to_TaskStep << endl;
        cout << "existing deps : ";
        for (auto dep : taskTrajInfo[ori_to_TaskID][ori_to_TaskStep].deps)
        {
            cout << "(" << dep.first << "," << dep.second << ") ; ";
        }
    }
    else{
        taskTrajInfo[ori_to_TaskID][ori_to_TaskStep].deps.erase(it);
    }
    

    auto new_dep = make_pair(ori_to_TaskID, ori_to_TaskStep);
    if (std::find(taskTrajInfo[dep.first][dep.second].deps.begin(), taskTrajInfo[dep.first][dep.second].deps.end(), new_dep) == taskTrajInfo[dep.first][dep.second].deps.end())
    {

        if (taskTrajInfo[ori_to_TaskID][ori_to_TaskStep].loc != taskTrajInfo[dep.first][dep.second].loc) 
        {
            cout << "Error : updateEdgeDep : ori_to_TaskID " << ori_to_TaskID << " ori_to_TaskStep " << ori_to_TaskStep << " dep.first " << dep.first << " dep.second " << dep.second << endl;
            cout << "taskTrajInfo[ori_to_TaskID][ori_to_TaskStep].loc : (" << taskTrajInfo[ori_to_TaskID][ori_to_TaskStep].loc.first << ", " << taskTrajInfo[ori_to_TaskID][ori_to_TaskStep].loc.second << ")" << endl;
            cout << "taskTrajInfo[dep.first][dep.second].loc : (" << taskTrajInfo[dep.first][dep.second].loc.first << ", " << taskTrajInfo[dep.first][dep.second].loc.second << ")" << endl;
        }

        // add dep to original dep
        taskTrajInfo[dep.first][dep.second].deps.emplace_back(new_dep);
        if (print_debug)
        {
            cout << "remove edge dep from task " << ori_to_TaskID << " step " << ori_to_TaskStep << " original dep task " << dep.first << " step " << dep.second << endl;
            cout << "add dep from task " << dep.first << " step " << dep.second << " current dep task " << ori_to_TaskID << " step " << ori_to_TaskStep << endl;
        }
    }
}

bool AgentAssigner::SwitchableBreakCycles(DirectedGraph &graph, int fromTask, int fromTaskStep, int taskID, int taskStep, int depth, vector<pair<pair<int, int>, pair<int, int>>> &updated_task_step, int &trail)
{
    if (depth > switch_depth_threshold || updated_task_step.size() > switch_edge_threshold || trail > trail_threshold)
    {
        cout << "SwitchableBreakCycles : depth " << depth << " exceed threshold " << switch_depth_threshold << " or updated_task_step size " << updated_task_step.size() << " exceed threshold " << switch_edge_threshold << " or trail " << trail << " exceed threshold " << trail_threshold << endl;
        return false;
    }

    DirectedGraph copiedGraph = graph;
    vector<pair<pair<int, int>, pair<int, int>>> updated_task_step_copy = updated_task_step;

    cout << "SwitchableBreakCycles : tying to swtich for task " << taskID << " at step " << taskStep << " depth " << depth << endl;

    if (print_debug)
    {
        cout << "## Analysis ---- depth " << depth << " : tying to swtich for task " << taskID << " at step " << taskStep << " num_dep " << taskTrajInfo[taskID][taskStep].deps.size() << endl;
        // get some information for switchbale analysis
        int num_task_remaining_deps = 0;
        for (int i = taskLoc[taskID] + 1; i < taskTrajInfo[taskID].size(); ++i)
        {
            if (taskTrajInfo[taskID][i].deps.size() > 0)
            {
                num_task_remaining_deps += taskTrajInfo[taskID][i].deps.size();
            }
        }
        cout << " num_task_remaining_deps " << num_task_remaining_deps;
        cout << " currStep_deps : ";
        for (auto one_dep : taskTrajInfo[taskID][taskStep].deps)
        {
            cout << "( " << one_dep.first << " " << one_dep.second << " curr " << taskLoc[one_dep.first] << " / " << taskTrajInfo[one_dep.first].size() - 1 << " ) ; ";
        }
    }

    if (taskStep == taskTrajInfo[taskID].size() - 1)
    { // all other task must pass it's end location first
        if (print_debug)
            cout << "FAIL : SwitchableBreakCycles: task " << taskID << " at step " << taskStep << " is finished" << endl;
        return false;
    }

    vector<vector<int>> cycles;

    if (print_debug)
        cout << "before switch : updated_task_step_copy size is " << updated_task_step_copy.size() << endl;
    bool succ;
    if (SWITCH == 6 && fromTask != -1 && fromTaskStep != -1)
    {
        succ = SwitchEdgeCycles(copiedGraph, cycles, fromTask, fromTaskStep, taskID, taskStep, updated_task_step_copy); // returns true if there's no cycle OR only one cycle
    }
    else
    {
        succ = SwitchVertexCycles(copiedGraph, cycles, taskID, taskStep, updated_task_step_copy); // returns true if there's no cycle OR only one cycle
    }

    trail += updated_task_step_copy.size();
    if (print_debug)
        cout << "after switch : updated_task_step_copy size is " << updated_task_step_copy.size() << endl;

    if (succ && cycles.size() == 0)
    {
        cout << "no cycle detected ~ depth " << depth << endl;
        if (print_debug)
        {
            auto debug_cycles = graph.getAllCycles();
            cout << "debug_cycles size : " << debug_cycles.size() << endl;
            for (auto one_cycle : debug_cycles)
            {
                cout << "debug cycle : ";
                for (auto node : one_cycle)
                {
                    cout << node << " ";
                }
                cout << endl;
            }
            cout << "debug has cycle : " << graph.hasCycle() << endl;
        }
        graph = copiedGraph;
        updated_task_step = updated_task_step_copy;
        return true;
    }
    else if (succ)
    { // try to break the cycle
        cout << "### SwitchableBreakCycles: one cycle detected, try to break edges " << endl;
        vector<bool> cycle_break_succ;
        cycle_break_succ.resize(cycles.size(), false);
        for (int i = 0; i < cycles.size(); ++i)
        {
            auto cycle = cycles[i];
            if (print_debug)
            {
                cout << "cycle " << i << " : ";
                for (auto node : cycle)
                {
                    cout << node << " ";
                }
                cout << endl;
            }

            if (!copiedGraph.doesCycleExist(cycle))
            {
                cout << "cycle " << i << " is not in the graph;" << endl;
                cycle_break_succ[i] = true;

                continue;
            }

            for (int idx = 1; idx < cycle.size() - 1; ++idx)
            { // start from 1 to skip the newly added edge
                int fromNode = cycle[idx];
                int toNode = cycle[idx + 1];

                int to_taskID = get<0>(id2taskStep[toNode]);
                int to_taskStep = get<1>(id2taskStep[toNode]);
                int from_taskID = get<0>(id2taskStep[fromNode]);
                int from_taskStep = get<1>(id2taskStep[fromNode]);

                if (find(updated_task_step_copy.begin(), updated_task_step_copy.end(), make_pair(make_pair(from_taskID, from_taskStep), make_pair(to_taskID, to_taskStep))) != updated_task_step_copy.end())
                {
                    cout << "SwitchableBreakCycles: edge " << fromNode << " ( task " << from_taskID << " step " << from_taskStep << " ) to " << toNode << " ( task " << to_taskID << " step " << to_taskStep << " ) already updated, skip" << endl;
                    continue;
                }

                if (to_taskID == from_taskID)
                {
                    cout << "SwitchableBreakCycles: edge " << fromNode << " to " << toNode << " is type 1 edge, skip" << endl;
                    continue;
                }
                if (print_debug)
                    cout << "SwitchableBreakCycles: try to break cycle from edge " << fromNode << " ( task " << from_taskID << " step " << from_taskStep << " ) to " << toNode << " ( task " << to_taskID << " step " << to_taskStep << " )" << endl;

                bool succ = SwitchableBreakCycles(copiedGraph, from_taskID, from_taskStep, to_taskID, to_taskStep, depth + 1, updated_task_step_copy, trail);
                if (succ)
                {
                    cycle_break_succ[i] = true;
                }
            }

            if (!cycle_break_succ[i])
            { // if one cycle can not break
                return false;
            }
        }

        if (std::all_of(cycle_break_succ.begin(), cycle_break_succ.end(), [](bool b)
                        { return b; })) // if all cycles can be broken
        {
            if (print_debug)
                cout << "all cycles can be broken ~ depth " << depth << " update_task_step_copy size is " << updated_task_step_copy.size() << endl;
            graph = copiedGraph;
            updated_task_step = updated_task_step_copy;
            return succ;
        }
    }

    return false;
}

// returns true if there's no cycle or only one cycle
// SwitchVertex will switch all the type-2 in_edges of (taskID, taskStep); so the original cycle must be broken; but there could be new cycles introduced by other task's dependencies
bool AgentAssigner::SwitchVertexCycles(DirectedGraph &copiedGraph, vector<vector<int>> &cycles, int taskID, int taskStep, vector<pair<pair<int, int>, pair<int, int>>> &updated_task_step)
{

    int ori_to_TaskID = taskID;
    int ori_to_TaskStep = taskStep; // try to free the next location
    int ori_to_vID = taskStep2id[make_tuple(taskID, ori_to_TaskStep)];
    cout << "switch vertex " << ori_to_vID << " for task " << taskID << " at step " << taskStep << endl;
    auto from_nodes_vID = copiedGraph.toFrom.at(ori_to_vID);
    bool succ = true;
    int num_of_cycle = 0;
    int num_type1_edge = 0;

    for (auto ori_from_vID : from_nodes_vID)
    {

        if (print_debug)
            cout << "from node " << ori_from_vID << endl;
        int ori_from_TaskID = get<0>(id2taskStep[ori_from_vID]);
        int ori_from_TaskStep = get<1>(id2taskStep[ori_from_vID]);

        if (ori_from_TaskID == ori_to_TaskID)
        { // same task skip type-1 edge
            num_type1_edge++;
            continue;
        }

        cout << "new precedent (ori_from_TaskID) task " << ori_from_TaskID << " at step " << ori_from_TaskStep - 1 << "( now reach step " << taskLoc[ori_from_TaskID] << " )" << endl;
        if (ori_from_TaskStep <= taskLoc[ori_from_TaskID]) // when from task reach ori_from_TaskStep; the  type-2 edge should be removed
        {
            cout << "Error : " << " ori_from_TaskStep " << ori_from_TaskStep << " taskLoc[ori_from_TaskID] " << taskLoc[ori_from_TaskID] << endl;
        }

        if (!preSwitchCheck(ori_from_TaskID, ori_from_TaskStep, ori_to_TaskID, ori_to_TaskStep))
        {
            cout << " preSwitchCheck failed " << endl;
            return false;
        }
        updated_task_step.push_back(make_pair(make_pair(ori_from_TaskID, ori_from_TaskStep), make_pair(ori_to_TaskID, ori_to_TaskStep))); // push back the current task step

        int new_from_vertexID = taskStep2id[make_tuple(ori_to_TaskID, ori_to_TaskStep + one_robust_offset)];
        int new_to_vertexID = taskStep2id[make_tuple(ori_from_TaskID, ori_from_TaskStep - one_robust_offset)];

        copiedGraph.removeEdge(ori_from_vID, ori_to_vID);
        copiedGraph.addEdge(new_from_vertexID, new_to_vertexID);

        auto one_cycles = copiedGraph.getCycleInGraph(new_from_vertexID);
        cycles.insert(cycles.end(), one_cycles.begin(), one_cycles.end());

        if (print_debug)
            cout << " find cycle size " << one_cycles.size() << " curr_total cycle size " << cycles.size() << endl;

        cout << "original dependency : " << "( " << ori_from_TaskID << " step " << ori_from_TaskStep << " ) --> " << " ( task " << ori_to_TaskID << " step " << ori_to_TaskStep << " ) "
             << "can switch to " << " ( task " << ori_to_TaskID << " step " << ori_to_TaskStep + 1 << " ) --> " << " ( task " << ori_from_TaskID << " step " << ori_from_TaskStep - 1 << " ) " << endl;
    }

    if (from_nodes_vID.size() == num_type1_edge)
    {
        cout << "switch FAIL : no type 2 edge" << endl;
        return false;
    }

    copiedGraph.removeDuplicateCycles(cycles); // remove duplicate cycles

    return succ;
}

// returns true if there's no cycle or only one cycle
bool AgentAssigner::SwitchEdgeCycles(DirectedGraph &copiedGraph, vector<vector<int>> &cycles, int ori_from_TaskID, int ori_from_TaskStep, int ori_to_TaskID, int ori_to_TaskStep, vector<pair<pair<int, int>, pair<int, int>>> &updated_task_step)
{
    int ori_to_vID = taskStep2id[make_tuple(ori_to_TaskID, ori_to_TaskStep)];
    int ori_from_vID = taskStep2id[make_tuple(ori_from_TaskID, ori_from_TaskStep)];
    cout << "switch edge " << ori_from_vID << " (" << ori_from_TaskID << " step " << ori_from_TaskStep << ") --> " << ori_to_vID << " ( " << ori_to_TaskID << " step " << ori_to_TaskStep << ")" << endl;

    if (ori_from_TaskID == ori_to_TaskID)
    {
        // type-1 edge can not be switched
        return false;
    }

    cout << "new precedent (ori_from_TaskID) task " << ori_from_TaskID << " at step " << ori_from_TaskStep - 1 << "( now reach step " << taskLoc[ori_from_TaskID] << " )" << endl;
    if (ori_from_TaskStep <= taskLoc[ori_from_TaskID]) // when from task reach ori_from_TaskStep; the  type-2 edge should be removed
    {
        cout << "Error : " << " ori_from_TaskStep " << ori_from_TaskStep << " taskLoc[ori_from_TaskID] " << taskLoc[ori_from_TaskID] << endl;
    }

    if (!preSwitchCheck(ori_from_TaskID, ori_from_TaskStep, ori_to_TaskID, ori_to_TaskStep))
    {
        cout << " preSwitchCheck failed " << endl;
        return false;
    }

    int new_from_vertexID = taskStep2id[make_tuple(ori_to_TaskID, ori_to_TaskStep + one_robust_offset)];
    int new_to_vertexID = taskStep2id[make_tuple(ori_from_TaskID, ori_from_TaskStep - one_robust_offset)];
    updated_task_step.push_back(make_pair(make_pair(ori_from_TaskID, ori_from_TaskStep), make_pair(ori_to_TaskID, ori_to_TaskStep))); // push back the current task step
    copiedGraph.removeEdge(ori_from_vID, ori_to_vID);
    copiedGraph.addEdge(new_from_vertexID, new_to_vertexID);
    cycles = copiedGraph.getCycleInGraph(new_from_vertexID);
    

    if (print_debug)
    {
        cout << " find cycle size " << cycles.size() << endl;
        for (auto one_cycle : cycles)
        {
            cout << "cycle : ";
            for (auto node : one_cycle)
            {
                cout << node << " ";
            }
            cout << endl;
        }
    }
    return true;
}

bool AgentAssigner::trajReplanGroup(int agentID, set<int> &finished_shelves, vector<vector<bool>> & mapf_map, vector<vector<pair<int, int>>> &mapf_solution, TPG &TPG)
{
    int taskID = agent_assignTask[agentID];
    auto build_table_start_time = std::chrono::system_clock::now();

    SIPP path_planner(mapf_map, mapf_solution[taskID][0], mapf_solution[taskID].back(), pickup_offset);

    // build PathTable
    PathTable path_table(path_planner.map_size, path_planner.map_size);

    // get the set of dependent tasks
    set<int> removal_set;
    int opt_end_step = min((int)(taskTrajInfo[taskID].size() - 1), taskPlannedStep[taskID] + traj_replan_window);
    for (int step = taskPlannedStep[taskID]; step <= opt_end_step; ++step)
    {
        auto deps = taskTrajInfo[taskID][step].deps;
        for (auto dep : deps)
        {
            int from_node = taskStep2id[make_tuple(dep.first, dep.second + 1)];
            int to_node = taskStep2id[make_tuple(taskID, step)];

            if (find(agent_assignTask.begin(), agent_assignTask.end(), dep.first) == agent_assignTask.end() && dep.first != taskID && curr_graph.EdgeInGraph(from_node, to_node) && find(finished_shelves.begin(), finished_shelves.end(), dep.first) == finished_shelves.end())
            {
                removal_set.insert(dep.first);
                if (print_debug)
                    cout << "task " << taskID << " step " << step << " has dep task " << dep.first << " step " << dep.second << " at loc (" << taskTrajInfo[dep.first][dep.second].loc.first << "," << taskTrajInfo[dep.first][dep.second].loc.second << ") which is not assigned to any agent, add to removal set" << endl;
            }
        }
    }

    if (removal_set.size() == 0){
        debug_time["trajRelan -- pathtable total"] += std::chrono::duration<double>(std::chrono::system_clock::now() - build_table_start_time).count();
        return false;
    }



    // set the task not in removal_set and not in finished_shelves to space_time_obstacles
    for (int shelf_i = 0; shelf_i < taskTrajInfo.size(); ++shelf_i)
    {
        if (finished_shelves.find(shelf_i) != finished_shelves.end() || removal_set.find(shelf_i) != removal_set.end() || find(agent_assignTask.begin(), agent_assignTask.end(), shelf_i) != agent_assignTask.end())
        {
            if (print_debug)
                cout << "shelf " << shelf_i << " is finished " << (finished_shelves.find(shelf_i) != finished_shelves.end()) << " or is in removal set " << (removal_set.find(shelf_i) != removal_set.end()) << " or is assigned to an agent " << (find(agent_assignTask.begin(), agent_assignTask.end(), shelf_i) != agent_assignTask.end()) << ", skip" << endl;
            continue; // skip finished shelves or the ones in removal set
        }
        path_table.insertPathAllowAfter(shelf_i,  mapf_solution[shelf_i], lowMap[0].size(), 0, traj_one_robust);
    }

    // hold the planned steps for the carrying task
    for (int shelf_i : agent_assignTask)
    {
        if (shelf_i != taskID && shelf_i >= 0)
        {
            int hold_step = max(TPG.shelf_constrain_t[shelf_i], 0); // hold the step for the shelf to be carried
            if (print_debug)
                cout << "hold_step for shelf " << shelf_i << " hold to mapf_t " << hold_step << " taskPlannedStep[shelf_i] " << taskPlannedStep[shelf_i] << " planned step loc (" << taskTrajInfo[shelf_i][taskPlannedStep[shelf_i]].loc.first << "," << taskTrajInfo[shelf_i][taskPlannedStep[shelf_i]].loc.second << ") and task current step :  " << taskLoc[shelf_i] << " TPG.shelf_constrain_t[shelf_i] " << TPG.shelf_constrain_t[shelf_i] << endl;
            assert(hold_step >= 0);
            path_table.insertPathAllowAfter(shelf_i, mapf_solution[shelf_i], lowMap[0].size(), hold_step, traj_one_robust);
        }
    }



    // hold the traj_replan_window for current task
    int hold_end_step = max(TPG.shelf_constrain_t[taskID], 0); // hold the step for the shelf to be carried
    int additional_holding_end_step = getTrajStep(mapf_solution[taskID], hold_end_step);
    if (print_debug)
        cout << "hold_end_step for shelf " << taskID << " is " << hold_end_step << " additional_holding_end_step " << additional_holding_end_step << " taskPlannedStep[taskID] " << taskPlannedStep[taskID] << " planned step loc (" << taskTrajInfo[taskID][taskPlannedStep[taskID]].loc.first << "," << taskTrajInfo[taskID][taskPlannedStep[taskID]].loc.second << ") and task current step :  " << taskLoc[taskID] << " TPG.shelf_constrain_t[taskID] " << TPG.shelf_constrain_t[taskID] << endl;
    path_table.insertPathAllowAfter(taskID, mapf_solution[taskID], lowMap[0].size(), additional_holding_end_step, traj_one_robust);
    debug_time["trajRelan -- pathtable total"] += std::chrono::duration<double>(std::chrono::system_clock::now() - build_table_start_time).count();

    // random replan priority
    std::vector<int> removal_vec(removal_set.begin(), removal_set.end());
    std::shuffle(removal_vec.begin(), removal_vec.end(), g);

    // replan path for shelves in removal_vec
    ConstraintTable constraint_table(lowMap[0].size(), path_planner.map_size, &path_table);
    std::unordered_map<int, vector<pair<int, int>>> shelf_newPath;
    bool replan_succ = true;
    for (auto shelf_i : removal_vec)
    {
        path_planner.update_config(mapf_solution[shelf_i][0], mapf_solution[shelf_i].back(), mapf_solution[shelf_i].size()); // update the start and end location of the path planner
        auto sipp_start_time = std::chrono::system_clock::now();
        auto new_traj = path_planner.findPathTraj(constraint_table);
        debug_time["trajRelan -- SIPP total"] += std::chrono::duration<double>(std::chrono::system_clock::now() - sipp_start_time).count();
        if (new_traj.size() == 0)
        {
            cout << "Warning : path planner failed to find a path for shelf " << shelf_i << endl;
            replan_succ = false;
            break;
        }
        else
        {
            auto new_path = path_planner.formatPath(new_traj, true);
            if (print_debug)
            {
                cout << "path planner found a path for shelf " << shelf_i << endl;
                for (int i = 0; i < new_path.size(); ++i)
                {
                    cout << "(" << new_path[i].first << "," << new_path[i].second << ") --> ";
                }
                cout << endl;
            }
            shelf_newPath[shelf_i] = new_path;
            path_table.insertPathAllowAfter(shelf_i, new_path, lowMap[0].size(), 0, traj_one_robust);
        }
    }

    // int new_plan_traj_sum = 0;
    // int new_plan_simp_traj_sum = 0;
    // int ori_plan_traj_sum = 0;
    // int ori_plan_simp_traj_sum = 0;
    for (auto &shelf_path : shelf_newPath)
    {
        int shelf_i = shelf_path.first;
        auto simp_path = getSimpTraj(shelf_path.second);
        auto ori_simp_path = getSimpTraj(mapf_solution[shelf_i]);
        int ori_size = mapf_solution[shelf_i].size();
        // new_plan_simp_traj_sum += simp_path.size();
        // new_plan_traj_sum += shelf_path.second.size();
        // ori_plan_traj_sum += mapf_solution[shelf_i].size();
        // ori_plan_simp_traj_sum += ori_simp_path.size();
        mapf_solution[shelf_i].clear();
        mapf_solution[shelf_i] = shelf_path.second; // update the mapf_solution with the new path
        if (simp_path.size() > ori_simp_path.size() || shelf_path.second.size() > mapf_solution[shelf_i].size())
        {
            cout << "Warning : new path for shelf " << shelf_i << " is longer than the original path, new path size " << simp_path.size() << " > original path size " << ori_simp_path.size() << endl;
            replan_succ = false;
        }
        else{
            cout << "replan shelf traj okay " << shelf_i << " with new simp path size " << simp_path.size() << " <= original simp path size " << ori_simp_path.size() << " and new traj size "  << mapf_solution[shelf_i].size() << " ori " << ori_size << endl;
        }

    }



    if (print_debug)
    {
        cout << "removal set size : " << removal_vec.size() << " shelves : ";
        for (auto shelf_i : removal_vec)
        {
            cout << shelf_i << " ";
        }
        cout << endl;

        cout << "carrying shelves : ";
        for (auto shelf_i : agent_assignTask)
        {
            if (shelf_i != -1)
            {
                cout << shelf_i << " ";
            }
        }
        cout << endl;

        if (replan_succ){
            TPG.mapf_collision_check(mapf_solution);
            // if (traj_one_robust > 0){
            //     TPG.mapf_collision_check_one_robust(mapf_solution);
            // }

        }
        
    }




    if (replan_succ){
        // update graph and dep in taskTrajInfo
        // set<pair<pair<int, int>, pair<int, int>>> debug_fromTaskStep_toTaskStep;
        // auto copied_taskTrajInfo = taskTrajInfo;

        // if (print_debug){
        //     for (int shelf_i = 0; shelf_i < taskTrajInfo.size(); ++shelf_i)
        //     {
        //         for (int step = taskLoc[shelf_i]; step < taskTrajInfo[shelf_i].size(); ++step)
        //         {
        //             auto deps = taskTrajInfo[shelf_i][step].deps;
        //             for (auto dep : deps)
        //             {

                        

        //                 debug_fromTaskStep_toTaskStep.insert(make_pair(make_pair(dep.first, dep.second), make_pair(shelf_i, step)));
        //                 if (print_debug && taskTrajInfo[shelf_i][step].loc != taskTrajInfo[dep.first][dep.second].loc)
        //                 {
        //                     cout << "debug fromTaskStep toTaskStep Error : dep from shelf " << dep.first << " step " << dep.second << " loc (" << taskTrajInfo[dep.first][dep.second].loc.first << "," << taskTrajInfo[dep.first][dep.second].loc.second << ") to shelf " << shelf_i << " step " << step << " loc (" << taskTrajInfo[shelf_i][step].loc.first << "," << taskTrajInfo[shelf_i][step].loc.second << ")" << endl;
        //                 }
        //                 else
        //                 {
        //                     cout << "debug fromTaskStep toTaskStep OK : dep from shelf " << dep.first << " step " << dep.second << " loc (" << taskTrajInfo[dep.first][dep.second].loc.first << "," << taskTrajInfo[dep.first][dep.second].loc.second << ") to shelf " << shelf_i << " step " << step << " loc (" << taskTrajInfo[shelf_i][step].loc.first << "," << taskTrajInfo[shelf_i][step].loc.second << ")" << endl;
        //                 }
        //             }
        //         }
        //     }
        // }

        std::map<int, std::vector<int>> mapf_oriStep_removal_vec; // save the original step for the removal shelves
        vector<vector<PointInfo>> taskTrajInfo_copy = taskTrajInfo; // copy the taskTrajInfo to update the information
        DirectedGraph graph_copy = curr_graph; // copy the current graph to update the information
        auto trajStep_Sat_copy = trajStep_Sat; // copy the trajStep_Sat to update the information

        set<XY> new_pass_locs; // save the new pass locations for the shelves in removal_vec
        map<pair<int, int>, pair<int, int>> oriTaskStep_simpTaskStep; // map from (taskID, taskStep) to (vertexID, loc)
        map<int, vector<XY>> shelf_newSimpTraj; // save the step and the sat time for the task
        auto part1_start_time = std::chrono::system_clock::now();
        // SEC remove information 
        for (int one_remove_shelf : removal_vec)
        {
            if (print_debug)
                cout << "update information for removal shelf " << one_remove_shelf << endl;

            
            
            for (auto one_loc : shelf_newPath[one_remove_shelf])
            {
                new_pass_locs.insert(one_loc);
                if (print_debug) cout << " ( " << one_loc.first << "," << one_loc.second << " ) --> ";
            }
            if (print_debug) cout << endl;

            // SEC : update dep in other unremoved shelves and curr_graph and trajStep_Sat
            for (int replan_step = taskPlannedStep[one_remove_shelf] + 1; replan_step < taskTrajInfo[one_remove_shelf].size(); ++replan_step) // remove the imformation from trajectory replannstep + 1 
            {
                // if (replan_step + 1 < taskTrajInfo[one_remove_shelf].size()){ // if it's not the last step; the last step should not constrian other shelves 
                //     int next_node_id = taskStep2id[make_tuple(one_remove_shelf, replan_step + 1)]; // the to nodes have the same location as current replan_step's location 
                //     std::unordered_set<int> to_nodes;
                //     if (curr_graph.fromTo.find(next_node_id) != curr_graph.fromTo.end()){
                //         to_nodes = curr_graph.fromTo.at(next_node_id); // get the to nodes of the next node
                //     }
    
    
                //     for (int one_to_node : to_nodes){
                //         int to_taskID = get<0>(id2taskStep[one_to_node]);
                //         int to_taskStep = get<1>(id2taskStep[one_to_node]);
                //         if (to_taskID == one_remove_shelf || find(removal_vec.begin(), removal_vec.end(), to_taskID) != removal_vec.end() || to_taskID == -1){
                //             continue; // skip the same task
                //         }


                //         if (taskTrajInfo[to_taskID][to_taskStep].loc != taskTrajInfo[one_remove_shelf][replan_step].loc)
                //         { // if the location is not the same, skip
                //             cout << " Error : to_taskID " << to_taskID << " step " << to_taskStep << " loc (" << taskTrajInfo[to_taskID][to_taskStep].loc.first << "," << taskTrajInfo[to_taskID][to_taskStep].loc.second << ") is not the same as one_remove_shelf " << one_remove_shelf << " replan_step " << replan_step << " loc (" << taskTrajInfo[one_remove_shelf][replan_step].loc.first << "," << taskTrajInfo[one_remove_shelf][replan_step].loc.second << ")" << endl;
                //         }
                //         else{
                //             cout << "OK : to_taskID " << to_taskID << " step " << to_taskStep << " loc (" << taskTrajInfo[to_taskID][to_taskStep].loc.first << "," << taskTrajInfo[to_taskID][to_taskStep].loc.second << ") is the same as one_remove_shelf " << one_remove_shelf << " replan_step " << replan_step << " loc (" << taskTrajInfo[one_remove_shelf][replan_step].loc.first << "," << taskTrajInfo[one_remove_shelf][replan_step].loc.second << ")" << endl;
                //         }

                //         // remove the dep in taskTrajInfo from to_nodes
                //         auto it = std::find(taskTrajInfo[to_taskID][to_taskStep].deps.begin(), taskTrajInfo[to_taskID][to_taskStep].deps.end(), make_pair(one_remove_shelf, replan_step));
                //         if (it != taskTrajInfo[to_taskID][to_taskStep].deps.end())
                //         {
                //             taskTrajInfo[to_taskID][to_taskStep].deps.erase(it);
                //             if (print_debug){
                //                 cout << "remove dep of shelf " << one_remove_shelf << " step " << replan_step << " from task " << to_taskID << " step " << to_taskStep << endl;
                //                 // debug_fromTaskStep_toTaskStep.erase(make_pair(make_pair(one_remove_shelf, replan_step), make_pair(to_taskID, to_taskStep))); // remove the dep from debug set
                //                 auto it = std::find(debug_fromTaskStep_toTaskStep.begin(), debug_fromTaskStep_toTaskStep.end(), make_pair(make_pair(one_remove_shelf, replan_step), make_pair(to_taskID, to_taskStep)));
                //                 if (it != debug_fromTaskStep_toTaskStep.end())
                //                 {
                //                     debug_fromTaskStep_toTaskStep.erase(it); // remove the dep from debug set
                //                 }
                //             }
                //         }
                        
                        
                //     }
    
                //     if (print_debug){
                //         // check if any type in debug_fromTaskStep_toTaskStep still starts with (one_remove_shelf, replan_step)
                //         for (auto dep : debug_fromTaskStep_toTaskStep)
                //         {
                //             if (dep.first.first == one_remove_shelf && dep.first.second == replan_step && dep.second.first != one_remove_shelf && find(removal_vec.begin(), removal_vec.end(), dep.second.first) == removal_vec.end())
                //             {
                //                 cout << "Error : still has dep from shelf " << one_remove_shelf << " step " << replan_step <<  " at loc (" << taskTrajInfo[one_remove_shelf][replan_step].loc.first << "," << taskTrajInfo[one_remove_shelf][replan_step].loc.second << ") "
                //                      << " to task " << dep.second.first << " step " << dep.second.second << " at loc (" << taskTrajInfo[dep.second.first][dep.second.second].loc.first << "," << taskTrajInfo[dep.second.first][dep.second.second].loc.second << ") ; dep first info " << dep.first.first << " " << dep.first.second  << endl;
                //                 exit(1); // exit the program if the graph has cycle
                //             }
                //         }

                //         // // check if any type in debug_fromTaskStep_toTaskStep still ends with (one_remove_shelf, replan_step)
                //         // for (auto dep : debug_fromTaskStep_toTaskStep)
                //         // {
                //         //     if (dep.second.first == one_remove_shelf && dep.second.second == replan_step )
                //         //     {
                //         //         cout << "Warning : still has dep from shelf " << one_remove_shelf << " step " << replan_step <<  " at loc (" << taskTrajInfo[one_remove_shelf][replan_step].loc.first << "," << taskTrajInfo[one_remove_shelf][replan_step].loc.second << ") "
                //         //              << " to task " << dep.second.first << " step " << dep.second.second << " at loc (" << taskTrajInfo[dep.second.first][dep.second.second].loc.first << "," << taskTrajInfo[dep.second.first][dep.second.second].loc.second << ")" << endl;
                //         //     }
                //         // }
                //     }
                // }
                

                // remove the item that depends on the one_remove_shelf at replan_step // TODO this part can be optimized
                for (int cons_shelf = 0; cons_shelf < taskNum; ++cons_shelf)
                {
                    if (cons_shelf == one_remove_shelf || find(removal_vec.begin(), removal_vec.end(), cons_shelf) != removal_vec.end() || cons_shelf == -1 || finished_shelves.find(cons_shelf) != finished_shelves.end())
                    {
                        continue; // skip the same shelf or the shelves in removal set
                    }

                    for (int cons_step = taskLoc[cons_shelf]; cons_step < taskTrajInfo[cons_shelf].size(); ++cons_step)
                    {

                        auto it = std::find(taskTrajInfo[cons_shelf][cons_step].deps.begin(), taskTrajInfo[cons_shelf][cons_step].deps.end(), make_pair(one_remove_shelf, replan_step));
                        if (it != taskTrajInfo[cons_shelf][cons_step].deps.end())
                        {
                            taskTrajInfo[cons_shelf][cons_step].deps.erase(it); // remove the dep
                            if (print_debug)
                            {
                                cout << "remove dep of shelf " << one_remove_shelf << " step " << replan_step << " from the to task " << cons_shelf << " step " << cons_step << endl;
                            }
                        }
                        
                    }
                }

                int curr_node_id = taskStep2id[make_tuple(one_remove_shelf, replan_step)];
                curr_graph.removeNode(curr_node_id); // remove the node from the graph
                trajStep_Sat.erase(make_pair(one_remove_shelf, replan_step)); // remove the step from trajStep_Sat

            }
            
            
            // SEC : update the taskTrajInfo for removed shelves 
            taskTrajInfo[one_remove_shelf].resize(taskPlannedStep[one_remove_shelf] + 1); // remove the steps after the planned step ; + 1 becuase the index start from 0

            if (print_debug)
            {
                cout << "last step of shelf " << one_remove_shelf << " is removed, now taskTrajInfo size is " << taskTrajInfo[one_remove_shelf].size() << endl;
            }

            // update the simplified information for the shelf (including the start location which repeat with the last element in taskTrajInfo)
            vector<pair<int, int>> simplified_traj;
            mapf_oriStep_removal_vec[one_remove_shelf].resize(mapf_solution[one_remove_shelf].size()); // resize the mapf_oriStep_removal_vec to the size of the mapf_solution
            for (int i = 0; i < mapf_solution[one_remove_shelf].size(); ++i)
            {
                if (i == 0 || mapf_solution[one_remove_shelf][i] != mapf_solution[one_remove_shelf][i - 1])
                {
                    simplified_traj.push_back(mapf_solution[one_remove_shelf][i]);

                    if (simplified_traj.size() > 1){
                        trajStep_Sat[make_pair(one_remove_shelf, taskPlannedStep[one_remove_shelf] + simplified_traj.size() - 1)] = INT_MAX; // set the sat time to 0 for the new step
                    }
                }
                mapf_oriStep_removal_vec[one_remove_shelf][i] = simplified_traj.size() + taskPlannedStep[one_remove_shelf] - 1; // mapf_oriStep
                
                oriTaskStep_simpTaskStep[make_pair(one_remove_shelf, i)] = make_pair(one_remove_shelf, simplified_traj.size() + taskPlannedStep[one_remove_shelf] - 1); // "-1" to remove the start location
            }
            shelf_newSimpTraj[one_remove_shelf] = simplified_traj;
            
        }

        debug_time["trajRelan -- part1"] += std::chrono::duration<double>(std::chrono::system_clock::now() - part1_start_time).count();

        auto part2_start_time = std::chrono::system_clock::now();
        // SEC initialize taskTrajInfo for adding location information and type-1 edges
        for (int one_remove_shelf : removal_vec)
        {
            taskTrajInfo[one_remove_shelf].resize(taskPlannedStep[one_remove_shelf] + shelf_newSimpTraj[one_remove_shelf].size()); // resize the taskTrajInfo to the new size
            for (int i = 1; i < shelf_newSimpTraj[one_remove_shelf].size(); ++i)
            {
                taskTrajInfo[one_remove_shelf][taskPlannedStep[one_remove_shelf] + i ].loc = shelf_newSimpTraj[one_remove_shelf][i]; // update the location of the taskTrajInfo
                //  add type-1 edge to the graph
                int curr_node_id = taskStep2id[make_tuple(one_remove_shelf, taskPlannedStep[one_remove_shelf] + i)];
                int pre_node_id = taskStep2id[make_tuple(one_remove_shelf, taskPlannedStep[one_remove_shelf] + i - 1)];
                curr_graph.addEdge(pre_node_id, curr_node_id); // add the edge to the graph
                if (curr_graph.hasCycleFromNode(curr_node_id))
                {
                    cout << "replan fail : adding type-1 edge from shelf " << one_remove_shelf << " step " << taskPlannedStep[one_remove_shelf] + i - 1 << " to step " << taskPlannedStep[one_remove_shelf] + i << " creates a cycle, replan failed" << endl;
                    curr_graph = graph_copy; // reset the graph to the original one
                    taskTrajInfo = taskTrajInfo_copy; // reset the taskTrajInfo to the original one
                    trajStep_Sat = trajStep_Sat_copy; // reset the trajStep_Sat to the original one
                    return false; // return false if the graph has cycle
                }
            }
        }
        debug_time["trajRelan -- part2"] += std::chrono::duration<double>(std::chrono::system_clock::now() - part2_start_time).count();

        // print the updated information for the removal shelves for visualization
        for (int one_remove_shelf : removal_vec)
        {
            cout <<"@ update information for shelf " << one_remove_shelf << " at sys_time " << sys_time + 1 << " shelf current step " << taskLoc[one_remove_shelf] << " shelf planned step " << taskPlannedStep[one_remove_shelf] << " new trajectory : ";
            for (int i = 0; i < taskTrajInfo[one_remove_shelf].size(); ++i)
            {
                cout << "(" << taskTrajInfo[one_remove_shelf][i].loc.first << "," << taskTrajInfo[one_remove_shelf][i].loc.second << ") --> ";
            }
            cout << endl;
        }

        if (print_debug){ 
            cout << "### updated taskTrajInfo for the removal_vec : " << endl;
            for (int shelf_i : removal_vec)
            {
                cout << "removal shelf " << shelf_i << " : ";
                cout << "taskTrajInfo size : " << taskTrajInfo[shelf_i].size() <<" trajStep_Sat size : " << trajStep_Sat.size() << endl;
                for (int step = 0; step < taskTrajInfo[shelf_i].size(); ++step)
                {
                    cout << "( t" << step << " " << taskTrajInfo[shelf_i][step].loc.first << "," << taskTrajInfo[shelf_i][step].loc.second << " sat " << trajStep_Sat[make_pair(shelf_i, step)] << " ) --> ";
                }
                cout << endl;
            }

            if (curr_graph.hasCycle()){
                cout << "Error : updated curr_graph has cycle after adding new edges before adding type 2 constraint, replan failed" << endl;
                exit(1); // exit the program if the graph has cycle
            }
            else
            {
                cout << "updated curr_graph has no cycle after adding new edges, replan succ" << endl;
                
            }

        }
        
        auto part3_start_time = std::chrono::system_clock::now();
        vector<vector<vector<pair<int, int>>>> sameLoc(
            rowNum, vector<vector<pair<int, int>>>(
                        colNum, vector<pair<int, int>>(0))); // save when one agent pass a location(vetex) in this solution

        // get the sameLoc for mapf_solution
        for (int shelf_i = 0; shelf_i < mapf_solution.size(); ++shelf_i)
        {
            for (int mapf_t = 0; mapf_t < mapf_solution[shelf_i].size(); ++mapf_t)
            {
                auto loc = mapf_solution[shelf_i][mapf_t];
                sameLoc[loc.first][loc.second].emplace_back(mapf_t, shelf_i);
            }
        }

        debug_time["trajRelan -- part3"] += std::chrono::duration<double>(std::chrono::system_clock::now() - part3_start_time).count();
        auto part4_start_time = std::chrono::system_clock::now();
        for (auto loc : new_pass_locs){
            
            // sort the sameLoc by the first element of the pair
            sort(sameLoc[loc.first][loc.second].begin(), sameLoc[loc.first][loc.second].end());
            if (print_debug){
                cout << "sorted sameLoc for loc (" << loc.first << "," << loc.second << ") : ";
                for (auto one_pair : sameLoc[loc.first][loc.second])
                {
                    cout << "( step " << one_pair.first << ", task " << one_pair.second << ") ";
                }
                cout << endl;
            }
            for (int from_idx = 0; from_idx < sameLoc[loc.first][loc.second].size(); ++from_idx)
            {
                int from_shelfID = sameLoc[loc.first][loc.second][from_idx].second;
                int from_shelfTime = sameLoc[loc.first][loc.second][from_idx].first;
                for (int to_idx = from_idx + 1; to_idx < sameLoc[loc.first][loc.second].size(); ++to_idx)
                {
                    int to_shelfID = sameLoc[loc.first][loc.second][to_idx].second;
                    int to_shelfTime = sameLoc[loc.first][loc.second][to_idx].first;
                    // only update the taskTrajInfo and curr_graph if the from_shelfID OR to_shelfID are in the removal_vec
                    if (from_shelfID != to_shelfID && (find(removal_vec.begin(), removal_vec.end(), from_shelfID) != removal_vec.end() || find(removal_vec.begin(), removal_vec.end(), to_shelfID) != removal_vec.end()))
                    {

                        int from_step;
                        int to_step;

                        if (find(removal_vec.begin(), removal_vec.end(), from_shelfID) == removal_vec.end())
                        {
                            from_step = TPG.mapf_oriStep[from_shelfID][from_shelfTime] + 1; // get the original step for the shelf in the mapf_solution
                        }
                        else // get the simplified step from oriTaskStep_simpTaskStep
                        {
                            from_step = oriTaskStep_simpTaskStep[make_pair(from_shelfID, from_shelfTime)].second + 1; // get the simplified step for the shelf in the mapf_solution
                        }

                        if (find(removal_vec.begin(), removal_vec.end(), to_shelfID) == removal_vec.end())
                        {
                            to_step = TPG.mapf_oriStep[to_shelfID][to_shelfTime]; // get the original step for the shelf in the mapf_solution
                        }
                        else // get the simplified step from oriTaskStep_simpTaskStep
                        {
                            to_step = oriTaskStep_simpTaskStep[make_pair(to_shelfID, to_shelfTime)].second; // get the simplified step for the shelf in the mapf_solution
                        }

                        if (print_debug)
                        {
                            cout << "add dep from shelf " << from_shelfID << " step " << from_step  << " to shelf " << to_shelfID << " step " << to_step << " at loc (" << loc.first << "," << loc.second << ")" << endl;
                            if (taskTrajInfo[to_shelfID][to_step].loc != taskTrajInfo[from_shelfID][from_step - 1].loc){ 
                                cout << "Error : dep from shelf " << from_shelfID << " step " << from_step - 1 << " loc ( " << taskTrajInfo[from_shelfID][from_step - 1].loc.first << "," << taskTrajInfo[from_shelfID][from_step - 1].loc.second << " ) to shelf " << to_shelfID << " step " << to_step << " loc ( " << taskTrajInfo[to_shelfID][to_step].loc.first << "," << taskTrajInfo[to_shelfID][to_step].loc.second << " ) is not the same" << endl;
                            }
                            else{
                                cout << "OK : dep from shelf " << from_shelfID << " step " << from_step - 1 << " loc ( " << taskTrajInfo[from_shelfID][from_step - 1].loc.first << "," << taskTrajInfo[from_shelfID][from_step - 1].loc.second << " ) to shelf " << to_shelfID << " step " << to_step << " loc ( " << taskTrajInfo[to_shelfID][to_step].loc.first << "," << taskTrajInfo[to_shelfID][to_step].loc.second << " ) is the same" << endl;
                            }
                        }

                        if (print_debug && (to_step <= taskPlannedStep[to_shelfID]))
                        {
                            cout << "Error : dep from shelf " << from_shelfID << " step " << from_step - 1 << " to shelf " << to_shelfID << " step " << to_step << " is added before the planned step, this may cause sth wrong" << endl;
                            exit(1); // exit the program if the graph has cycle
                        }

                        if (find(taskTrajInfo[to_shelfID][to_step].deps.begin(), taskTrajInfo[to_shelfID][to_step].deps.end(), make_pair(from_shelfID, from_step - 1)) == taskTrajInfo[to_shelfID][to_step].deps.end())
                        {
                            taskTrajInfo[to_shelfID][to_step].deps.emplace_back(make_pair(from_shelfID, from_step - 1)); // add the dep to the taskTrajInfo
                            if (print_debug)
                            {
                                cout << "add dep from task " << from_shelfID << " step " << from_step - 1 << " to shelf " << to_shelfID << " step " << to_step << endl;
                            }
                        }

                        // auto part4_1_start_time = std::chrono::system_clock::now();
                        curr_graph.addEdge(taskStep2id[make_tuple(from_shelfID, from_step)], taskStep2id[make_tuple(to_shelfID, to_step)]); // add the edge to the graph
                        // if (curr_graph.hasCycleFromNode(taskStep2id[make_tuple(to_shelfID, to_step)]))
                        // {
                        //     auto part4_2_start_time = std::chrono::system_clock::now();
                        //     auto debug_cycles = curr_graph.getAllCycles();
                        //     cout << "debug_cycles size : " << debug_cycles.size() << endl;
                        //     for (auto one_cycle : debug_cycles)
                        //     {
                        //         cout << "cycle : ";
                        //         for (auto node : one_cycle)
                        //         {
                        //             cout << node << " ";
                        //         }
                        //         cout << endl;
                        //     }
                        //     cout << "replan fail : adding type-2 edge from shelf " << from_shelfID << " step " << from_step - 1 << " to shelf " << to_shelfID << " step " << to_step << " creates a cycle, replan failed" << endl;
                        //     curr_graph = graph_copy; // reset the graph to the original one
                        //     taskTrajInfo = taskTrajInfo_copy; // reset the taskTrajInfo to the original one
                        //     trajStep_Sat = trajStep_Sat_copy; // reset the trajStep_Sat to the original one
                        //     debug_time["trajRelan -- part4_2"] += std::chrono::duration<double>(std::chrono::system_clock::now() - part4_2_start_time).count();
                        //     return false; // return false if the graph has cycle
                        // }
                        // debug_time["trajRelan -- part4_1"] += std::chrono::duration<double>(std::chrono::system_clock::now() - part4_1_start_time).count();

                      
                    }
                }
            }
            
        }

        auto part4_1_start_time = std::chrono::system_clock::now();
        if (curr_graph.hasCycle())
        {
            // auto debug_cycles = curr_graph.getAllCycles();
            // cout << "debug_cycles size : " << debug_cycles.size() << endl;
            // for (auto one_cycle : debug_cycles)
            // {
            //     cout << "cycle : ";
            //     for (auto node : one_cycle)
            //     {
            //         cout << node << " ";
            //     }
            //     cout << endl;
            // }
            
            curr_graph = graph_copy; // reset the graph to the original one
            taskTrajInfo = taskTrajInfo_copy; // reset the taskTrajInfo to the original one
            trajStep_Sat = trajStep_Sat_copy; // reset the trajStep_Sat to the original one
            return false; // return false if the graph has cycle
        }
        debug_time["trajRelan -- part4_2"] += std::chrono::duration<double>(std::chrono::system_clock::now() - part4_1_start_time).count();


        debug_time["trajRelan -- part4"] += std::chrono::duration<double>(std::chrono::system_clock::now() - part4_start_time).count();

        if (print_debug){
            if (curr_graph.hasCycle()){
                cout << "Error : copiedGraph has cycle after adding new edges, replan failed" << endl;
                auto debug_cycles = curr_graph.getAllCycles();
                cout << "debug_cycles size : " << debug_cycles.size() << endl;
                for (auto one_cycle : debug_cycles)
                {
                    cout << "cycle : ";
                    for (auto node : one_cycle)
                    {
                        cout << node << " ";
                    }
                    cout << endl;
                }
                exit(1); // exit the program if the graph has cycle
            }
            else
            {
                cout << "copiedGraph has no cycle after adding new edges, replan succ" << endl;
                
            }
        }


        if (replan_succ){
            // udpate based on mapf_oriStep_removal_vec
            for (auto one_update_info : mapf_oriStep_removal_vec)
            {
                int one_remove_shelfID = one_update_info.first;
                TPG.mapf[one_remove_shelfID].clear(); // clear the mapf for the shelf
                TPG.mapf[one_remove_shelfID] = mapf_solution[one_remove_shelfID]; // update the mapf for the shelf
                TPG.mapf_oriStep[one_remove_shelfID].clear();
                TPG.mapf_oriStep[one_remove_shelfID] = one_update_info.second;
                if (print_debug){
                    cout << "update mapf_oriStep for shelf " << one_remove_shelfID << " with size " << TPG.mapf_oriStep[one_remove_shelfID].size() << endl;
                    for (int i = 0; i < TPG.mapf_oriStep[one_remove_shelfID].size(); ++i)
                    {
                        int step = TPG.mapf_oriStep[one_remove_shelfID][i];
                        cout << "( step " << i << " oriStep " << one_update_info.second[i] << " ) --> ";
                    }
                    cout << endl;
                }
            }
        }
    }



    return replan_succ;
}

bool AgentAssigner::trajReplan(int agentID, TPG & TPG)
{
    
    auto runtime1 = std::chrono::system_clock::now();
    if (rebuild_TPG){
        
        TPG_build_count += 1; // increase the TPG build count
        TPG.build_TPG(agent_Paths, taskTrajInfo, agentPickupLen, agentCarryLen, agentCarryingStep, agent_assignTask, curr_graph, taskLoc, task_carryAgent, taskStep2id, id2taskStep);

        for (auto info : TPG.debug_time){
            debug_time[info.first] += info.second; // update the debug time for TPG
        }
        rebuild_TPG = false; // no need to update TPG again
        // cout << "rebuild TPG " << " mapf_solution[96].size() " << TPG.mapf[96].size() << endl; // TODO debug del 

    }


    debug_time["trajRelan -- TPG"] +=  std::chrono::duration<double>(std::chrono::system_clock::now() - runtime1).count(); // update the time for trajReplan
    // int start_time = max(0, agentPickupLen[agentID] + agentCarryLen[agentID] - release_offset - 1); // -1 is because the agentID is starting at the locaiton
    int taskID = agent_assignTask[agentID];
    if (print_debug)
    {
        TPG.print_mapf();
        if (traj_one_robust > 0){
            bool debug_one_robust = TPG.mapf_collision_check_one_robust(TPG.mapf);
            cout << "traj_one_robust is " << traj_one_robust << " check if the graph has cycle with one robust : " << debug_one_robust << endl;
            if (!debug_one_robust){
                exit(1); // exit the program if the graph has cycle
            }
        }
    }

    auto mapf_solution = TPG.mapf;  // normlized from the 1 timestep before the earlist agent available time to include the start location
    // cout << "debug " << " mapf_solution[96].size() " << TPG.mapf[96].size() << endl; // TODO debug del 

    auto runtime2 = std::chrono::system_clock::now();

    bool replan_succ = false;
    // if (TRAJ_PLAN_OPTION == 1)
    // {
    //     replan_succ = trajReplanSingle(agentID, finished_shelves, lowMap_with_shelves, mapf_solution, TPG);
    // }
    // else if (TRAJ_PLAN_OPTION == 2)
    if (TRAJ_PLAN_OPTION == 2)
    {
        replan_succ = trajReplanGroup(agentID, finished_shelves, lowMap_with_shelves, mapf_solution, TPG);
    }
    debug_time["trajRelan -- planpath total"] += std::chrono::duration<double>(std::chrono::system_clock::now() - runtime2).count(); // update the time for trajReplan

    if (replan_succ){
        cout << "replan_SUCC : shelves in removal set successfully" << endl;
    }
    else{
        cout << "replan_FAIL : shelves in removal set failed" << endl;
    }

    debug_time["trajReplan"] += std::chrono::duration<double>(std::chrono::system_clock::now() - runtime1).count(); // update the time for trajReplan
    return replan_succ; 
}


void AgentAssigner::trajReplanMain()
{

    TPG_call_time += 1;

    if (TRAJ_PLAN_OPTION == 0 && SWITCH == 0){
        cout << "trajReplanMain : TRAJ_PLAN_OPTION is 0, no replan needed" << endl;
        return; // no replan needed
    }

    debug_time["trajRelan -- TPG"] = 0;
    debug_time["trajRelan -- TPG inner"] = 0;
    debug_time["trajRelan -- planpath total"] = 0;
    debug_time["trajRelan -- SIPP total"] = 0;
    debug_time["trajRelan -- pathtable total"] = 0;
    debug_time["trajRelan -- part1"] = 0;
    debug_time["trajRelan -- part2"] = 0;
    debug_time["trajRelan -- part3"] = 0;
    debug_time["trajRelan -- part4"] = 0;
    debug_time["trajRelan -- part4_1"] = 0;
    debug_time["trajRelan -- part4_2"] = 0;

    cout << " ############ trajReplanMain ############ " << endl;
    int test = 0;
    TPG TPG;
    TPG.print_debug = print_debug;
    rebuild_TPG = true;
    UpdatableAgentHeap heap(heap_threshold);
    vector<int> heap_agents;
    for (int agent_id = 0; agent_id < agentNum; ++agent_id)
    {
        if (idle_agents.find(agent_id) != idle_agents.end())
        {
            if (print_debug)
                cout << "agent " << agent_id << " is idle to parking " << endl;
            continue;
        }
        // available and assigned agent
        if (avail_agents.find(agent_id) != avail_agents.end())
        {
            heap.push({agent_id, 0, true, 0});
        }
        // previously assigned agent
        else
        {
            heap.push({agent_id, (int)agent_Paths[agent_id].size() - agentDummyLen[agent_id] - release_offset, true, 0});
        }
        heap_agents.push_back(agent_id);
    }

    // plan paths for non-idle agent (agent that has a task)
    set<int> finished_agents;
    while (heap.top().movable != false)
    {

        if (print_debug)
            heap.print_heap();

        AgentTime replan_agent = heap.top();
        int agentID = replan_agent.agentId;
        int taskID = agent_assignTask[agentID];
        int failed_count = replan_agent.fail_count;

        // if the end point is already the end of the trajectory; not movable and skip
        if (taskPlannedStep[taskID] >= taskTrajInfo[taskID].size() - 1)
        {
            heap.update({agentID, replan_agent.time, false, failed_count + 1});
            finished_agents.insert(agentID);
            if (print_debug)
                cout << "BREAK : " << "agent " << agentID << " is carrying task  " << agent_assignTask[agentID] << " to the end " << taskPlannedStep[taskID] << " / " << taskTrajInfo[taskID].size() - 1 << endl;
            continue;
        }

        int next_step_avail_time = (int)getTaskLocAvailTime(taskID, taskPlannedStep[taskID] + 1);
        int next_step_earlist_reach_time = (int)(sys_time + agent_Paths[agentID].size() - agentDummyLen[agentID] - release_offset + 1);

        // IF end point can continue ; end time should available at the time arrived at that location ; "pickup_offset + release_offset" is beucase allowing the task to hold and wait, if it's (pickup_offset + release_offset) timestep we can already relase and pickup a nearby task
        if (print_debug)
        {
            cout << "CONTINUE CHECK : agentID " << agentID << " taskID " << taskID << " taskPlannedStep[taskID] " << taskPlannedStep[taskID] << endl;
            cout << "next_step_avail_time " << next_step_avail_time << " next_step_earlist_reach_time " << next_step_earlist_reach_time << "( taskID " << taskID << " sys_time " << sys_time << " agent_Paths[agentID].size()" << agent_Paths[agentID].size() << " agentDummyLen " << agentDummyLen[agentID] << " agentCarryLen " << agentCarryLen[agentID] << " release_offset " << release_offset << " )" << endl;
        }


        if ((agentCarryLen[agentID] > 0 && next_step_avail_time <= next_step_earlist_reach_time) || (avail_agents.find(agentID) != avail_agents.end() && agentCarryLen[agentID] == 0)) // if end point is available OR it's the task assigned to a free agent
        {
            auto start_time1 = std::chrono::system_clock::now();
            if (print_debug)
                cout << "trajReplanMain: TRY  CONTINUE ON END POINT avail " << " agentID " << agentID << " agentCarryLen " << agentCarryLen[agentID] << " next_step_avail_time " << next_step_avail_time << " next_step_earlist_reach_time " << next_step_earlist_reach_time << " (avail_agents.find(agentID) != avail_agents.end() && agentCarryLen[agentID] == 0) " << (avail_agents.find(agentID) != avail_agents.end() && agentCarryLen[agentID] == 0) << endl;
            int succ = SingleAgentPlanPathAdv(agentID, taskID);
            if (succ)
            {
                heap.makeAllMovable(finished_agents);
                int agent_time = agent_Paths[agentID].size() - agentDummyLen[agentID] - release_offset;
                heap.update({agentID, agent_time, false, failed_count + 1});
                TPG_update_count += 1; // increase the TPG update count
                // rebuild_TPG = true; // update the TPG if the path is successfully planned
                // udpate the shelf_constrain_t in TPG
                if (!rebuild_TPG){ // if not rebuilding TPG, then upate it; otherwise the shelf_constrain_t will be updated in TPG.build_TPG()
                    for (int mapf_planned_t = TPG.shelf_constrain_t[taskID]+1; mapf_planned_t < TPG.mapf_oriStep[taskID].size(); ++mapf_planned_t)
                    {
                        if (TPG.mapf_oriStep[taskID][mapf_planned_t - 1] == taskPlannedStep[taskID] and TPG.mapf_oriStep[taskID][mapf_planned_t] != taskPlannedStep[taskID])
                        {
                            TPG.shelf_constrain_t[taskID] = mapf_planned_t - 1; // update the shelf_constrain_t to the next step
                            if (print_debug)
                                cout << "trajReplanMain: update shelf_constrain_t for task " << taskID << " to " << TPG.shelf_constrain_t[taskID] << endl;
                            break;
                        }
                    }
                }

                
            }
            else
            {
                heap.update({agentID, replan_agent.time, false, failed_count + 1});
            }
            debug_time["continue moving"] += std::chrono::duration<double>(std::chrono::system_clock::now() - start_time1).count(); // update the time for continue moving
            
        }
        // If end point is blocked
        else if (agentCarryLen[agentID] > 0 && (next_step_avail_time == INT_MAX) && SwitchableMain(taskID, taskPlannedStep[taskID] + 1))
        {
            if (print_debug)
                cout << "trajReplanMain: TRY  CONTINUE ON SWITCHED POINT " << "agentID " << agentID << " agentCarryLen " << agentCarryLen[agentID] << " next_step_avail_time " << next_step_avail_time << endl;
            rebuild_TPG = true; // update the TPG if the path is successfully planned
            int succ = SingleAgentPlanPathAdv(agentID, taskID);
            if (succ)
            {
                heap.makeAllMovable(finished_agents);
                int agent_time = agent_Paths[agentID].size() - agentDummyLen[agentID] - release_offset;
                heap.update({agentID, agent_time, false, failed_count + 1});
                TPG_update_count += 1; // increase the TPG update count
                
            }
            else
            {
                if (print_debug)
                    cout << "trajReplanMain: plan path not succ; " << "agentID " << agentID << " agentCarryLen " << agentCarryLen[agentID] << " next_step_avail_time " << next_step_avail_time << endl;
                heap.update({agentID, replan_agent.time, false, failed_count + 1});
            }
        }
        else if (agentCarryLen[agentID] > 0 && (next_step_avail_time == INT_MAX) && trajReplan(agentID, TPG))
        {
            if (print_debug)
                cout << "trajReplanMain: TRY  REPLAN ON SWITCHED POINT agentCarryLen " << agentCarryLen[agentID] << " next_step_avail_time " << next_step_avail_time << endl;
            // rebuild_TPG = true; // update the TPG if the path is successfully planned
            int succ = SingleAgentPlanPathAdv(agentID, taskID);
            if (succ)
            {
                heap.makeAllMovable(finished_agents);
                int agent_time = agent_Paths[agentID].size() - agentDummyLen[agentID] - release_offset;
                heap.update({agentID, agent_time, false, failed_count + 1});
                cout << "trajReplanMain: REPLAN SUCC for agent " << agentID << " taskID " << taskID << " with new time " << agent_time << endl;
                TPG_update_count += 1; // increase the TPG update count
                if (!rebuild_TPG){ // if not rebuilding TPG, then upate it; otherwise the shelf_constrain_t will be updated in TPG.build_TPG()
                    for (int mapf_planned_t = TPG.shelf_constrain_t[taskID]+1; mapf_planned_t < TPG.mapf_oriStep[taskID].size(); ++mapf_planned_t)
                    {
                        if (TPG.mapf_oriStep[taskID][mapf_planned_t - 1] == taskPlannedStep[taskID] and TPG.mapf_oriStep[taskID][mapf_planned_t] != taskPlannedStep[taskID])
                        {
                            TPG.shelf_constrain_t[taskID] = mapf_planned_t - 1; // update the shelf_constrain_t to the next step
                            if (print_debug)
                                cout << "trajReplanMain: update shelf_constrain_t for task " << taskID << " to " << TPG.shelf_constrain_t[taskID] << endl;
                            break;
                        }
                    }
                }
            }
            else
            {
                heap.update({agentID, replan_agent.time, false, failed_count + 1});
                cout << "trajReplanMain: REPLAN FAIL for agent " << agentID << " taskID " << taskID << " with time " << replan_agent.time << endl;
            }
        }
        else
        { // skip
            if (print_debug)
                cout << "BREAK : " << "agent " << agentID << " is carrying task " << agent_assignTask[agentID] << " till step " << taskPlannedStep[taskID] << " / " << taskTrajInfo[taskID].size() - 1 << endl;
            heap.update({agentID, replan_agent.time, false, failed_count + 1});
        }
    }



}

// get the remaining number of type-2 dependencies for each task since planned step
int AgentAssigner::getType2DepNum()
{

    int num = 0;
    for (int taskID = 0; taskID < taskTrajInfo.size(); ++taskID)
    {
        for (int step = taskPlannedStep[taskID] + 1; step < taskTrajInfo[taskID].size(); ++step)
        {
            num += taskTrajInfo[taskID][step].deps.size() - 1;
        }
    }
    return num;
}

int AgentAssigner::getTrajStep(vector<pair<int, int>> &traj, int start_step)
{

    vector<pair<int, int>> simplified_traj;
    vector<int> original_indices;

    for (int i = start_step; i < traj.size(); ++i)
    {
        if (i == start_step || traj[i] != traj[i - 1])
        {
            simplified_traj.push_back(traj[i]);
            original_indices.push_back(i);
        }
    }

    if (simplified_traj.size() - 1 <= traj_replan_window)
    {
        return traj.size() - 1;
    }

    else
    {
        // return the last step of the simplified traj
        return original_indices[traj_replan_window + 1] - 1;
    }
}

vector<pair<int, int>> AgentAssigner::getSimpTraj(vector<pair<int, int>> &traj)
{
    vector<pair<int, int>> simplified_traj;

    for (int i = 0; i < traj.size(); ++i)
    {
        if (i == 0 || traj[i] != traj[i - 1])
        {
            simplified_traj.push_back(traj[i]);
        }
    }
    return simplified_traj;
}




bool AgentAssigner::SingleAgentPlanPathAdv(int agentID, int taskID)
{
    auto start_time = std::chrono::system_clock::now();
    vector<XY> pickupPath;
    vector<XY> futureShelfTraj; // loc
    vector<XY> carryPath;
    vector<int> carrySteps;
    vector<pair<XY, int>> futureTraj_loc_step; // (loc, planned step)
    vector<XY> dummyPath;
    vector<XY> full_path;

    auto last_info = resultTrack[agentID].back();
    auto last_task_step = make_pair(get<1>(last_info), get<3>(last_info));




    // check if need to release previous task frist
    int AGENT_STATE = 0; // (0) agent to pickup the first task; (1) agent continue pickup
    // agent_start_time_norm need to be consistent with the time in constraint table; A* timestep 0 is the at agent_Paths[agentID][0]; "-1" because the index start from 0
    int agent_startLoc_normT = max(0, (int)agent_Paths[agentID].size() - agentDummyLen[agentID] - release_offset ); // agent start from the location before relasing the shelf, don't need to "-1" becuase we've include the previous timestep 
    XY agent_curr_loc;
    if (agentCarryLen[agentID] > 0)
    {
        AGENT_STATE = 1;
        if (print_debug)
            cout << " AGENT_STATE " << AGENT_STATE << " agent " << agentID << " continue carrying the same task " << taskID << " at step " << taskPlannedStep[taskID] << endl;
        int agent_start_loc_index = max(0, agent_startLoc_normT - 1); // "-1" as agent_Paths didn't include the previous passed step;
        agent_curr_loc = agent_Paths[agentID][agent_start_loc_index];  //  agent start from the location before relasing the shelf OR start from the last location of the task
    }
    else
    {
        if (print_debug)
            cout << " AGENT_STATE " << AGENT_STATE << " agent " << agentID << " start moving to task " << taskID << " at step " << taskPlannedStep[taskID] << endl;
        agent_curr_loc = get<0>(last_info);
    }
    cout << "## plan path for agent " << agentID << " ( AGENT_STATE " << AGENT_STATE << " avail " << (avail_agents.find(agentID) != avail_agents.end()) << " ) at " << agent_curr_loc.first << ", " << agent_curr_loc.second << " to task " << taskID << " at " << taskLoc[taskID] << " planned step " << taskPlannedStep[taskID] << endl;

    // estimate future path & first_goal_loc
    XY first_goal_loc;
    int trajFinsihTime = 0;
    int carrying_task_wait_time = 0;
    if (taskID != -1)
    {
        auto info = getFinishTimeAdv(agentID, taskID);
        if (print_debug)
            cout << "getFinishTimeAdv : taskID " << taskID << " trajFinsihTime " << info.first << " carrying_task_wait_time " << info.second << " task_avail_time[taskID] " << task_avail_time[taskID] << " sys_time " << sys_time << endl;
        trajFinsihTime = info.first;
        carrying_task_wait_time = info.second; // for carrying agent will hold the shelf for task_earlist_start_time_norm step; for free agents will start carrying the shelf after task_earlist_start_time_norm
        for (int j = taskPlannedStep[taskID]; j <= trajFinsihTime; ++j)
        {
            futureShelfTraj.push_back(taskTrajInfo[taskID][j].loc);
            futureTraj_loc_step.push_back(make_pair(taskTrajInfo[taskID][j].loc, j));
        }
        first_goal_loc = futureShelfTraj[0];

        if (print_debug)
        { 
            cout << "Init : futureShelfTraj : ";
            for (auto &loc : futureShelfTraj)
            {
                cout << loc.first << "," << loc.second << "-->";
            }
            cout << endl;
        }
    }
    else
    {
        first_goal_loc = parkLoc[agentID];
        if (agent_curr_loc == first_goal_loc){
            agent_Paths[agentID].clear();
            agent_prePaths[agentID].clear();
            agentCarryingStep[agentID].clear();

            agentPickupLen[agentID] = 0;
            agentCarryLen[agentID] = 0;
            agentDummyLen[agentID] = 0;
            cout << "agent already at the parking location (" << first_goal_loc.first << "," << first_goal_loc.second << "), no need to plan path" << endl;
            return true;

        }
    }

    if (print_debug && futureShelfTraj.size() <= 1)
    {
        cout << "futureShelfTraj.size() <= 1 taskHasDep " << taskID << " : " << taskHasDep(taskID) <<  " AGENT_STATE " << AGENT_STATE << endl;
    }

    if (futureShelfTraj.size() <= 1 || (carrying_task_wait_time > 0 && carrying_task_wait_time >= release_offset + pickup_offset && AGENT_STATE == 1)){ // wait too much
        return false;
    }

    
    
    bool succ = false;
    auto agent_loc_map = lowMap; 
    for (int agent_id = 0; agent_id < agentNum; ++agent_id)
    {
        if (agent_id == agentID)
        {
            continue; // skip the current agent
        }
        // mark the agent's parking location as occupied
        agent_loc_map[parkLoc[agent_id].first][parkLoc[agent_id].second] = true;
    }
    SIPP path_planner(agent_loc_map, agent_curr_loc, first_goal_loc, pickup_offset); 
    PathTable path_table(path_planner.map_size, path_planner.map_size);
    for (int agent_i = 0; agent_i < agentNum; ++agent_i)
    {
        if (agent_i == agentID)
        {
            continue; // skip the current agent and idle agents
        }
        auto agent_path_temp = agent_Paths[agent_i];
        agent_path_temp.insert(agent_path_temp.begin(), get<0>(resultTrack[agent_i].back())); // step 0 is the last moved location
        path_table.insertPathAllowAfter(agent_i,  agent_path_temp, lowMap[0].size(), 0, traj_one_robust); // insert the current location to the path
    }
    ConstraintTable constraint_table(lowMap[0].size(), path_planner.map_size, &path_table);


    if (AGENT_STATE == 0) // pickup the first task
    {
        // future trajectory = pickup + shelf + release
        int task_earlist_start_time_norm;
        if (taskID != -1){
            task_earlist_start_time_norm = max(0, task_avail_time[taskID] - (sys_time - 1));
            for (int i = 0; i < pickup_offset; i++)
            {
                futureShelfTraj.insert(futureShelfTraj.begin(), taskTrajInfo[taskID][taskLoc[taskID]].loc);
                futureTraj_loc_step.insert(futureTraj_loc_step.begin(), make_pair(taskTrajInfo[taskID][taskLoc[taskID]].loc, taskLoc[taskID]));
            }
            for (int i = 0; i < release_offset; i++)
            {
                futureShelfTraj.push_back(taskTrajInfo[taskID][trajFinsihTime].loc);
                futureTraj_loc_step.push_back(make_pair(taskTrajInfo[taskID][trajFinsihTime].loc, trajFinsihTime));
            }
            if (agent_startLoc_normT != 0){
                cout << " Warning : agent_startLoc_normT " << agent_startLoc_normT << " is not 0 for AGENT_STATE 0" << endl;
            }
        }
        else{
            task_earlist_start_time_norm = 0;
        }

        auto path_planner_time = std::chrono::system_clock::now();
        succ = path_planner.MultiLabelPathFinding(constraint_table, 0, task_earlist_start_time_norm, false, first_goal_loc, futureShelfTraj, parkLoc[agentID], pickupPath, carryPath, carrySteps, dummyPath);
        agent_path_finding_time += std::chrono::duration<double>(std::chrono::system_clock::now() - path_planner_time).count(); // update the time for path finding
    }
    else if (AGENT_STATE == 1 && (carrying_task_wait_time == 0 || carrying_task_wait_time < release_offset + pickup_offset)) // continue carrying the same task
    {       // continue carrying the same task; agent_startLoc_normT is the index in agent_Paths, + 1 becuase we add the already visited location in the beginning of agents' path and then equals the SIPP timestep
        int task_earlist_start_time_norm = max(agent_startLoc_normT + 1, task_avail_time[taskID] - (sys_time - 1)); // for carrying task it just start from the agent start time step
        // future trajectory = holding (for task_earlist_start_time_norm) + shelf + release
        for (int i = 0; i < carrying_task_wait_time; i++)
        {
            if (print_debug)
                cout << "futureShelfTraj instert carrying_task_wait_time : " << taskTrajInfo[taskID][taskPlannedStep[taskID]].loc.first << "," << taskTrajInfo[taskID][taskPlannedStep[taskID]].loc.second << endl;
            futureShelfTraj.insert(futureShelfTraj.begin(), taskTrajInfo[taskID][taskPlannedStep[taskID]].loc);
            futureTraj_loc_step.insert(futureTraj_loc_step.begin(), make_pair(taskTrajInfo[taskID][taskPlannedStep[taskID]].loc, taskPlannedStep[taskID]));
        }
        for (int i = 0; i < release_offset; i++)
        {
            if (print_debug)
                cout << "futureShelfTraj push_back release_offset : " << taskTrajInfo[taskID][trajFinsihTime].loc.first << "," << taskTrajInfo[taskID][trajFinsihTime].loc.second << endl;
            futureShelfTraj.push_back(taskTrajInfo[taskID][trajFinsihTime].loc);
            futureTraj_loc_step.push_back(make_pair(taskTrajInfo[taskID][trajFinsihTime].loc, trajFinsihTime));
        }
        auto path_planner_time = std::chrono::system_clock::now();
        succ = path_planner.MultiLabelPathFinding(constraint_table, agent_startLoc_normT, task_earlist_start_time_norm, true, first_goal_loc, futureShelfTraj, parkLoc[agentID], pickupPath, carryPath, carrySteps, dummyPath);
        agent_path_finding_time += std::chrono::duration<double>(std::chrono::system_clock::now() - path_planner_time).count(); // update the time for path finding

    }
    else
    {
        cout << "Error : AGENT_STATE " << AGENT_STATE << " agentID " << agentID << " taskID " << taskID << endl;
        exit(1);
    }

    if (!succ || (AGENT_STATE == 1 && pickupPath.size() > 0)) // path not found Error
    {                                                         // if can't find continuos path release the shelf first then pickup the shelf again
        succ = false;
        cout << "Warning : can not carrying the same task at continoue timestep " << "agentID " << agentID << " taskID " << taskID << " pickupPath.size() " << pickupPath.size() << endl;
        futureShelfTraj.clear();
        if (print_debug)
            cout << "succ " << succ << " pickupPath.size() " << pickupPath.size() << endl;
    }



    if (succ)
    {
        if (taskID != -1 && futureShelfTraj.size() > 0 && carryPath != futureShelfTraj){
            vector<XY> new_futureShelfTraj;
            vector<pair<XY, int>> new_futureTraj_loc_step;
            for (int idx = 0; idx < carrySteps.size(); ++idx)
            {
                new_futureShelfTraj.push_back(futureShelfTraj[carrySteps[idx]]); 
                new_futureTraj_loc_step.push_back(futureTraj_loc_step[carrySteps[idx]]);
            }
            futureShelfTraj = new_futureShelfTraj; // update the future shelf trajectory
            futureTraj_loc_step = new_futureTraj_loc_step; // update the future trajectory time

        }

        if (print_debug){
            cout << "futureShelfTraj size " << futureShelfTraj.size() << " carryPath size " << carryPath.size() << " dummyPath size " << dummyPath.size() << endl;
            cout << "futureShelfTraj : ";
            for (auto &loc : futureShelfTraj)
            {
                cout << loc.first << "," << loc.second << "-->";
            }
            cout << endl;
        }


        vector<int> futureTraj_step;
        for (auto traj_time : futureTraj_loc_step)
        {
            futureTraj_step.push_back(traj_time.second);
        }
        // get full_path from pickupPath + futureShelfTraj + dummyPath
        full_path = pickupPath;
        full_path.insert(full_path.end(), futureShelfTraj.begin(), futureShelfTraj.end());
        full_path.insert(full_path.end(), dummyPath.begin(), dummyPath.end());


        if (print_debug)
        {
        cout << "agent " << agentID << " pickupPath : ";
        for (auto loc : pickupPath)
        {
            cout << "(" << loc.first << ", " << loc.second << ")  --> ";
        }
        cout << endl;

        cout << "agent " << agentID << " futureShelfTraj : ";
        for (auto loc : futureShelfTraj)
        {
            cout << "(" << loc.first << ", " << loc.second << ")  --> ";
        }
        cout << endl;

        cout << "agent " << agentID << " dummyPath : ";
        for (auto loc : dummyPath)
        {
            cout << "(" << loc.first << ", " << loc.second << ")  --> ";
        }
        cout << endl;

        cout << "agent " << agentID << " full_path : ";
        for (auto loc : full_path)
        {
            cout << "(" << loc.first << ", " << loc.second << ")  --> ";
        }
        cout << endl;

        cout << "agent " << agentID << " correspond futureTraj_step : ";
        for (auto step : futureTraj_step)
        {
            cout << step << " --> ";
        }
        cout << endl;
        }

        int futureTrajStartTime = -1;
        if (AGENT_STATE == 0)
        {
            agent_Paths[agentID].clear();
            agent_prePaths[agentID].clear();
            agent_Paths[agentID] = full_path;
            agent_prePaths[agentID] = full_path;
            agentCarryingStep[agentID].clear();
            agentCarryingStep[agentID].insert(agentCarryingStep[agentID].end(), futureTraj_step.begin(), futureTraj_step.end());

            agentPickupLen[agentID] = pickupPath.size();
            agentCarryLen[agentID] = futureShelfTraj.size();
            agentDummyLen[agentID] = dummyPath.size();
            futureTrajStartTime = sys_time + agentPickupLen[agentID] + 1;
      
        }
        else
        { // AGENT_STATE == 1; continue carrying the same task
            if (pickupPath.size() > 0)
            {
                cout << " Error : carrying agent has a pick up path! AGENT_STATE " << AGENT_STATE << " agentID " << agentID << " taskID " << taskID << " pickupPath.size() " << pickupPath.size() << endl;
                exit(1);
            }

            agent_Paths[agentID].resize(agent_Paths[agentID].size() - agentDummyLen[agentID] - release_offset); // remove the dummy path and release offset);
            futureTrajStartTime = sys_time + agent_Paths[agentID].size() + 1;                                       // " -1 " becuase it's continue carrying the same task the start step of future trajectory is repeat with the previous end
            agent_Paths[agentID].insert(agent_Paths[agentID].end(), full_path.begin(), full_path.end());
            agent_prePaths[agentID] = agent_Paths[agentID];

            agentCarryLen[agentID] = agentCarryLen[agentID] - release_offset + futureShelfTraj.size();
            agentDummyLen[agentID] = dummyPath.size();                                             // update the dummy length with the new path
            agentCarryingStep[agentID].resize(agentCarryingStep[agentID].size() - release_offset); // remove the release offset
            agentCarryingStep[agentID].insert(agentCarryingStep[agentID].end(), futureTraj_step.begin(), futureTraj_step.end());

            if (print_debug)
            {
                cout << "agent " << agentID << " carrying step : ";
                for (auto step : agentCarryingStep[agentID])
                {
                    cout << step << " --> ";
                }
                cout << endl;
            }
        }


        cout <<"@ update information for agent " << agentID << " carrying shelf " << agent_assignTask[agentID] << " sys_time " << sys_time + 1 << endl;
        cout << "agent pickup path : ";
        for (int t = 0; t < agentPickupLen[agentID]; t++){
            cout << "(" << agent_Paths[agentID][t].first << ", " << agent_Paths[agentID][t].second << ")  --> ";
        }
        cout << endl;
        cout << "agent carry path : ";
        for (int t = agentPickupLen[agentID]; t < agentPickupLen[agentID] + agentCarryLen[agentID]; t++){
            cout << "(" << agent_Paths[agentID][t].first << ", " << agent_Paths[agentID][t].second << ")  --> ";
        }
        cout << endl;
        cout << "agent dummy path : ";
        for (int t = agentPickupLen[agentID] + agentCarryLen[agentID]; t < agentPickupLen[agentID] + agentCarryLen[agentID] + agentDummyLen[agentID]; t++){
            cout << "(" << agent_Paths[agentID][t].first << ", " << agent_Paths[agentID][t].second << ")  --> ";
        }
        cout << endl;



        if (print_debug)
        {
        cout << "agent " << agentID << " plan path : ";
        for (auto loc : agent_Paths[agentID])
        {
            cout << "(" << loc.first << ", " << loc.second << ")  --> ";
        }
        cout << endl;
        cout << "pickupLen " << agentPickupLen[agentID] << " carryLen " << agentCarryLen[agentID] << " dummyLen " << agentDummyLen[agentID] << endl;
        }

        // update the task trajectory satisfied time
        // NOTE only need to update trajStep_Sat, becuase we don't care about the task_avail_time[] for unassigned task, for the assigned task we will get it's available time everytime we call FUN SingleAgentPlanPath
        if (!REPLAN_ALL && ADV_EST && taskID != -1 && futureShelfTraj.size() > 0)
        {
            if (futureTrajStartTime < 0)
            {
                cout << "Error : futureTrajStartTime < 0 " << futureTrajStartTime << " agentID " << agentID << " taskID " << taskID << endl;
                exit(1);
            }
            if (print_debug)
                cout << "UPDATE TASK EST --- futureTrajStartTime " << futureTrajStartTime << " agentID " << agentID << " taskID " << taskID << endl;
            // (loc, planned step)
            for (int idx = 0; idx < futureTraj_loc_step.size(); idx++) // auto traj_time : futureTraj_loc_step 
            {
                int step_t = futureTraj_loc_step[idx].second;
                find(futureTraj_step.begin() + idx, futureTraj_step.end(), step_t); // find the step in the future trajectory
                if (trajStep_Sat[make_pair(taskID, step_t)] == INT_MAX && (idx == 0 || find(futureTraj_step.begin() + idx, futureTraj_step.end(), step_t - 1) == futureTraj_step.end())) // previous step not in the future trajectory
                {
                    trajStep_Sat[make_pair(taskID, step_t)] = futureTrajStartTime + idx;
                    cout << "REPLAN SOME --- Update trajStep_Sat [" << taskID << " , " << step_t << " ] @ " << " (" << futureTraj_loc_step[idx].first.first << ", " << futureTraj_loc_step[idx].first.second << ") "
                             << " : " << trajStep_Sat[make_pair(taskID, step_t)] << endl;
                }
                else if (idx > 0 && print_debug)
                {
                    cout << "Warning : trajStep_Sat[ " << taskID << " , " << step_t << " ] @ " << " (" << futureTraj_loc_step[idx].first.first << ", " << futureTraj_loc_step[idx].first.second << ") "
                         << " : " << trajStep_Sat[make_pair(taskID, step_t)] << " != INT_MAX; has been set before. " << endl;
                }
            }
        }

        taskPlannedStep[taskID] = trajFinsihTime;
    }
    debug_time["pathFinding -- total"] += std::chrono::duration<double>(std::chrono::system_clock::now() - start_time).count();
    
    return succ;
}
