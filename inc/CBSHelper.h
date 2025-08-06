#pragma once
#include "ECBS.h"
#include "CBS.h"
#include "SIPP.h"
#include "SpaceTimeAStar.h"
#include <boost/program_options.hpp>
#include <queue>
#include <map>
struct PointInfo
{								 // describe the loc and dependency relationship of one point during a path
	vector<pair<int, int>> deps; //<dependent agent id a, a's time
	// vector<pair<int, int>> childs; //<childs agent id a, a's time
	pair<int, int> loc;			 // current point loc
};
struct AInfo
{
	int h;
	int g;
	pair<int,int> loc;
	int tp;
	int fa;
	unsigned long long hash = 0;
	AInfo(int _h, int _g, pair<int,int> _loc, int _tp = 1, int _fa = -1) : h(_h), g(_g), loc(_loc), tp(_tp), fa(_fa) {}
	void print()
	{
		// printf("g%d h%d loc%d %d tp%d fa%d\n", g, h, loc.first, loc.second, tp, fa);
		cout << " nxtNode " << loc.first << "," << loc.second << " tp " << tp << " g " << g << " h " << h << " hash " << hash << endl;
	}
	void genHash(unsigned long long faHash)
	{
		hash = loc.first * 1091ull + loc.second * 1093ull + g * 1097ull + tp * 1109ull;
	}
	// Define operator< for priority_queue
	// bool operator<(const AInfo& other) const {
	// 	if ((g + h) != (other.g + other.h)){
	// 		return (g + h) > (other.g + other.h); // Lower f = higher priority
	// 	}
	// 	else{
	// 		return g < other.g; // Higher g = higher priority
	// 	}
	// }
};
bool operator<(const AInfo &l, const AInfo &r);
int calH(const pair<int,int> &l, const pair<int,int> &r);
class CBSHelper
{
public:
	int expand_ll_node = 0;
	CBSHelper(heuristics_type _h, heuristics_type _h_hat, high_level_solver_type _s,
			  boost::program_options::variables_map &v, double _so) : h(_h), h_hat(_h_hat), s(_s), vm(v), subopt(_so) {}
	~CBSHelper() {}
	// return true when solution found, otherwise false
	bool GetCBSSolution(const vector<vector<bool>> &map,
						const vector<pair<pair<int, int>, pair<int, int>>> &agent, int agentNum, const vector<vector<pair<pair<pair<int,int>, pair<int,int>>, int>>> &constraints,
						vector<vector<pair<int, int>>> &solution, vector<vector<pair<int,int>>> &futurePath, bool chain_conflict)
	{
		///////////////////////////////////////////////////////////////////////////
		/// load the instance
		//////////////////////////////////////////////////////////////////////
		Instance instance(map, agent, agentNum);

		// srand(vm["seed"].as<int>());
		srand(0);

		//////////////////////////////////////////////////////////////////////
		/// initialize the solver
		//////////////////////////////////////////////////////////////////////
		vector<SingleAgentSolver *> search_engines;
		vector<Path> past_paths;
		vector<vector<int>> futurePathTr(agentNum);
		bool sipp = vm["sipp"].as<bool>();
		search_engines.resize(agentNum);

		conflict_selection conflict = conflict_selection::EARLIEST;
		node_selection n = node_selection::NODE_CONFLICTPAIRS;
		ECBS ecbs(instance, false, vm["screen"].as<int>());
		ecbs.setPrioritizeConflicts(vm["prioritizingConflicts"].as<bool>());
		ecbs.setDisjointSplitting(vm["disjointSplitting"].as<bool>());
		ecbs.setBypass(vm["bypass"].as<bool>());
		ecbs.setRectangleReasoning(vm["rectangleReasoning"].as<bool>());
		ecbs.setCorridorReasoning(vm["corridorReasoning"].as<bool>());
		ecbs.setHeuristicType(h, h_hat);
		ecbs.setTargetReasoning(vm["targetReasoning"].as<bool>());
		ecbs.setMutexReasoning(false);
		ecbs.setConflictSelectionRule(conflict);
		ecbs.setNodeSelectionRule(n);
		ecbs.setSavingStats(vm["stats"].as<bool>());
		ecbs.setHighLevelSolver(s, subopt);
		ecbs.use_chain_conflict = chain_conflict;
		//////////////////////////////////////////////////////////////////////
		// run
		double runtime = 0;
		int lowerbound = 0;
		int runs = 1;
		for (int i = 0; i < runs; i++)
		{
			ecbs.clear();
			ecbs.solve(vm["cutoffTime"].as<double>() / runs, lowerbound);
			runtime += ecbs.runtime;
			if (ecbs.solution_found)
			{
				ecbs.outputPaths(solution);
				break;
			}
			lowerbound = ecbs.getLowerBound();
			ecbs.randomRoot = true;
			cout << "Failed to find solutions in Run " << i << endl;
			
		}
		return ecbs.solution_found;
	}
	bool GetCBSSolution(const vector<vector<bool>> &map,
						const vector<pair<pair<int, int>, pair<int, int>>> &agent, int agentNum, const vector<vector<pair<pair<pair<int,int>, pair<int,int>>, int>>> &constraints,
						vector<vector<pair<int, int>>> &solution, bool chain_conflict)
	{
		vector<vector<pair<int,int>>> futurePath(agentNum);
		return GetCBSSolution(map, agent, agentNum, constraints, solution, futurePath, chain_conflict);
	}

	bool hasConflict(vector<set<pair<pair<int,int>, pair<int,int>>>> &curC, vector<set<pair<pair<int,int>, pair<int,int>>>> &cmmC, pair<int,int> curr, pair<int,int> next, int t)
	{

		if (curC[t].count(make_pair(curr, next)))
		{
			cout << " conflict on " << curr.first << "," << curr.second << " " << next.first << "," << next.second << endl;
			return true;
		}
		else if (curC[t].count(make_pair(next, curr)))
		{
			cout << " conflict on " << next.first << "," << next.second << " " << curr.first << "," << curr.second << endl;
			return true;
		}
		else if (curC[t].count(make_pair(pair<int,int>(-1, -1), next)))
		{
			cout << " vertex conflict on " << pair<int,int>(-1, -1).first << "," << pair<int,int>(-1, -1).second << " " << next.first << "," << next.second << endl;
			return true;
		}
		else if (cmmC[t].count(make_pair(curr, next)))
		{
			cout << " conflict on " << curr.first << "," << curr.second << " " << next.first << "," << next.second << endl;
			return true;
		}
		else if (cmmC[t].count(make_pair(next, curr)))
		{
			cout << " conflict on " << next.first << "," << next.second << " " << curr.first << "," << curr.second << endl;
			return true;
		}
		else if (cmmC[t].count(make_pair(pair<int,int>(-1, -1), next)))
		{
			cout << " vertex conflict on " << pair<int,int>(-1, -1).first << "," << pair<int,int>(-1, -1).second << " " << next.first << "," << next.second << endl;
			return true;
		}
	}

	bool hasConflict(vector<set<pair<pair<int,int>, pair<int,int>>>> &curC, pair<int,int> curr, pair<int,int> next, int t)
	{

		if (curC[t].count(make_pair(curr, next)))
		{
			cout << " conflict on " << curr.first << "," << curr.second << " " << next.first << "," << next.second << endl;
			return true;
		}
		else if (curC[t].count(make_pair(next, curr)))
		{
			cout << " conflict on " << next.first << "," << next.second << " " << curr.first << "," << curr.second << endl;
			return true;
		}
		else if (curC[t].count(make_pair(pair<int,int>(-1, -1), next)))
		{
			cout << " vertex conflict on " << pair<int,int>(-1, -1).first << "," << pair<int,int>(-1, -1).second << " " << next.first << "," << next.second << endl;
			return true;
		}
	}

	// round-based with priority
	bool GetCBSSolutionRound(const vector<vector<bool>> &map,
							 const vector<pair<pair<int, int>, pair<int, int>>> &agent, int agentNum, const vector<vector<pair<pair<pair<int,int>, pair<int,int>>, int>>> &constraints,
							 vector<vector<pair<int, int>>> &solution, vector<int> &priority)
	{
		int aN = agentNum;
		vector<pair<int, int>> sortSeq(aN);
		solution.clear();
		solution.resize(aN);
		for (int i = 0; i < aN; ++i)
		{
			sortSeq[i] = make_pair(-priority[i], i);
		}
		sort(sortSeq.begin(), sortSeq.end());
		vector<vector<int>> rounds;
		vector<int> curRound;
		int pre = sortSeq[0].first;
		// split rounds
		for (int i = 0; i < aN; ++i)
		{
			if (sortSeq[i].first != pre)
			{
				pre = sortSeq[i].first;
				rounds.push_back(curRound);
				curRound.clear();
			}
			curRound.push_back(sortSeq[i].second);
			if (i == aN - 1)
			{
				rounds.push_back(curRound);
			}
		}
		// assume constraints are the same for each agent
		vector<pair<pair<pair<int,int>, pair<int,int>>, int>> c;
		if (constraints.size() > 0)
			c = constraints[0];
		// round-based cbs
		for (auto &r : rounds)
		{
			vector<pair<pair<int, int>, pair<int, int>>> at;
			vector<vector<pair<int, int>>> s;
			int n = r.size();
			for (int i = 0; i < n; ++i)
			{
				at.push_back(agent[r[i]]);
			}
			vector<vector<pair<pair<pair<int,int>, pair<int,int>>, int>>> ct(n, c);
			if (!GetCBSSolution(map, at, n, ct, s, false))
			{
				return false;
			}
			for (int i = 0; i < n; ++i)
			{
				solution[r[i]] = s[i];
			}

			for (int i = 0; i < n; ++i)
			{
				for (int j = 1; j < s[i].size(); ++j)
				{
					c.push_back(make_pair(make_pair(s[i][j], pair<int,int>(-1, -1)), j));
					c.push_back(make_pair(make_pair(s[i][j], s[i][j - 1]), j));
				}
				for (int j = s[i].size(); j < 10; ++j)
				{
					c.push_back(make_pair(make_pair(s[i][s[i].size() - 1], pair<int,int>(-1, -1)), j));
				}
			}
		}
		return true;
	}

	bool GetPriorityPlanMLAStar(const vector<vector<bool>> &map,
								const vector<pair<pair<int, int>, pair<int, int>>> &agent, const vector<int> &priority, int idleAgentNum,
								vector<vector<pair<int,int>>> &futurePath, const vector<pair<int,int>> &parkLoc, const vector<pair<int,int>> &allParkLoc, const vector<int> &minStartTime,
								const vector<vector<pair<pair<pair<int,int>, pair<int,int>>, int>>> &constraints, vector<vector<pair<int, int>>> &solution, vector<vector<pair<int, int>>> &solutionPark)
	{
		expand_ll_node = 0;
		int mX = map.size(), mY = map[0].size();
		int aN = idleAgentNum;
		int maxLen = (mX + mY) * 4;
		solution = vector<vector<pair<int, int>>>(aN, vector<pair<int, int>>(0));
		solutionPark = vector<vector<pair<int, int>>>(aN, vector<pair<int, int>>(0));
		// the larger priority, the prior to plan
		vector<int> seq(aN);
		vector<pair<int, int>> sortSeq(aN);
		for (int i = 0; i < aN; ++i)
		{
			sortSeq[i] = make_pair(-priority[i], i);
		}
		sort(sortSeq.begin(), sortSeq.end());
		for (int i = 0; i < aN; ++i)
		{
			seq[i] = sortSeq[i].second;
		}
		vector<set<pair<pair<int,int>, pair<int,int>>>> cmmC(maxLen);
		vector<vector<bool>> curMap = map;
		int dx[5] = {1, -1, 0, 0, 0};
		int dy[5] = {0, 0, 1, -1, 0};
		// plan path for each agent
		for (auto seq_idx : seq)
		{
			// debug TODO del
			cout << " plan path for agent idx " << seq_idx << endl;
			cout << "agent " << agent[seq_idx].first.first << "," << agent[seq_idx].first.second << "->" << agent[seq_idx].second.first << "," << agent[seq_idx].second.second << endl;
			cout << "park " << parkLoc[seq_idx].first << "," << parkLoc[seq_idx].second << endl;
			cout << "future path ";
			for (auto p : futurePath[seq_idx])
			{
				cout << "(" << p.first << "," << p.second << ") ";
			}
			cout << endl;
			// debug TODO del

			// prepare info
			solution[seq_idx].clear();
			vector<set<pair<pair<int,int>, pair<int,int>>>> curC(maxLen);
			for (auto c : constraints[seq_idx])
			{
				int t = c.second;
				pair<int,int> v1 = c.first.first, v2 = c.first.second;
				if (v2.first == -1)
				{ // vertex constraint
					curC[t].insert(make_pair(pair<int,int>(-1, -1), v1));
				}
				else
				{
					curC[t].insert(c.first);
				}
			}
			// set the parking location
			for (auto loc : allParkLoc)
			{
				if (loc != parkLoc[seq_idx])
				{
					curMap[loc.first][loc.second] = true;
				}
				else
				{
					curMap[loc.first][loc.second] = false;
				}
			}

			int minT = minStartTime[seq_idx];
			std::priority_queue<AInfo> open;
			set<std::tuple<int, int, int, int>> closed;
			std::vector<AInfo> expandedNodes;
			vector<std::pair<AInfo, int>> NodeState;
			pair<int,int> futureStart = futurePath[seq_idx].size() > 0 ? futurePath[seq_idx][0] : agent[seq_idx].second;
			pair<int,int> futureEnd = futurePath[seq_idx].size() > 0 ? *futurePath[seq_idx].rbegin() : agent[seq_idx].second;
			int hPark = calH(futureEnd, parkLoc[seq_idx]);
			open.push(AInfo(calH(agent[seq_idx].first, agent[seq_idx].second) + hPark, 0, agent[seq_idx].first, 1, -1));
			int sol = -1;
			std::map<unsigned long long, AInfo> hash2Node;
			// multi-label A* search
			int max_node_num = 100 ; // mX * mX * mY * mY
			bool print_debug = false;
			while (!open.empty())
			{
				AInfo curNode = open.top();
				if (print_debug) cout << " curNode " << curNode.loc.first << "," << curNode.loc.second << " tp " << curNode.tp << " g " << curNode.g << " h " << curNode.h << endl;
				expand_ll_node++;
				AInfo nxtNode = curNode;
				int curId = expandedNodes.size();
				nxtNode.fa = curId;
				open.pop();
				// closed.insert(curNode.hash);
				closed.insert(make_tuple(curNode.loc.first, curNode.loc.second, curNode.tp, curNode.g));
				expandedNodes.push_back(curNode);
				NodeState.push_back(make_pair(curNode, 1));

				if (curId >= max_node_num) // over time limit
				{
					cout << "over max_node_num" << " curId " << curId << " max_node_num " << max_node_num << endl;
					break;
				}
				if (curNode.g + futurePath.size() >= maxLen)
				{
					cout << "over curNode.g + futurePath.size()" << " curNode.g " << curNode.g << " futurePath.size() " << futurePath.size() << endl;
					continue;
				}
				if (curNode.tp == 2 && curNode.loc == parkLoc[seq_idx])
				{
					sol = curId;
					break;
				}
				// check if can contioue on the trajectory
				if (curNode.tp == 1 && curNode.loc == agent[seq_idx].second && curNode.g >= minT)
				{
					bool hasConf = false;
					int t = curNode.g + 1;
					if (futurePath[seq_idx].size() > 0)
					{
						// if (curC[t].count(make_pair(curNode.loc, futureStart)) || curC[t].count(make_pair(futureStart, curNode.loc)) || curC[t].count(make_pair(pair<int,int>(-1, -1), futureStart)) ||
						// 	cmmC[t].count(make_pair(curNode.loc, futureStart)) || cmmC[t].count(make_pair(futureStart, curNode.loc)) || cmmC[t].count(make_pair(pair<int,int>(-1, -1), futureStart)))
						// {
						// 	hasConf = true;
						// }
						hasConf = hasConflict(curC, cmmC, curNode.loc, futureStart, t);
						for (int j = 0; j < futurePath[seq_idx].size() - 1; ++j)
						{
							++t;
							// if (curC[t].count(make_pair(futurePath[seq_idx][j], futurePath[seq_idx][j + 1])) || curC[t].count(make_pair(futurePath[seq_idx][j + 1], futurePath[seq_idx][j])) || curC[t].count(make_pair(pair<int,int>(-1, -1), futurePath[seq_idx][j + 1])) ||
							// 	cmmC[t].count(make_pair(futurePath[seq_idx][j], futurePath[seq_idx][j + 1])) || cmmC[t].count(make_pair(futurePath[seq_idx][j + 1], futurePath[seq_idx][j])) || cmmC[t].count(make_pair(pair<int,int>(-1, -1), futurePath[seq_idx][j + 1])))
							// {
							// 	hasConf = true;
							// }
							hasConf = hasConflict(curC, cmmC, futurePath[seq_idx][j], futurePath[seq_idx][j + 1], t);
						}
					}
					if (!hasConf)
					{
						printf("get into stage 2\n");
						nxtNode.tp = 2;
						nxtNode.loc = futureEnd;
						nxtNode.genHash(curNode.hash);
						if (!closed.count(make_tuple(nxtNode.loc.first, nxtNode.loc.second, nxtNode.tp, nxtNode.g)))
						{
							if (print_debug) cout << " push node curr size " << open.size() << " nxtNode " << nxtNode.loc.first << "," << nxtNode.loc.second << " tp " << nxtNode.tp << " g " << nxtNode.g << " h " << nxtNode.h << " hash " << nxtNode.hash << endl;
							open.push(nxtNode);
							NodeState.push_back(make_pair(nxtNode, 0));
						}
						else
						{
							cout << " node already in closed " << nxtNode.loc.first << "," << nxtNode.loc.second << " tp " << nxtNode.tp << " g " << nxtNode.g << " h " << nxtNode.h << " hash " << nxtNode.hash << endl;
						}
					}
				}
				const pair<int,int> &cur = curNode.loc;
				int t = curNode.g + 1;
				if (curNode.tp == 2)
				{
					t += futurePath[seq_idx].size();
				}
				for (int ii = 0; ii < 5; ++ii)
				{
					pair<int,int> nxt = make_pair(cur.first + dx[ii], cur.second + dy[ii]);
					if (nxt.first < 0 || nxt.first >= mX || nxt.second < 0 || nxt.second >= mY || curMap[nxt.first][nxt.second])
					{
						cout << " out of bound " << nxt.first << "," << nxt.second << " mX " << mX << " mY " << mY << endl;
						continue; // not reachable
					}
					if (hasConflict(curC, cmmC, cur, nxt, t))
					{
						if (print_debug) cout << " conflict on " << cur.first << "," << cur.second << " " << nxt.first << "," << nxt.second << endl;
						continue; // meet constraint
					}
					nxtNode.g = curNode.g + 1;
					if (curNode.tp == 1)
					{
						nxtNode.h = calH(nxt, agent[seq_idx].second) + hPark;
					}
					else
					{
						nxtNode.h = calH(nxt, parkLoc[seq_idx]);
					}
					nxtNode.loc = nxt;
					nxtNode.tp = curNode.tp;
					nxtNode.genHash(curNode.hash);
					if (!closed.count(make_tuple(nxtNode.loc.first, nxtNode.loc.second, nxtNode.tp, nxtNode.g)))
					{
						if (print_debug) cout << " push node curr size " << open.size() << " nxtNode " << nxtNode.loc.first << "," << nxtNode.loc.second << " tp " << nxtNode.tp << " g " << nxtNode.g << " h " << nxtNode.h << endl;
						open.push(nxtNode);
						NodeState.push_back(make_pair(nxtNode, 0));
					}
					else
					{
						if (print_debug) cout << " node already in closed " << nxtNode.loc.first << "," << nxtNode.loc.second << " tp " << nxtNode.tp << " g " << nxtNode.g << " h " << nxtNode.h << endl;
					}
				}
			}
			// postprocess
			if (sol == -1)
			{ 	// not reachable
				cout << " fail to find path for agent " << seq_idx << endl;
				for (auto c : constraints[seq_idx])
				{
					int t = c.second;
					pair<int,int> v1 = c.first.first, v2 = c.first.second;
					printf("cs %d, %d ; %d, %d t %d\n", v1.first, v1.second, v2.first, v2.second, t);
				}
				printf("cmm constraints\n");
				for (int ii = 0; ii < 3; ++ii)
				{
					if (cmmC[ii].size() > 0)
					{
						for (auto item : cmmC[ii])
						{
							printf("%d, %d ; %d, %d t %d\n", item.first.first, item.first.second, item.second.first, item.second.second, ii);
						}
					}
				}
				printf("expanded %d\n", expandedNodes.size());
				printf("ag%d %d->%d %d\n", agent[seq_idx].first.first, agent[seq_idx].first.second, agent[seq_idx].second.first, agent[seq_idx].second.second);
				printf("ft%d %d->%d %d\n", futureStart.first, futureStart.second, futureEnd.first, futureEnd.second);
				printf("pk%d %d\n", parkLoc[seq_idx].first, parkLoc[seq_idx].second);
				for (auto node : expandedNodes)
				{
					node.print();
				}

				cout << "expand situation " << endl;
				for (auto item : NodeState)
				{
					if (item.second == 1)
					{
						cout << " pop node ";
					}
					else
					{
						cout << " push node ";
					}
					item.first.print();
				}

				cout << " parking " << endl;
				int parkID = 0;
				for (auto one_park : allParkLoc)
				{
					cout << "park " << parkID << " (" << one_park.first << "," << one_park.second << ") ";
					parkID++;
				}

				return false;
			}
			vector<pair<int,int>> curSol, curParkSol;
			while (expandedNodes[sol].tp == 2)
			{
				curParkSol.push_back(expandedNodes[sol].loc);
				sol = expandedNodes[sol].fa;
			}
			std::reverse(curParkSol.begin(), curParkSol.end());
			solutionPark[seq_idx] = curParkSol;
			while (1)
			{
				curSol.push_back(expandedNodes[sol].loc);
				if (expandedNodes[sol].fa == -1)
				{
					break;
				}
				sol = expandedNodes[sol].fa;
			};
			std::reverse(curSol.begin(), curSol.end());
			solution[seq_idx] = curSol;
			for (int t = 1; t < curSol.size(); ++t)
			{
				cmmC[t].insert(make_pair(pair<int,int>(-1, -1), curSol[t]));
				cmmC[t].insert(make_pair(curSol[t], curSol[t - 1]));
			}
			cmmC[curSol.size()].insert(make_pair(pair<int,int>(-1, -1), futureStart));
			cmmC[curSol.size()].insert(make_pair(futureStart, *curSol.rbegin()));
			for (int idx = 1; idx < futurePath[seq_idx].size(); ++idx)
			{
				cmmC[idx + curSol.size()].insert(make_pair(pair<int,int>(-1, -1), futurePath[seq_idx][idx]));
				cmmC[idx + curSol.size()].insert(make_pair(futurePath[seq_idx][idx], futurePath[seq_idx][idx - 1]));
			}
			for (int idx = 1; idx < curParkSol.size(); ++idx) // exclude the first item
			{
				cmmC[idx + curSol.size() + futurePath.size()].insert(make_pair(pair<int,int>(-1, -1), curParkSol[idx]));
				cmmC[idx + curSol.size() + futurePath.size()].insert(make_pair(curParkSol[idx], curParkSol[idx - 1]));
			}
			// debug  TODO del
			cout << "curSol " << seq_idx << " ";
			for (auto p : curSol)
			{
				cout << "(" << p.first << "," << p.second << ") ";
			}
			cout << endl;
			cout << "futurePath " << seq_idx << " ";
			for (auto p : futurePath[seq_idx])
			{
				cout << "(" << p.first << "," << p.second << ") ";
			}
			cout << endl;
			cout << "curParkSol " << seq_idx << " ";
			for (auto p : curParkSol)
			{
				cout << "(" << p.first << "," << p.second << ") ";
			}
			cout << endl;

			if (solution[seq_idx][0] != agent[seq_idx].first || *solution[seq_idx].rbegin() != agent[seq_idx].second)
			{
				printf("check failed!!!!!!\n");
			}
			
		}
		cout << "expand_ll_node : " << expand_ll_node << endl;
		// printf("70\n");
		// cout <<"done"<< endl;
		return true;
	}

	// NOTE: SingleAgentMLAStar align timestep = 0 at the replan agent's current location
	// update pickupPath , dummyPath ; if pickupPath.size() == 0 mean it continue carrying the shelf
	// return true when solution found, otherwise false
	bool SingleAgentMLAStar(const vector<vector<bool>> &map,
							const pair<int, int> start_loc, pair<int, int> first_goal_loc, int agent_id,
							vector<pair<int,int>> &futureShelfTraj, const vector<pair<int,int>> &allParkLoc, const vector<pair<pair<pair<int,int>, pair<int,int>>, int>> &constraint, vector<pair<int,int>> &pickupPath, vector<pair<int,int>> &dummyPath, int minT, int agent_start_time)
	{
		expand_ll_node = 0;
		int mX = map.size(), mY = map[0].size();
		int maxLen = (mX + mY) * 4;
		pickupPath = vector<pair<int, int>>(0);
		dummyPath = vector<pair<int, int>>(0);
		bool print_debug = false;

		vector<vector<bool>> curMap = map;
		int dx[5] = {1, -1, 0, 0, 0};
		int dy[5] = {0, 0, 1, -1, 0};
		// plan path for each agent
		if (printAll)
		{
			cout << " plan path for agent idx " << agent_id << endl;
			cout << " agent start loc : " << start_loc.first << "," << start_loc.second << "->" << first_goal_loc.first << "," << first_goal_loc.second << " park " << allParkLoc[agent_id].first << "," << allParkLoc[agent_id].second << " agent_start_time " << agent_start_time << endl;
			cout << "future path ";
			for (auto p : futureShelfTraj)
			{
				cout << "(" << p.first << "," << p.second << ") ";
			}
			cout << endl;
		}

		// prepare info
		pickupPath.clear();
		vector<set<pair<pair<int,int>, pair<int,int>>>> curC(maxLen);
		for (auto c : constraint)
		{
			int t = c.second;
			pair<int,int> v1 = c.first.first, v2 = c.first.second;
			if (v2.first == -1)
			{
				// vertex constraint
				curC[t].insert(make_pair(pair<int,int>(-1, -1), v1));
			}
			else
			{
				curC[t].insert(c.first);
			}
		}
		// set the parking location
		for (auto loc : allParkLoc)
		{
			if (loc != allParkLoc[agent_id])
			{
				curMap[loc.first][loc.second] = true;
			}
			else
			{
				curMap[loc.first][loc.second] = false;
			}
		}

		
		std::priority_queue<AInfo> open;
		set<std::tuple<int, int, int, int>> closed;
		std::vector<AInfo> expandedNodes;
		vector<std::pair<AInfo, int>> NodeState; // for debug
		bool to_park_only = false;
		if (futureShelfTraj.size() == 0)
		{
			to_park_only = true;
		}
		else
		{
			to_park_only = false;
		}
		pair<int,int> futureStart;
		pair<int,int> futureEnd;
		if (!to_park_only)
		{
			futureStart = futureShelfTraj[0];
			futureEnd = *futureShelfTraj.rbegin();
		}
		else
		{
			futureStart = first_goal_loc;
			futureEnd = first_goal_loc;
		}
		int hPark = calH(futureEnd, allParkLoc[agent_id]);
		
		if (!to_park_only)
		{
			open.push(AInfo(calH(start_loc, first_goal_loc) + hPark, agent_start_time, start_loc, 1, -1));
		}
		else
		{
			open.push(AInfo(calH(start_loc, first_goal_loc) + hPark, agent_start_time, start_loc, 2, -1));
		}
		int sol = -1;
		std::map<unsigned long long, AInfo> hash2Node;
		// multi-label A* search
		int max_node_num = 100; //  mX * mX * mY * mY
		while (!open.empty())
		{
			expand_ll_node++;
			AInfo curNode = open.top();
			if (print_debug) cout << " curNode " << curNode.loc.first << "," << curNode.loc.second << " tp " << curNode.tp << " g " << curNode.g << " h " << curNode.h << endl;
			AInfo nxtNode = curNode;
			int curId = expandedNodes.size();
			nxtNode.fa = curId;
			open.pop();
			closed.insert(make_tuple(curNode.loc.first, curNode.loc.second, curNode.tp, curNode.g));
			expandedNodes.push_back(curNode);
			NodeState.push_back(make_pair(curNode, 1));

			if (curId >= max_node_num) // over time limit
			{
				cout << "over max_node_num" << " curId " << curId << " max_node_num " << max_node_num << endl;
				break;
			}
			if (curNode.g + futureShelfTraj.size() >= maxLen)
			{
				cout << "over curNode.g + futureShelfTraj.size()" << " curNode.g " << curNode.g << " futureShelfTraj.size() " << futureShelfTraj.size() << endl;
				continue;
			}
			if (curNode.tp == 2 && curNode.loc == allParkLoc[agent_id])
			{
				sol = curId;
				break;
			}
			// check if can contioue on the trajectory
			if (curNode.tp == 1 && curNode.loc == first_goal_loc && curNode.g >= minT)
			{
				bool hasConf = false;
				int t = curNode.g + 1;
				if (futureShelfTraj.size() > 0)
				{
					hasConf = hasConflict(curC, curNode.loc, futureStart, t);
					for (int j = 0; j < futureShelfTraj.size() - 1; ++j)
					{
						
						hasConf = hasConflict(curC, futureShelfTraj[j], futureShelfTraj[j + 1], t);
						if (print_debug) cout << " check conflict on " << " futureShelfTraj" << futureShelfTraj[j].first << "," << futureShelfTraj[j].second <<  " --> " << futureShelfTraj[j + 1].first << "," << futureShelfTraj[j + 1].second << " t " << t << " hasConf " << hasConf << endl;
						++t;
					}
				}
				if (!hasConf)
				{
					printf("get into stage 2\n");
					nxtNode.tp = 2;
					nxtNode.loc = futureEnd;
					nxtNode.genHash(curNode.hash);
					if (!closed.count(make_tuple(nxtNode.loc.first, nxtNode.loc.second, nxtNode.tp, nxtNode.g)))
					{
						if (print_debug) cout << " push node curr size " << open.size() << " nxtNode " << nxtNode.loc.first << "," << nxtNode.loc.second << " tp " << nxtNode.tp << " g " << nxtNode.g << " h " << nxtNode.h << " hash " << nxtNode.hash << endl;
						open.push(nxtNode);
						NodeState.push_back(make_pair(nxtNode, 0));
					}
					else
					{
						if (print_debug) cout << " node already in closed " << nxtNode.loc.first << "," << nxtNode.loc.second << " tp " << nxtNode.tp << " g " << nxtNode.g << " h " << nxtNode.h << " hash " << nxtNode.hash << endl;
					}
				}
			}
			const pair<int,int> &cur = curNode.loc;
			int t = curNode.g + 1;
			if (curNode.tp == 2)
			{
				t += futureShelfTraj.size();
			}
			for (int ii = 0; ii < 5; ++ii)
			{
				pair<int,int> nxt = make_pair(cur.first + dx[ii], cur.second + dy[ii]);
				if (nxt.first < 0 || nxt.first >= mX || nxt.second < 0 || nxt.second >= mY || curMap[nxt.first][nxt.second])
				{
					cout << " out of bound " << nxt.first << "," << nxt.second << " mX " << mX << " mY " << mY << endl;
					continue; // not reachable
				}
				if (hasConflict(curC, cur, nxt, t))
				{
					if (print_debug) cout << " conflict on cur " << cur.first << "," << cur.second << " nxt" << nxt.first << "," << nxt.second << endl;
					continue; // meet constraint
				}
				nxtNode.g = curNode.g + 1;
				if (curNode.tp == 1)
				{
					nxtNode.h = calH(nxt, first_goal_loc) + hPark;
					
				}
				else
				{
					nxtNode.h = calH(nxt, allParkLoc[agent_id]);
				}
				nxtNode.loc = nxt;
				nxtNode.tp = curNode.tp;
				nxtNode.genHash(curNode.hash);
				if (!closed.count(make_tuple(nxtNode.loc.first, nxtNode.loc.second, nxtNode.tp, nxtNode.g)))
				{
					if (print_debug) cout << " push node curr size " << open.size() << " nxtNode " << nxtNode.loc.first << "," << nxtNode.loc.second << " tp " << nxtNode.tp << " g " << nxtNode.g << " h " << nxtNode.h << endl;
					open.push(nxtNode);
					NodeState.push_back(make_pair(nxtNode, 0));
				}
				else
				{
					cout << " node already in closed " << nxtNode.loc.first << "," << nxtNode.loc.second << " tp " << nxtNode.tp << " g " << nxtNode.g << " h " << nxtNode.h << endl;
				}
			}
		}
		// postprocess
		if (sol == -1)
		{ // not reachable
			cout << " fail to find path for agent " << agent_id << endl;
			for (auto c : constraint)
			{
				int t = c.second;
				pair<int,int> v1 = c.first.first, v2 = c.first.second;
				printf("cs %d, %d ; %d, %d t %d\n", v1.first, v1.second, v2.first, v2.second, t);
			}

			printf("expanded %d\n", expandedNodes.size());
			for (auto node : expandedNodes)
			{
				node.print();
			}

			cout << "expand situation " << endl;
			for (auto item : NodeState)
			{
				if (item.second == 1)
				{
					cout << " pop node ";
				}
				else
				{
					cout << " push node ";
				}
				item.first.print();
			}

			cout << " parking " << endl;
			int parkID = 0;
			for (auto one_park : allParkLoc)
			{
				cout << "park " << parkID << " (" << one_park.first << "," << one_park.second << ") ";
				parkID++;
			}

			return false;
		}

		vector<pair<pair<int,int>, int>> curSol, curParkSol;
		// get dummyPath
		while (expandedNodes[sol].tp == 2 && sol != -1)
		{
			curParkSol.push_back(make_pair(expandedNodes[sol].loc, expandedNodes[sol].g));
			sol = expandedNodes[sol].fa;
		}
		std::reverse(curParkSol.begin(), curParkSol.end());
		if (!to_park_only && curParkSol.size() > 0)
		{
			// remove the first item which repeat with future path
			curParkSol.erase(curParkSol.begin()); // Remove first element
		}
		for (const auto& entry : curParkSol) {
			dummyPath.push_back({entry.first.first, entry.first.second});
		}

		// get pickupPath
		while (1 && !to_park_only)
		{
			curSol.push_back(make_pair(expandedNodes[sol].loc, expandedNodes[sol].g));
			if (expandedNodes[sol].fa == -1)
			{
				break;
			}
			sol = expandedNodes[sol].fa;
		};
		std::reverse(curSol.begin(), curSol.end());
		curSol;
		
		if (!to_park_only) 
		{
			for (const auto& entry : curSol) {
				pickupPath.push_back({entry.first.first, entry.first.second});
			}
			pickupPath.erase(pickupPath.begin()); // Remove first element which repeat with agent current location
			if (pickupPath .size() > 0)
				// remove the last item which repeat with future path; pickupPath could be empty if the next step is the shelf
				pickupPath.pop_back(); // Remove last element
		}else{
			pickupPath.clear();
			dummyPath.erase(dummyPath.begin()); // Remove first element which repeat with agent current location
		}

		cout << "curSol " << agent_id << " ";
		for (auto p : curSol)
		{
			cout << "(" << p.first.first << "," << p.first.second << " t " << p.second << ") ";
		}
		cout << endl;
		cout << "futureShelfTraj " << agent_id << " ";
		for (auto p : futureShelfTraj)
		{
			cout << "(" << p.first << "," << p.second << ") ";
		}
		cout << endl;
		cout << "curParkSol " << agent_id << " ";
		for (auto p : curParkSol)
		{
			cout << "(" << p.first.first << "," << p.first.second << " t " << p.second << ") ";
		}
		cout << endl;

		if (!to_park_only && (curSol[0].first != start_loc || (*curSol.rbegin()).first != first_goal_loc))
		{
			printf("check failed!!!!!!\n");
			auto last_pair = (*curSol.rbegin()).first; // Dereference reverse iterator
			cout << "curSol[0] " << curSol[0].first.first << "," << curSol[0].second << " start_loc " << start_loc.first << "," << start_loc.second << " *curSol.rbegin()  " << last_pair.first << "," << last_pair.second << " first_goal_loc " << first_goal_loc.first << "," << first_goal_loc.second << endl;
		}
		else if (to_park_only && (curParkSol[0].first != start_loc || (*curParkSol.rbegin()).first != first_goal_loc))
		{
			printf("check failed!!!!!!\n");
			auto last_pair = (*curParkSol.rbegin()).first; // Dereference reverse iterator
			cout << "curParkSol[0] " << curParkSol[0].first.first << "," << curParkSol[0].first.second << " start_loc " << start_loc.first << "," << start_loc.second << " *dummyPath.rbegin()  " << last_pair.first << "," << last_pair.second << " first_goal_loc " << first_goal_loc.first << "," << first_goal_loc.second << endl;
		}
		cout << "expand_ll_node : " << expand_ll_node << endl;

		curSol.clear();
		curParkSol.clear();
		return true;
	}

	// return true if the path is found
	bool GetPriorityPlan(const vector<vector<bool>> &map,
						 const vector<pair<pair<int, int>, pair<int, int>>> &agent, const vector<int> &priority, int agentNum,
						 const vector<vector<pair<int,int>>> &futurePath,
						 const vector<vector<pair<pair<pair<int,int>, pair<int,int>>, int>>> &constraints, vector<vector<pair<int, int>>> &solution)
	{
		// cout << "start" << endl;
		int mX = map.size(), mY = map[0].size();
		int aN = agentNum;
		int mLen = (mX + mY) * 4;
		solution = vector<vector<pair<int, int>>>(aN, vector<pair<int, int>>(0));
		// the larger priority, the prior to plan
		vector<int> seq(aN);
		vector<pair<int, int>> sortSeq(aN);
		solution.clear();
		for (int i = 0; i < aN; ++i)
		{
			sortSeq[i] = make_pair(-priority[i], i);
		}
		sort(sortSeq.begin(), sortSeq.end());
		for (int i = 0; i < aN; ++i)
		{
			seq[i] = sortSeq[i].second;
		}
		vector<set<pair<pair<int,int>, pair<int,int>>>> cmmC(mLen);
		int curLen = 0;
		// plan path for each agent
		for (auto i : seq)
		{
			solution[i].clear();
			// gather constraints
			vector<set<pair<pair<int,int>, pair<int,int>>>> curC(mLen);
			for (auto c : constraints[i])
			{
				int t = c.second;
				pair<int,int> v1 = c.first.first, v2 = c.first.second;
				if (v2.first == -1)
				{ // vertex constraint
					// TODO
					curC[t].insert(make_pair(pair<int,int>(v1.first - 1, v1.second), v1));
					curC[t].insert(make_pair(pair<int,int>(v1.first + 1, v1.second), v1));
					curC[t].insert(make_pair(pair<int,int>(v1.first, v1.second - 1), v1));
					curC[t].insert(make_pair(pair<int,int>(v1.first, v1.second + 1), v1));
					curC[t].insert(make_pair(v1, v1));
				}
				else
				{
					curC[t].insert(c.first);
				}
			}
			// calculate path by bfs
			std::priority_queue<AInfo> q;
			vector<std::map<pair<int,int>, pair<int,int>>> vit(mLen);
			int dx[4] = {1, -1, 0, 0};
			int dy[4] = {0, 0, 1, -1};
			vit[0].insert(make_pair(agent[i].first, agent[i].first));
			// find the last time goal point is captured by previous agents
			int minT = 0;
			for (int t = 0; t <= curLen; ++t)
			{
				bool hasC = false;
				if (curC[t].count(make_pair(agent[i].second, agent[i].second)) ||
					cmmC[t].count(make_pair(agent[i].second, agent[i].second)))
				{
					hasC = true;
				}
				if (hasC)
				{
					minT = max(minT, t + 1);
				}
			}

			bool found = false;
			for (int t = 1; t < mLen; ++t)
			{
				if (found)
					break;
				for (auto loc : vit[t - 1])
				{
					cout << "test " << endl;
					pair<int, int> cur = loc.first;
					if (loc.first == agent[i].second && t >= minT)
					{
						found = true;
						break;
					}
					// stay
					bool hasC = false;
					if (curC[t].count(make_pair(cur, cur)) || cmmC[t].count(make_pair(cur, cur)))
					{
						hasC = true;
					}
					if (!hasC)
						vit[t].insert(make_pair(cur, cur));
					// move
					for (int ii = 0; ii < 4; ++ii)
					{
						pair<int, int> nxt = make_pair(cur.first + dx[ii], cur.second + dy[ii]);
						if (nxt.first < 0 || nxt.first >= mX || nxt.second < 0 || nxt.second >= mY || map[nxt.first][nxt.second])
						{
							continue;
						}
						bool hasC = false;
						if (curC[t].count(make_pair(cur, nxt)) || cmmC[t].count(make_pair(cur, nxt)))
						{
							hasC = true;
						}
						for (auto j : seq)
						{
							if (j == i)
								continue;
							if (agent[j].second == nxt)
							{
								hasC = true;
								break;
							}
						}
						if (hasC)
						{
							continue;
						}
						vit[t].insert(make_pair(nxt, cur));
					}
				}
			}

			// find path
			int solT = -1;
			for (int t = minT; t < mLen; ++t)
				if (vit[t].count(agent[i].second))
				{
					solT = t;
					break;
				}
			curLen = max(curLen, solT);
			if (solT == -1)
			{ // not reachable
				return false;
			}
			pair<int, int> cur = agent[i].second;
			solution[i] = vector<pair<int, int>>(solT + 1);
			// add part1 constraint
			int t = solT;
			while (t)
			{
				solution[i][t] = cur;
				pair<int, int> tmp = vit[t][cur];
				// add to constraint
				cmmC[t].insert(make_pair(cur, tmp));
				cmmC[t].insert(make_pair(pair<int,int>(cur.first - 1, cur.second), cur));
				cmmC[t].insert(make_pair(pair<int,int>(cur.first + 1, cur.second), cur));
				cmmC[t].insert(make_pair(pair<int,int>(cur.first, cur.second - 1), cur));
				cmmC[t].insert(make_pair(pair<int,int>(cur.first, cur.second + 1), cur));
				cmmC[t].insert(make_pair(cur, cur));
				cur = tmp;
				t--;
			}
			// add part2 constraint
			t = solT + 1;
			pair<int, int> pre = solution[i][solT];
			for (auto cur : futurePath[i])
			{
				cmmC[t].insert(make_pair(cur, pre));
				cmmC[t].insert(make_pair(pair<int,int>(cur.first - 1, cur.second), cur));
				cmmC[t].insert(make_pair(pair<int,int>(cur.first + 1, cur.second), cur));
				cmmC[t].insert(make_pair(pair<int,int>(cur.first, cur.second - 1), cur));
				cmmC[t].insert(make_pair(pair<int,int>(cur.first, cur.second + 1), cur));
				cmmC[t].insert(make_pair(cur, cur));
				pre = cur;
				t++;
			}
			solution[i][0] = agent[i].first;
			// cout << i << ": ";
			// for (auto v : solution[i]) {
			//	cout << v.first << "," << v.second << "-->";
			// }
			// cout << endl;
		}
		// cout <<"done"<< endl;
		return true;
	}
	void TestPP()
	{
		int mX = 10, mY = 10;
		vector<vector<bool>> map;
		vector<pair<pair<int, int>, pair<int, int>>> agent;
		vector<int> estFuturePathLen;
		int agentNum = 3;
		vector<vector<pair<pair<pair<int,int>, pair<int,int>>, int>>> constraints;
		vector<vector<pair<int, int>>> solution;

		for (int i = 0; i < mX; ++i)
		{
			map.push_back(vector<bool>(mY, false));
		}
		agent.push_back(make_pair(make_pair(0, 0), make_pair(9, 9)));
		agent.push_back(make_pair(make_pair(1, 1), make_pair(8, 8)));
		agent.push_back(make_pair(make_pair(8, 9), make_pair(1, 2)));
		for (int i = 0; i < agentNum; ++i)
		{
			vector<pair<pair<pair<int,int>, pair<int,int>>, int>> cs;
			cs.push_back(make_pair(make_pair(pair<int,int>(0, 0), pair<int,int>(0, 1)), 1));
			cs.push_back(make_pair(make_pair(pair<int,int>(1, 1), pair<int,int>(1, 2)), 1));
			cs.push_back(make_pair(make_pair(pair<int,int>(1, 1), pair<int,int>(1, 2)), 2));
			cs.push_back(make_pair(make_pair(pair<int,int>(1, 1), pair<int,int>(2, 1)), 3));
			constraints.push_back(cs);
		}
		estFuturePathLen.push_back(10);
		estFuturePathLen.push_back(8);
		estFuturePathLen.push_back(9);
		vector<vector<pair<int,int>>> futurePath(agentNum, vector<pair<int,int>>(0));
		GetPriorityPlan(map, agent, estFuturePathLen, agentNum, futurePath, constraints, solution);
		for (int i = 0; i < agentNum; ++i)
		{
			cout << i << ": ";
			for (auto v : solution[i])
			{
				cout << v.first << "," << v.second << "-->";
			}
			cout << endl;
		}
	}

private:
	boost::program_options::variables_map vm;
	heuristics_type h;
	heuristics_type h_hat;
	high_level_solver_type s;
	double subopt;
	bool printAll = true;
};
