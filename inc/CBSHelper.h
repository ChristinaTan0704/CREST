#pragma once
#include "ECBS.h"
#include "CBS.h"
#include "SIPP.h"
#include "SpaceTimeAStar.h"
#include <boost/program_options.hpp>
#include <queue>
#include <map>
typedef pair<int, int> XY;
struct PointInfo {//describe the loc and dependency relationship of one point during a path
	vector<pair<int, int>>deps;//<dependent agent id a, a's time 
	pair<int, int>loc;//current point loc
};
struct AInfo {
	int h;
	int g;
	XY loc;
	int tp;
	int fa;
	unsigned long long hash = 0;
	AInfo(int _h, int _g, XY _loc, int _tp=1, int _fa=-1) :h(_h), g(_g), loc(_loc), tp(_tp), fa(_fa) {}
	void print() {
		printf("g%d h%d loc%d %d tp%d fa%d\n", g, h, loc.first, loc.second, tp, fa);
	}
	void genHash(unsigned long long faHash) {
		hash = loc.first * 1091ull + loc.second * 1093ull + g * 1097ull + tp * 1109ull;
	}
};
bool operator<(const AInfo& l, const AInfo& r);
int calH(const XY& l, const XY& r);
class CBSHelper
{
public:
	int expand_ll_node = 0;
	CBSHelper(heuristics_type _h, heuristics_type _h_hat, high_level_solver_type _s,
		boost::program_options::variables_map& v, double _so) :h(_h), h_hat(_h_hat), s(_s), vm(v), subopt(_so){}
	~CBSHelper() {}
	// return true when solution found, otherwise false
	bool GetCBSSolution(const vector<vector<bool>>& map,
		const vector<pair<pair<int, int>, pair<int, int>>>& agent, int agentNum, const vector<vector<pair<pair<XY, XY>, int>>>& constraints,
		vector<vector<pair<int, int>>>& solution, vector<vector<XY>>& futurePath, bool chain_conflict) {
		///////////////////////////////////////////////////////////////////////////
		/// load the instance
		//////////////////////////////////////////////////////////////////////
		Instance instance(map, agent, agentNum);

		//srand(vm["seed"].as<int>());
		srand(1997);

		//////////////////////////////////////////////////////////////////////
		/// initialize the solver
		//////////////////////////////////////////////////////////////////////
		vector<ConstraintTable> initial_constraints;
		vector<SingleAgentSolver*> search_engines;
		vector<Path> past_paths;
		vector<vector<int>>futurePathTr(agentNum);
		bool sipp = vm["sipp"].as<bool>();
		initial_constraints.resize(agentNum,
			ConstraintTable(instance.num_of_cols, instance.map_size));

		search_engines.resize(agentNum);
		
		for (int i = 0; i < agentNum; i++)
		{
			if (sipp)
				search_engines[i] = new SIPP(instance, i);
			else
				search_engines[i] = new SpaceTimeAStar(instance, i);
			if (constraints.size() > i) {
				for (auto cons : constraints[i]) {
					if (cons.first.second == XY(-1, -1)) {
						initial_constraints[i].insert2CT(instance.linearizeCoordinate(cons.first.first), cons.second, cons.second + 1);
					}
					else {
						initial_constraints[i].insert2CT(instance.linearizeCoordinate(cons.first.first),
							instance.linearizeCoordinate(cons.first.second), cons.second, cons.second + 1);
					}

				}
			}
		}
		for (int i = 0; i < min((int)futurePath.size(),agentNum); ++i) {
			for (auto p : futurePath[i]) {
				futurePathTr[i].push_back(instance.linearizeCoordinate(p));
			}
		}
		conflict_selection conflict = conflict_selection::EARLIEST;
		node_selection n = node_selection::NODE_CONFLICTPAIRS;
		ECBS ecbs(search_engines, initial_constraints, past_paths, vm["screen"].as<int>());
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
		//ecbs.setHighLevelSolver(s, vm["suboptimality"].as<double>());
		ecbs.setFuturePath(futurePathTr);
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
			if (ecbs.solution_found) {
				ecbs.outputPaths(solution);
				break;
			}
			lowerbound = ecbs.getLowerBound();
			ecbs.randomRoot = true;
			cout << "Failed to find solutions in Run " << i << endl;
		}
		return ecbs.solution_found;
	}
	bool GetCBSSolution(const vector<vector<bool>>& map,
		const vector<pair<pair<int, int>, pair<int, int>>>& agent, int agentNum, const vector<vector<pair<pair<XY, XY>, int>>>& constraints,
		vector<vector<pair<int, int>>>& solution, bool chain_conflict) {
		vector<vector<XY>>futurePath(agentNum);
		return GetCBSSolution(map, agent, agentNum, constraints, solution, futurePath, chain_conflict);
	}

	//round-based with priority
	bool GetCBSSolutionRound(const vector<vector<bool>>& map,
		const vector<pair<pair<int, int>, pair<int, int>>>& agent, int agentNum, const vector<vector<pair<pair<XY, XY>, int>>>& constraints,
		vector<vector<pair<int, int>>>& solution, vector<int>& priority) {
		int aN = agentNum;
		vector<pair<int, int>>sortSeq(aN);
		solution.clear();
		solution.resize(aN);
		for (int i = 0; i < aN; ++i) {
			sortSeq[i] = make_pair(-priority[i], i);
		}
		sort(sortSeq.begin(), sortSeq.end());
		vector<vector<int>>rounds;
		vector<int>curRound;
		int pre = sortSeq[0].first;
		//split rounds
		for (int i = 0; i < aN; ++i) {
			if (sortSeq[i].first != pre) {
				pre = sortSeq[i].first;
				rounds.push_back(curRound);
				curRound.clear();
			}
			curRound.push_back(sortSeq[i].second);
			if (i == aN - 1) {
				rounds.push_back(curRound);
			}
		}
		//assume constraints are the same for each agent
		vector<pair<pair<XY, XY>, int>>c;
		if (constraints.size() > 0)c = constraints[0];
		//round-based cbs
		for (auto& r : rounds) {
			vector<pair<pair<int, int>, pair<int, int>>>at;
			vector<vector<pair<int, int>>> s;
			int n = r.size();
			for (int i = 0; i < n; ++i) {
				at.push_back(agent[r[i]]);
			}
			vector<vector<pair<pair<XY, XY>, int>>>ct(n, c);
			if (!GetCBSSolution(map, at, n, ct, s, false)) {
				return false;
			}
			for (int i = 0; i < n; ++i) {
				solution[r[i]] = s[i];
			}

			for (int i = 0; i < n; ++i) {
				for (int j = 1; j < s[i].size(); ++j) {
					c.push_back(make_pair(make_pair(s[i][j], XY(-1, -1)), j));
					c.push_back(make_pair(make_pair(s[i][j], s[i][j - 1]), j));
				}
				for (int j = s[i].size(); j < 10; ++j) {
					c.push_back(make_pair(make_pair(s[i][s[i].size()-1], XY(-1, -1)), j));
				}
			}
		}
		return true;
	}


	bool GetPriorityPlanMLAStar(const vector<vector<bool>>& map,
		const vector<pair<pair<int, int>, pair<int, int>>>& agent, const vector<int>& priority, int agentNum,
		vector<vector<XY>>& futurePath, const vector<XY>& parkLoc, const set<XY>& allParkLoc, const vector<int>& minStartTime,
		const vector<vector<pair<pair<XY, XY>, int>>>& constraints, vector<vector<pair<int, int>>>& solution, vector<vector<pair<int, int>>>& solutionPark) {
		//cout << "start" << endl;
		//printf("10\n");
		expand_ll_node = 0;
		int mX = map.size(), mY = map[0].size();
		int aN = agentNum;
		int maxLen = (mX + mY) * 4;
		solution = vector<vector<pair<int, int>>>(aN, vector<pair<int, int>>(0));
		solutionPark = vector<vector<pair<int, int>>>(aN, vector<pair<int, int>>(0));
		//the larger priority, the prior to plan
		vector<int>seq(aN);
		vector<pair<int, int>>sortSeq(aN);
		for (int i = 0; i < aN; ++i) {
			sortSeq[i] = make_pair(-priority[i], i);
		}
		sort(sortSeq.begin(), sortSeq.end());
		for (int i = 0; i < aN; ++i) {
			seq[i] = sortSeq[i].second;
		}
		vector<set<pair<XY, XY>>>cmmC(maxLen);
		vector<vector<bool>>curMap = map;
		int dx[5] = { 1,-1,0,0,0 };
		int dy[5] = { 0,0,1,-1,0 };
		//plan path for each agent
		for (auto i : seq) {
			//prepare info
			solution[i].clear();
			vector<set<pair<XY, XY>>>curC(maxLen);
			for (auto c : constraints[i]) {
				int t = c.second;
				XY v1 = c.first.first, v2 = c.first.second;
				if (v2.first == -1) {//vertex constraint
					curC[t].insert(make_pair(XY(-1, -1), v1));
				}
				else {
					curC[t].insert(c.first);
				}
			}
			for (auto loc : allParkLoc) {
				if (loc != parkLoc[i]) {
					curMap[loc.first][loc.second] = true;
				}
				else {
					curMap[loc.first][loc.second] = false;
				}
			}
			//printf("22\n");
			int minT = minStartTime[i];
			/*for (int t = 0; t < maxLen; ++t) {
				if (curC[t].count(make_pair(XY(-1, -1), agent[i].second)) ||
					cmmC[t].count(make_pair(XY(-1, -1), agent[i].second))) {
					minT = max(minT, t + 1);
				}
			}*/
			//printf("23\n");
			//prepare search
			std::priority_queue<AInfo>open;
			std::set<unsigned long long>closed;
			std::vector<AInfo>expandedNodes;
			//printf("24\n");
			if (futurePath[i].size() > 3) {
				futurePath[i].resize(3);
			}
			
			XY futureStart = futurePath[i].size() > 0 ? futurePath[i][0] : agent[i].second;
			XY futureEnd = futurePath[i].size() > 0 ? *futurePath[i].rbegin() : agent[i].second;
			int hPark = calH(futureEnd, parkLoc[i]);
			open.push(AInfo(calH(agent[i].first, agent[i].second)+hPark, 0, agent[i].first, 1, -1));
			int sol = -1;
			//multi-label A* search
			int max_node_num = mX * mX * mY * mY;
			//printf("%d\n", minT);
			while (!open.empty()) {
				//printf("30\n");
				AInfo curNode = open.top();
				expand_ll_node ++ ;
				AInfo nxtNode = curNode;
				int curId = expandedNodes.size();
				nxtNode.fa = curId;
				open.pop();
				closed.insert(curNode.hash);
				expandedNodes.push_back(curNode);
				//if (minT>=20) {
				//	printf("=%d %d\n",curNode.g,curNode.h);
				//}
				if (curNode.tp == 2 && sol == -1) {
					sol = curId;//in case the third part is hard to visit
				}
				/*if (curId > 100000) {
					printf("==g%d h%d loc%d %d tp%d\n", curNode.g, curNode.h, curNode.loc.first, curNode.loc.second, curNode.tp);
				}
				if (curId == 100000) {

					printf("cur constraints %d\n",curNode.tp);
					for (auto c : constraints[i]) {
						int t = c.second;
						XY v1 = c.first.first, v2 = c.first.second;
						printf("cs %d %d=%d %d at%d\n", v1.first, v1.second, v2.first,v2.second,t);
					}
					printf("cmm constraints\n");
					for (int ii = 0; ii < 50; ++ii) {
						if (cmmC[ii].size() > 0) {
							for (auto item : cmmC[ii]) {
								printf("%d %d=%d %d at %d\n", item.first.first, item.first.second, item.second.first, item.second.second, ii);
							}
						}
					}
					printf("ag%d %d->%d %d\n", agent[i].first.first, agent[i].first.second, agent[i].second.first, agent[i].second.second);
					printf("ft%d %d->%d %d\n", futureStart.first, futureStart.second, futureEnd.first, futureEnd.second);
					printf("pk%d %d\n", parkLoc[i].first, parkLoc[i].second);
					
				}*/
				if (curId >= max_node_num) {
					break;
				}
				//printf("31\n");
				if (curNode.g+futurePath.size() >= maxLen) {
					continue;
				}
				if (curNode.tp == 2 && curNode.loc == parkLoc[i]) {
					sol = curId;
					break;
				}
				//printf("32\n");
				if (curNode.tp == 1 && curNode.loc == agent[i].second && curNode.g >= minT) {
					bool hasConf = false;
					//printf("trying\n");
					int t = curNode.g + 1;
					if (futurePath[i].size() > 0) {
						if (curC[t].count(make_pair(curNode.loc, futureStart)) || curC[t].count(make_pair(XY(-1, -1), futureStart)) ||
							cmmC[t].count(make_pair(curNode.loc, futureStart)) || cmmC[t].count(make_pair(XY(-1, -1), futureStart))) {
							hasConf = true;
						}
						//printf("33\n");
						for (int j = 0; j < futurePath[i].size() - 1; ++j) {
							++t;
							if (curC[t].count(make_pair(futurePath[i][j], futurePath[i][j + 1])) || curC[t].count(make_pair(XY(-1, -1), futurePath[i][j + 1])) ||
								cmmC[t].count(make_pair(futurePath[i][j], futurePath[i][j + 1])) || cmmC[t].count(make_pair(XY(-1, -1), futurePath[i][j + 1]))) {
								hasConf = true;
								/*if (curC[t].count(make_pair(futurePath[i][j], futurePath[i][j + 1])) || curC[t].count(make_pair(XY(-1, -1), futurePath[i][j + 1])))
									printf("====cur=%d %d %d %d %d %d\n", t, j, futurePath[i][j].first, futurePath[i][j].second, futurePath[i][j + 1].first,futurePath[i][j+1].second);
								if (cmmC[t].count(make_pair(futurePath[i][j], futurePath[i][j + 1])) || cmmC[t].count(make_pair(XY(-1, -1), futurePath[i][j + 1])))
									printf("====cmm=%d %d %d %d %d %d\n", t, j, futurePath[i][j].first, futurePath[i][j].second, futurePath[i][j + 1].first, futurePath[i][j + 1].second);*/
							}
						}
					}
					//printf("34\n");
					if (!hasConf) {
						//printf("get into 2\n");
						nxtNode.tp = 2;
						nxtNode.loc = futureEnd;
						nxtNode.genHash(curNode.hash);
						if (!closed.count(nxtNode.hash)) {
							open.push(nxtNode);
						}
					}
				}
				//printf("35\n");
				const XY& cur = curNode.loc;
				int t = curNode.g + 1;
				if (curNode.tp == 2) {
					t += futurePath[i].size();
				}
				//printf("36\n");
				for (int ii = 0; ii < 5; ++ii) {
					XY nxt = make_pair(cur.first + dx[ii], cur.second + dy[ii]);
					if (nxt.first < 0 || nxt.first >= mX || nxt.second < 0 || nxt.second >= mY || curMap[nxt.first][nxt.second]) {
						continue;//not reachable
					}
					//printf("%d %d\n", nxt.first, nxt.second);
					if (curC[t].count(make_pair(cur, nxt)) || curC[t].count(make_pair(XY(-1,-1),nxt)) || 
						cmmC[t].count(make_pair(cur, nxt)) || cmmC[t].count(make_pair(XY(-1,-1),nxt))) {
						continue;//meet constraint
					}
					nxtNode.g = curNode.g + 1;
					if (curNode.tp == 1) {
						nxtNode.h = calH(nxt, agent[i].second) + hPark;
					}
					else {
						nxtNode.h = calH(nxt, parkLoc[i]);
					}
					nxtNode.loc = nxt;
					nxtNode.tp = curNode.tp;
					nxtNode.genHash(curNode.hash);
					if (!closed.count(nxtNode.hash)) {
						
						open.push(nxtNode);
					}
				}
				//printf("37\n");
				//printf("40\n");
			}
			//printf("50 %d\n", expandedNodes.size());
			/*if (expandedNodes.size() >= 100000) {
				printf("cur constraints\n");
				for (auto c : constraints[i]) {
					int t = c.second;
					XY v1 = c.first.first, v2 = c.first.second;
					printf("cs %d %d=%d %d at%d\n", v1.first, v1.second, v2.first,v2.second,t);
				}
				printf("cmm constraints\n");
				for (int ii = 0; ii < 50; ++ii) {
					if (cmmC[ii].size() > 0) {
						for (auto item : cmmC[ii]) {
							printf("%d %d=%d %d at %d\n", item.first.first, item.first.second, item.second.first, item.second.second, ii);
						}
					}
				}
				printf("ag%d %d->%d %d\n", agent[i].first.first, agent[i].first.second, agent[i].second.first, agent[i].second.second);
				printf("ft%d %d->%d %d\n", futureStart.first, futureStart.second, futureEnd.first, futureEnd.second);
				printf("pk%d %d\n", parkLoc[i].first, parkLoc[i].second);
			}*/
			//postprocess
			if (sol==-1) {//not reachable
				printf("51\n");
				for (auto c : constraints[i]) {
					int t = c.second;
					XY v1 = c.first.first, v2 = c.first.second;
					printf("cs %d %d=%d %d at%d\n", v1.first, v1.second, v2.first, v2.second, t);
				}
				printf("cmm constraints\n");
				for (int ii = 0; ii < 3; ++ii) {
					if (cmmC[ii].size() > 0) {
						for (auto item : cmmC[ii]) {
							printf("%d %d=%d %d at %d\n", item.first.first, item.first.second, item.second.first, item.second.second, ii);
						}
					}
				}
				printf("expanded %d\n", expandedNodes.size());
				printf("ag%d %d->%d %d\n", agent[i].first.first, agent[i].first.second, agent[i].second.first, agent[i].second.second);
				printf("ft%d %d->%d %d\n", futureStart.first, futureStart.second, futureEnd.first, futureEnd.second);
				printf("pk%d %d\n", parkLoc[i].first, parkLoc[i].second);
				for (auto node : expandedNodes) {
					node.print();
				}
				return false;
			}
			vector<XY>curSol,curParkSol;
			while (expandedNodes[sol].tp == 2) {
				//sol->print();
				curParkSol.push_back(expandedNodes[sol].loc);
				sol = expandedNodes[sol].fa;
			}
			//printf("52\n");
			std::reverse(curParkSol.begin(), curParkSol.end());
			solutionPark[i] = curParkSol;
			while (1) {
				//sol->print();
				curSol.push_back(expandedNodes[sol].loc);
				if (expandedNodes[sol].fa == -1) {
					break;
				}
				sol = expandedNodes[sol].fa;
			};
			//printf("53\n");
			std::reverse(curSol.begin(), curSol.end());
			solution[i] = curSol;
			//printf("54\n");
			for (int t = 1; t < curSol.size(); ++t) {
				cmmC[t].insert(make_pair(XY(-1, -1), curSol[t]));
				cmmC[t].insert(make_pair(curSol[t], curSol[t - 1]));
			}
			//printf("55\n");
			cmmC[curSol.size()].insert(make_pair(XY(-1, -1), futureStart));
			cmmC[curSol.size()].insert(make_pair(futureStart, *curSol.rbegin()));
			//printf("56\n");
			for (int t = 1; t < futurePath[i].size(); ++t) {
				cmmC[t + curSol.size()].insert(make_pair(XY(-1, -1), futurePath[i][t]));
				cmmC[t + curSol.size()].insert(make_pair(futurePath[i][t], futurePath[i][t - 1]));
			}
			//printf("57\n");
			for (int t = 1; t < curParkSol.size(); ++t) {
				cmmC[t + curSol.size()].insert(make_pair(XY(-1, -1), curParkSol[t]));
				cmmC[t + curSol.size()].insert(make_pair(curParkSol[t], curParkSol[t - 1]));
			}
			if (solution[i][0] != agent[i].first || *solution[i].rbegin() != agent[i].second) {
				printf("check failed!!!!!!\n");
			}
			//printf("60 %d\n",i);
		}
		//printf("70\n");
		//cout <<"done"<< endl;
		return true;
	}

	bool GetPriorityPlan(const vector<vector<bool>>& map,
		const vector<pair<pair<int, int>, pair<int, int>>>& agent, const vector<int>& priority, int agentNum, 
		const vector<vector<XY>>& futurePath,
		const vector<vector<pair<pair<XY, XY>, int>>>& constraints, vector<vector<pair<int, int>>>& solution) {
		//cout << "start" << endl;
		int mX = map.size(), mY = map[0].size();
		int aN = agentNum;
		int mLen = (mX + mY) * 4;
		solution = vector<vector<pair<int, int>>>(aN, vector<pair<int, int>>(0));
		//the larger priority, the prior to plan
		vector<int>seq(aN);
		vector<pair<int, int>>sortSeq(aN);
		solution.clear();
		for (int i = 0; i < aN; ++i) {
			sortSeq[i] = make_pair(-priority[i], i);
		}
		sort(sortSeq.begin(), sortSeq.end());
		for (int i = 0; i < aN; ++i) {
			seq[i] = sortSeq[i].second;
		}
		vector<set<pair<XY, XY>>>cmmC(mLen);
		int curLen = 0;
		//plan path for each agent
		for (auto i : seq) {
			solution[i].clear();
			//gather constraints
			vector<set<pair<XY, XY>>>curC(mLen);
			for (auto c : constraints[i]) {
				int t = c.second;
				XY v1 = c.first.first, v2 = c.first.second;
				if (v2.first == -1) {//vertex constraint
					//TODO
					curC[t].insert(make_pair(XY(v1.first - 1, v1.second), v1));
					curC[t].insert(make_pair(XY(v1.first + 1, v1.second), v1));
					curC[t].insert(make_pair(XY(v1.first, v1.second-1), v1));
					curC[t].insert(make_pair(XY(v1.first, v1.second+1), v1));
					curC[t].insert(make_pair(v1, v1));
				}
				else {
					curC[t].insert(c.first);
				}
			}
			//calculate path by bfs
			std::priority_queue<AInfo>q;
			vector<std::map<XY,XY>>vit(mLen);
			int dx[4] = { 1,-1,0,0 };
			int dy[4] = { 0,0,1,-1 };
			vit[0].insert(make_pair(agent[i].first, agent[i].first));
			//find the last time goal point is captured by previous agents
			int minT = 0;
			for (int t = 0; t <= curLen; ++t) {
				bool hasC = false;
				if (curC[t].count(make_pair(agent[i].second, agent[i].second)) || 
					cmmC[t].count(make_pair(agent[i].second, agent[i].second))) {
					hasC = true;
				}
				if (hasC) {
					minT = max(minT, t + 1);
				}
			}

			bool found = false;
			for (int t = 1; t < mLen; ++t) {
				if (found)break;
				for (auto loc : vit[t - 1]) {
					cout << "test " << endl;
					pair<int, int>cur = loc.first;
					if (loc.first == agent[i].second && t >= minT) {
						found = true;
						break;
					}
					//stay
					bool hasC = false;
					if (curC[t].count(make_pair(cur,cur))|| cmmC[t].count(make_pair(cur, cur))) {
						hasC = true;
					}
					if(!hasC)vit[t].insert(make_pair(cur, cur));
					//move
					for (int ii = 0; ii < 4; ++ii) {
						pair<int, int>nxt = make_pair(cur.first + dx[ii], cur.second + dy[ii]);
						if (nxt.first < 0 || nxt.first >= mX || nxt.second < 0 || nxt.second >= mY || map[nxt.first][nxt.second]) {
							continue;
						}
						bool hasC = false;
						if (curC[t].count(make_pair(cur, nxt)) || cmmC[t].count(make_pair(cur, nxt))) {
							hasC = true;
						}
						for (auto j : seq) {
							if (j == i)continue;
							if (agent[j].second == nxt) {
								hasC = true;
								break;
							}
						}
						if (hasC) {
							continue;
						}
						vit[t].insert(make_pair(nxt, cur));
					}
				}
			}

			
			//find path
			int solT = -1;
			for (int t = minT; t < mLen; ++t)if (vit[t].count(agent[i].second)) {
				solT = t;
				break;
			}
			curLen = max(curLen, solT);
			if (solT==-1) {//not reachable
				return false;
			}
			pair<int, int>cur = agent[i].second;
			solution[i] = vector<pair<int, int>>(solT + 1);
			//add part1 constraint
			int t = solT;
			while (t) {
				solution[i][t] = cur;
				pair<int,int>tmp = vit[t][cur];
				//add to constraint
				cmmC[t].insert(make_pair(cur, tmp));
				cmmC[t].insert(make_pair(XY(cur.first - 1, cur.second), cur));
				cmmC[t].insert(make_pair(XY(cur.first + 1, cur.second), cur));
				cmmC[t].insert(make_pair(XY(cur.first, cur.second - 1), cur));
				cmmC[t].insert(make_pair(XY(cur.first, cur.second + 1), cur));
				cmmC[t].insert(make_pair(cur, cur));
				cur = tmp;
				t--;
			}
			//add part2 constraint
			t = solT + 1;
			pair<int, int>pre = solution[i][solT];
			for (auto cur:futurePath[i]) {
				cmmC[t].insert(make_pair(cur, pre));
				cmmC[t].insert(make_pair(XY(cur.first - 1, cur.second), cur));
				cmmC[t].insert(make_pair(XY(cur.first + 1, cur.second), cur));
				cmmC[t].insert(make_pair(XY(cur.first, cur.second - 1), cur));
				cmmC[t].insert(make_pair(XY(cur.first, cur.second + 1), cur));
				cmmC[t].insert(make_pair(cur, cur));
				pre = cur;
				t++;
			}
			solution[i][0] = agent[i].first;
			//cout << i << ": ";
			//for (auto v : solution[i]) {
			//	cout << v.first << "," << v.second << "-->";
			//}
			//cout << endl;
		}
		//cout <<"done"<< endl;
		return true;
	}
	void TestPP() {
		int mX = 10, mY = 10;
		vector<vector<bool>> map;
		vector<pair<pair<int, int>, pair<int, int>>> agent;
		vector<int> estFuturePathLen;
		int agentNum = 3;
		vector<vector<pair<pair<XY, XY>, int>>> constraints;
		vector<vector<pair<int, int>>> solution;

		for (int i = 0; i < mX; ++i) {
			map.push_back(vector<bool>(mY, false));
		}
		agent.push_back(make_pair(make_pair(0, 0), make_pair(9, 9)));
		agent.push_back(make_pair(make_pair(1, 1), make_pair(8, 8)));
		agent.push_back(make_pair(make_pair(8, 9), make_pair(1, 2)));
		for (int i = 0; i < agentNum; ++i) {
			vector < pair<pair<XY, XY>, int>>cs;
			cs.push_back(make_pair(make_pair(XY(0, 0), XY(0, 1)), 1));
			cs.push_back(make_pair(make_pair(XY(1, 1), XY(1, 2)), 1));
			cs.push_back(make_pair(make_pair(XY(1, 1), XY(1, 2)), 2));
			cs.push_back(make_pair(make_pair(XY(1, 1), XY(2, 1)), 3));
			constraints.push_back(cs);
		}
		estFuturePathLen.push_back(10);
		estFuturePathLen.push_back(8);
		estFuturePathLen.push_back(9);
		vector<vector<XY>>futurePath(agentNum, vector<XY>(0));
		GetPriorityPlan(map, agent, estFuturePathLen, agentNum, futurePath, constraints, solution);
		for (int i = 0; i < agentNum; ++i) {
			cout << i << ": ";
			for (auto v : solution[i]) {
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
};

