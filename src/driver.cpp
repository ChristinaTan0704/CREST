/* Copyright (C) Jiaoyang Li
* Unauthorized copying of this file, via any medium is strictly prohibited
* Confidential
* Written by Jiaoyang Li <jiaoyanl@usc.edu>, May 2020
*/

/*driver.cpp
* Solve a MAPF instance on 2D grids.
*/
#include <boost/program_options.hpp>
#include <boost/tokenizer.hpp>
#include "ECBS.h"
#include"CBSHelper.h"
#include "AgentAssigner.h"

/* Main function */
int main(int argc, char** argv)
{
	namespace po = boost::program_options;
	// Declare the supported options.
	po::options_description desc("Allowed options");
	desc.add_options()
		("help", "produce help message")
		// advanced 
		("heu_option", po::value<int>()->default_value(0), "")
		("singleReplan_option", po::value<int>()->default_value(0), "")
		("traj_replan_option", po::value<int>()->default_value(0), "(0) no replan; (1) replan all agents; (2) replan only the finished / blocked agents")
		("heap_threshold", po::value<int>()->default_value(3), "")
		("switch", po::value<int>()->default_value(2), "(0) non-switchable ; (1) simple switchable for one edge (2) advanced switchable by breaking cycle")
		("complete", po::value<bool>()->default_value(true), "gaurantee completeness or not")
		("option", po::value<int>()->default_value(0), "(0) original verion, replan free agent when state change (1) greedy match ")
		("debug", po::value<bool>()->default_value(true), "gaurantee completeness or not")
		("replan_all", po::value<bool>()->default_value(false), "replan all free agent or replan only the finsihed / blocked agents")
		("adv_est", po::value<bool>()->default_value(true), "")
		("switch_simp_graph", po::value<bool>()->default_value(true), "")
		("overhead", po::value<int>()->default_value(0), "overhead for pickup and release")
		("trail_threshold", po::value<int>()->default_value(50), "trail threshold for SWITCH 5; break all cycles ")

		// init 1-robust
		("initR", po::value<bool>()->default_value(true), " generate 1-robust initial solution or not")
		("logAll", po::value<bool>()->default_value(false), "log all information or not")


		// params for the input instance and experiment settings
		("map,m", po::value<string>()->required(), "input file for map")
		("agents,a", po::value<string>()->required(), "input file for agents")
		("output,o", po::value<string>(), "output file for statistics")
		("outputPaths", po::value<string>(), "output file for paths")
		("agentNum,k", po::value<int>()->default_value(0), "number of agents")
		("cutoffTime,t", po::value<double>()->default_value(7200), "cutoff time (seconds)")
		("screen,s", po::value<int>()->default_value(0), "screen option (0: none; 1: results; 2:all)")
		("stats", po::value<bool>()->default_value(false), "write to files some detailed statistics")

		// params for CBS node selection strategies
		("highLevelSolver", po::value<string>()->default_value("EES"), "the high-level solver (A*, A*eps, EES, NEW)")
		("lowLevelSolver", po::value<bool>()->default_value(true), "using suboptimal solver in the low level")
		("inadmissibleH", po::value<string>()->default_value("Global"), "inadmissible heuristics (Zero, Global, Path, Local, Conflict)")
		("suboptimality", po::value<double>()->default_value(1.2), "suboptimality bound")

		// params for CBS improvement
		("heuristics", po::value<string>()->default_value("WDG"), "admissible heuristics for the high-level search (Zero, CG,DG, WDG)")
		("prioritizingConflicts", po::value<bool>()->default_value(true), "conflict prioirtization. If true, conflictSelection is used as a tie-breaking rule.")
		("bypass", po::value<bool>()->default_value(true), "Bypass1")
		("disjointSplitting", po::value<bool>()->default_value(false), "disjoint splitting")
		("rectangleReasoning", po::value<bool>()->default_value(true), "rectangle reasoning")
		("corridorReasoning", po::value<bool>()->default_value(true), "corridor reasoning")
		("targetReasoning", po::value<bool>()->default_value(true), "target reasoning")
		("restart", po::value<int>()->default_value(0), "rapid random restart times")
		("sipp", po::value<bool>()->default_value(false), "using sipp as the single agent solver")
		("bal", po::value<bool>()->default_value(true), "balanced match")
		("skp", po::value<bool>()->default_value(true), "skip conflict")
		("fut", po::value<int>()->default_value(4), "future steps")
		("seed", po::value<int>()->default_value(1000), "random seed")
		("usepp", po::value<bool>()->default_value(false), "use pp when eecbs lead to potential conflict")
		("priorpp", po::value<bool>()->default_value(false), "use pp first, then eecbs")
		("nocycle", po::value<bool>()->default_value(false), "try break all cycles")
		("mlapp", po::value<bool>()->default_value(false), "use mla pp")
		;
	po::variables_map vm;
	po::store(po::parse_command_line(argc, argv, desc), vm);



	// TODO Del
	// DirectedGraph graph;

    // // Add edges based on the given lines
    // graph.addEdge(153, 221);
    // graph.addEdge(153, 39);
    // graph.addEdge(153, 154);

    // graph.addEdge(221, 598);
    // graph.addEdge(221, 512);
    // graph.addEdge(221, 222);

    // graph.addEdge(598, 671);
    // graph.addEdge(598, 500);
    // graph.addEdge(598, 37);
    // graph.addEdge(598, 599);

    // graph.addEdge(671, 222);
    // graph.addEdge(671, 501);
    // graph.addEdge(671, 151);
    // graph.addEdge(671, 424);
    // graph.addEdge(671, 38);
    // graph.addEdge(671, 672);

    // graph.addEdge(222, 39);
    // graph.addEdge(222, 223);

    // graph.addEdge(223, 501);
    // graph.addEdge(223, 424);
    // graph.addEdge(223, 151);
    // graph.addEdge(223, 38);
    // graph.addEdge(223, 224);

    // graph.addEdge(151, 808);
    // graph.addEdge(151, 423);
    // graph.addEdge(151, 152);

    // graph.addEdge(152, 501);
    // graph.addEdge(152, 424);
    // graph.addEdge(152, 38);
    // graph.addEdge(152, 153);

	// /*
	// [151, 152, 153, 221, 222, 223, 151]

	// [151, 152, 153, 221, 598, 671, 151]

	// [151, 152, 153, 221, 598, 671, 222, 223, 151]
	
	// */

    // // Get all cycles
    // std::vector<std::vector<int>> cycles = graph.getCycleInGraph(153);

    // // Print all cycles
    // std::cout << "Detected cycles:\n";
    // for (const auto &cycle : cycles) {
    //     for (size_t i = 0; i < cycle.size(); ++i) {
    //         std::cout << cycle[i];
    //         if (i < cycle.size() - 1) std::cout << " -> ";
    //     }
    //     std::cout << std::endl;
    // }
	// exit(1);
	// TODO del

	
	if (vm.count("help")) {
		cout << desc << endl;
		return 1;
	}

	po::notify(vm);
	if (vm["suboptimality"].as<double>() < 1)
	{
		cerr << "Suboptimal bound should be at least 1!" << endl;
		return -1;
	}

	high_level_solver_type s;
	if (vm["highLevelSolver"].as<string>() == "A*")
		s = high_level_solver_type::ASTAR;
	else if (vm["highLevelSolver"].as<string>() == "A*eps")
		s = high_level_solver_type::ASTAREPS;
	else if (vm["highLevelSolver"].as<string>() == "EES")
		s = high_level_solver_type::EES;
	else if (vm["highLevelSolver"].as<string>() == "NEW")
		s = high_level_solver_type::NEW;
	else
	{
		cout << "WRONG high level solver!" << endl;
		return -1;
	}

	if (s == high_level_solver_type::ASTAR && vm["suboptimality"].as<double>() > 1)
	{
		cerr << "A* cannot perform suboptimal search!" << endl;
		return -1;
	}

    heuristics_type h;
	if (vm["heuristics"].as<string>() == "Zero")
		h = heuristics_type::ZERO;
	else if (vm["heuristics"].as<string>() == "CG")
		h = heuristics_type::CG;
	else if (vm["heuristics"].as<string>() == "DG")
		h = heuristics_type::DG;
	else if (vm["heuristics"].as<string>() == "WDG")
		h = heuristics_type::WDG;
	else
	{
		cout << "WRONG heuristics strategy!" << endl;
		return -1;
	}

    if ((h == heuristics_type::CG || h == heuristics_type::DG) && vm["lowLevelSolver"].as<bool>())
    {
        cerr << "CG or DG heuristics do not work with low level of suboptimal search!" << endl;
        return -1;
    }

	heuristics_type h_hat; // inadmissible heuristics
	if (s == high_level_solver_type::ASTAR ||
	    s == high_level_solver_type::ASTAREPS ||
	    vm["inadmissibleH"].as<string>() == "Zero")
		h_hat = heuristics_type::ZERO;
	else if (vm["inadmissibleH"].as<string>() == "Global")
		h_hat = heuristics_type::GLOBAL;
	else if (vm["inadmissibleH"].as<string>() == "Path")
		h_hat = heuristics_type::PATH;
	else if (vm["inadmissibleH"].as<string>() == "Local")
		h_hat = heuristics_type::LOCAL;
	else if (vm["inadmissibleH"].as<string>() == "Conflict")
		h_hat = heuristics_type::CONFLICT;
	else
	{
		cout << "WRONG inadmissible heuristics strategy!" << endl;
		return -1;
	}
	srand((int)time(0));
	
	int runs = 1;
	int failureType = 0;
	int randomSeed = vm["seed"].as<int>();
	double subOpt = vm["suboptimality"].as<double>();
	bool naive_mode = false;

	//std::random_device rd;
	// for (int i = 1; i <= runs; ++i) {
	std::mt19937 g(randomSeed);
	CBSHelper cbs(h, h_hat, s, vm, subOpt);
	//read file
	AgentAssigner agentAssigner(vm["map"].as<string>(), vm["agents"].as<string>(),
		vm["agentNum"].as<int>(), vm["bal"].as<bool>(), vm["skp"].as<bool>(), vm["fut"].as<int>(), 
		vm["usepp"].as<bool>(), vm["priorpp"].as<bool>(), vm["nocycle"].as<bool>(), vm["mlapp"].as<bool>(), cbs, g, vm["initR"].as<bool>(), vm["logAll"].as<bool>());
	agentAssigner.SWITCH = vm["switch"].as<int>();
	agentAssigner.COMPLETE = vm["complete"].as<bool>();
	agentAssigner.OPTION = vm["option"].as<int>();
	agentAssigner.print_debug = vm["debug"].as<bool>();
	agentAssigner.REPLAN_ALL= vm["replan_all"].as<bool>();
	agentAssigner.ADV_EST = vm["adv_est"].as<bool>();
	agentAssigner.pickup_offset = vm["overhead"].as<int>();
	agentAssigner.release_offset = vm["overhead"].as<int>();
	agentAssigner.switch_simp_graph = vm["switch_simp_graph"].as<bool>();
	agentAssigner.trail_threshold = vm["trail_threshold"].as<int>();
	agentAssigner.TRAJ_PLAN_OPTION = vm["traj_replan_option"].as<int>();
	agentAssigner.heap_threshold = vm["heap_threshold"].as<int>();
	agentAssigner.SINGLE_REPLAN_OPTION = vm["singleReplan_option"].as<int>();

	agentAssigner.Run();
	// }
	// 	//run
	// 	int f1 = agentAssigner.fail();
	// 	if(f1){
	// 		failureType = f1;
	// 	}
	// 	else {
	// 		if (!naive_mode) {
	// 			bool f2 = agentAssigner.Run();
	// 			if (!f2) {
	// 				failureType = -1;
	// 			}
	// 			else {
	// 				failureType = 0;
	// 				break;
	// 			}
	// 		}
	// 		else {
	// 			int len = 0;
	// 			pair<int,int> prev = agentAssigner.agent[0];
	// 			for (int ii = 0;; ++ii) {
	// 				bool finished = true;
	// 				for (auto track : agentAssigner.taskTrajInfo) {
	// 					if (track.size() > ii + 1) {
	// 						finished = false;
	// 						len += abs(track[ii].loc.first - prev.first) + abs(track[ii].loc.second - prev.second) + 1;
	// 						prev = track[ii + 1].loc;
	// 					}
	// 				}
	// 				if (finished) {
	// 					break;
	// 				}
	// 			}
	// 			freopen("data.txt", "a", stdout);
	// 			double pad = 0.0;
	// 			printf("%f\t%f\t%f\t%f\t%d\t%d\t%d\t%d\t%d\t%d\t%d\t%d\t%d\t%d\t%d\t%d\n", pad, pad, pad, pad, len, pad, pad,
	// 				len, len, pad, pad, pad, pad, pad, pad, pad);
	// 			fclose(stdout);
	// 			break;
	// 		}
	// 	}
	// 	if (i < runs) {
	// 		cout << "failed, will start " << (i + 1) << "th retry" << endl;
	// 		//subOpt += 0.2;
	// 	}
	// 	else {
	// 		cout << "all retry failed" << endl;
	// 	}
	// }
	// freopen("error.txt", "a", stdout);
	// printf("%d %f\n", failureType, subOpt);
	// fclose(stdout);
	
 

	return 0;

}