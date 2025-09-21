version that with 
1. simulation architecture 
2. SWITCH_OPTION 1 to 6
3. TPG finish
4. also using SIPP MLA* for path planning + update the MLA* SIPP to enable shelve moving forward and backward
5. update the TPG to be more efficient (built less often)



/local-scratchb/jiaqit/exp/DDMAPD/cmake-build-debug/final_ddmapd -m /local-scratchb/jiaqit/exp/dd-mapd-lns/data/S24-2/2.map -a /local-scratchb/jiaqit/exp/dd-mapd-lns/data/S24-2/2.scen -k 8 --fut=10000 --skp=0 --bal=1 --suboptimality=1.8 --usepp=0 --mlapp=1 --initR=1 --logAll=1 --option 0 --adv_est true --replan_all false --debug true --overhead 0 --switch_simp_graph 1 --switched_trail_threshold 50 --traj_replan_option 2 --heap_threshold 1000   >  waste/vis_24_overhad0.log


/local-scratchb/jiaqit/exp/DDMAPD/cmake-build-debug/debug -m /local-scratchb/jiaqit/exp/dd-mapd-lns/data/S24-2/2.map -a /local-scratchb/jiaqit/exp/dd-mapd-lns/data/S24-2/2.scen -k 8 --fut=10000 --skp=0 --bal=1 --suboptimality=1.8 --usepp=0 --mlapp=1 --initR=1 --logAll=1 --option 0 --adv_est true --replan_all false --debug false --overhead 1 --switch_simp_graph 1 --switched_trail_threshold 50 --traj_replan_option 2 --heap_threshold 1000   >  waste/vis_24_overhad1.log


/local-scratchb/jiaqit/exp/DDMAPD/cmake-build-debug/debug -m /local-scratchb/jiaqit/exp/dd-mapd-lns/data/S96-2/10.map -a /local-scratchb/jiaqit/exp/dd-mapd-lns/data/S96-2/10.scen -k 100 --fut=10000 --skp=0 --bal=1 --suboptimality=1.8 --usepp=0 --mlapp=1 --initR=1 --logAll=1 --option 0 --switch 4 --adv_est true --replan_all false  --debug false --overhead 1 --switch_simp_graph 1 --switched_trail_threshold 50 --traj_replan_option 2 --heap_threshold 1 &> /local-scratchh/jiaqit/output/ddmapd/debug9/adv_est_complete_pp_option0_switch4_overhead1_switch_simp_graph1_trail_threshold50_SimpTraj_trajReplan2_heap_threshold1/log_mapS96-2_id10_mlapp1_initR1_logAll1_trajReplan2.log


/local-scratchb/jiaqit/exp/DDMAPD/cmake-build-debug/final_ddmapd -m /local-scratchb/jiaqit/exp/dd-mapd-lns/data/S24-2/2.map -a /local-scratchb/jiaqit/exp/dd-mapd-lns/data/S24-2/2.scen -k 8 --fut=10000 --skp=0 --bal=1 --suboptimality=1.8 --usepp=0 --mlapp=1 --initR=1 --logAll=1 --option 0 --adv_est true --replan_all false --debug true --overhead 0 --switch_simp_graph 1 --switched_trail_threshold 50 --traj_replan_option 0 --switch 0 --heap_threshold 1000   >  waste/vis_24_overhad0.log




/local-scratchb/jiaqit/exp/DDMAPD/cmake-build-debug/final_ddmapd -m /local-scratchb/jiaqit/exp/dd-mapd-lns/data/S24-2/2.map -a /local-scratchb/jiaqit/exp/dd-mapd-lns/data/S24-2/2.scen -k 8 --fut=10000 --skp=0 --bal=1 --suboptimality=1.8 --usepp=0 --mlapp=1 --initR=1 --logAll=1 --option 0 --adv_est true --replan_all false --debug true --overhead 0 --switch_simp_graph 1 --switched_trail_threshold 50 --traj_replan_option 0 --switch 0 --heap_threshold 1000   >  waste/vis_24_overhead0.log

python /local-scratchb/jiaqit/exp/dd-mapd-lns/debug/result_check.py --option 3 --overhead 0 --file_path waste/vis_24_overhead0.log



/local-scratchb/jiaqit/exp/DDMAPD/cmake-build-debug/final_ddmapd -m /local-scratchb/jiaqit/exp/dd-mapd-lns/data/S24-2/2.map -a /local-scratchb/jiaqit/exp/dd-mapd-lns/data/S24-2/2.scen -k 8 --fut=10000 --skp=0 --bal=1 --suboptimality=1.8 --usepp=0 --mlapp=1 --initR=1 --logAll=1 --option 0 --adv_est true --replan_all false --debug true --overhead 1 --switch_simp_graph 1 --switched_trail_threshold 50 --traj_replan_option 0 --switch 0 --heap_threshold 1000   >  waste/vis_24_overhead1.log



/local-scratchb/jiaqit/exp/DDMAPD/cmake-build-debug/final_ddmapd -m /local-scratchb/jiaqit/exp/dd-mapd-lns/data/S24-2/10.map -a /local-scratchb/jiaqit/exp/dd-mapd-lns/data/S24-2/10.scen -k 8 --fut=10000 --skp=0 --bal=1 --suboptimality=1.8 --usepp=0 --mlapp=1 --initR=1 --logAll=1 --option 0 --adv_est true --replan_all false --debug true --overhead 0 --switch_simp_graph 1 --switched_trail_threshold 50 --traj_replan_option 2 --switch 4 --heap_threshold 1000   >  waste/vis_24_overhead0.log



/local-scratchh/jiaqit/output/ddmapd/debugMoveShelf/adv_est_complete_pp_option0_switch4_overhead1_switch_simp_graph1_trail_threshold50_SimpTraj_trajReplan2_heap_threshold10000/log_mapS48-2_id8_mlapp1_initR1_logAll1_trajReplan2.log





python /local-scratchb/jiaqit/exp/dd-mapd-lns/debug/result_check.py --option 3 --overhead 0 --file_path waste/48_overhead0.log



/local-scratchb/jiaqit/exp/DDMAPD/cmake-build-debug/final_ddmapd -m /local-scratchb/jiaqit/exp/dd-mapd-lns/data/S48-2/8.map -a /local-scratchb/jiaqit/exp/dd-mapd-lns/data/S48-2/8.scen -k 8 --fut=10000 --skp=0 --bal=1 --suboptimality=1.8 --usepp=0 --mlapp=1 --initR=1 --logAll=1 --option 0 --adv_est true --replan_all false --debug true --overhead 1 --switch_simp_graph 1 --switched_trail_threshold 50 --traj_replan_option 2 --switch 4 --heap_threshold 10000   >  waste/48_overhead1.log

/local-scratchb/jiaqit/exp/DDMAPD/cmake-build-debug/final_ddmapd -m /local-scratchb/jiaqit/exp/dd-mapd-lns/data/S48-2/8.map -a /local-scratchb/jiaqit/exp/dd-mapd-lns/data/S48-2/8.scen -k 32 --fut=10000 --skp=0 --bal=1 --suboptimality=1.8 --usepp=0 --mlapp=1 --initR=1 --logAll=1 --option 0 --switch 4 --adv_est true --replan_all false  --debug true --overhead 1 --switch_simp_graph 1 --switched_trail_threshold 50 --traj_replan_option 2 --heap_threshold 10000 &> waste/48_overhead1_new.log



python /local-scratchb/jiaqit/exp/dd-mapd-lns/debug/result_check.py --option 3 --overhead 1 --file_path  waste/48_overhead1_new.log





python /local-scratchb/jiaqit/exp/dd-mapd-lns/debug/result_check.py --option 3 --overhead 1 --file_path waste/debug.log



ERROR Vertex collision at timestep 490, location (14, 25) between shelf 346 and shelf 242.
ERROR Vertex collision at timestep 491, location (14, 25) between shelf 346 and shelf 242.
ERROR Vertex collision at timestep 492, location (14, 25) between shelf 346 and shelf 242.
ERROR Vertex collision at timestep 493, location (14, 25) between shelf 346 and shelf 242.
ERROR Vertex collision at timestep 494, location (14, 25) between shelf 346 and shelf 242.
ERROR Vertex collision at timestep 495, location (14, 25) between shelf 346 and shelf 242.
ERROR Vertex collision at timestep 496, location (14, 25) between shelf 346 and shelf 242.


/local-scratchb/jiaqit/exp/DDMAPD/cmake-build-debug/final_ddmapd -m /local-scratchb/jiaqit/exp/dd-mapd-lns/data/warehouse_map/medium30_r50_t100/map_1.map -a /local-scratchb/jiaqit/exp/dd-mapd-lns/data/warehouse_map/medium30_r50_t100/scene_1.scen -k 52 --fut=10000 --skp=0 --bal=1 --suboptimality=1.8 --usepp=0 --mlapp=1 --initR=1 --logAll=1 --option 0 --switch 4 --adv_est true --replan_all false --debug true --overhead 1 --switch_simp_graph 1 --switched_trail_threshold 50 --traj_replan_option 2 --heap_threshold 1 > waste/warehouse_split.log


gdb --args /local-scratchb/jiaqit/exp/DDMAPD/cmake-build-debug/final_ddmapd -m /local-scratchb/jiaqit/exp/dd-mapd-lns/data/S24-2/8.map -a /local-scratchb/jiaqit/exp/dd-mapd-lns/data/S24-2/8.scen -k 8 --fut=10000 --skp=0 --bal=1 --suboptimality=1.8 --usepp=0 --mlapp=1 --initR=1 --logAll=1 --option 0 --switch 0 --adv_est true --replan_all false --debug false --overhead 0 --switch_simp_graph 1 --switched_trail_threshold 50 --traj_replan_option 2 --heap_threshold 10000


/local-scratchb/jiaqit/exp/DDMAPD/cmake-build-debug/final_ddmapd -m /local-scratchb/jiaqit/exp/dd-mapd-lns/data/S24-2/8.map -a /local-scratchb/jiaqit/exp/dd-mapd-lns/data/S24-2/8.scen -k 8 --fut=10000 --skp=0 --bal=1 --suboptimality=1.8 --usepp=0 --mlapp=1 --initR=1 --logAll=1 --option 0 --switch 0 --adv_est true --replan_all false --debug true --overhead 0 --switch_simp_graph 1 --switched_trail_threshold 50 --traj_replan_option 2 --heap_threshold 10000   > waste/vis_24_overhead0.log



/local-scratchf/jiaqit/exp/CoMAWR/cmake-build-debug/CoMAWR -m /local-scratchb/jiaqit/exp/dd-mapd-lns/data/S24-2/8.map -a /local-scratchb/jiaqit/exp/dd-mapd-lns/data/S24-2/8.scen -k 8 --fut=10000 --skp=0 --bal=1 --suboptimality=1.8 --usepp=0 --mlapp=1 --initR=1 --logAll=1 --option 0 --switch 0 --adv_est true --replan_all false --debug true --overhead 0 --switch_simp_graph 1 --switched_trail_threshold 50 --traj_replan_option 2 --heap_threshold 10000   > waste/debug24S.log



/local-scratchf/jiaqit/exp/CoMAWR/cmake-build-debug/CoMAWR -m /local-scratchb/jiaqit/exp/dd-mapd-lns/data/S24-2/8.map -a /local-scratchb/jiaqit/exp/dd-mapd-lns/data/S24-2/8.scen -k 8 --fut=10000 --skp=0 --bal=1 --suboptimality=1.8 --usepp=0 --mlapp=1 --initR=1 --logAll=1 --option 0 --switch 0 --adv_est true --replan_all false --debug false --overhead 0 --switch_simp_graph 1 --switched_trail_threshold 50 --traj_replan_option 2 --heap_threshold 10000   > waste/debug24S.log

python /local-scratchb/jiaqit/exp/dd-mapd-lns/debug/result_check.py --option 3 --overhead 0 --file_path waste/debug24S.log > waste/check.log

original:
makespan: 268 sum_of_cost: 2022 pickup_count: 198 succ_rate : -0.00211416 switch_succ_count : -1 switch_count : 473 traj_sum : 1210 travel_dis : 812 runtime : 1.91589 agent_path_finding_time : 0.179234 init_sol_time : 0.939715 init_time : 0.981212

ori : makespan: 210 sum_of_cost: 1570 pickup_count: 190 succ_rate : -0.00223714 switch_succ_count : -1 switch_count : 447 traj_sum : 991 travel_dis : 579 runtime : 1.43722 agent_path_finding_time : 0.140883 init_sol_time : 0.668409 init_time : 0.69883

makespan: 223 sum_of_cost: 1712 pickup_count: 0 succ_rate : 1 switch_succ_count : -1 switch_count : -1 traj_sum : 1015 travel_dis : 697 runtime : 3.3807 agent_path_finding_time : 6.94495e-310 init_sol_time : 4.6519e-310 init_time : 0.706361





/local-scratchf/jiaqit/exp/CoMAWR/cmake-build-debug/CoMAWR -m /local-scratchb/jiaqit/exp/dd-mapd-lns/data/S24-2/3.map -a /local-scratchb/jiaqit/exp/dd-mapd-lns/data/S24-2/3.scen -k 8 --fut=10000 --skp=0 --bal=1 --suboptimality=1.8 --usepp=0 --mlapp=1 --initR=1 --logAll=1 --option 0 --switch 0 --adv_est true --replan_all false --debug false --overhead 0 --switch_simp_graph 1 --switched_trail_threshold 50 --traj_replan_option 2 --heap_threshold 10000   > waste/debug24S.log





/local-scratchf/jiaqit/exp/CoMAWR/cmake-build-debug/CoMAWR -m /local-scratchb/jiaqit/exp/dd-mapd-lns/data/S24-2/3.map -a /local-scratchb/jiaqit/exp/dd-mapd-lns/data/S24-2/3.scen -k 8 --fut=10000 --skp=0 --bal=1 --suboptimality=1.8 --usepp=0 --mlapp=1 --initR=1 --logAll=1 --option 0 --switch 0 --adv_est true --replan_all false --debug true --overhead 1 --switch_simp_graph 1 --switched_trail_threshold 50 --traj_replan_option 2 --heap_threshold 10000   > waste/debug24S.log



/local-scratchf/jiaqit/exp/CoMAWR/cmake-build-debug/CoMAWR -m /local-scratchb/jiaqit/exp/dd-mapd-lns/data/S24-2/23.map -a /local-scratchb/jiaqit/exp/dd-mapd-lns/data/S24-2/23.scen -k 8 --fut=10000 --skp=0 --bal=1 --suboptimality=1.8 --usepp=0 --mlapp=1 --initR=1 --logAll=1 --option 0 --switch 0 --adv_est true --replan_all false --debug false --overhead 1 --switch_simp_graph 1 --switched_trail_threshold 50 --traj_replan_option 2 --heap_threshold 10000   > waste/debug24S.log


python /local-scratchb/jiaqit/exp/dd-mapd-lns/debug/result_check.py --option 3 --overhead 1 --file_path waste/debug24S.log > waste/check.log




/local-scratchf/jiaqit/exp/CoMAWR/cmake-build-debug/CoMAWR -m /local-scratchb/jiaqit/exp/dd-mapd-lns/data/S24-2/3.map -a /local-scratchb/jiaqit/exp/dd-mapd-lns/data/S24-2/3.scen -k 8 --fut=10000 --skp=0 --bal=1 --suboptimality=1.8 --usepp=0 --mlapp=1 --initR=1 --logAll=1 --option 0 --switch 0 --adv_est true --replan_all false --debug false --overhead 1 --switch_simp_graph 1 --switched_trail_threshold 50 --traj_replan_option 2 --heap_threshold 10000  > waste/debug24S.log







/local-scratchf/jiaqit/exp/CoMAWR/cmake-build-debug/CoMAWR -m /local-scratchb/jiaqit/exp/dd-mapd-lns/data/S24-2/3.map -a /local-scratchb/jiaqit/exp/dd-mapd-lns/data/S24-2/3.scen -k 8 --fut=10000 --skp=0 --bal=1 --suboptimality=1.8 --usepp=0 --mlapp=1 --initR=1 --logAll=1 --option 0 --switch 0 --adv_est true --replan_all false --debug false --overhead 1 --switch_simp_graph 1 --switched_trail_threshold 50 --traj_replan_option 2 --heap_threshold 10000  > waste/debug24S.log


/local-scratchf/jiaqit/exp/CoMAWR/cmake-build-debug/CoMAWR -m /local-scratchb/jiaqit/exp/dd-mapd-lns/data/S24-2/3.map -a /local-scratchb/jiaqit/exp/dd-mapd-lns/data/S24-2/3.scen -k 8 --fut=10000 --skp=0 --bal=1 --suboptimality=1.8 --usepp=0 --mlapp=1 --initR=1 --logAll=1 --option 0 --switch 0 --adv_est true --replan_all false --debug false --overhead 0 --switch_simp_graph 1 --switched_trail_threshold 50 --traj_replan_option 2 --heap_threshold 10000  > waste/debug24S.log



/local-scratchf/jiaqit/exp/CoMAWR/cmake-build-debug/CoMAWR -m /local-scratchb/jiaqit/exp/dd-mapd-lns/data/S24-2/3.map -a /local-scratchb/jiaqit/exp/dd-mapd-lns/data/S24-2/3.scen -k 8 --fut=10000 --skp=0 --bal=1 --suboptimality=1.8 --usepp=0 --mlapp=1 --initR=1 --logAll=1 --option 0 --switch 0 --adv_est true --replan_all false --debug true --overhead 0 --switch_simp_graph 1 --switched_trail_threshold 50 --traj_replan_option 2 --heap_threshold 10000  > waste/debug24S.log




/local-scratchf/jiaqit/exp/CoMAWR/cmake-build-debug/CoMAWR -m /local-scratchb/jiaqit/exp/dd-mapd-lns/data/warehouse_map/medium_20_shelf_fromCenter/map_12.map -a /local-scratchb/jiaqit/exp/dd-mapd-lns/data/warehouse_map/medium_20_shelf_fromCenter/scene_12.scen -k 100 --fut=10000 --skp=0 --bal=1 --suboptimality=1.8 --usepp=0 --mlapp=1 --initR=1 --logAll=1 --option 0 --switch 0 --adv_est true --replan_all false  --debug false --overhead 1 --switch_simp_graph 1 --switched_trail_threshold 5 --traj_replan_option 0 --heap_threshold 5




/local-scratchb/jiaqit/exp/DDMAPD/cmake-build-debug/final_ddmapd -m /local-scratchb/jiaqit/exp/dd-mapd-lns/data/warehouse_map/medium_20_shelf_fromCenter/map_12.map -a /local-scratchb/jiaqit/exp/dd-mapd-lns/data/warehouse_map/medium_20_shelf_fromCenter/scene_12.scen -k 100 --fut=10000 --skp=0 --bal=1 --suboptimality=1.8 --usepp=0 --mlapp=1 --initR=1 --logAll=1 --option 0 --switch 0 --adv_est true --replan_all false  --debug false --overhead 1 --switch_simp_graph 1 --switched_trail_threshold 5 --traj_replan_option 0 --heap_threshold 5


/local-scratchb/jiaqit/exp/DDMAPD/cmake-build-debug/final_ddmapd -m /local-scratchb/jiaqit/exp/dd-mapd-lns/data/S48-2/12.map -a /local-scratchb/jiaqit/exp/dd-mapd-lns/data/S48-2/12.scen -k 100 --fut=10000 --skp=0 --bal=1 --suboptimality=1.8 --usepp=0 --mlapp=1 --initR=1 --logAll=1 --option 0 --switch 0 --adv_est true --replan_all false  --debug false --overhead 1 --switch_simp_graph 1 --switched_trail_threshold 5 --traj_replan_option 0 --heap_threshold 5 &> waste/S48.log




/local-scratchf/jiaqit/exp/CoMAWR/cmake-build-debug/CoMAWR -m /local-scratchb/jiaqit/exp/dd-mapd-lns/data/S24-2/3.map -a /local-scratchb/jiaqit/exp/dd-mapd-lns/data/S24-2/3.scen -k 8 --fut=10000 --skp=0 --bal=1 --suboptimality=1.8 --usepp=0 --mlapp=1 --initR=1 --logAll=1 --option 0 --switch 0 --adv_est true --replan_all false --debug true --overhead 0 --switch_simp_graph 1 --switched_trail_threshold 50 --traj_replan_option 2 --heap_threshold 10000  > waste/debug24S.log

waste/debug24S.log


/local-scratchf/jiaqit/exp/CoMAWR/cmake-build-debug/CoMAWR -m /local-scratchb/jiaqit/exp/dd-mapd-lns/data/S24-2/3.map -a /local-scratchb/jiaqit/exp/dd-mapd-lns/data/S24-2/3.scen -k 8 --fut=10000 --skp=0 --bal=1 --suboptimality=1.8 --usepp=0 --mlapp=1 --initR=1 --logAll=1 --option 0 --switch 4 --adv_est true --replan_all false --debug true --overhead 0 --switch_simp_graph 1 --switched_trail_threshold 50 --traj_replan_option 2 --heap_threshold 10000 > waste/debug24S_switch.log


<!-- -m /local-scratchb/jiaqit/exp/dd-mapd-lns/data/S24-2/3.map -a /local-scratchb/jiaqit/exp/dd-mapd-lns/data/S24-2/3.scen -k 8 --fut=10000 --skp=0 --bal=1 --suboptimality=1.8 --usepp=0 --mlapp=1 --initR=1 --logAll=1 --option 0 --switch 4 --adv_est true --replan_all false --debug true --overhead 0 --switch_simp_graph 1 --switched_trail_threshold 50 --traj_replan_option 2 --heap_threshold 10000 -->



/local-scratchf/jiaqit/exp/CoMAWR/cmake-build-debug/CoMAWR -m /local-scratchb/jiaqit/exp/dd-mapd-lns/data/S24-2/3.map -a /local-scratchb/jiaqit/exp/dd-mapd-lns/data/S24-2/3.scen -k 8 --fut=10000 --skp=0 --bal=1 --suboptimality=1.8 --usepp=0 --mlapp=1 --initR=1 --logAll=1 --option 0 --switch 4 --adv_est true --replan_all false --debug true --overhead 0 --switch_simp_graph 1 --switched_trail_threshold 50 --traj_replan_option 2 --heap_threshold 10000  > waste/debug24S.log


makespan: 253 sum_of_cost: 1582 pickup_count: 0 succ_rate : 0.293103 switch_succ_count : 34 switch_count : 116 traj_sum : 1023 travel_dis : 559 runtime : 2.10595 agent_path_finding_time : 4.67144e-310 init_sol_time : 4.67144e-310 init_time : 0.681164


/local-scratchf/jiaqit/exp/CoMAWR/cmake-build-debug/CoMAWR -m /local-scratchb/jiaqit/exp/dd-mapd-lns/data/S24-2/3.map -a /local-scratchb/jiaqit/exp/dd-mapd-lns/data/S24-2/3.scen -k 8 --fut=10000 --skp=0 --bal=1 --suboptimality=1.8 --usepp=0 --mlapp=1 --initR=1 --logAll=1 --option 0 --switch 4 --adv_est true --replan_all false --debug true --overhead 0 --switch_simp_graph 1 --switched_trail_threshold 50 --traj_replan_option 2 --heap_threshold 10000  > waste/debug24S_new.log



/local-scratchf/jiaqit/exp/CoMAWR/CoMAWR -m /local-scratchb/jiaqit/exp/dd-mapd-lns/data/S24-2/3.map -a /local-scratchb/jiaqit/exp/dd-mapd-lns/data/S24-2/3.scen -k 8 --fut=10000 --skp=0 --bal=1 --suboptimality=1.8 --usepp=0 --mlapp=1 --initR=1 --logAll=1 --option 0 --switch 4 --adv_est true --replan_all false --debug true --overhead 0 --switch_simp_graph 1 --switched_trail_threshold 50 --traj_replan_option 2 --heap_threshold 10000  > waste/debug24S_new.log

/local-scratchf/jiaqit/exp/CoMAWR/CoMAWR -m /local-scratchb/jiaqit/exp/dd-mapd-lns/data/S24-2/24.map -a /local-scratchb/jiaqit/exp/dd-mapd-lns/data/S24-2/24.scen -k 8 --fut=10000 --skp=0 --bal=1 --suboptimality=1.8 --usepp=0 --mlapp=1 --initR=1 --logAll=1 --option 0 --switch 4 --adv_est true --replan_all false --debug true --overhead 1 --switch_simp_graph 1 --switched_trail_threshold 50 --traj_replan_option 2 --heap_threshold 10000  > waste/debug24S_new.log


/local-scratchf/jiaqit/exp/CoMAWR/CoMAWR -m /local-scratchb/jiaqit/exp/dd-mapd-lns/data/S24-2/24.map -a /local-scratchb/jiaqit/exp/dd-mapd-lns/data/S24-2/24.scen -k 8 --fut=10000 --skp=0 --bal=1 --suboptimality=1.8 --usepp=0 --mlapp=1 --initR=1 --logAll=1 --option 0 --switch 0 --adv_est true --replan_all false --debug true --overhead 1 --switch_simp_graph 1 --switched_trail_threshold 50 --traj_replan_option 2 --heap_threshold 10000  > waste/debug24S_new.log


/local-scratchf/jiaqit/exp/CoMAWR/CoMAWR -m /local-scratchb/jiaqit/exp/dd-mapd-lns/data/S24-2/24.map -a /local-scratchb/jiaqit/exp/dd-mapd-lns/data/S24-2/24.scen -k 8 --fut=10000 --skp=0 --bal=1 --suboptimality=1.8 --usepp=0 --mlapp=1 --initR=1 --logAll=1 --option 0 --switch 0 --adv_est true --replan_all false --debug true --overhead 1 --switch_simp_graph 1 --switched_trail_threshold 50 --traj_replan_option 2 --heap_threshold 10000  > waste/debug24S_new.log



/local-scratchf/jiaqit/exp/CoMAWR/CoMAWR -m /local-scratchb/jiaqit/exp/dd-mapd-lns/data/S24-2/24.map -a /local-scratchb/jiaqit/exp/dd-mapd-lns/data/S24-2/24.scen -k 8 --fut=10000 --skp=0 --bal=1 --suboptimality=1.8 --usepp=0 --mlapp=1 --initR=1 --logAll=1 --option 0 --switch 0 --adv_est true --replan_all false --debug false --overhead 0 --switch_simp_graph 1 --switched_trail_threshold 50 --traj_replan_option 2 --heap_threshold 10000  > waste/debug24S_new.log



python /local-scratchb/jiaqit/exp/dd-mapd-lns/debug/result_check.py --option 3 --overhead 1 --file_path waste/debug24S_new.log > waste/check.log


python /local-scratchb/jiaqit/exp/dd-mapd-lns/debug/result_check.py --option 3 --overhead 0 --file_path waste/debug24S_new.log


/local-scratchf/jiaqit/exp/CoMAWR/CoMAWR -m /local-scratchb/jiaqit/exp/dd-mapd-lns/data/S24-2/24.map -a /local-scratchb/jiaqit/exp/dd-mapd-lns/data/S24-2/24.scen -k 8 --fut=10000 --skp=0 --bal=1 --suboptimality=1.8 --usepp=0 --mlapp=1 --initR=1 --logAll=1 --option 0 --switch 0 --adv_est true --replan_all false --debug false --overhead 0 --switch_simp_graph 1 --switched_trail_threshold 50 --traj_replan_option 2 --heap_threshold 10000  > waste/debug24S_new.log



/local-scratchf/jiaqit/exp/CoMAWR/CoMAWR -m /local-scratchb/jiaqit/exp/dd-mapd-lns/data/S24-2/4.map -a /local-scratchb/jiaqit/exp/dd-mapd-lns/data/S24-2/4.scen -k 8 --fut=10000 --skp=0 --bal=1 --suboptimality=1.8 --usepp=0 --mlapp=1 --initR=1 --logAll=1 --option 0 --switch 0 --adv_est true --replan_all false --debug false --overhead 0 --switch_simp_graph 1 --switched_trail_threshold 5 --traj_replan_option 2 --heap_threshold 10000  > waste/debug24S_new.log  


python /local-scratchb/jiaqit/exp/dd-mapd-lns/debug/result_check.py --option 3 --overhead 0 --file_path waste/debug24S_new.log


/local-scratchf/jiaqit/exp/CoMAWR/CoMAWR -m /local-scratchb/jiaqit/exp/dd-mapd-lns/data/S24-2/6.map -a /local-scratchb/jiaqit/exp/dd-mapd-lns/data/S24-2/6.scen -k 8 --fut=10000 --skp=0 --bal=1 --suboptimality=1.8 --usepp=0 --mlapp=1 --initR=1 --logAll=1 --option 0 --switch 0 --adv_est true --replan_all false --debug true --overhead 1 --switch_simp_graph 1 --switched_trail_threshold 5 --traj_replan_option 2 --heap_threshold 5 > waste/debug24S_new.log  





/local-scratchf/jiaqit/exp/CoMAWR/CoMAWR -m /local-scratchb/jiaqit/exp/dd-mapd-lns/data/S24-2/24.map -a /local-scratchb/jiaqit/exp/dd-mapd-lns/data/S24-2/24.scen -k 8 --fut=10000 --skp=0 --bal=1 --suboptimality=1.8 --usepp=0 --mlapp=1 --initR=1 --logAll=1 --option 0 --switch 4 --adv_est true --replan_all false --debug false --overhead 1 --switch_simp_graph 1 --switched_trail_threshold 50 --traj_replan_option 0 --heap_threshold 10000  > waste/debug24S_new.log


/local-scratchf/jiaqit/exp/CoMAWR/CoMAWR -m /local-scratchb/jiaqit/exp/dd-mapd-lns/data/S24-2/23.map -a /local-scratchb/jiaqit/exp/dd-mapd-lns/data/S24-2/23.scen -k 20 --fut=10000 --skp=0 --bal=1 --suboptimality=1.8 --usepp=0 --mlapp=1 --initR=1 --logAll=1 --option 0 --switch 0 --adv_est true --replan_all false --debug false --overhead 1 --switch_simp_graph 1 --switched_trail_threshold 5 --traj_replan_option 2 --heap_threshold 5 > waste/debug24S_new.log




/local-scratchf/jiaqit/exp/CoMAWR/CoMAWR -m /local-scratchb/jiaqit/exp/dd-mapd-lns/data/S24-2/17.map -a /local-scratchb/jiaqit/exp/dd-mapd-lns/data/S24-2/17.scen -k 20 --fut=10000 --skp=0 --bal=1 --suboptimality=1.8 --usepp=0 --mlapp=1 --initR=1 --logAll=1 --option 0 --switch 0 --adv_est true --replan_all false --debug false --overhead 0 --switch_simp_graph 1 --switched_trail_threshold 5 --traj_replan_option 2 --heap_threshold 5  > waste/debug24S_new.log

python /local-scratchb/jiaqit/exp/dd-mapd-lns/debug/result_check.py --option 3 --overhead 0 --file_path waste/debug24S_new.log

/local-scratchh/jiaqit/output/ddmapd/CoMAWR/replan_debug/S24-2_agent20_option0_switch0_trajReplan2_overhead0_trail_threshold5_heap_threshold5/log_map_id11_mlapp1_initR1_logAll1_trajReplan2.log


/local-scratchf/jiaqit/exp/CoMAWR/CoMAWR -m /local-scratchb/jiaqit/exp/dd-mapd-lns/data/S24-2/11.map -a /local-scratchb/jiaqit/exp/dd-mapd-lns/data/S24-2/11.scen -k 20 --fut=10000 --skp=0 --bal=1 --suboptimality=1.8 --usepp=0 --mlapp=1 --initR=1 --logAll=1 --option 0 --switch 0 --adv_est true --replan_all false --debug true --overhead 0 --switch_simp_graph 1 --switched_trail_threshold 5 --traj_replan_option 2 --heap_threshold 5  > waste/debug24S_new.log



 python /local-scratchb/jiaqit/exp/dd-mapd-lns/debug/result_check.py --option 3 --overhead 1 --file_path  waste/debug24S_new.log


  /local-scratchf/jiaqit/exp/CoMAWR/CoMAWR -m /local-scratchb/jiaqit/exp/dd-mapd-lns/data/S24-2/23.map -a /local-scratchb/jiaqit/exp/dd-mapd-lns/data/S24-2/23.scen -k 8 --fut=10000 --skp=0 --bal=1 --suboptimality=1.8 --usepp=0 --mlapp=1 --initR=1 --logAll=1 --option 0 --switch 0 --adv_est true --replan_all false --debug true --overhead 1 --switch_simp_graph 1 --switched_trail_threshold 5 --traj_replan_option 2 --heap_threshold 5  > waste/debug24S_new.log


    /local-scratchf/jiaqit/exp/CoMAWR/CoMAWR -m /local-scratchb/jiaqit/exp/dd-mapd-lns/data/S24-2/11.map -a /local-scratchb/jiaqit/exp/dd-mapd-lns/data/S24-2/11.scen -k 8 --fut=10000 --skp=0 --bal=1 --suboptimality=1.8 --usepp=0 --mlapp=1 --initR=1 --logAll=1 --option 0 --switch 0 --adv_est true --replan_all false --debug true --overhead 0 --switch_simp_graph 1 --switched_trail_threshold 5 --traj_replan_option 2 --heap_threshold 5  > waste/debug24S_new.log



/local-scratchf/jiaqit/exp/CoMAWR/CoMAWR -m /local-scratchb/jiaqit/exp/dd-mapd-lns/data/S24-2/11.map -a /local-scratchb/jiaqit/exp/dd-mapd-lns/data/S24-2/11.scen -k 8 --fut=10000 --skp=0 --bal=1 --suboptimality=1.8 --usepp=0 --mlapp=1 --initR=1 --logAll=1 --option 0 --switch 0 --adv_est true --replan_all false --debug false --overhead 0 --switch_simp_graph 1 --switched_trail_threshold 5 --traj_replan_option 2 --heap_threshold 5  > waste/debug24S_new.log



        python /local-scratchb/jiaqit/exp/dd-mapd-lns/debug/result_check.py --option 3 --overhead 0 --file_path  waste/debug24S_new.log




/home/jiaqit/exp/ddmapd-adv/CoMAWR -m /home/jiaqit/exp/data/S24-2/11.map -a /home/jiaqit/exp/data/S24-2/11.scen -k 8 --fut=10000 --skp=0 --bal=1 --suboptimality=1.8 --usepp=0 --mlapp=1 --initR=1 --logAll=1 --option 0 --switch 0 --adv_est true --replan_all false --debug false --overhead 0 --switch_simp_graph 1 --switched_trail_threshold 5 --traj_replan_option 0 --heap_threshold 5  > waste/debug24S_new.log



 python /home/jiaqit/exp/dd-mapd-lns/debug/result_check.py --option 3 --overhead 0 --file_path  waste/debug24S_new.log



 /home/jiaqit/exp/ddmapd-adv/CoMAWR -m /home/jiaqit/exp/data/S24-2/11.map -a /home/jiaqit/exp/data/S24-2/11.scen -k 8 --fut=10000 --skp=0 --bal=1 --suboptimality=1.8 --usepp=0 --mlapp=1 --initR=1 --logAll=1 --option 0 --switch 0 --adv_est true --replan_all false --debug true --overhead 0 --switch_simp_graph 1 --switched_trail_threshold 5 --traj_replan_option 0 --heap_threshold 5  > waste/debug24S_new.log


 /home/jiaqit/exp/ddmapd-adv/CoMAWR -m /home/jiaqit/exp/data/S24-2/11.map -a /home/jiaqit/exp/data/S24-2/11.scen -k 8 --fut=10000 --skp=0 --bal=1 --suboptimality=1.8 --usepp=0 --mlapp=1 --initR=1 --logAll=1 --option 1 --switch 0 --adv_est true --replan_all false --debug true --overhead 0 --switch_simp_graph 1 --switched_trail_threshold 5 --traj_replan_option 0 --heap_threshold 5  > waste/debug24S_new.log


  gdb --args /home/jiaqit/exp/ddmapd-adv/CoMAWR -m /home/jiaqit/exp/data/S24-2/11.map -a /home/jiaqit/exp/data/S24-2/11.scen -k 8 --fut=10000 --skp=0 --bal=1 --suboptimality=1.8 --usepp=0 --mlapp=1 --initR=1 --logAll=1 --option 1 --switch 0 --adv_est true --replan_all false --debug true --overhead 0 --switch_simp_graph 1 --switched_trail_threshold 5 --traj_replan_option 0 --heap_threshold 5 





 /home/jiaqit/exp/ddmapd-adv/CoMAWR -m /home/jiaqit/exp/data/S24-2/11.map -a /home/jiaqit/exp/data/S24-2/11.scen -k 8 --fut=10000 --skp=0 --bal=1 --suboptimality=1.8 --usepp=0 --mlapp=1 --initR=1 --logAll=1 --option 1 --switch 0 --adv_est true --replan_all false --debug false --overhead 0 --switch_simp_graph 1 --switched_trail_threshold 5 --traj_replan_option 0 --heap_threshold 5  > waste/debug24S_new.log


 /home/jiaqit/exp/ddmapd-adv/CoMAWR -m /home/jiaqit/exp/data/S24-2/11.map -a /home/jiaqit/exp/data/S24-2/11.scen -k 8 --fut=10000 --skp=0 --bal=1 --suboptimality=1.8 --usepp=0 --mlapp=1 --initR=1 --logAll=1 --option 1 --switch 0 --adv_est true --replan_all false --debug false --overhead 0 --switch_simp_graph 1 --switched_trail_threshold 5 --traj_replan_option 0 --heap_threshold 5  > waste/debug24S_new.log

 /home/jiaqit/exp/ddmapd-adv/CoMAWR -m /home/jiaqit/exp/data/S24-2/11.map -a /home/jiaqit/exp/data/S24-2/11.scen -k 8 --fut=10000 --skp=0 --bal=1 --suboptimality=1.8 --usepp=0 --mlapp=1 --initR=1 --logAll=1 --option 1 --switch 0 --adv_est true --replan_all false --debug false --overhead 0 --switch_simp_graph 1 --switched_trail_threshold 5 --traj_replan_option 0 --heap_threshold 5 --singleReplan_option 0 > waste/debug24S_singleReplan_option0.log

  /home/jiaqit/exp/ddmapd-adv/CoMAWR -m /home/jiaqit/exp/data/S24-2/11.map -a /home/jiaqit/exp/data/S24-2/11.scen -k 8 --fut=10000 --skp=0 --bal=1 --suboptimality=1.8 --usepp=0 --mlapp=1 --initR=1 --logAll=1 --option 1 --switch 0 --adv_est true --replan_all false --debug false --overhead 0 --switch_simp_graph 1 --switched_trail_threshold 5 --traj_replan_option 0 --heap_threshold 5 --singleReplan_option 1 > waste/debug24S_singleReplan_option1.log

   /home/jiaqit/exp/ddmapd-adv/CoMAWR -m /home/jiaqit/exp/data/S24-2/11.map -a /home/jiaqit/exp/data/S24-2/11.scen -k 8 --fut=10000 --skp=0 --bal=1 --suboptimality=1.8 --usepp=0 --mlapp=1 --initR=1 --logAll=1 --option 1 --switch 0 --adv_est true --replan_all false --debug false --overhead 0 --switch_simp_graph 1 --switched_trail_threshold 5 --traj_replan_option 0 --heap_threshold 5 --singleReplan_option 2 > waste/debug24S_singleReplan_option2.log



 python /home/jiaqit/exp/dd-mapd-lns/debug/result_check.py --option 3 --overhead 0 --file_path  waste/debug24S_new.log

 waste/debug24S_new.log



 /home/jiaqit/exp/ddmapd-adv/CoMAWR -m /home/jiaqit/exp/data/S24-2/11.map -a /home/jiaqit/exp/data/S24-2/11.scen -k 20 --fut=10000 --skp=0 --bal=1 --suboptimality=1.6 --usepp=0 --mlapp=1 --initR=1 --logAll=1 --option 0 --switch 0 --adv_est true --replan_all false  --debug true --overhead 0 --switch_simp_graph 1 --switched_trail_threshold 5 --traj_replan_option 0 --heap_threshold 5 --heu_option 0 --singleReplan_option 2 > waste/debug24S_new.log


 /home/jiaqit/exp/output/ablation/singleAgentReplan/S24-2_agent20_option0_heu_option0_switch0_trajReplan0_overhead0_trail_threshold5_heap_threshold5_singleReplan_option2/log_map_id11_mlapp1_initR1_logAll1_trajReplan0_heu_option0.log


 /home/jiaqit/exp/ddmapd-adv/CoMAWR -m /home/jiaqit/exp/data/S24-2/21.map -a /home/jiaqit/exp/data/S24-2/21.scen -k 8 --fut=10000 --skp=0 --bal=1 --suboptimality=1.6 --usepp=0 --mlapp=1 --initR=1 --logAll=1 --option 0 --switch 0 --adv_est true --replan_all false --debug false --overhead 0 --switch_simp_graph 1 --switched_trail_threshold 5 --traj_replan_option 2 --heap_threshold 5 --heu_option 0 --singleReplan_option 0 &> /home/jiaqit/exp/output/ablation/singleAgentReplan/S24-2_agent8_option0_heu_option0_switch0_trajReplan2_overhead0_trail_threshold5_heap_threshold5_singleReplan_option0/log_map_id21_mlapp1_initR1_logAll1_trajReplan2_heu_option0.log



  /home/jiaqit/exp/ddmapd-adv/CoMAWR -m /home/jiaqit/exp/data/S24-2/21.map -a /home/jiaqit/exp/data/S24-2/21.scen -k 8 --fut=10000 --skp=0 --bal=1 --suboptimality=1.6 --usepp=0 --mlapp=1 --initR=1 --logAll=1 --option 0 --switch 0 --adv_est true --replan_all false --debug false --overhead 0 --switch_simp_graph 1 --switched_trail_threshold 5 --traj_replan_option 2 --heap_threshold 5 --heu_option 0 --singleReplan_option 0 &> waste/debug24S_new.log


 python /home/jiaqit/exp/dd-mapd-lns/debug/result_check.py --option 3 --overhead 0 --file_path   waste/debug24S_new.log



/home/jiaqit/exp/ddmapd-adv/CoMAWR -m /home/jiaqit/exp/data/S24-2/4.map -a /home/jiaqit/exp/data/S24-2/4.scen -k 8 --fut=10000 --skp=0 --bal=1 --suboptimality=1.6 --usepp=0 --mlapp=1 --initR=1 --logAll=1 --option 0 --switch 4 --adv_est true --replan_all false --debug false --overhead 1 --switch_simp_graph 1 --switched_trail_threshold 5 --traj_replan_option 2 --heap_threshold 5 --heu_option 2 --singleReplan_option 0  >   waste/debug24S_new.log



/home/jiaqit/exp/CoMAWR/CoMAWR -m /home/jiaqit/exp/data/S24-2/4.map -a /home/jiaqit/exp/data/S24-2/4.scen -k 8 --fut=10000 --skp=0 --bal=1 --suboptimality=1.6 --usepp=0 --mlapp=1 --initR=1 --logAll=1 --option 0 --switch 4 --adv_est true --replan_all false --debug false --overhead 1 --switch_simp_graph 1 --switched_trail_threshold 5 --traj_replan_option 2 --heap_threshold 5 --heu_option 2  >   waste/debug24S_ori_version.log


tac waste/debug24S_new.log | head -n 1
makespan: 298 sum_of_cost: 1952 pickup_count: 0 succ_rate : 0.0151771 switch_succ_count : 18 switch_count : 1186 traj_sum : 1063 travel_dis : 889 runtime : 2.41808 agent_path_finding_time : 0 init_sol_time : 0 init_time : 0.18481

makespan: 281 sum_of_cost: 1963 pickup_count: 0 succ_rate : 0.0130776 switch_succ_count : 15 switch_count : 1147 traj_sum : 1059 travel_dis : 904 runtime : 2.55198 agent_path_finding_time : 0 init_sol_time : 0 init_time : 0.174852



File: /home/jiaqit/exp/output/ablation/framework_testout/S24-2_agent20_option0_heu_option0_switch4_trajReplan0_overhead0_trail_threshold5_heap_threshold5_singleReplan_option2/log_map_id21_mlapp1_initR1_logAll1_trajReplan0_heu_option0.log


/home/jiaqit/exp/ddmapd-adv/CoMAWR -m /home/jiaqit/exp/data/S24-2/4.map -a /home/jiaqit/exp/data/S24-2/4.scen -k 8 --fut=10000 --skp=0 --bal=1 --suboptimality=1.6 --usepp=0 --mlapp=1 --initR=1 --logAll=1 --option 0 --switch 4 --adv_est true --replan_all false --debug false --overhead 0 --switch_simp_graph 1 --switched_trail_threshold 5 --traj_replan_option 0 --heap_threshold 5 --heu_option 2 --singleReplan_option 2  >   waste/debug24S_new.log


 python /home/jiaqit/exp/dd-mapd-lns/debug/result_check.py --option 3 --overhead 0 --file_path   waste/debug24S_new.log


  /home/jiaqit/exp/ddmapd-adv/CoMAWR -m /home/jiaqit/exp/data/S24-2/19.map -a /home/jiaqit/exp/data/S24-2/19.scen -k 20 --fut=10000 --skp=0 --bal=1 --suboptimality=1.6 --usepp=0 --mlapp=1 --initR=1 --logAll=1 --option 0 --switch 0 --adv_est true --replan_all false --debug false --overhead 0 --switch_simp_graph 1 --switched_trail_threshold 5 --traj_replan_option 2 --heap_threshold 5 --heu_option 2 --singleReplan_option 1



  /home/jiaqit/exp/ddmapd-adv/CoMAWR -m /home/jiaqit/exp/data/S24-2/19.map -a /home/jiaqit/exp/data/S24-2/19.scen -k 20 --fut=10000 --skp=0 --bal=1 --suboptimality=1.6 --usepp=0 --mlapp=1 --initR=1 --logAll=1 --option 0 --switch 0 --adv_est true --replan_all false --debug true --overhead 0 --switch_simp_graph 1 --switched_trail_threshold 5 --traj_replan_option 2 --heap_threshold 5 --heu_option 2 --singleReplan_option 1  >   waste/debug24S_new.log



    /home/jiaqit/exp/ddmapd-adv/CoMAWR -m /home/jiaqit/exp/data/S24-2/19.map -a /home/jiaqit/exp/data/S24-2/19.scen -k 20 --fut=10000 --skp=0 --bal=1 --suboptimality=1.6 --usepp=0 --mlapp=1 --initR=1 --logAll=1 --option 0 --switch 0 --adv_est true --replan_all false --debug false --overhead 0 --switch_simp_graph 1 --switched_trail_threshold 5 --traj_replan_option 2 --heap_threshold 5 --heu_option 2 --singleReplan_option 1 




/home/jiaqit/exp/ddmapd-adv/CoMAWR -m /home/jiaqit/exp/data/S24-2/18.map -a /home/jiaqit/exp/data/S24-2/18.scen -k 8 --fut=10000 --skp=0 --bal=1 --suboptimality=1.6 --usepp=0 --mlapp=1 --initR=1 --logAll=1 --option 0 --switch 0 --adv_est true --replan_all false --debug false --overhead 0 --switch_simp_graph 1 --switched_trail_threshold 5 --traj_replan_option 2 --heap_threshold 5 --heu_option 2 --singleReplan_option 0 &> /home/jiaqit/exp/output/ablation/singeAgentReplan/S24-2_agent8_option0_heu_option2_switch0_trajReplan2_overhead0_trail_threshold5_heap_threshold5_singleReplan_option0/log_map_id18_mlapp1_initR1_logAll1_trajReplan2_heu_option2.log


/home/jiaqit/exp/ddmapd-adv/CoMAWR -m /home/jiaqit/exp/data/S24-2/18.map -a /home/jiaqit/exp/data/S24-2/18.scen -k 8 --fut=10000 --skp=0 --bal=1 --suboptimality=1.6 --usepp=0 --mlapp=1 --initR=1 --logAll=1 --option 0 --switch 0 --adv_est true --replan_all false --debug true --overhead 0 --switch_simp_graph 1 --switched_trail_threshold 5 --traj_replan_option 2 --heap_threshold 5 --heu_option 2 --singleReplan_option 0  > waste/debug24S_new_temp.log



 python /home/jiaqit/exp/dd-mapd-lns/debug/result_check.py --option 3 --overhead 1 --file_path  waste/debug24S_new_temp.log



/home/jiaqit/exp/output/ablation/singeAgentReplan/S24-2_agent20_option0_heu_option2_switch4_trajReplan2_overhead1_trail_threshold5_heap_threshold5_singleReplan_option0/log_map_id21_mlapp1_initR1_logAll1_trajReplan2_heu_option2.log


/home/jiaqit/exp/ddmapd-adv/CoMAWR -m /home/jiaqit/exp/data/S24-2/21.map -a /home/jiaqit/exp/data/S24-2/21.scen -k 20 --fut=10000 --skp=0 --bal=1 --suboptimality=1.6 --usepp=0 --mlapp=1 --initR=1 --logAll=1 --option 0 --switch 4 --adv_est true --replan_all false  --debug true --overhead 1 --switch_simp_graph 1 --switched_trail_threshold 5 --traj_replan_option 2 --heap_threshold 5 --heu_option 2 --singleReplan_option 0 > waste/debug24S_new_temp.log


/home/jiaqit/exp/output/ablation/singeAgentReplan/S24-2_agent20_option0_heu_option2_switch4_trajReplan2_overhead1_trail_threshold5_heap_threshold5_singleReplan_option0/log_map_id21_mlapp1_initR1_logAll1_trajReplan2_heu_option2.log


/home/jiaqit/exp/ddmapd-adv/CoMAWR -m /home/jiaqit/exp/data/S24-2/21.map -a /home/jiaqit/exp/data/S24-2/21.scen -k 20 --fut=10000 --skp=0 --bal=1 --suboptimality=1.6 --usepp=0 --mlapp=1 --initR=1 --logAll=1 --option 0 --switch 4 --adv_est true --replan_all false  --debug false --overhead 1 --switch_simp_graph 1 --switched_trail_threshold 5 --traj_replan_option 2 --heap_threshold 5 --heu_option 2 --singleReplan_option 0 






/home/jiaqit/exp/output/ablation/singeAgentReplan/S24-2_agent20_option0_heu_option2_switch0_trajReplan2_overhead0_trail_threshold5_heap_threshold5_singleReplan_option0/log_map_id22_mlapp1_initR1_logAll1_trajReplan2_heu_option2.log

/home/jiaqit/exp/output/ablation/singeAgentReplan/S24-2_agent20_option0_heu_option2_switch0_trajReplan2_overhead0_trail_threshold5_heap_threshold5_singleReplan_option0/log_map_id22_mlapp1_initR1_logAll1_trajReplan2_heu_option2.log



/home/jiaqit/exp/ddmapd-adv/CoMAWR -m /home/jiaqit/exp/data/S24-2/22.map -a /home/jiaqit/exp/data/S24-2/22.scen -k 20 --fut=10000 --skp=0 --bal=1 --suboptimality=1.6 --usepp=0 --mlapp=1 --initR=1 --logAll=1 --option 0 --switch 0 --adv_est true --replan_all false  --debug true --overhead 0 --switch_simp_graph 1 --switched_trail_threshold 5 --traj_replan_option 2 --heap_threshold 5 --heu_option 2 --singleReplan_option 0 > waste/debug24S_new.log

/home/jiaqit/exp/ddmapd-adv/CoMAWR -m /home/jiaqit/exp/data/S24-2/22.map -a /home/jiaqit/exp/data/S24-2/22.scen -k 20 --fut=10000 --skp=0 --bal=1 --suboptimality=1.6 --usepp=0 --mlapp=1 --initR=1 --logAll=1 --option 0 --switch 0 --adv_est true --replan_all false  --debug false --overhead 0 --switch_simp_graph 1 --switched_trail_threshold 5 --traj_replan_option 2 --heap_threshold 5 --heu_option 2 --singleReplan_option 0 > waste/debug24S_new_temp.log

 python /home/jiaqit/exp/dd-mapd-lns/debug/result_check.py --option 3 --overhead 0 --file_path  waste/debug24S_new_temp.log



 /home/jiaqit/exp/ddmapd-adv/CoMAWR -m /home/jiaqit/exp/data/S24-2/25.map -a /home/jiaqit/exp/data/S24-2/25.scen -k 20 --fut=10000 --skp=0 --bal=1 --suboptimality=1.6 --usepp=0 --mlapp=1 --initR=1 --logAll=1 --option 0 --switch 0 --adv_est true --replan_all false  --debug false --overhead 1 --switch_simp_graph 1 --switched_trail_threshold 5 --traj_replan_option 0 --heap_threshold 5 --heu_option 2 --singleReplan_option 2 &> /home/jiaqit/exp/output/ablation/singeAgentReplan/S24-2_agent20_option0_heu_option2_switch0_trajReplan0_overhead1_trail_threshold5_heap_threshold5_singleReplan_option2/log_map_id25_mlapp1_initR1_logAll1_trajReplan0_heu_option2.log



 /home/jiaqit/exp/ddmapd-adv/CoMAWR -m /home/jiaqit/exp/data/S24-2/25.map -a /home/jiaqit/exp/data/S24-2/25.scen -k 20 --fut=10000 --skp=0 --bal=1 --suboptimality=1.6 --usepp=0 --mlapp=1 --initR=1 --logAll=1 --option 0 --switch 0 --adv_est true --replan_all false  --debug false --overhead 1 --switch_simp_graph 1 --switched_trail_threshold 5 --traj_replan_option 0 --heap_threshold 5 --heu_option 2 --singleReplan_option 2 &> /home/jiaqit/exp/output/ablation/singeAgentReplan/S24-2_agent20_option0_heu_option2_switch0_trajReplan0_overhead1_trail_threshold5_heap_threshold5_singleReplan_option2/log_map_id25_mlapp1_initR1_logAll1_trajReplan0_heu_option2.log



  /home/jiaqit/exp/ddmapd-adv/CoMAWR -m /home/jiaqit/exp/data/S24-2/25.map -a /home/jiaqit/exp/data/S24-2/25.scen -k 20 --fut=10000 --skp=0 --bal=1 --suboptimality=1.6 --usepp=0 --mlapp=1 --initR=1 --logAll=1 --option 0 --switch 0 --adv_est true --replan_all false  --debug false --overhead 1 --switch_simp_graph 1 --switched_trail_threshold 5 --traj_replan_option 0 --heap_threshold 5 --heu_option 2 --singleReplan_option 2 >  waste/debug24S_new_temp.log




  /home/jiaqit/exp/ddmapd-adv/CoMAWR -m /home/jiaqit/exp/data/S24-2/25.map -a /home/jiaqit/exp/data/S24-2/25.scen -k 20 --fut=10000 --skp=0 --bal=1 --suboptimality=1.6 --usepp=0 --mlapp=1 --initR=1 --logAll=1 --option 0 --switch 0 --adv_est true --replan_all false  --debug true --overhead 1 --switch_simp_graph 1 --switched_trail_threshold 5 --traj_replan_option 0 --heap_threshold 5 --heu_option 2 --singleReplan_option 2 >  waste/debug24S_new.log




 python /home/jiaqit/exp/dd-mapd-lns/debug/result_check.py --option 3 --overhead 1 --file_path  waste/debug24S_new_temp.log



/home/jiaqit/exp/ddmapd-adv/CoMAWR -m /home/jiaqit/exp/data/S24-2/25.map -a /home/jiaqit/exp/data/S24-2/25.scen -k 20 --fut=10000 --skp=0 --bal=1 --suboptimality=1.6 --usepp=0 --mlapp=1 --initR=1 --logAll=1 --option 0 --switch 0 --adv_est true --replan_all false  --debug false --overhead 1 --switched_trail_threshold 5 --traj_replan_option 2 --heap_threshold 5 --heu_option 2 --singleReplan_option 0 --framework_option 0 >  waste/debug24S_framework0.log


/home/jiaqit/exp/ddmapd-adv/CoMAWR -m /home/jiaqit/exp/data/S24-2/25.map -a /home/jiaqit/exp/data/S24-2/25.scen -k 20 --fut=10000 --skp=0 --bal=1 --suboptimality=1.6 --usepp=0 --mlapp=1 --initR=1 --logAll=1 --option 0 --switch 0 --adv_est true --replan_all false  --debug false --overhead 1 --switched_trail_threshold 5 --traj_replan_option 2 --heap_threshold 5 --heu_option 2 --singleReplan_option 0 --framework_option 1 >  waste/debug24S_framework1.log


/home/jiaqit/exp/ddmapd-adv/CoMAWR -m /home/jiaqit/exp/data/S24-2/25.map -a /home/jiaqit/exp/data/S24-2/25.scen -k 20 --fut=10000 --skp=0 --bal=1 --suboptimality=1.6 --usepp=0 --mlapp=1 --initR=1 --logAll=1 --option 0 --switch 0 --adv_est true --replan_all false  --debug false --overhead 1 --traj_replan_option 2 --heap_threshold 100000 --heu_option 2 --singleReplan_option 0 --framework_option 0 --sipp_option 1 >  waste/debug24S_framework0_sipp1.log



/home/jiaqit/exp/ddmapd-adv/CoMAWR --suboptimality=1.2 --debug false -m /home/jiaqit/exp/data/S24-2/25.map -a /home/jiaqit/exp/data/S24-2/25.scen -k 24 --framework_option=1 --sipp_option=1 --option=0 --heu_option=2 --singleReplan_option=2 --switch_replan=1 --traj_replan_option=1 --overhead=1 --heap_threshold=5 >  waste/debug24S_new.log



/home/jiaqit/exp/output/ablation/setting_testout/S24-2_agent8_framework0_sipp0_option0_heu_option2_singleReplan_option0_switch0_trajReplan0_overhead0_heap_threshold5/log_map_id4.log




/home/jiaqit/exp/ddmapd-adv/CoMAWR  -m /home/jiaqit/exp/data/S24-2/4.map -a /home/jiaqit/exp/data/S24-2/4.scen -k 8 --suboptimality=1.2 --debug=false --framework_option=0 --sipp_option=0 --option=0 --heu_option=2 --singleReplan_option=0 --switch_option=0 --traj_replan_option=0 --overhead=0 --heap_threshold=5 >  waste/debug24S_new.log


/home/jiaqit/exp/ddmapd-adv/CoMAWR  -m /home/jiaqit/exp/data/S24-2/4.map -a /home/jiaqit/exp/data/S24-2/4.scen -k 8 --suboptimality=1.2 --debug=false --framework_option=0 --sipp_option=0 --option=0 --heu_option=2 --singleReplan_option=0 --switch_option=0 --traj_replan_option=0 --overhead=0 --heap_threshold=5 



File: /home/jiaqit/exp/output/ablation/setting_testout/S24-2_agent24_framework0_sipp0_option0_HEU0_SIPP0_singleReplan0_switch0_trajReplan0_overhead0_heapThreshold5/log_map_id22.log
Result:
ERROR Edge collision at timestep 50, between (10, 7) and (11, 7) involving agent 6 and agent 5.
ERROR Edge collision at timestep 84, between (5, 19) and (5, 18) involving agent 21 and agent 1.
ERROR Collision detected.


File: /home/jiaqit/exp/output/ablation/setting_testout/S24-2_agent24_framework0_sipp0_option0_HEU0_SIPP0_singleReplan0_switch0_trajReplan0_overhead0_heapThreshold5/log_map_id22.log
Result:
ERROR Edge collision at timestep 50, between (10, 7) and (11, 7) involving agent 6 and agent 5.
ERROR Edge collision at timestep 84, between (5, 19) and (5, 18) involving agent 21 and agent 1.
ERROR Collision detected.

/home/jiaqit/exp/ddmapd-adv/CoMAWR --suboptimality=1.6 --debug true -m /home/jiaqit/exp/data/S24-2/22.map -a /home/jiaqit/exp/data/S24-2/22.scen -k 24 --framework_option=0 --sipp_option=0 --option=0 --heu_option=0 --singleReplan_option=0 --switch_option=0 --traj_replan_option=0 --overhead=0 --heap_threshold=5  >  waste/debug24S_new.log


ERROR Edge collision at timestep 50, between (10, 7) and (11, 7) involving agent 6 and agent 5.




/home/jiaqit/exp/ddmapd-adv/CoMAWR --suboptimality=1.6 --debug false -m /home/jiaqit/exp/data/S24-2/22.map -a /home/jiaqit/exp/data/S24-2/22.scen -k 24 --framework_option=0 --sipp_option=0 --option=0 --heu_option=0 --singleReplan_option=0 --switch_option=0 --traj_replan_option=0 --overhead=0 --heap_threshold=5  >  waste/debug24S_new.log



 python /home/jiaqit/exp/dd-mapd-lns/debug/result_check.py --option 3 --overhead 0 --file_path waste/debug24S_new.log



/home/jiaqit/exp/output/ablation/setting_testout/S24-2_agent8_framework1_sipp0_option0_HEU0_SIPP0_singleReplan1_switch1_trajReplan0_overhead0_heapThreshold5/log_map_id8.log


gdb --args /home/jiaqit/exp/ddmapd-adv/CoMAWR --suboptimality=1.6 --debug false -m /home/jiaqit/exp/data/S24-2/8.map -a /home/jiaqit/exp/data/S24-2/8.scen -k 8 --framework_option=1 --sipp_option=0 --option=0 --heu_option=0 --singleReplan_option=1 --switch_option=1 --traj_replan_option=0 --overhead=0 --heap_threshold=5 



gdb --args 
/home/jiaqit/exp/ddmapd-adv/CoMAWR --suboptimality=1.6 --debug true -m /home/jiaqit/exp/data/S24-2/8.map -a /home/jiaqit/exp/data/S24-2/8.scen -k 8 --framework_option=1 --sipp_option=0 --option=0 --heu_option=0 --singleReplan_option=1 --switch_option=1 --traj_replan_option=0 --overhead=0 --heap_threshold=5 >  waste/debug24S_new.log



 python /home/jiaqit/exp/dd-mapd-lns/debug/result_check.py --option 3 --overhead 0 --file_path waste/debug24S_new.log

1488052 Error : dep from shelf 110 step 17 to shelf 38 step 13 is added before the planned step, this may cause sth wrong


/home/jiaqit/exp/output/ablation/setting_testout/S24-2_agent8_framework0_sipp0_option0_HEU2_SIPP0_singleReplan2_switch0_trajReplan0_overhead1_heapThreshold5/log_map_id20.log



/home/jiaqit/exp/ddmapd-adv/CoMAWR --suboptimality=1.6 --debug true -m /home/jiaqit/exp/data/S24-2/20.map -a /home/jiaqit/exp/data/S24-2/20.scen -k 8 --framework_option=0 --sipp_option=0 --option=0 --heu_option=2 --singleReplan_option=2 --switch_option=0 --traj_replan_option=0 --overhead=1 --heap_threshold=5 >  waste/debug24S_new.log



/usr/bin/bash: line 1: 3940663 Segmentation fault      (core dumped) /home/jiaqit/exp/ddmapd-adv/CoMAWR --suboptimality=1.6 --debug false -m /home/jiaqit/exp/data/S24-2/20.map -a /home/jiaqit/exp/data/S24-2/20.scen -k 8 --framework_option=0 --sipp_option=0 --option=0 --heu_option=2 --singleReplan_option=2 --switch_option=0 --traj_replan_option=0 --overhead=1 --heap_threshold=5 &> /home/jiaqit/exp/output/ablation/setting_testout/S24-2_agent8_framework0_sipp0_option0_HEU2_SIPP0_singleReplan2_switch0_trajReplan0_overhead1_heapThreshold5/log_map_id20.log
/usr/bin/bash: line 1: 3959531 Segmentation fault      (core dumped) /home/jiaqit/exp/ddmapd-adv/CoMAWR --suboptimality=1.6 --debug false -m /home/jiaqit/exp/data/S24-2/7.map -a /home/jiaqit/exp/data/S24-2/7.scen -k 8 --framework_option=0 --sipp_option=0 --option=0 --heu_option=2 --singleReplan_option=2 --switch_option=0 --traj_replan_option=1 --overhead=1 --heap_threshold=5 &> /home/jiaqit/exp/output/ablation/setting_testout/S24-2_agent8_framework0_sipp0_option0_HEU2_SIPP0_singleReplan2_switch0_trajReplan1_overhead1_heapThreshold5/log_map_id7.log
/usr/bin/bash: line 1: 3964418 Segmentation fault      (core dumped) /home/jiaqit/exp/ddmapd-adv/CoMAWR --suboptimality=1.6 --debug false -m /home/jiaqit/exp/data/S24-2/20.map -a /home/jiaqit/exp/data/S24-2/20.scen -k 8 --framework_option=1 --sipp_option=1 --option=0 --heu_option=0 --singleReplan_option=2 --switch_option=0 --traj_replan_option=1 --overhead=0 --heap_threshold=5 &> /home/jiaqit/exp/output/ablation/setting_testout/S24-2_agent8_framework1_sipp1_option0_HEU0_SIPP1_singleReplan2_switch0_trajReplan1_overhead0_heapThreshold5/log_map_id20.log
/usr/bin/bash: line 1: 4019380 Segmentation fault      (core dumped) /home/jiaqit/exp/ddmapd-adv/CoMAWR --suboptimality=1.6 --debug false -m /home/jiaqit/exp/data/S24-2/17.map -a /home/jiaqit/exp/data/S24-2/17.scen -k 24 --framework_option=0 --sipp_option=0 --option=0 --heu_option=0 --singleReplan_option=2 --switch_option=1 --traj_replan_option=1 --overhead=0 --heap_threshold=5 &> /home/jiaqit/exp/output/ablation/setting_testout/S24-2_agent24_framework0_sipp0_option0_HEU0_SIPP0_singleReplan2_switch1_trajReplan1_overhead0_heapThreshold5/log_map_id17.log


/home/jiaqit/exp/output/ablation/setting_testout/S24-2_agent24_framework0_sipp0_option0_HEU0_SIPP0_singleReplan2_switch1_trajReplan1_overhead0_heapThreshold5/log_map_id17.log


/home/jiaqit/exp/ddmapd-adv/CoMAWR --suboptimality=1.6 --debug true -m /home/jiaqit/exp/data/S24-2/20.map -a /home/jiaqit/exp/data/S24-2/20.scen -k 8 --framework_option=0 --sipp_option=0 --option=0 --heu_option=2 --singleReplan_option=2 --switch_option=0 --traj_replan_option=0 --overhead=1 --heap_threshold=5 >  waste/debug24S_new.log

/home/jiaqit/exp/ddmapd-adv/CoMAWR --suboptimality=1.6 --debug true -m /home/jiaqit/exp/data/S24-2/20.map -a /home/jiaqit/exp/data/S24-2/20.scen -k 8 --framework_option=0 --sipp_option=0 --option=0 --heu_option=2 --singleReplan_option=2 --switch_option=0 --traj_replan_option=0 --overhead=1 --heap_threshold=5 &>  waste/debug24S_new.log



 /home/jiaqit/exp/ddmapd-adv/CoMAWR --suboptimality=1.6 --debug false -m /home/jiaqit/exp/data/S24-2/20.map -a /home/jiaqit/exp/data/S24-2/20.scen -k 8 --framework_option=0 --sipp_option=0 --option=0 --heu_option=2 --singleReplan_option=2 --switch_option=0 --traj_replan_option=0 --overhead=1 --heap_threshold=5 >  waste/debug24S_new.log



  python /home/jiaqit/exp/dd-mapd-lns/debug/result_check.py --option 3 --overhead 0 --file_path /home/jiaqit/exp/output/medium_testout/medium_20_shelf_fromCenter_agent8_framework0_option0_HEU2_SIPP0_singleReplan1_switch0_trajReplan0_overhead0_heapThreshold5/log_map_id14.log


 /home/jiaqit/exp/ddmapd-adv/CoMAWR --suboptimality=1.6 --debug false -m /home/jiaqit/exp/data/medium_27_r30_t60/map_17.map -a /home/jiaqit/exp/data/medium_27_r30_t60/scene_17.scen -k 8 --framework_option=0 --sipp_option=0 --option=0 --heu_option=0 --singleReplan_option=1 --switch_option=1 --traj_replan_option=1 --overhead=1 --heap_threshold=5 &> waste/temp.log

/home/jiaqit/exp/output/medium_testout/medium_27_r30_t60_agent8_framework0_option0_HEU0_SIPP0_singleReplan1_switch1_trajReplan1_overhead1_heapThreshold5/log_map_id17.log

 /home/jiaqit/exp/ddmapd-adv/CoMAWR --suboptimality=1.6 --debug false -m /home/jiaqit/exp/data/medium_27_r30_t60/map_17.map -a /home/jiaqit/exp/data/medium_27_r30_t60/scene_17.scen -k 8 --framework_option=0 --sipp_option=0 --option=0 --heu_option=0 --singleReplan_option=1 --switch_option=1 --traj_replan_option=1 --overhead=1 --heap_threshold=5 &> waste/log_map_id17.log



 /home/jiaqit/exp/ddmapd-adv/CoMAWR --suboptimality=1.6 --debug false -m /home/jiaqit/exp/data/S24-2/20.map -a /home/jiaqit/exp/data/S24-2/20.scen -k 8 --framework_option=0 --sipp_option=0 --option=0 --heu_option=2 --singleReplan_option=2 --switch_option=0 --traj_replan_option=0 --overhead=1 --heap_threshold=5 >  waste/debug24S_new.log



/home/jiaqit/exp/ddmapd-adv/CoMAWR --debug false \
-m /home/jiaqit/exp/dd-mapd-lns/data/warehouse_map/gen/distributed_and_exchanged/map_1.map \
-a /home/jiaqit/exp/dd-mapd-lns/data/warehouse_map/gen/distributed_and_exchanged/scene_1.scen \
--solution /home/jiaqit/exp/dd-mapd-lns/data/warehouse_map/gen/distributed_and_exchanged/shelfOnly_1.json \
-k 100 --framework_option=0 --sipp_option=0 --option=0 --heu_option=0 \
--singleReplan_option=0 --switch_option=0 --traj_replan_option=0 --overhead=1 --heap_threshold=5  >  waste/json_input.log



python /home/jiaqit/exp/dd-mapd-lns/debug/result_check.py  --option 3 --overhead 1 --file_path ../waste/json_baseline_test.log


/home/jiaqit/exp/ddmapd-adv/CoMAWR --suboptimality=1.6 --debug true -m /home/jiaqit/exp/dd-mapd-lns/data/S24-2/11.map \
-a /home/jiaqit/exp/dd-mapd-lns/data/S24-2/11.scen -k 8 --framework_option=0 --sipp_option=0 --option=0 --heu_option=0 --singleReplan_option=0 --switch_option=0 --traj_replan_option=1 --overhead=0 --heap_threshold=5 &> waste/debug24S_new.log


python /home/jiaqit/exp/dd-mapd-lns/debug/result_check.py  --option 3 --overhead 0 --file_path waste/debug24S_new.log



/home/jiaqit/exp/ddmapd-adv/CoMAWR --suboptimality=1.6 --debug false -m /home/jiaqit/exp/dd-mapd-lns/data/S24-2/11.map \
-a /home/jiaqit/exp/dd-mapd-lns/data/S24-2/11.scen -k 8 --framework_option=0 --sipp_option=0 --option=0 --heu_option=0 --singleReplan_option=0 --switch_option=0 --traj_replan_option=1 --overhead=0 --heap_threshold=5 &> waste/debug24S_new.log




/home/jiaqit/exp/ddmapd-adv/CoMAWR --suboptimality=1.6 --debug false -m /home/jiaqit/exp/dd-mapd-lns/data/S24-2/11.map \
-a /home/jiaqit/exp/dd-mapd-lns/data/S24-2/11.scen -k 8 --framework_option=0 --sipp_option=0 --option=0 --heu_option=0 --singleReplan_option=0 --switch_option=0 --traj_replan_option=1 --overhead=0 --heap_threshold=5 &> waste/debug24S_new.log






/home/jiaqit/exp/ddmapd-adv/CoMAWR --suboptimality=1.6 --debug false -m /home/jiaqit/exp/dd-mapd-lns/data/S24-2/11.map \
-a /home/jiaqit/exp/dd-mapd-lns/data/S24-2/11.scen -k 8 --framework_option=0 --sipp_option=0 --option=0 --heu_option=0 --singleReplan_option=0 --switch_option=0 --traj_replan_option=0 --overhead=0 --heap_threshold=5 &> waste/debug24S_new.log