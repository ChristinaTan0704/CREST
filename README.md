version that with 
1. simulation architecture 
2. SWITCH 1 to 6
3. TPG finish
also using SIPP MLA* for path planning
TODO : update the MLA* SIPP to enable shelve moving forward and backward



/local-scratchb/jiaqit/exp/DDMAPD/cmake-build-debug/debug -m /local-scratchb/jiaqit/exp/dd-mapd-lns/data/S24-2/2.map -a /local-scratchb/jiaqit/exp/dd-mapd-lns/data/S24-2/2.scen -k 8 --fut=10000 --skp=0 --bal=1 --suboptimality=1.8 --usepp=0 --mlapp=1 --initR=1 --logAll=1 --option 0 --adv_est true --replan_all false --debug false --overhead 0 --switch_simp_graph 1 --trail_threshold 50 --traj_replan_option 2 --heap_threshold 1000   >  waste/vis_24_overhad0.log


/local-scratchb/jiaqit/exp/DDMAPD/cmake-build-debug/debug -m /local-scratchb/jiaqit/exp/dd-mapd-lns/data/S24-2/2.map -a /local-scratchb/jiaqit/exp/dd-mapd-lns/data/S24-2/2.scen -k 8 --fut=10000 --skp=0 --bal=1 --suboptimality=1.8 --usepp=0 --mlapp=1 --initR=1 --logAll=1 --option 0 --adv_est true --replan_all false --debug false --overhead 1 --switch_simp_graph 1 --trail_threshold 50 --traj_replan_option 2 --heap_threshold 1000   >  waste/vis_24_overhad1.log


/local-scratchb/jiaqit/exp/DDMAPD/cmake-build-debug/debug -m /local-scratchb/jiaqit/exp/dd-mapd-lns/data/S96-2/10.map -a /local-scratchb/jiaqit/exp/dd-mapd-lns/data/S96-2/10.scen -k 100 --fut=10000 --skp=0 --bal=1 --suboptimality=1.8 --usepp=0 --mlapp=1 --initR=1 --logAll=1 --option 0 --switch 4 --adv_est true --replan_all false  --debug false --overhead 1 --switch_simp_graph 1 --trail_threshold 50 --traj_replan_option 2 --heap_threshold 1 &> /local-scratchh/jiaqit/output/ddmapd/debug9/adv_est_complete_pp_option0_switch4_overhead1_switch_simp_graph1_trail_threshold50_SimpTraj_trajReplan2_heap_threshold1/log_mapS96-2_id10_mlapp1_initR1_logAll1_trajReplan2.log