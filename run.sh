
# Create the folder if it doesn't exist
data_foler="/home/jiaqit/exp/ddmapd/data"
executable="/home/jiaqit/exp/ddmapd-adv/debug"
output_folder="/home/jiaqit/exp/ddmapd/output"
cmd_array=()
# map_list=( "S24-2"  "S48-2"  "S96-2") # "S24-2"   "S96-2"
# agent_num=(8 32 100) # 8 100 32 100 100
# map_list=( "S24-2"  "S48-2" "S96-2" ) # "S24-2"   "S96-2"
# agent_num=(8 32 100) # 8 100 32 100 100
# map_list=( "S24-2" ) # "S24-2"   "S96-2"
# agent_num=(8 ) # 8 100 32 100 100
# map_list=( "S48-2" ) # "S24-2"   "S96-2"
# agent_num=(32 ) # 8 100 32 100 100

map_list=( "S96-2" ) # "S24-2"   "S96-2"
agent_num=(100 ) # 8 100 32 100 100
# traj_replan_option

for ((i=0; i<${#map_list[@]}; i++)); do
	    map=${map_list[$i]}
	        agents=${agent_num[$i]}
		    for traj_replan_option in 2; do # TODO 0 2
			            for heap_threshold in 1 ; do
					                for switched_trail_threshold in 50 ; do # 30 50 100
								                for ((switch_simp_graph=1; switch_simp_graph<=1; switch_simp_graph++)); do # = 1
											                    for ((overhead=0; overhead<=1; overhead++)); do # = 1 # TODO 1
														                            for switch in 0 4; do # TODO 4
																		                                for ((option=0; option<=0; option++)); do # = 1
																							                                folder="${output_folder}/adv_est_complete_pp_option${option}_switch${switch}_overhead${overhead}_switch_simp_graph${switch_simp_graph}_trail_threshold${switched_trail_threshold}_SimpTraj_trajReplan${traj_replan_option}_heap_threshold${heap_threshold}"
																											                                if [ ! -d "$folder" ]; then
																																                                    mkdir -p "$folder"
																																				                                    fi
																																								                                    for ((id=1; id<=25; id++)); do # = 1
																																													                                        for mlapp in 1; do
																																																			                                        for initR in 1; do
																																																									                                            logAll=0
																																																														                                                if [ "$mlapp" -eq 1 ] && [ "$initR" -eq 1 ]; then
																																																																					                                                logAll=1
																																																																											                                            fi
																																																																																                                                log_file="${folder}/log_map${map}_id${id}_mlapp${mlapp}_initR${initR}_logAll${logAll}_trajReplan${traj_replan_option}.log"
																																																																																						                                            cmd_array+=("${executable} -m ${data_foler}/${map}/${id}.map -a ${data_foler}/${map}/${id}.scen -k $agents --fut=10000 --skp=0 --bal=1 --suboptimality=1.8 --usepp=0 --mlapp=$mlapp --initR=$initR --logAll=$logAll --option $option --switch $switch --adv_est true --replan_all false  --debug false --overhead $overhead --switch_simp_graph $switch_simp_graph --switched_trail_threshold $switched_trail_threshold --traj_replan_option $traj_replan_option --heap_threshold $heap_threshold &> $log_file")
																																																																																											                                            done
																																																																																																                                        done
																																																																																																					                                done
																																																																																																									                            done
																																																																																																												                            done
																																																																																																															                        done
																																																																																																																		                done
																																																																																																																				            done
																																																																																																																					            done
																																																																																																																						        done
																																																																																																																						done

																																																																																																																						for cmd in "${cmd_array[@]}"; do
																																																																																																																							    echo "$cmd"
																																																																																																																						    done
																																																																																																																						    echo "Total commands: ${#cmd_array[@]}"
																																																																																																																						    parallel -j 25 ::: "${cmd_array[@]}"

