code introduction:

based on EECBS code(https://github.com/Jiaoyang-Li/EECBS)
main algorithms in[AgentAssigner CBSHelper]

run procedure:

1.download and follow https://github.com/Jiaoyang-Li/EECBS instructions
2.replace[AgentAssigner.cpp&h CBSHelper.cpp&h driver.cpp] into EECBS codebase
3.use data in data folder to run

example execution parameter:
cmake-build-debug/eecbs -m ../data/24/1.map -a ../data/24/1.scen -o test.csv --outputPaths=paths.txt -k 32 -t 200 --fut=8 --skp=0 --bal=1 --seed=1000 

## Reference commands

cmake-build-debug/eecbs -m ../data/8/1.map -a ../data/8/1.scen -o test.csv --outputPaths=paths.txt -k 4 -t 200 --fut=8 --skp=0 --bal=1 --seed=1000 --mlapp 1 --restart 100 --priorpp 1

cmake-build-debug/eecbs -m ../data/20-2/5.map -a ../data/20-2/5.scen -o test.csv --outputPaths=paths.txt -k 8 --fut=8 --skp=0 --bal=1 --suboptimality=1.2 --usepp=0 --priorpp=0 

<!-- run ivf8 -->
cmake-build-debug/eecbs -m ../data/20-2/5.map -a ../data/20-2/5.scen -o test.csv --outputPaths=paths.txt -k 8 --fut=8 --skp=0 --bal=1 --suboptimality=1.2 --usepp=0 --priorpp=0 

<!-- run pp on ivf8 setting ! this can't run as pp needs to work on maps start with S to make sure there are safe locaiton in the map -->
cmake-build-debug/eecbs -m ../data/20-2/5.map -a ../data/20-2/5.scen -o test.csv --outputPaths=paths.txt -k 8 --fut=8 --skp=0 --bal=1 --suboptimality=1.8 --usepp=0 --mlapp=1

<!-- run pp test setting -->
cmake-build-debug/eecbs -m ../data/S64-400/5.map -a ../data/S64-400/5.scen -o test.csv --outputPaths=paths.txt -k 400 --fut=8 --skp=0 --bal=1 --suboptimality=1.8 --usepp=0 --mlapp=1

cmake-build-debug/eecbs -m ../data/S64-2/5.map -a ../data/S64-2/5.scen -o test.csv --outputPaths=paths.txt -k 32 --fut=8 --skp=0 --bal=1 --suboptimality=1.8 --usepp=0 --mlapp=1

cmake-build-debug/eecbs -m ../data/S24-2/5.map -a ../data/S24-2/5.scen -o test.csv --outputPaths=paths.txt -k 8 --fut=8 --skp=0 --bal=1 --suboptimality=1.8 --usepp=0 --mlapp=1


cmake-build-debug/eecbs -m ../data/S27-w/5.map -a ../data/S27-w/5.scen -o test.csv --outputPaths=paths.txt -k 8 --fut=0 --skp=0 --bal=1 --suboptimality=1.8 --usepp=0 --mlapp=1


-m ../data/S96-2/5.map -a ../data/S96-2/5.scen -o test.csv --outputPaths paths.txt -k 100 --fut 0 --skp 0 --bal 1 --suboptimality 1.8 --usepp 0 --mlapp 1

<!-- check if there are no solution  -->
cmake-build-debug/eecbs -m ../data/S27-w/5.map -a ../data/S27-w/5.scen -o test.csv --outputPaths=paths.txt -k 8 --fut=0 --skp=0 --bal=1 --suboptimality=1.8 --usepp=0 --mlapp=1 --initR 0 --logAll 0

cmake-build-debug/eecbs -m ../data/S27-w/5.map -a ../data/S27-w/5.scen -o test.csv --outputPaths=paths.txt -k 8 --fut=0 --skp=0 --bal=1 --suboptimality=1.8 --usepp=0 --mlapp=1 --initR 1 --logAll 0

cmake-build-debug/eecbs -m ../data/S27-w/5.map -a ../data/S27-w/5.scen -o test.csv --outputPaths=paths.txt -k 8 --fut=0 --skp=0 --bal=1 --suboptimality=1.8 --usepp=0 --mlapp=1 --initR 1

## Parameters

-k / --agentNum : number of agents
--mlapp : use 1-robust mla pp

## Other

suboptimality=1.8
(here k is number of agent, t is time limit, fut is future step, bal is with/without roundbasedmatch, suboptimality is EECBS suboptimality)
(please use randomseed 1000 as above to achieve the same result as paper)
(experiment all done on win10, but may be much easier to configure on linux)


experiment data introduction:

each subfolder is a setting 
'24'-like is size=24&density=40%
'24-2'-like is size=24&density=20%
'24-w'-like is warehouse-like setting
'24-2-2'-like is the same wiuth '24-2' but feasible with more agents
each setting has 100 testcases, and we use the first 50 for experiment
gen.cpp is used for generating all random test cases


video introduction:

all are results of fully optimized version
solid squares are shelves, solid circles are agents and translucent squares are delivery locations

random-size24-den40-n8.mp4: random-generated, size 24*24, density 40%, 8 agents
random-size96-den20-n100.mp4: random-generated, size 96*96, density 20%, 100 agents
warehouse-size27-n32.mp4: warehouse-like, size 27*27, 32 agents, each shelf has a random delivery location 


## LNS

step 1 transform txt to json

python lns_py/data_preprocess.py \
--log_file_path ./output/dd-mapd-baseline/log_S96-2_99_1_1.txt \
--output_folder_path ./output/dd-mapd-baseline-cppInput/log_S96-2_99_1_1



python lns_py/data_preprocess.py \
--log_file_path ./output/dd-mapd-baseline/log_S24-2_97_1_1.txt \
--output_folder_path ./output/dd-mapd-baseline-cppInput/log_S24-2_97_1_1


agent_seq.json  full_dependency_graph.dat  segment_info.json  simple_dependency_graph.dat


/local-scratchb/jiaqit/exp/dd-mapd-lns/EECBS/cmake-build-debug/eecbs -m /local-scratchb/jiaqit/exp/dd-mapd-lns/data/S24-2/97.map -a /local-scratchb/jiaqit/exp/dd-mapd-lns/data/S24-2/97.scen -k 8 --fut=8 --skp=0 --bal=1 --suboptimality=1.8 --usepp=0 --mlapp=1 --initR=1 --logAll=1 

/local-scratchb/jiaqit/exp/dd-mapd-lns/EECBS/eecbs -m /local-scratchb/jiaqit/exp/dd-mapd-lns/data/S24-2/97.map -a /local-scratchb/jiaqit/exp/dd-mapd-lns/data/S24-2/97.scen -k 8 --fut=8 --skp=0 --bal=1 --suboptimality=1.8 --usepp=0 --mlapp=1 --initR=1 --logAll=1 # ddmapd-adv
# ddmapd-adv
# ddmapd-adv
