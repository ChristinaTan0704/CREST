# CREST: Constraint-Release Execution for Multi-Robot Warehouse Shelf Rearrangement

CREST is an execution framework for **Double-Deck Multi-Agent Pickup and Delivery (DD-MAPD)**, the problem of coordinating mobile robots to rearrange inventory shelves in automated warehouses. Robots must transport shelves from pickup to delivery locations while avoiding collisions at two levels: agent-agent interactions on the floor, and shelf-shelf interactions during carrying.

## Overview

CREST follows a two-stage decomposition:

1. **Trajectory Planning**: A MAPF solver (ECBS) computes safe 1-robust collision-free trajectories for all shelves, producing a dependency graph that encodes inter-shelf traversal order constraints.
2. **Execution with Constraint Release**: CREST assigns agents to shelves and executes trajectories by proactively releasing dependency constraints, enabling more continuous shelf carrying without full replanning.

CREST integrates three complementary constraint-release strategies that reduce agent idle time and unnecessary shelf switching:

| Flag | Strategy | Description |
|------|----------|-------------|
| `--STR` | Single Trajectory Replanning | Replans the unexecuted segment of a single shelf's trajectory to shorten its path and release blocking constraints |
| `--DW` | Dependency Switching | Reverses Type-2 dependency arcs to allow a constrained shelf to proceed before its constraining shelf |
| `--GTR` | Group Trajectory Replanning | Replans unexecuted segments of all constraining shelves to release a blocked shelf's next waypoint |

## Requirements

- **C++14** or later
- **CMake** 3.10+
- **Boost** (program_options, system, filesystem)
- **Eigen3**
- **nlohmann/json** (fetched automatically by CMake)

## Build

```bash
mkdir -p build && cd build
cmake ..
make -j4
```

The binary is produced at `CREST`.

## Usage

```
./CREST -m <map_file> -a <scenario_file> -k <num_agents> [options]
```

### Required Arguments

| Argument | Description |
|----------|-------------|
| `-m, --map` | Map file (grid layout) |
| `-a, --agents` | Scenario file (shelf pickup/delivery locations) |
| `-k, --agentNum` | Number of agents |

### Constraint-Release Strategies

| Argument | Type | Default | Description |
|----------|------|---------|-------------|
| `--STR` | bool | `false` | Enable Single Trajectory Replanning |
| `--DW` | bool | `false` | Enable Dependency Switching |
| `--GTR` | bool | `false` | Enable Group Trajectory Replanning |

### Execution Settings

| Argument | Type | Default | Description |
|----------|------|---------|-------------|
| `--overhead` | bool | `false` | Model lift/place overhead (each action costs Δ=1 timestep) |
| `--suboptimality` | double | `1.2` | Suboptimality bound for ECBS trajectory generation |

### Other Options

| Argument | Type | Default | Description |
|----------|------|---------|-------------|
| `--solution` | string | `""` | Pre-computed shelf trajectory file (skip MAPF stage) |
| `-o, --output` | string | — | Output file for statistics |
| `-t, --cutoffTime` | double | `7200` | Runtime cutoff in seconds |

## Example Commands

**Baseline (no constraint release):**
```bash
./CREST --suboptimality=1.6 -m data/1.map -a data/1.scen -k 8 \
  --STR=false --DW=false --GTR=false --overhead=false
```

**CREST with all strategies enabled:**
```bash
./CREST --suboptimality=1.6 -m data/1.map -a data/1.scen -k 8 \
  --STR=true --DW=true --GTR=true --overhead=false
```

**With lift/place overhead (Δ=1):**
```bash
./CREST --suboptimality=1.6 -m data/1.map -a data/1.scen -k 8 \
  --STR=true --DW=true --GTR=true --overhead=true
```

## Output Metrics

Each run prints a single result line:

```
sum_of_cost : <int>  makespan : <int>  agent_travel_time : <int>
pickup_count : <int>  rearrage_shelf_num : <int>  pickup_droppoff_overhead : <int>
traj_sum : <int>  gap : <int>  runtime : <float>
agent_path_finding_time : <float>  init_sol_time : <float>  init_time : <float>
```

| Metric | Description |
|--------|-------------|
| `sum_of_cost` | Total timesteps across all agent paths |
| `makespan` | Time until all shelves reach delivery locations |
| `agent_travel_time` | Timesteps spent moving without carrying a shelf (idle travel) |
| `pickup_count` | Number of shelf pickup events |
| `rearrage_shelf_num` | Number of shelves that were rearranged |
| `pickup_droppoff_overhead` | Timesteps spent on lift/place actions |
| `traj_sum` | Sum of all shelf trajectory lengths |
| `gap` | `sum_of_cost - traj_sum` (agent overhead above shelf movement) |
| `runtime` | Total wall-clock time (seconds) |
| `agent_path_finding_time` | Time spent in single-agent path planning (seconds) |
| `init_time` | Time for initialization and trajectory generation (seconds) |

## Reference Results

CREST uses a **delay-minimizing** agent-to-task assignment heuristic: agents are matched to shelves to minimize pickup delays, prioritizing tasks that can be picked up closest to their release time.

Example results using `data/1.map` and `data/1.scen` with 8 agents and suboptimality 1.6:

**Baseline (STR=false, DW=false, GTR=false, overhead=false):**
```
sum_of_cost : 1701 makespan : 254 agent_travel_time : 550 pickup_count : 152
rearrage_shelf_num : 57 pickup_droppoff_overhead : 190 traj_sum : 1031 gap : 670
```

**CREST+All (STR=true, DW=true, GTR=true, overhead=false):**
```
sum_of_cost : 1536 makespan : 219 agent_travel_time : 486 pickup_count : 119
rearrage_shelf_num : 57 pickup_droppoff_overhead : 124 traj_sum : 1003 gap : 533
```

**With lift/place overhead (STR=true, DW=true, GTR=true, overhead=true):**
```
sum_of_cost : 1856 makespan : 267 agent_travel_time : 458 pickup_count : 141
rearrage_shelf_num : 57 pickup_droppoff_overhead : 450 traj_sum : 999 gap : 857
```

## Map and Scenario Format

Maps use the standard [MAPF benchmark](https://movingai.com/benchmarks/mapf.html) format:
- `.map`: Grid file with `@`/`.` for obstacles/free cells
- `.scen`: Scenario file with shelf start and goal locations

## Architecture

```
src/
├── driver.cpp            # Entry point, argument parsing
├── Executor.cpp          # Main CREST execution loop (agent assignment,
│                         #   constraint release, path coordination)
├── SIPP.cpp              # Multi-Label Safe Interval Path Planning (MLSIPP)
│                         #   for agent path computation
├── SpaceTimeAStar.cpp    # A* for single trajectory replanning (STR)
├── PathTable.cpp         # Collision lookup table for path planning
├── AnytimeBCBS.cpp       # Anytime bounded CBS
├── AnytimeEECBS.cpp      # Anytime Enhanced ECBS (trajectory generation)
└── CBS/                  # Conflict-Based Search components
    ├── CBS.cpp / ECBS.cpp
    ├── CBSHeuristic.cpp  # WDG/DG/CG admissible heuristics
    ├── RectangleReasoning.cpp
    └── CorridorReasoning.cpp

inc/
├── Executor.h            # Executor class (CREST main execution engine)
├── TPG.h                 # Temporal Precedence Graph (dependency tracking)
├── directGraph.h         # Directed graph with cycle detection for dependencies
├── SIPP.h                # MLSIPP path planner interface
├── CBSHelper.h           # CBS utility functions
└── Matcher.h             # Agent-task matching (Hungarian method)
```
