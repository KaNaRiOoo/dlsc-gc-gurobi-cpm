# dlsc_gc_planner

This package presents the source code of "Decentralized Trajectory Planning for Quadrotor Swarm in Cluttered Environments with Goal Convergence Guarantee".

- **Authors:** Jungwon Park ([LARS](https://lars.seoultech.ac.kr/), SeoulTech), Yunwoo Lee, Inkyu Jang, and H. Jin Kim ([LARR](http://larr.snu.ac.kr/), Seoul National University)
- **Paper:** [IJRR](https://journals.sagepub.com/doi/full/10.1177/02783649241312352)
- **Video:** [Youtube](https://youtu.be/AH_L9LO-arU?si=Xp28KLiMbtH0aS3a)


<img src="images/thumbnail1.gif" alt="alt text" width="45%"/> <img src="images/thumbnail2.gif" alt="alt text" width="45%"/>


## 1. Install
This work is implemented based on C++17. Tested in the ROS Melodic, Ubuntu 18.04

(1) Install ROS Melodic for Ubuntu 18.04 or ROS Noetic for Ubuntu 20.04 (See http://wiki.ros.org/ROS/Installation, desktop-full version is recommended)

(2) Install CPLEX (https://www.ibm.com/products/ilog-cplex-optimization-studio)

(3) Set ROS distro

- ROS Melodic
```
export ROS_DISTRO=melodic
```
- ROS Noetic
```
export ROS_DISTRO=noetic
```

(4) Install dependancies and clone packages
```
sudo apt-get install ros-$ROS_DISTRO-octomap
sudo apt-get install ros-$ROS_DISTRO-octomap-*
sudo apt-get install ros-$ROS_DISTRO-dynamic-edt-3d
cd ~/catkin_ws/src
git clone https://github.com/qwerty35/dlsc_gc_msgs.git
git clone https://github.com/qwerty35/dlsc_gc_planner.git
```

(5) Before building packages, check CMAKELIST that CPLEX_PREFIX_DIR is indicating the intallation location. For instance, if CPLEX is installed in ```/opt/ibm/ILOG/CPLEX_Studio2211```, then CPLEX_PREFIX_DIR should be:
```
set(CPLEX_PREFIX_DIR /opt/ibm/ILOG/CPLEX_Studio2211)
```

(6) Build packages
```
cd ~/catkin_ws
catkin_make
source ~/catkin_ws/devel/setup.bash
```

## 2. Demo
- Run single mission
```
source ~/catkin_ws/devel/setup.bash
roslaunch dlsc_gc_planner simulation.launch
```
- Run 3D simulation in empty spaces sequentially
```
source ~/catkin_ws/devel/setup.bash
roslaunch dlsc_gc_planner testall_DLSCGC_empty.launch
```
- Run 2D simulation in obstacle environments sequentially
```
source ~/catkin_ws/devel/setup.bash
roslaunch dlsc_gc_planner testall_DLSCGC_2D.launch
```
- Run 3D simulation in obstacle environments sequentially
```
source ~/catkin_ws/devel/setup.bash
roslaunch dlsc_gc_planner testall_DLSCGC_3D.launch
```
The simulation result will be saved at ```dlsc_gc_planner/log```.

## 3. Configuration
You can configure the simulation setting at the launch, mission files.
- ```launch/simulation.launch```: Mission, octomap, parameters for algorithm
- ```missions/*.json```: Start, goal, dynamical limits of the agent, map size

See the comments in the ```launch/simulation.launch``` and ```missions/readme.txt``` file for more details

Note: If you want to generate the mission file automatically, then use the matlab script in ```matlab/mission_generator```

## 4. Simulation launch entry points

All simulation launch files are in `dlsc_gc_planner/launch`. Build the catkin workspace and source the environment before running any launch:

```bash
cd /path/to/your/catkin_ws
source devel/setup.bash
```

Launch arguments are changed with the normal ROS syntax:

```bash
roslaunch dlsc_gc_planner <launch_file> arg_name:=value
```

For example:

```bash
roslaunch dlsc_gc_planner simulation_square_scalability_maze.launch agents:=40 priority_model:=cpm rviz:=true
```

### 4.1 Common controls

These arguments are shared by most launch files:

| Argument | Default location/value | Meaning |
|---|---|---|
| `mission` | file under `dlsc_gc_planner/missions` | Mission JSON: agent starts, goals, limits, and world bounds. |
| `world_file_name` | file under `dlsc_gc_planner/world` | Obstacle/world file, usually `.csv` or `.bt`. |
| `use_octomap` | usually `true` | Enable obstacle map loading. |
| `rviz` | launch dependent | Open RViz with `launch/rviz_config/multi_config.rviz`. |
| `log_vis` | launch dependent | Publish visualization marker topics. Use `true` when you want to see RViz data. |
| `show_feasible_region` | `false` | Publish each agent's feasible region markers. |
| `save_result_csv` | `true` | Save result CSV files in `dlsc_gc_planner/log`. |
| `rosbag` | `false` | Record the main visualization topics to `dlsc_gc_planner/log/rosbag*.bag`. |
| `replay` | `false`, except `replay.launch` | Replay an existing result CSV instead of running a new plan. |
| `replay_file_name` | file under `dlsc_gc_planner/log` | Saved CSV file used when `replay:=true`. |
| `experiment` | `false` | If `true`, the simulator waits for `/start_planning`. |
| `patrol` | `false` | Agents patrol between start and goal after arrival. |
| `max_noise` | `0.0` | Random noise added to starts and goals. |

Common visual run:

```bash
roslaunch dlsc_gc_planner simulation.launch rviz:=true log_vis:=true
```

Show feasible regions:

```bash
roslaunch dlsc_gc_planner simulation.launch rviz:=true log_vis:=true show_feasible_region:=true
```

Save a rosbag:

```bash
roslaunch dlsc_gc_planner simulation.launch rviz:=true log_vis:=true rosbag:=true
```

If a run was started without RViz, open the same RViz config manually:

```bash
rviz -d $(rospack find dlsc_gc_planner)/launch/rviz_config/multi_config.rviz
```

Useful visualization topics:

| Topic | What it shows |
|---|---|
| `/agent_trajectories_history` | Executed agent trajectories. |
| `/desired_trajs_vis` | Current planned trajectories. |
| `/start_goal_points` | Start and goal markers. |
| `/collision_model` | Agent collision bodies. |
| `/obstacle_collision_model` | Obstacle collision bodies. |
| `/collision_alert` | Predicted collision alerts. |
| `/grid_path_vis` | Grid path from the goal planner. |
| `/world_boundary` | Mission/world bounds. |
| `/communication_range` | Communication ranges when enabled. |
| `/communication_group` | Communication groups when enabled. |

For experiment mode, start and stop through services:

```bash
rosservice call /start_planning
rosservice call /stop_planning
rosservice call /start_patrol
rosservice call /stop_patrol
```

Check active topics and parameters while a simulation is running:

```bash
rostopic list
rosparam get /multi_sync_simulator_node/mission
rosparam get /multi_sync_simulator_node/world/file_name
rosparam get /multi_sync_simulator_node/priority/model
rosnode info /multi_sync_simulator_node
```

### 4.2 All launch files

| Launch file | Use this for | Minimal command |
|---|---|---|
| `simulation.launch` | Base DLSC-GC simulation with existing mission/world files. | `roslaunch dlsc_gc_planner simulation.launch` |
| `simulation_random_maze.launch` | Generate a fresh random maze CSV, then run the base simulator. | `roslaunch dlsc_gc_planner simulation_random_maze.launch` |
| `simulation_random_closed_special_maze.launch` | Generate closed-maze tasks with narrow/wide corridors and `distance` or `cpm` priority. | `roslaunch dlsc_gc_planner simulation_random_closed_special_maze.launch` |
| `simulation_square_scalability_maze.launch` | 20 m x 20 m square scalability task, typically 10-60 agents. | `roslaunch dlsc_gc_planner simulation_square_scalability_maze.launch` |
| `simulation_closed_large_maze.launch` | Larger generated closed-maze task with configurable size and agent count. | `roslaunch dlsc_gc_planner simulation_closed_large_maze.launch` |
| `mc_single.launch` | Generate and run one Monte Carlo scenario. | `roslaunch dlsc_gc_planner mc_single.launch` |
| `replay.launch` | Replay a saved CSV result in RViz. | `roslaunch dlsc_gc_planner replay.launch replay_file_name:=result_XXXXXXXX_DLSCGC_10agents.csv` |
| `testall_DLSCGC_empty.launch` | Sequential empty-space demo. | `roslaunch dlsc_gc_planner testall_DLSCGC_empty.launch` |
| `testall_DLSCGC_2D.launch` | Sequential 2D obstacle demo. | `roslaunch dlsc_gc_planner testall_DLSCGC_2D.launch` |
| `testall_DLSCGC_3D.launch` | Sequential 3D obstacle demo. | `roslaunch dlsc_gc_planner testall_DLSCGC_3D.launch` |

### 4.3 Base simulation

`simulation.launch` runs `multi_sync_simulator_node` directly. Use it when the mission and world files already exist:

```bash
roslaunch dlsc_gc_planner simulation.launch \
  mission:=maze10_dense/maze10_1.json \
  world_file_name:=maze_icra2023/dense/maze1.csv \
  use_octomap:=true \
  rviz:=true \
  log_vis:=true \
  save_result_csv:=true
```

Default values:

| Argument | Default |
|---|---|
| `mission` | `maze10_dense/maze10_1.json` |
| `world_file_name` | `maze_icra2023/dense/maze1.csv` |
| `world/dimension` | `2` in the launch file |
| `mode/planner` | `dlsc_gc` |
| `mode/goal` | `grid_based_planner` |
| `mode/mapf` | `pibt` |
| `multisim/time_step` | `0.2` |
| `multisim/max_planner_iteration` | `600` |
| `traj/dt` | `0.2` |
| `traj/M` | `10` |
| `grid/resolution` | `0.5` |
| `plan/goal_threshold` | `0.1` |

### 4.4 Random maze simulation

`simulation_random_maze.launch` generates `world/maze_random/current.csv` before starting the simulator:

```bash
roslaunch dlsc_gc_planner simulation_random_maze.launch \
  random_seed:=1 \
  random_open_ratio:=0.48 \
  random_grid_resolution:=0.5 \
  rviz:=true \
  log_vis:=true
```

Generation arguments:

| Argument | Default | Meaning |
|---|---|---|
| `random_seed` | `-1` | `-1` creates a new random map; non-negative values are reproducible. |
| `random_grid_resolution` | `0.5` | Grid resolution for the generated map. |
| `random_open_ratio` | `0.48` | Approximate free-space ratio. |
| `random_min_x`, `random_max_x` | `0.0`, `4.0` | X bounds. |
| `random_min_y`, `random_max_y` | `0.0`, `4.0` | Y bounds. |
| `random_center_z` | `1.25` | Wall center height. |
| `random_wall_height` | `2.5` | Wall height. |
| `world_file_name` | `maze_random/current.csv` | Generated world CSV path under `world/`. |

### 4.5 Random closed special maze

`simulation_random_closed_special_maze.launch` generates both world and mission files, then includes `simulation.launch`. It supports two priority models:

- `priority_model:=distance`: distance-priority baseline.
- `priority_model:=cpm`: CPM-based priority.

CPM example:

```bash
roslaunch dlsc_gc_planner simulation_random_closed_special_maze.launch \
  seed:=7 \
  priority_model:=cpm \
  agents:=10 \
  maze_cols:=18 \
  maze_rows:=14 \
  cell_size:=0.5 \
  rviz:=true \
  log_vis:=true
```

Distance baseline:

```bash
roslaunch dlsc_gc_planner simulation_random_closed_special_maze.launch \
  seed:=7 \
  priority_model:=distance \
  agents:=10 \
  rviz:=true \
  log_vis:=true
```

Task-generation arguments:

| Argument | Default | Meaning |
|---|---|---|
| `seed` | `-1` | `-1` creates a new random task; non-negative values are reproducible. |
| `agents` | `10` | Number of agents. |
| `maze_cols`, `maze_rows` | `18`, `14` | Logical maze size. |
| `cell_size` | `0.5` | Grid cell size in meters. |
| `wide_ratio` | `0.14` | Ratio of wide corridors. |
| `extra_wide_ratio` | `0.01` | Additional wide-corridor ratio. |
| `extra_open_ratio` | `0.03` | Extra open-cell ratio. |
| `min_goal_distance` | `36` | Minimum start-goal distance in grid steps. |
| `min_spawn_separation` | `4` | Minimum agent spawn separation. |
| `agent_z` | `1.0` | Agent z position in the 2D world. |
| `wall_center_z`, `wall_height` | `1.25`, `2.5` | Generated wall geometry. |
| `mission_file` | `random_closed_special_maze/current.json` | Generated mission path under `missions/`. |
| `world_file` | `random_closed_special_maze/current.csv` | Generated world path under `world/`. |

Runtime arguments:

| Argument | Default |
|---|---|
| `rviz` | `false` |
| `log_vis` | same as `rviz` |
| `max_planner_iteration` | `2200` |
| `time_step` | `0.15` |
| `goal_threshold` | `0.45` |
| `control_input_weight` | `0.01` |
| `terminal_weight` | `1.0` |

CPM priority parameters:

| Argument | Default |
|---|---|
| `priority_w_space` | `-0.4` |
| `priority_w_effort` | `0.3` |
| `priority_w_detour` | `0.3` |
| `priority_accessibility_radius` | `2.0` |
| `priority_retreat_distance` | `2.0` |
| `priority_detour_conflict_radius` | `1.0` |
| `priority_interaction_distance` | `2.2` |
| `priority_lateral_sidestep_length` | `1.2` |
| `priority_forward_lookahead_distance` | `2.4` |
| `priority_max_step_motion_length` | `0.9` |
| `priority_max_consecutive_qp_failures` | `6` |

### 4.6 Square scalability maze

`simulation_square_scalability_maze.launch` wraps `simulation_random_closed_special_maze.launch` with a square 20 m x 20 m configuration:

```bash
roslaunch dlsc_gc_planner simulation_square_scalability_maze.launch \
  seed:=1 \
  agents:=40 \
  priority_model:=cpm \
  rviz:=true \
  log_vis:=true
```

Distance baseline:

```bash
roslaunch dlsc_gc_planner simulation_square_scalability_maze.launch \
  seed:=1 \
  agents:=40 \
  priority_model:=distance \
  rviz:=true \
  log_vis:=true
```

Default square-maze settings:

| Argument | Default |
|---|---|
| `seed` | `1` |
| `priority_model` | `cpm` |
| `agents` | `10` |
| `maze_cols`, `maze_rows` | `19`, `19` |
| `cell_size` | `0.5128205128205128` |
| `wide_ratio` | `0.20` |
| `extra_wide_ratio` | `0.03` |
| `extra_open_ratio` | `0.05` |
| `min_goal_distance` | `34` |
| `min_spawn_separation` | `3` |
| `max_planner_iteration` | `3200` |
| `time_step` | `0.15` |
| `goal_threshold` | `0.45` |

Typical scalability sweep:

```bash
roslaunch dlsc_gc_planner simulation_square_scalability_maze.launch agents:=10 priority_model:=cpm
roslaunch dlsc_gc_planner simulation_square_scalability_maze.launch agents:=20 priority_model:=cpm
roslaunch dlsc_gc_planner simulation_square_scalability_maze.launch agents:=30 priority_model:=cpm
roslaunch dlsc_gc_planner simulation_square_scalability_maze.launch agents:=40 priority_model:=cpm
roslaunch dlsc_gc_planner simulation_square_scalability_maze.launch agents:=50 priority_model:=cpm
roslaunch dlsc_gc_planner simulation_square_scalability_maze.launch agents:=60 priority_model:=cpm
```

### 4.7 Closed large maze

`simulation_closed_large_maze.launch` generates a larger closed maze through `generate_closed_large_maze_task.py` and then runs the simulator:

```bash
roslaunch dlsc_gc_planner simulation_closed_large_maze.launch \
  maze_seed:=1 \
  agent_count:=10 \
  maze_cols:=12 \
  maze_rows:=10 \
  priority_model:=cpm \
  rviz:=true \
  log_vis:=true
```

Important arguments:

| Argument | Default | Meaning |
|---|---|---|
| `maze_seed` | `-1` | `-1` creates a new random task; non-negative values are reproducible. |
| `agent_count` | `10` | Number of agents. |
| `maze_cols`, `maze_rows` | `12`, `10` | Logical maze size. |
| `maze_cell_size` | `0.5` | Grid cell size in meters. |
| `maze_extra_open_ratio` | `0.08` | Extra open-cell ratio. |
| `maze_min_goal_distance` | `18` | Minimum start-goal distance. |
| `priority_model` | `distance` | `distance` or `cpm`. |
| `rviz`, `log_vis` | `true`, `true` | RViz and marker publishing. |
| `multisim/max_planner_iteration` | `1500` in the launch file | Maximum planner iterations. |

The same CPM priority arguments from section 4.5 are also available here.

### 4.8 Monte Carlo single scenario

`mc_single.launch` generates one scenario with `generate_mc_scenario.py`, then includes `simulation.launch`:

```bash
roslaunch dlsc_gc_planner mc_single.launch \
  scenario:=asymmetric_corridor \
  seed:=1 \
  priority_model:=cpm \
  agents:=4 \
  rviz:=true
```

Arguments:

| Argument | Default | Meaning |
|---|---|---|
| `scenario` | `asymmetric_corridor` | Scenario name accepted by `scripts/generate_mc_scenario.py`. |
| `seed` | `1` | Deterministic generation seed. |
| `priority_model` | `distance` | `distance` or `cpm`. |
| `agents` | `4` | Number of agents. |
| `width`, `height` | `36`, `24` | Generated grid dimensions. |
| `cell_size` | `0.5` | Grid cell size in meters. |
| `mission_file` | `mc/$(arg scenario)/seed_$(arg seed).json` | Generated mission path. |
| `world_file` | `mc/$(arg scenario)/seed_$(arg seed).csv` | Generated world path. |
| `rviz` | `false` | Enable RViz for this single MC run. |

### 4.9 Replay saved results

Simulation results are saved under `dlsc_gc_planner/log` when `save_result_csv:=true`. Replay one saved CSV with:

```bash
roslaunch dlsc_gc_planner replay.launch \
  replay_file_name:=result_XXXXXXXX_DLSCGC_10agents.csv \
  rviz:=true \
  log_vis:=true
```

You can also replay through `simulation.launch`:

```bash
roslaunch dlsc_gc_planner simulation.launch \
  replay:=true \
  replay_file_name:=result_XXXXXXXX_DLSCGC_10agents.csv \
  rviz:=true \
  log_vis:=true
```

If the replayed result used a specific obstacle map, pass the matching `mission` and `world_file_name` too:

```bash
roslaunch dlsc_gc_planner replay.launch \
  mission:=maze10_tro2022_spin4_100/maze10_1.json \
  world_file_name:=maze_tro2022/maze9_11.bt \
  replay_file_name:=result_XXXXXXXX_DLSCGC_10agents.csv \
  rviz:=true
```

### 4.10 Sequential demo launch files

The three `testall` launch files run the original sequential demos:

| Launch file | Default mission | Default world | Dimension | Notes |
|---|---|---|---|---|
| `testall_DLSCGC_empty.launch` | `empty10` | `maze_icra2023/dense` | `3` | Empty-space demo, `use_octomap:=false`, communication range `-1`, `traj/M:=5`. |
| `testall_DLSCGC_2D.launch` | `maze10_dense` | `maze_icra2023/dense` | `2` | 2D obstacle demo. |
| `testall_DLSCGC_3D.launch` | `forest10_spin4_50` | `forest_tro2022` | `3` | 3D forest/obstacle demo. |

Examples:

```bash
roslaunch dlsc_gc_planner testall_DLSCGC_empty.launch rviz:=true log_vis:=true
roslaunch dlsc_gc_planner testall_DLSCGC_2D.launch rviz:=true log_vis:=true
roslaunch dlsc_gc_planner testall_DLSCGC_3D.launch rviz:=true log_vis:=true
```

These launch files also support the common arguments such as `rosbag`, `save_result_csv`, `replay`, `replay_file_name`, `experiment`, `patrol`, and `show_feasible_region`.

### 4.11 Batch runner scripts

For repeated experiments, use the Python runners instead of launching each seed manually. From the package directory:

```bash
python3 scripts/run_square_scalability_monte_carlo.py --help
python3 scripts/run_random_closed_special_maze_monte_carlo.py --help
python3 scripts/run_closed_large_maze_monte_carlo.py --help
python3 scripts/run_monte_carlo.py --help
```

From the catkin source root, use:

```bash
python3 dlsc_gc_planner/scripts/run_square_scalability_monte_carlo.py --help
python3 dlsc_gc_planner/scripts/run_random_closed_special_maze_monte_carlo.py --help
python3 dlsc_gc_planner/scripts/run_closed_large_maze_monte_carlo.py --help
python3 dlsc_gc_planner/scripts/run_monte_carlo.py --help
```

These scripts call the launch files internally and collect per-run files such as `summary_all.csv`, `trajectory.csv`, `world.csv`, `mission.json`, and aggregate CSV summaries under `dlsc_gc_planner/log`.

## 5. Acknowledgment
This work is implemented based on the following packages.

(1) PIBT (https://github.com/Kei18/mapf-IR)

(2) rapidjson (https://rapidjson.org/)

(3) openGJK (https://www.mattiamontanari.com/opengjk/)

(4) convhull_3d (https://github.com/leomccormack/convhull_3d)
