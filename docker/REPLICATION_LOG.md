---
venue: TRO
year: 2024
repo: alexberndt__sadg-controller
url: https://github.com/alexberndt/sadg-controller
commit: c2626d9
paper: Receding Horizon Re-Ordering of Multi-Agent Execution Schedules
languages: Python (C++ for the ECBS planner)
ros: ROS 2 Humble
upstream_docker: "Dockerfile not run: it clones the main branch at build time and needs a display; own headless Dockerfile used"
replication_files: docker/{Dockerfile.demo,run_demo.sh,ros_run.sh,ros_monitor.py,large_fleet.launch.py,sadg_sim.py,summarise.py,start_poses.py,show_cases.sh,switch_cases.py,ros_stop_case.py,suggested_fixes.patch}
base_image: ros:humble-ros-core
gpu_required: "no"
data: bundled roadmaps
demo: "ROS 2 run with 8 agents checked for arrival and distance, then our simulator around the SADG classes with brute-force checks and two 30-agent plans; one figure"
run_command: "docker build -f docker/Dockerfile.demo -t sadg:demo . && docker run --rm --init sadg:demo"
result: partial
result_detail: "ROS: 8 and 40 agents all arrive, closest 2.5 m; MILP equals brute force 1489/1489; re-ordering beats ADG by 3.8/4.9/9.3 % at 10/25/50 s delay (paper about 6.3/14/21.5; 7.0/8.0/18.8 at the code's 2 m/s); two indexing defects let agents share a place in 11 of 115 fleet runs, none with our correction"
fixes: "headless Agg backend; submodule pinned; controller started after the agents (lost start poses); agents at 5 Hz for 40 agents on 2 CPUs; delay simulator, ADG baseline and statistics written by us"
image_size: 869 MB
build_minutes: 2
work_minutes: 128
date: "2026-12-30"
---

## Summary
The released controller works in ROS 2, and its optimiser is correct: on every small case it finds the brute-force optimum. Re-ordering reduces the
cumulative completion time compared with ADG, and more so for longer delays, as the paper says. In our simulator the gain is about half of Fig. 13 or
less at 25 and 50 s. The released code also has two defects in deciding which dependencies may be switched. They break the collision-free guarantee
in some runs and can crash the controller. The paper's algorithm does not have the first one, and with both corrected from outside all runs were clean.

## Repository
Python package: ECBS plan (libMultiRobotPlanning 4c75fa20) -> SADG -> MILP with the CBC of python-mip, every 2 s, H = 5. **Not released:** the delay
model, the ADG baseline and the statistics scripts of Sec. VII. Out of scope: Setting 2 (K-CBSH-RM) and the Gazebo test.
Authors' code here: roadmaps, planner call, compiler, groups, `optimize()`, ROS nodes. **Ours:** `sadg_sim.py` (delays, baseline, checks), the monitor.

## Steps
1. Criterion written before the first build (`criterion.txt`); later changes in `amendments.txt`. The two defects were suspected from reading the code.
2. README launch, `test`, 8 agents, unmodified, `MPLBACKEND=Agg`: works in 6 of 7 runs. In the other one, 4 agents never received their start pose
   (volatile subscription, controller publishes once) and drove from (0, 0). The demo starts the controller 10 s later.
3. `half_maze`, 40 agents, unmodified launch on 2 CPUs: nobody arrived in 420 s, because the controller could not process 40 x 25 Hz poses. With
   `large_fleet.launch.py` (same nodes, no drawing node, agents at 5 Hz through their own parameter, controller after 40 s) it works.
4. Simulator: 20 % of the fleet stopped in each interval, h = 2 s, H = 5, w = 1.8, same plan and delays with re-ordering on and off, 1 m/s as in the
   paper (the code's constant of 2 m/s is set to 1 at run time). Points without rotation. Goals are redrawn if an agent would start on its goal.
   ECBS limit 60 s (paper: 10 min); this dropped islands with 50 and 70 agents for one seed each.
5. After seeing the low gains: one extra run at the code's own 2 m/s. It explains, it does not replace the result.

## Result
| Criterion | Outcome |
|---|---|
| C1 README launch, 8 agents | holds: 8/8 arrive, closest 2.5 m (6 of 7 launches, see step 2) |
| C2 half_maze, 40 agents | holds with our launch file: 40/40 arrive, closest 2.5 m, 208 s |
| C3 gain close to Fig. 13 | positive and growing, but below the 0.5x limit at 25 and 50 s: **fails** |
| C4 guarantees | cycles 0, deadlocks 0, cost never worse, brute force 1489/1489 (71 with a gain, up to 4 switches); shared places and a crash: **fails** |
| C5 time (reported) | below 1 s on average for 30 and 50 agents, not for 70 |

Improvement over ADG by eq. (6), released code, mean and standard deviation over runs, 4 roadmaps; paper values read by eye:

| Delay | 1 m/s (19 plans: 8/7/4 with 30/50/70 agents) | 2 m/s (13 plans, 30 and 50 agents) | Fig. 13 |
|---|---|---|---|
| 5 s | 1.7 ± 1.5 % | - | 4 |
| 10 s | 3.8 ± 2.7 % | 7.0 ± 2.9 % | 6.3 |
| 25 s | 4.9 ± 3.2 % | 8.0 ± 6.1 % | 14 |
| 50 s | 9.3 ± 5.0 % | 18.8 ± 11.3 % (12 plans) | 21.5 |

By roadmap (Fig. 17; its caption says 20 s, the text 10 s), delay 10 s, 1 m/s: Full Maze 4.9, Warehouse 4.7, Half Maze 3.5, Islands 0.9 % (3 to 6 plans
each). The order agrees with the text: Full Maze and Warehouse best, Islands least. The paper's values are 6 to 11 %.

Time of `optimize()` with its debug printing switched off, load 3 to 7 on 8 threads: 30 agents 0.25 s, 50 agents 0.64 s, 70 agents 1.41 s on average
(CBC alone 0.16, 0.45, 1.11 s). Fig. 18: below 1 s up to 70 agents. The machine was shared, so this is no speed comparison.

**Defects**
- `compiler.py`: the reverse dependency uses `vertices_i[k - 1]`. For k = 0 Python returns the *last* vertex and no IndexError, so the first step of a
  route is treated as switchable. Alg. 2, line 20 of the paper excludes this.
- `dependency_group.py`: a group is marked unswitchable only if its *first* member has no reverse; otherwise `optimize()` stops with
  `AttributeError: 'NoneType' object has no attribute 'get_tail'`. `is_switchable` also checks one tracked head per direction, which for opposite
  groups and after a switch is not the earliest one, so a dependency can be switched when its new head is already running or done.

| Runs with | 1 m/s, fleets (76) | 2 m/s, fleets (39) | small maps, 6-8 agents (158) |
|---|---|---|---|
| two agents in one place, released | 1 | 10 | 0 |
| crash, released | 0 | 1 | 1 |
| either, with our correction | 0 | 0 | 0 |

We did not separate which defect causes which collision. The correction changes the mean gain by less than 1 point.
```
[ros] test, 8 agents: arrived 8, closest_m 2.5, ok true
[sim] released: 20 runs, outcome ok 20, brute force 290/290 equal
[demo] RESULT: PASS
```
The demo's PASS covers its own few seeds only; the defects do not show there.

## How to reproduce
```
git clone -b osrr-docker https://github.com/OpenSourceRoboticsRepos/alexberndt__sadg-controller.git
cd alexberndt__sadg-controller
docker build -f docker/Dockerfile.demo -t sadg:demo .
docker run --rm --init --cpus=2 -e ROS_DOMAIN_ID=96 sadg:demo     # about 4 min
```
Fleet runs, in a shell of the image after sourcing `/opt/ros/humble/setup.bash` and `/ws/install/setup.bash`: `python3 /demo/sadg_sim.py --roadmaps warehouse
full_maze half_maze islands --agents 30 50 70 --seeds 0 40 --delays 5 10 25 50 --minutes 58 --out <file>` (add `--speed 2` for the second table column).

## Limitations / notes
- 19 plans instead of 100 per setting, and fewer with 70 agents. The spread is large, so single cells of the tables are rough.
- The gap to Fig. 13 cannot be assigned: the authors' simulator, seeds, bound w and rotation handling are not released. The speed matters much: delays
  weigh more on shorter routes. At 2 m/s the 25 s value is still low (8 against 14 %).
- Single runs can lose against ADG (2 of 19 at 5 s, 1 of 19 at 10 and at 25 s): the optimiser does not know future delays.
- `roadmap.py` seeds `random` with 1 at import, so the launch files always run the same starts and goals.

## Reviewer note (2026-12-30)
- Gains, spreads, times, brute-force and collision counts recomputed from the raw files with a separate script: all agree (1489/1489; shared
  places in 1 of 76 and 10 of 39 fleet runs, one crash in 39 and one in 158, none with the correction or with ADG). Smallest distance recomputed from the ROS tracks: 2.5 m, goal error 0.
- Both defects confirmed in the source. `compiler.py` line `vertices_i[k - 1]` has no check for k = 0, against Alg. 2 line 20; `append_switch` never
  updates `contains_unswitchable_dependency`. The collisions come from our simulator, not from a ROS run; they were 10 times more frequent at the code's own 2 m/s.

## Test of this branch (2027-01-01)
Made on a second computer (2 CPU cores, 12 GB, no GPU) with upstream `main` c2626d9 (no later commit on `main`). Raw output recomputed with a separate script.

**Corrections to the text above**
- The `k - 1` defect is upstream issue #26 (1 Dec 2025), and pull request #27 (2 Feb 2026, open) has the fix. The log did not mention them.
- The demo could not start the planner as the user of the image: the upstream `CMakeLists.txt` installs `ecbs` without the execute permission for
  other users. `Dockerfile.demo` now adds it.
- Starting the controller later does not prevent lost start poses. The pose is published at once after the publisher is created, and agents that are
  not yet connected miss it, also when they already run. `start_poses.py` now repeats the lost ones (used by both ROS checks).
- For `is_switchable` only the groups of opposite direction are affected: `append_switch` overwrites `first_head_inactive` with a head of the forward
  dependencies, so no reverse head is checked. Groups of the same direction are checked correctly, also after a switch.

**Which change removes which problem.** Real patched copies of the package, same plans and delays. "#27" = that pull request, "groups" =
`suggested_fixes.patch` for `dependency_group.py`. Seeds from 0 on, 4 roadmaps, as many plans as fitted in 50 min per speed.

| Runs with | ADG | released | #27 only | groups only | both |
|---|---|---|---|---|---|
| 2 m/s (19 plans with 30 or 50 agents x 3 delays = 57): two agents in one place | 0 | 18 | 17 | 0 | 0 |
| - of these, distance below 2.45 m / below 0.5 m | 0 / 0 | 11 / 8 | 11 / 8 | 0 / 0 | 0 / 0 |
| 2 m/s: crash in `optimize()` | 0 | 3 | 2 | 0 | 0 |
| 1 m/s (15 plans with 30, 50 or 70 agents x 4 delays = 60): place shared or crash | 0 | 0 | 0 | 0 | 0 |

The three crashed runs are also among the 18. No cycle, no deadlock and no step with a higher model cost in any run. In the other 7 of the 18 runs a place
was given to two agents, but the paused one had not moved yet, so they stayed 2.5 m apart. The rule (an agent holds the start and the goal of its step until
the step is completed) is Definition 3 of the paper. It was checked a second time by a replay of the event log.

Gain over ADG in %, mean and standard deviation over the finished runs, runs that lose against ADG in brackets:

| Delay | 1 m/s, released | 1 m/s, both | 2 m/s, released | 2 m/s, both |
|---|---|---|---|---|
| 5 s | 1.6 ± 1.7 (2 of 15) | 1.6 ± 1.7 (2 of 15) | - | - |
| 10 s | 3.9 ± 2.7 (1 of 15) | 3.9 ± 2.7 (1 of 15) | 5.3 ± 4.4 (2 of 19) | 5.3 ± 4.3 (2 of 19) |
| 25 s | 5.1 ± 2.6 (0 of 15) | 5.1 ± 2.6 (0 of 15) | 7.5 ± 5.6 (0 of 18) | 7.2 ± 5.5 (0 of 19) |
| 50 s | 9.8 ± 5.1 (0 of 15) | 9.8 ± 5.1 (0 of 15) | 17.8 ± 11.0 (0 of 17) | 17.0 ± 10.9 (0 of 19) |

**With the ROS nodes** (`ros_stop_case.py`: `full_maze`, 10 agents, process of agent9 paused for 16 s in the step with index 4). Smallest distance; one
cell is 2.5 m. The case was found by a search with a model of the nodes (11 settings with 4 to 15 agents, one pause of 16 s each time; only this one showed it).

| | released | #27 only | groups only | both | released, no pause |
|---|---|---|---|---|---|
| m | 1.70, 1.36, 1.62 | 1.62, 1.58 | 2.50, 2.50 | 2.50, 2.50 | 2.50 |

Two earlier attempts with the same pause gave 1.58 and 1.37 m; other attempts could not be used because start poses were lost.

**Lost start poses.** README launch (`test`, 8 agents): 0 of 10 launches. `full_maze`, 10 agents, controller started 10 s after the agents: 3 of 10 launches,
one agent each. With `transient_local` for the agent's subscription (second part of `suggested_fixes.patch`): 0 of 10 in both settings.

**Small maps** (`test` and `cover`, 6 and 8 agents, delays 10 and 25 s, `sadg_sim.py --brute 8`, 318 runs per speed): released code at 1 m/s no shared place and
1 crash, at 2 m/s 13 runs with a shared place and 5 crashes; none with our correction or with ADG. Brute force equal in 3211/3211 (1 m/s) and 5618/5618
(2 m/s) optimisations of the released code, 381 of them with a gain, up to 8 switches.

**Demo and large fleet.** Demo from a clone of this branch: PASS, 8/8 agents arrive, closest 2.5 m, brute force 290/290. `half_maze` with 40 agents and
`large_fleet.launch.py`: 40/40 arrive in 207 s, closest 2.5 m, start pose sent again to 3 agents. `show_cases.sh`: all three small plans and the ROS case
show the problem (1.54 m), exit code 1 as intended.

**Not checked:** the turning time of the robots, which our simulator leaves out, and the reason for the smaller gains.
