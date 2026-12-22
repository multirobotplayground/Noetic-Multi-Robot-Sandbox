---
venue: IROS
year: 2024
repo: multirobotplayground__Noetic-Multi-Robot-Sandbox
url: https://github.com/multirobotplayground/Noetic-Multi-Robot-Sandbox
commit: d008d7e
paper: Communication-Constrained Multi-Robot Exploration with Intermittent Rendezvous
languages: C++, Python
ros: ROS 1 Noetic
upstream_docker: none
replication_files: Dockerfile, docker/run_demo.sh, docker/monitor.py, docker/sandbox_headless.launch
base_image: ros:noetic-ros-base-focal
gpu_required: optional
data: bundled worlds and plan; two public Gazebo models (construction_barrel, starting_pen; about 6 MB) downloaded in the build
demo: 3 Pioneer 3AT robots explore the Gazebo testing area (sandbox.world) with the paper's intermittent-rendezvous policy; agreements fulfilled and explored area are measured in 2 missions
run_command: docker build -t osrr/multirobotplayground__noetic-multi-robot-sandbox:demo . && docker run --rm --gpus all -e NVIDIA_DRIVER_CAPABILITIES=all osrr/multirobotplayground__noetic-multi-robot-sandbox:demo
result: partial
result_detail: "sandbox.world, released code, 2 criterion missions: all 5 agreements fulfilled in both, but 91.3 % and 99.7 % of the area known (95 % required in both): FAIL 1/2; 3 repeats 92.0, 83.0 and 99.9 %; likely cause: hard-coded 10-cell frontier limit (100 % in 2/2 with it removed); one further default demo later: PASS 2/2 (99.9 and 100 %), so 4 of 7 real-time missions complete; sandbox_no_houses.world (looks like Fig. 9): 100 % and 5/5 in 2/2; large_map 3 of 4 required agreements; Table I simulator not released"
fixes: "headless launch without gzclient, RViz, tmux and gnome-terminal; GPU lidar and depth cameras rendered through VirtualGL/EGL; ROS apt source moved from snapshots.ros.org to packages.ros.org; Gazebo models missing from the repository fetched at a pinned commit; simulation speed capped at real time (world file: uncapped)"
image_size: 4.8 GB
build_minutes: 7
work_minutes: 115
date: "2026-12-22"
---

# Noetic-Multi-Robot-Sandbox (IROS 2024)

## Summary

The repository holds the Gazebo proof of concept of the paper (Section V). It builds without source changes and the
paper's policy (`silva_2024`) runs headless with three robots. In every `sandbox.world` mission all five agreements of the committed
rendezvous plan were fulfilled. The other claim of Section V, that the robots "fully explore the environment", held in
only 1 of the 2 criterion missions (91.3 % and 99.7 % of the testing area known, 95 % required), so that run
of the demo ended with FAIL. The likely cause is a cluster-size limit fixed in the code, which makes the robots ignore doorways of
7-8 cells. The outcome varies from run to run: a further run of the same demo passed 2 of 2, which makes 4 complete missions out of 7
at real-time speed. In `sandbox_no_houses.world`, which has no side rooms and looks more like Fig. 9 of the paper, both missions we
ran were complete (see "Further runs").

The paper's quantitative results (Table I, Figs. 6-8) come from another, discrete simulator with city maps and
base-station/relay baselines. That simulator, those maps and the genetic-algorithm solver are not in the repository
(the job-shop transformation of the plan is, as part of the MILP generator),
so there are no paper numbers to compare with.

## Repository

ROS 1 Noetic catkin workspace: Gazebo robots and launch files (`multirobotsimulations`), exploration stack and policies
(`multirobotexploration`), vendored `navigation` and `laserscan_to_pointcloud`, and a MILP plan generator. No Docker
files, no recorded results (`bags/.bag` is a 9 KB file without documentation, not inspected).

## Steps

### Target and pass criterion (written before the first build and run)

Target: Section V of the paper (Gazebo proof of concept, Fig. 9): "the robots were able to fully explore the
environment in the proposed testing area, executing agreements during the exploration process", two trials.

Criterion, for EACH of two trials (policy `silva_2024`, `sandbox.launch` poses, `sandbox.world`, committed
`rendezvous_plan.yaml`, 3 robots):

1. agreements 0-3 of the committed plan are fulfilled by all their participants, without timeout (agreement 4 ends at
   exactly 1800 s in `mips.jobs`, the policy's 30 min limit, `Alysson2024Node.cpp:829`, so it is reported but not required);
2. the union of the robots' maps knows at least 95 % of the cells of the flat testing area.

Reported without a threshold: coverage of each robot's own fused map, distance, waiting times, real-time factor.
The 95 % threshold and the area (the flat pit of `heightmap.png`, 30.2 x 40.3 m, 0.5 m cells) are ours; the paper gives neither.

### Build

1. `ros:noetic-ros-base-focal`; the image's `snapshots.ros.org` source answers 403, replaced by `packages.ros.org`.
2. `sandbox.world` refers to `model://construction_barrel` and `model://starting_pen`, which are not in the repository;
   fetched from `osrf/gazebo_models` at commit 8163eb4. First attempts failed on our side (no git in the image; git 2.25
   needs `extensions.partialClone` for a filtered fetch).
3. `catkin build` of the 20 packages succeeded with no source change (`-j3 -p3`, 2 min 55 s).

### Running

4. `docker/sandbox_headless.launch` is `sandbox.launch` without gzclient and RViz; `exploration_stack_bringup.launch` is
   used unchanged, once per robot, as in `spawn_robot.sh`. gzserver runs under Xvfb + VirtualGL (EGL), so the GPU
   renders the 3 lidars and 12 depth cameras.
5. Smoke run (134 s of mission, stopped on purpose): simulation at 5.8 x real time, because the world file asks for 10000
   steps of 5 ms per second (no real limit).
6. Two missions at that uncapped speed: 5/5 agreements, but 92.7 % and 94.3 % of the area. In the first one two robots
   lost their first goal (robot 1 stood still for over 2 min, robot 2 never moved): our monitor had started the mission
   just before `move_base` was ready. The monitor now also waits for `move_base` (added after the criterion runs, in
   which all robots moved).
7. **Criterion runs** (the demo default, chosen before the first run: speed capped at 1 x real time): FAIL, 1 of 2.
8. Three more missions with a diagnosis added to the monitor: each time a robot is told "no frontier left", the
   frontier clusters still present in its map are listed. Missions that ended incomplete still had clusters of 7-8 cells
   at (4.7, -20.8) and (-14, 0.7), the doorways of the two side rooms; the complete one had none.
9. The launch file sets `cluster_detection_min` to 3 (`exploration_stack_bringup.launch:159`), but
   `sa::ComputeClusters` first drops every cluster of 10 cells or fewer (`SearchAlgorithms.cpp:316`,
   `if(cluster.size() > 10)`). Why some missions still get in: do robots sometimes see into a room from a place
   that makes the cluster larger than 10 cells? Not confirmed.
10. Check in a separate image (not the demo): only that constant changed to 0, two missions. See Result.
11. Supplementary: one mission on `large_map` (the default of `src/scripts/demo.sh`), criterion written before it:
    agreements 0-3 required, coverage reported only. Speed cap 3 x.
12. `python3 rendezvous_plan_generator/RendezvousMILP.py 3 5 30 2 5 1.0 10.0` (command of `docs/usage.md`, free CBC solver,
    python-mip 1.15.0) reproduces the committed `K`, `W` and `mips.jobs` digit for digit in under a second. This MILP is the
    planner of the ICAR 2025 follow-up, not the genetic algorithm of the IROS paper.

All containers were limited to 3 CPUs; builds used 3 jobs.

## Result

Criterion runs (last lines):

```
[trial] silva_2024_trial1 FAIL: agreements 4/4 required (5/5 in the plan), arena known 91.3 % (95 % at - s), per robot ['91.3 %', '91.3 %', '91.3 %'], sim 208 s, rtf 0.99
[trial] silva_2024_trial2 PASS: agreements 4/4 required (5/5 in the plan), arena known 99.7 % (95 % at 155 s), per robot ['99.7 %', '99.7 %', '99.7 %'], sim 363 s, rtf 0.99
[demo] RESULT: FAIL (1/2 trials passed)
```

All missions in `sandbox.world`:

| Runs | Agreements fulfilled | Area known (union) | 95 % reached at | Mission length (sim) | Real-time factor |
| --- | --- | --- | --- | --- | --- |
| **criterion, trial 1** | 5/5 | **91.3 %** | - | 208 s | 0.99 |
| **criterion, trial 2** | 5/5 | **99.7 %** | 155 s | 363 s | 0.99 |
| repeat 1 | 5/5 | 92.0 % | - | 203 s | 0.98 |
| repeat 2 | 5/5 | 83.0 % | - | 186 s | 0.98 |
| repeat 3 | 5/5 | 99.9 % | 171 s | 375 s | 0.99 |
| uncapped speed 1 (start-up problem, see step 6) | 5/5 | 92.7 % | - | 249 s | 5.35 |
| uncapped speed 2 | 5/5 | 94.3 % | - | 182 s | 5.11 |
| variant with the constant 10 -> 0, trial 1 (not the released code) | 5/5 | 100.0 % | 83 s | 234 s | 0.99 |
| variant with the constant 10 -> 0, trial 2 (not the released code) | 5/5 | 100.0 % | 71 s | 252 s | 0.99 |

Supplementary `large_map` mission (released code, 1803 s of mission, real-time factor 1.70): **FAIL**, agreements 0-2
fulfilled, 3 and 4 not; 73.2 % of the corridors known by the union, 54-59 % by each robot. Here the schedule is exercised:

| Agreement | Planned end | Robots set off (first participant) | Fulfilled |
| --- | --- | --- | --- |
| 0 (robots 1, 2) | 337.5 s | 339 s | 491 s |
| 1 (robots 0, 1) | 675 s | 677 s | 1023 s |
| 2 (robots 0, 1) | 1012.5 s | 1365 s | 1601 s |
| 3 (robots 1, 2) | 1462.5 s | 1621 s | no: robot 2 was waiting when the 30 min limit ended the mission |
| 4 (robots 0, 1) | 1800 s | - | no |

The robots leave on time, but the plan reserves no travel time (100-235 s per trip here) and each exploration interval only
starts after the previous meeting, so the delays add up.

Paper (Section V) vs ours:

| | Paper | Ours |
| --- | --- | --- |
| Trials | 2 | 2 (criterion) + 3 repeats |
| Robots | 4 | 3 (launch files, plan and scripts are for 3) |
| Environment fully explored | yes, both trials (no number) | `sandbox.world`: 4 of 7 at real-time speed, with the further run (>= 95 %); `sandbox_no_houses.world`: 2 of 2 |
| Agreements executed | yes (no number) | 5/5 in every sandbox mission, 3/5 on the large map |
| Speed | 0.5 m/s average | 0.7-0.9 m/s while moving (without the waits) |

## Further runs (2026-12-22, after the criterion runs)

They do not replace the criterion runs. Both use the image built from the files of this pull request, with the released code.

1. The default demo once more, in full: the monitor had been edited after the criterion runs (it also waits for `move_base`, and
   lists the open frontiers). **PASS, 2 of 2.**
2. `sandbox_no_houses.world`, a world of the repository that no script uses: the same pit and start poses with a full grid of 62
   barrels, without inner walls and side rooms. Same criterion, written before the run. **PASS, 2 of 2.**

| Runs | Agreements fulfilled | Area known (union) | 95 % reached at | Mission length (sim) | Real-time factor |
| --- | --- | --- | --- | --- | --- |
| default demo, trial 1 | 5/5 | 99.9 % | 133 s | 395 s | 0.99 |
| default demo, trial 2 | 5/5 | 100.0 % | 100 s | 448 s | 0.99 |
| `sandbox_no_houses.world`, trial 1 | 5/5 | 100.0 % | 44 s | 167 s | 0.78 |
| `sandbox_no_houses.world`, trial 2 | 5/5 | 100.0 % | 47 s | 173 s | 0.77 |

- As 4 of 7 missions are complete with the released code, 2 of 2 with the variant is weak evidence by itself. The stronger sign is that
  the robots reported "no frontier left" while clusters of 7-8 cells were open at the doorways.
- In trial 1 of the default demo robot 2 drove back and forth near (6, -15) for over 200 s, trying to reach a frontier at (6.25, -21.75)
  on the other side of a wall. It left when the scheduled time of agreement 0 came (339 s), and all agreements were then fulfilled:
  here the schedule did act in `sandbox.world`.

The second world was run by mounting it over the default one:
`-v $PWD/gazebo_resources/worlds/sandbox_no_houses.world:/sandbox/gazebo_resources/worlds/sandbox.world:ro`.

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/multirobotplayground__Noetic-Multi-Robot-Sandbox.git
cd multirobotplayground__Noetic-Multi-Robot-Sandbox
docker build -t osrr/multirobotplayground__noetic-multi-robot-sandbox:demo .
mkdir -p out && chmod a+w out
docker run --rm --gpus all -e NVIDIA_DRIVER_CAPABILITIES=all \
    -v $PWD/out:/out -e OUT_DIR=/out osrr/multirobotplayground__noetic-multi-robot-sandbox:demo
```

`out` must be writable by uid 1000; it receives the trajectories, coverage curves, a map picture and the ROS logs.
About 15 min for the two missions. `-e MAP=large_map -e TRIALS=1 -e MAX_RTF=3` runs the large map. Without a GPU, drop `--gpus all` and the driver
variable: software rendering ran at 0.92 x real
time in a 40 s test, no full mission.

## Limitations / notes

- Only Section V is covered. Nothing of Table I or Figs. 6-8 can be run from this repository.
- In the `sandbox.world` missions of the table in "Result" the scheduled times never trigger (once in the further runs). The first agreement is due after 337.5 s of exploration, but the
  robots run out of (accepted) frontiers earlier and then go to the rendezvous at once
  (`Alysson2024Node.cpp:572`), and the later agreements follow within seconds to about two minutes. "Agreements fulfilled" there shows the
  meeting, waiting and consensus logic, not the schedule.
- The released stack differs from the paper's description: 3 robots instead of 4, communication range 5 m instead of 3 m,
  octomap with the simulator's odometry as pose instead of gmapping (`gmapping.launch` is not included by the stack),
  move_base/teb as planner.
- Is `sandbox.world` the environment of Fig. 9? Not confirmed: the figure shows a rectangular area with a regular grid of
  blocks and no inner walls; this world has a similar grid of barrels plus walls and two side rooms. `sandbox_no_houses.world`
  looks closer to the figure, also not confirmed.
- `docs/usage.md` names the methods `Silva2024`/`Silva2025` as the argument of `start_exploration.sh`, but that argument only
  names the bag; the policy is the `method` variable of `spawn_robot.sh` (default `silva_2025`). The launch file expects the
  lower-case names (`silva_2024`), not `Silva2024`.

## Reviewer note (2026-12-22)

Written before the further runs above.

- Checked against the raw logs of the criterion runs, the repeats, the uncapped runs, the variant and the large map: agreements, known area, mission lengths and real-time factors agree with the tables. The limit `cluster.size() > 10` is in `SearchAlgorithms.cpp`, while the launch file sets `cluster_detection_min` to 3.
- The result stays `partial`: the pre-set criterion passes in 1 of 2 missions, and the paper's quantitative results (Table I, Figs. 6-8) come from a simulator that is not in the repository. The 95 % threshold is ours; the paper only says "fully explore".
- The variant without the limit (100 % in 2 of 2 missions) supports the explanation but is only two runs and is not the released code.
