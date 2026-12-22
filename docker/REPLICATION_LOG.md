---
venue: ICRA
year: 2023
repo: tudelft__AvoidBench
url: https://github.com/tudelft/AvoidBench
commit: b9afb97
paper: "AvoidBench: A high-fidelity vision-based obstacle avoidance benchmarking suite for multi-rotors"
languages: C++, CUDA, Python
ros: ROS 1 Noetic
upstream_docker: "prebuilt image (hangyutud/noetic_avoidbench, 5.6 GB compressed, October 2022, not tried); no Dockerfile"
replication_files: Dockerfile, docker/demo/ (run_demo.sh, env_metrics.py, run_agile.py, agile.launch, agile_result.py, make_config.py, paper_fig5c.json)
base_image: nvidia/cuda:11.6.2-cudnn8-devel-ubuntu20.04
gpu_required: "yes"
data: "downloaded: authors' Unity player v0.0.3 (379 MB) and Agile-Autonomy checkpoint ckpt-62 (60 MB, in the authors' fork); maps are generated"
demo: "default: 30 indoor + 30 outdoor Unity maps, traversability against relative gap size, Fig. 5(c); mode agile: closed-loop flights of the authors' Agile-Autonomy version, Fig. 5(a) and 6"
run_command: docker build --build-arg JOBS=3 -t osrr/tudelft__avoidbench:demo . && docker run --rm --gpus all -e NVIDIA_DRIVER_CAPABILITIES=all --shm-size=1g osrr/tudelft__avoidbench:demo
result: partial
result_detail: "Agile-Autonomy, 10 maps x 4 trials (paper 30x30): PASS at the limit, success rate 0.375 vs 0.524 expected from Fig. 5(a) (limit 0.15), goal velocity 3.15 m/s vs about 3.1; environment metrics: FAIL, indoor traversability 1.94 below the paper's curve on average (Spearman 0.98 vs 0.98), outdoor mean 9.21 vs 8.76 but maximum 13.60 above the limit of 13; Ego-planner and MBPlanner not tested (integration not released)"
fixes: "Open3D 0.9 source build replaced by prebuilt 0.16 with forwarding headers for the old include paths; pybind11 and yaml-cpp pinned (they follow master); TensorFlow 2.5.3 (last with tensorflow.python.keras.applications); cryptography pinned; Unity under Xvfb + VirtualGL EGL with explicit ports 10255/10256; headless launch without RViz, rqt and global planner; network started after the first odometry message; missing traj/ folder created"
image_size: 17.4 GB
build_minutes: 20
work_minutes: 220
date: "2026-12-22"
---

## Summary

AvoidBench builds in Docker and runs headless with the authors' prebuilt Unity player on the RTX 3090. No Unity editor or account was needed. Two results of the paper were tested:

- **Flights (Fig. 5(a), Fig. 6).** The authors' own Agile-Autonomy version, with their checkpoint, flew 40 trials on 10 forest maps. The success rate was 0.375; the paper's figure gives 0.524 for maps of the same traversability. This meets the criterion only just (difference 0.149, limit 0.15). The goal velocity (3.15 m/s) and the path optimality (0.043) match the paper.
- **Environment metrics (Fig. 5(c)).** The trend is reproduced, the values are not. Indoor traversability grows with gap size as in the paper, but lies 1.94 lower on average (about 16 %). Outdoor, the mean is close (9.21 against 8.76), but some maps exceed the paper's range. Both scenes FAIL the criteria.

The result is *partial*: one of the three planners, 40 trials where the paper has 900, and an offset in the environment metrics that is not explained.

## Repository

- `avoidlib`: bridge to Unity (ZeroMQ), stereo matching on CUDA, Python module `avoidbridge`.
- `avoidmetrics`: environment and flight metrics, Python module `avoidmetrics`.
- `avoid_manage`: state machine of the benchmark and the task files.
- `src/ThirdP`: RotorS (Gazebo), RPG quadrotor control, MPC.
- Unity player: GitHub release v0.0.3 of the repository.
- Planner: https://github.com/NPU-yuhang/agile_autonomy (81a19c3), linked in the README, with `ckpt-62`. The paper says that the network was retrained on AvoidBench scenes. The integration of Ego-planner and MBPlanner is not published (open issue 14).

## Steps

1. Read the paper from text and from page images. It has no tables, only figures. The 60 points of Fig. 5(c) were read from the figure embedded in the PDF (`docker/demo/paper_fig5c.json`; reading error about 0.02 in gap size and 0.1 in traversability). The medians of Fig. 5(a) for Agile-Autonomy were read as 0.23, 0.38, 0.60, 0.62 and 0.65.
2. Wrote the pass criteria before the first run and did not change them:
   - Indoor, repository's `task_indoor.yaml`: mean absolute difference to the paper's curve at the same gap size <= 0.6, and Spearman >= 0.90.
   - Outdoor, radius interval of the paper [2.3, 5.8] m: mean within 1.0 of the paper's mean, and all maps within 3 to 13 (the paper's bins).
   - Agile-Autonomy, 10 maps x 4 trials: success rate (goal reached, no collision) within 0.15 of the paper's median for the same traversability bins, and goal velocity of successful trials within 15 % of 3.1 m/s.
3. The seeds of the paper's maps are not given. I compared the gap sizes in Fig. 5(c) with the maps that seeds 1 to 3000 would give with the current code; none matched. So the comparison is between different random maps of the same kind.
4. Build errors and fixes:
   - `fatal error: Open3D/Geometry/KDTreeFlann.h: No such file or directory`: Open3D 0.16, used here instead of the 0.9.0 of the README, moved its headers. Small forwarding headers solve it. Version 0.9.0 was not built.
   - `module 'lib' has no attribute 'X509_V_FLAG_NOTIFY_POLICY'`: a new `cryptography` breaks Ubuntu's pyOpenSSL and then pip. Pinned to 3.3.2.
   - `pybind11` and `yaml-cpp` are cloned from `master` in three packages. Now cloned once, at v2.10.4 and 0.7.0, as a precaution. One build stopped at the yaml-cpp step of `avoid_manage`; its cause was not recorded, so it is not known whether `master` was at fault.
5. Environment metrics. `env_metrics.py` uses the authors' modules for everything measured: Unity builds each map and exports its point cloud, and `avoidmetrics` computes the metrics. The map parameters are drawn as in `AvoidManage::getMissionParam`. Problems in my first versions, before any complete run:
   - The cloud was read while Unity was still writing it, which gave the value of an empty map (27.5 outdoor). The bridge repeats its request every 10 ms (`unity_bridge.cpp`, `getPointCloud`), so the file is probably written more than once. The script now waits until the file is complete and quiet for 3 s; the authors' node sleeps 5 s.
   - `avoidmetrics` also runs A* from start to goal. On one map it did not finish in more than ten minutes. The likely reason is that my fixed start or goal point was inside an obstacle (not confirmed). The script now uses the same point for both, because no flight takes place. The two metrics do not depend on it.
   - Destroying the C++ objects from Python aborts with `double free or corruption (out)`. The script leaves without destructors.
6. Flights. The launch file includes the authors' `rotors_gazebo.launch` and the planner node of their `simulation.launch`, without RViz and without the global planner (`perform_global_planning` is false in their file). Fixes: `rotors_description` was not built; `traj/`, where the planner writes its predictions, does not exist in the clone; the planner's input timer dies with `no attribute 'odom_rot_input'` if it starts before the first odometry message, so the network starts after it.
7. The task file for the flights differs from the current one in the repository: camera field of view 91 degrees instead of 100 (91 was the value when the planner was released, and it is what the published `camera_info` describes), radius interval of the paper, seed 128 (the value in the repository at that time), 10 maps, 4 trials.
8. A trial run on another seed (1 map, 2 trials) checked the plumbing; the judged run came after it.

## Result

### Flights, Agile-Autonomy (one run, 41 min)

| Metric | Paper | Ours |
| --- | --- | --- |
| Maps x trials | 30 x 30 | 10 x 4 |
| Success rate, goal reached without collision | 0.524 (medians of Fig. 5(a) for our maps' traversability) | 0.375 (15 of 40) |
| Goal reached, one collision allowed | not given | 0.525 (21 of 40) |
| Goal velocity, successful trials | about 3.1 m/s (Fig. 6(c)) | 3.15 m/s (2.91 to 3.37) |
| Path optimality, successful trials | 0.02 to 0.08 (Fig. 6(a)) | 0.043 |
| Processing time | 0.7 to 2.8 ms (Fig. 6(e)) | median 5.4 ms, mean 6.3 ms |
| Mission progress | 0.43 to 0.90 (Fig. 6(d)) | 0.74 (1 - relative end distance, a slightly different definition) |

```
[demo] trials 40 of 40, success rate 0.375 (paper, same traversability: 0.524), goal reached at all 0.525
[demo] successful trials: goal velocity 3.15 m/s (paper about 3.1), path optimality 0.043 (paper 0.02..0.08)
[demo] processing time 6.32 ms (paper 0.7..2.8 ms), mean progress 0.74 (1 - relative end distance)
[demo] agile RESULT: PASS
```

- The PASS is at the limit: one success fewer would be a FAIL. With 40 trials the 95 % interval of the success rate is about +-0.15.
- The paper defines success as reaching the goal without collision. The code sets `finished` when the goal is reached, even after one collision, and stops the trial at the second. With that reading the rate is 0.525. Which one was used for Fig. 5(a)? Not known.
- The paper's main observation, that success grows with traversability, is not visible here (Spearman -0.03 over 10 maps). Four trials per map are too few to test it.
- 17 trials ended at the second collision. 2 trials stopped short of the goal and ran into the 150 s limit.
- Simulation speed: 0.48 of real time over the run. The authors' world file sets 0.5, so the machine kept up. The mean processing time is raised by the two trials that ran into the time limit (18 and 22 ms).

### Environment metrics (30 + 30 maps)

| Scene | Metric | Paper, Fig. 5(c) | Ours | Verdict |
| --- | --- | --- | --- | --- |
| Indoor | Traversability, mean (range) | 12.64 (9.72 to 15.03) | 10.64 (7.43 to 13.53) | |
| Indoor | Mean absolute difference to the curve | | 1.94 (limit 0.6) | FAIL |
| Indoor | Spearman, gap size and traversability | 0.976 | 0.984 | met |
| Outdoor | Traversability, mean (range) | 8.76 (3.77 to 12.07) | 9.21 (5.73 to 13.60) | mean met, maximum above 13: FAIL |
| Outdoor | Spearman, gap size and traversability | 0.720 | 0.946 | not judged |

Output of the default command with the final image:

```
[demo] OpenGL renderer string: NVIDIA GeForce RTX 3090/PCIe/SSE2
[demo] indoor: 30 maps measured (Unity connected: True)
[demo] indoor: traversability mean 10.64 range 7.43..13.53, Spearman 0.984 | paper mean 12.64 range 9.72..15.03, Spearman 0.976
[demo] indoor: difference to the paper's curve: mean -1.936, mean absolute 1.936, max 3.336
[demo] indoor RESULT: FAIL
[demo] outdoor: 30 maps measured (Unity connected: True)
[demo] outdoor: traversability mean 9.21 range 5.73..13.60, Spearman 0.946 | paper mean 8.76 range 3.77..12.07, Spearman 0.720
[demo] outdoor RESULT: FAIL
[demo] RESULT: FAIL
```

All 60 maps were generated and measured twice, with identical values. In the first outdoor pass A* blocked map 1 after all clouds had been exported, so I stopped that container and measured the saved point clouds of all 30 maps with the corrected script. The second pass ran without interruption.

- The indoor offset is systematic. After the runs I found that a shift of about 1.1 to 1.3 in gap size (0.8 to 0.9 m in the Poisson radius) puts our maps close to the paper's curve, with a mean absolute residual of about 0.4. In the repository's history the indoor `radius_origin` was 1.5 m from October 2022 and became 2.5 m in January 2025 (commit 6de1b39). Was the figure made with radii labelled about 1 m lower than those used? Not confirmed.
- The Unity player is not the cause: release v0.0.2 gives the same values as v0.0.3 on the three indoor maps tested.
- In the paper, several outdoor maps have a low traversability at a large gap size, which the authors attribute to the bush trees. Our outdoor maps follow the gap size more closely. The ratio of bushes to red trees is fixed inside the player (issue 12) and may differ from the paper's 2:3; not checked.

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/tudelft__AvoidBench.git
cd tudelft__AvoidBench
docker build --build-arg JOBS=3 -t osrr/tudelft__avoidbench:demo .
mkdir -p out && chmod a+w out
# environment metrics, about 25 min
docker run --rm --gpus all -e NVIDIA_DRIVER_CAPABILITIES=all --shm-size=1g -v "$PWD/out:/out" osrr/tudelft__avoidbench:demo
# Agile-Autonomy: maps, trials, seed; about 41 min
docker run --rm --gpus all -e NVIDIA_DRIVER_CAPABILITIES=all --shm-size=1g -v "$PWD/out:/out" osrr/tudelft__avoidbench:demo agile 10 4 128
```

`env 3 indoor` is a quick check (3 maps). If the build cannot resolve host names, add `--network=host`.

## Limitations / notes

- Not tested: Ego-planner, MBPlanner, the contrast factor (it compares two planners) and the real-world flights.
- The flights were run once, on 10 maps. The paper uses 30 maps and 30 trials.
- An NVIDIA GPU is required: the stereo matching is CUDA only.
- Built with 3 jobs and run on 3 CPU cores of a shared machine, which may affect the processing times.
- The packages compile with `-march=native`: the image may not run on an older CPU than that of the build machine.
- No network was trained. The authors' prebuilt Docker image was not tried, to avoid a 5.6 GB download; it dates from before the current code.

## Reviewer note (2026-12-22)

- Recounted from `agile_metrics.txt`: 15 of 40 trials reach the goal without collision, 6 more with one collision. The environment metrics agree with the logs of both passes, and the criteria file is older than the first runs.
- The result stays `partial`. The PASS of the flights rests on a margin of 0.001 and on 40 trials, so it should be read as "compatible with the paper, lower on average", not as a confirmation. The plumbing check on another seed (1 map, 2 trials) reached the goal twice, both times with a collision, so it counted no success.
- The indoor offset is measured with our own driver around the authors' modules, on other random maps. A difference in our driver cannot be excluded.
- Two of three planners, the contrast factor and the real flights are not covered.
