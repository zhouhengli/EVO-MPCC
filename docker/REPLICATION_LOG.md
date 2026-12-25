---
venue: ICRA
year: 2025
repo: zhouhengli__VPMPCC
url: https://github.com/zhouhengli/EVO-MPCC
commit: 8db9b70
paper: A Data-Driven Aggressive Autonomous Racing Framework Utilizing Local Trajectory Planning with Velocity Prediction
languages: C++, Python
ros: ROS 1 Noetic
upstream_docker: "no Dockerfile; README gives a prebuilt image on Google Drive (3.2 GB, not used) and steps from ros:noetic-robot-focal (followed)"
replication_files: Dockerfile, docker/run_demo.sh, docker/demo/{package.xml,CMakeLists.txt,race.launch,lap_monitor.py,timed_planner.py,sim_clock.py,make_variant.py}
base_image: ros:noetic-robot-focal
gpu_required: "no"
data: bundled (map, track wheV1racing with reference velocity profile, tuned parameters)
demo: "closed-loop race in the authors' simulator with the parameters of the ICRA paper: one first lap and 25 flying laps, compared with Tables II and III"
run_command: "docker build -t vpmpcc:demo . && docker run --rm --cpus=2 vpmpcc:demo"
result: success
result_detail: "25 flying laps without collision in both full runs, mean lap 16.213 s and 16.210 s (paper, simulation: 16.12 s, +0.6 %); 16.203 s with the simulated clock at half speed; the released reference line gives the paper's vehicle limits exactly (62.8 m, 15.88 s, 3.95 m/s, 9.16 m/s); MPC solve 7.2-7.8 ms (paper 7.04 ms). Not reproduced: the MPCC baseline (not released; our approximation hits the wall in the first corner), the Bayesian optimisation (not released) and the real car"
fixes: "ROS packages from packages.ros.org; numpy, scipy and matplotlib pinned; workspace rebuilt instead of the tracked build/ and devel/; launch without RViz that selects BO_params_icra (the default is BO_params_OT); start signal sent by a script; no upstream file edited"
image_size: 2.95 GB
build_minutes: 2
work_minutes: 45
date: "2026-12-24"
---

## Summary

Success. The repository, now called EVO-MPCC, still holds the ICRA 2025 method. With the parameter file of that paper, the car drives
25 laps in the authors' simulator without touching a wall. The mean lap is 16.21 s; the paper reports 16.12 s in simulation (Table II).
Two full runs agree within 0.003 s, and a run at half speed gives the same lap time, so the result does not depend on the speed of the computer.

The comparison with standard MPCC could not be repeated, because the authors' MPCC is not in the repository. The Bayesian optimisation
that found the parameters is not there either, and the experiments on the real car are out of reach.

## Repository

- `src/evo-mpcc_planner`: the planner, in Python with CasADi and IPOPT. `src/f1tenth_simulator`: the simulator (single-track model, Pacejka tyres).
- `params/mpc/BO_params_icra.json`: the ICRA paper. Its values are the paper's optimal parameters
  [6, 3, 6, 3.9, 1, 19.0, 28, 15.7, 0.3] (Section V-B) with more digits. `BO_params_LTM` and `BO_params_OT` belong to the later EVO-MPCC paper.
- The mode follows from the parameter file: `overtaking: false` gives EVO-RVT, which the README identifies with VPMPCC.
- One branch, no tags or releases, one closed issue and one merged pull request, both about a missing file path (24 December 2026).
- The first code release (commit a140175, September 2025) has the same VPMPCC cost, parameters, track, tyre data and simulator source.
  The later changes add the overtaking mode and a velocity scale, which is 1.0 for the ICRA file.

## Steps

1. Read the paper (arXiv v3, text and page images of the tables), the code, the history and the issues.
2. Checked the released reference line before any run: 62.81 m, 15.88 s, mean 3.95 m/s, maximum 9.16 m/s. This is the "vehicle limits" row of Table III.
3. Wrote the pass criterion before the first run. All four are needed:
   - reference line 62.8 m and 15.88 s, within 0.5 %;
   - 25 consecutive flying laps without a wall collision (Table III has 25 laps);
   - mean flying lap within 5 % of 16.12 s (Table II, proposed OFR, simulation);
   - mean solve time below the control period of 25 ms.
4. Built the image from the README's own steps. The build worked the first time.
5. Two trial runs with one lap failed because of our own scripts, and were corrected:
   - `pbl_sim.launch` uses the argument `map_name` without declaring it. This works from the command line, as upstream does, but an
     include needs `pass_all_args`.
   - `/tracked_pose` has no time stamp, so the lap timer now uses the odometry message, which carries the same pose with a stamp.
6. Ran the full demo twice, once more with a simulated clock at half speed, and three comparison runs. The criterion was not changed.

## Result

| | Paper | Run 1 | Run 2 | Half speed (5 laps) |
| --- | --- | --- | --- | --- |
| Mean lap, simulation (Table II) | 16.12 s | 16.213 s | 16.210 s | 16.203 s |
| Spread of the laps (std) | - | 0.015 s | 0.013 s | 0.008 s |
| Laps without collision | 25 (car) | 25 | 25 | 5 |
| Mean projected velocity | 3.68 m/s (car) | 3.87 m/s | 3.87 m/s | 3.88 m/s |
| Share of vehicle limits | 93.18 % (car) | 97.96 % | 97.98 % | 98.02 % |
| Maximum speed | 6.39 m/s (car) | 7.03 m/s | 7.02 m/s | 7.02 m/s |
| Mean solve time | 7.04 ms (car's computer) | 7.76 ms | 7.23 ms | 7.45 ms |

The values marked "car" come from the real vehicle (mean lap 17.05 s), so a faster lap in simulation is expected: the paper also has
16.12 s in simulation. Solve times were measured on a busy computer and are only indicative. All MPC solves converged.

```
[demo] reference line 62.81 m (paper 62.8), its velocity profile 15.88 s (paper 15.88)
[demo] max speed 7.03 m/s, max distance to reference 0.206 m, max |slip| 0.139 rad, pose 100.0 Hz (longest gap 0.024 s), last position (11.75, 7.57)
[demo] 25 flying laps: mean 16.213 s, std 0.015, min 16.175, max 16.238 (paper: 16.12 simulation, 17.05 car)
[demo] mean projected velocity 3.87 m/s, 97.96 % of the vehicle limits (paper, car: 3.68, 93.18 %)
[demo] wall collisions: 0
[demo] 16941 MPC solves: mean 7.76 ms, std 3.13, max 27.3 (paper: 7.04 ms, std 4.64); 0 not converged
[demo] checks: {'reference': True, 'all_laps_no_collision': True, 'lap_time': True, 'real_time': True}
[demo] RESULT: PASS
```

Comparison runs, outside the criterion:

- **Velocity term off** (`MODE=no_vp`, q_v = 0, everything else as in the paper): the car hits the wall about one second after the start.
  The parameters were tuned with the term on, so this shows that the planner needs it, not that a tuned MPCC would fail.
- **MPCC** (`MODE=mpcc`, the parameters printed in Section V-B, centreline as reference): the car hits the wall in the first corner, at normal and
  at half speed. It does the same when v_p is forced equal to v, as the paper describes MPCC. The paper's MPCC completes laps (30.44 s on the car).
  Our version runs inside the authors' VPMPCC code and is only an approximation, so this says nothing about their baseline.

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/zhouhengli__VPMPCC.git
cd zhouhengli__VPMPCC
docker build -t vpmpcc:demo .
docker run --rm --cpus=2 vpmpcc:demo                               # 1 + 25 laps, about 8 minutes
docker run --rm --cpus=2 -e RTF=0.5 -e LAPS=5 vpmpcc:demo          # simulated clock, half speed
docker run --rm --cpus=2 -e MODE=no_vp -e LAPS=3 vpmpcc:demo       # velocity term off
docker run --rm --cpus=2 -e MODE=mpcc -e LAPS=3 vpmpcc:demo        # approximate MPCC
```

`-e DEMO_OUT=<dir>` with a mounted folder keeps the trajectory, the solver times and a summary.

## README steps on a clean clone

Checked on 24 December 2026 in `ros:noetic-robot-focal`, without a screen (RViz cannot open there, but the other nodes run):

- `setup_env.sh` installs everything that is needed.
- The compiled files in `build/` and `devel/` work as they are, because the README mounts the clone at the same path (`/home/ddrx/f1tenth_ws`).
- `sim_setup.sh -n mapwheV1` and `ddrx_nmpcc.launch` start, and the car drives with the default file (`BO_params_OT`). With `params_file: "BO_params_icra"`
  a flying lap takes 16.21 s without collision, as in our image.

## Limitations / notes

- Not covered: the Bayesian optimisation and its ablations (Table II, other rows; MATLAB `bayesopt`, not released), MPCC and VTAPP (Table III, not released),
  and the real car.
- The paper does not say how the 16.12 s were timed. We time from one crossing of the start of the reference line to the next. The first lap, which begins
  about 2.7 m after the standing start, takes 16.09-16.12 s; the flying laps take 16.18-16.25 s. Both are within 1 % of the paper.
- The paper used ROS Melodic on Ubuntu 18.04 for its simulations; the released code is for Noetic.
- Equation (5) divides q_v by v_Δ,max = 10 m/s, outside the square. The code divides the error by 10 inside the square, so for the same q_v its term is ten times
  smaller than in the printed equation. The released code with the printed parameters gives the paper's lap time, so the code is probably what was used.
- The MPCC parameters printed in the paper (for example gamma = 39.0) lie outside the search bounds printed in Section V-A (gamma at most 10). Those bounds are given for VPMPCC, so MPCC probably had its own.
- `ddrx_unified_params.yaml` selects `BO_params_OT`. For the ICRA paper, `params_file` has to be set to `BO_params_icra`; the README explains the files.
- The demo was run with 2 CPUs. In some runs the planner prints a "publish() to a closed topic" traceback when it is stopped after the last lap. It is harmless.

## Reviewer note (2026-12-24)

- Lap times recomputed from the recorded trajectories with an own finish line at another place of the track: 25 laps in each full run, mean 16.212 and 16.210 s, no jump in the positions; 16.204 s at half speed. The mean solve times agree too.
- The values 16.12 s (Table II, proposed), 15.88 s and 9.16 m/s (vehicle limits, Table III) were read in the paper, and `BO_params_icra.json` holds the parameters printed there.
- Success refers to the paper's method in simulation. Its comparison with MPCC and the Bayesian optimisation were not reproduced.
