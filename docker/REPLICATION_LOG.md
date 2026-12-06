---
venue: RAL
year: 2018
repo: ethz-adrl__towr
url: https://github.com/ethz-adrl/towr
commit: d6c6787
paper: Gait and Trajectory Optimization for Legged Systems Through Phase-Based End-Effector Parameterization
languages: C++ (MATLAB auxiliary scripts)
ros: none (optional ROS 1 wrapper towr_ros not built)
upstream_docker: none
replication_files: CLAUDE.md, Dockerfile, docker/towr_demo.cc, docker/CMakeLists.txt, docker/run_demo.sh
base_image: ubuntu:20.04
gpu_required: "no"
data: none
demo: upstream gtest + hopper example, then 11 IPOPT gait/trajectory optimizations (monoped, biped, HyQ, ANYmal; flat, block, stairs, gap, slope; with/without phase-duration optimization) verified for feasibility
run_command: docker build --progress=plain -t osrr/ethz-adrl__towr:demo . && docker run --rm --name osrr_towr osrr/ethz-adrl__towr:demo
result: success
result_detail: towr-test 4/4 passed; hopper example "Optimal Solution Found" in 6 iters; 11/11 robot/terrain scenarios solved (IPOPT status 0, max viol <= 2.5e-5, goal xy reached, feet on terrain), 0.1-1.2 s each (gap with timing optimization 13.9 s)
fixes: none in upstream code; ifopt 2.0.7 built from source (not in Ubuntu apt); demo linked via CMake find_package(towr) since raw g++ link of pkg-config ipopt flags failed (missing -lblas/-llapack dev symlinks)
image_size: 1.82 GB
build_minutes: 2
work_minutes: 25
date: "2026-12-05"
---

## Summary

TOWR, the ETH ADRL C++ library for phase-based gait and trajectory optimization of legged robots, builds cleanly on Ubuntu 20.04 with apt IPOPT 3.11.9 and ifopt 2.0.7 from source. The upstream unit tests pass, the upstream hopper example finds an optimal solution, and a replication demo solves 11 problems for all four bundled robot models on five terrains. Four of them also optimize the phase durations (gait timing), which is the paper's main contribution. Every solution is checked for IPOPT success, constraint feasibility, goal reaching and foot/terrain contact consistency. CPU only, about 20 s.

## Repository

- `towr/`: core library (CMake/catkin), the hopper example `test/hopper_example.cc` and gtest unit tests.
- `towr_ros/`: ROS 1 wrapper with an interactive ncurses/xterm keyboard UI and rviz visualization through `xpp`. It is interactive and needs a GUI, so it is not replicated.
- `towr/matlab/`: helper derivation and plotting scripts (not needed).
- There are no upstream Docker files. HEAD is d6c6787 (2021-03-29).

## Steps

1. Read the README, `towr/CMakeLists.txt`, `test/hopper_example.cc` and `towr_ros/src/towr_ros_app.cc`, which shows how gaits are set up with GaitGenerator and how IPOPT is configured.
2. Wrote the `Dockerfile`: `ubuntu:20.04`, `coinor-libipopt-dev libeigen3-dev libgtest-dev cmake`, ifopt tag 2.0.7 (contemporary with towr 1.x; towr needs ifopt >= 2.0.1) built and installed from source, then towr built with its unmodified CMakeLists (Release) and installed. GTest targets were found, so `towr-test` was built as well.
3. Wrote `docker/towr_demo.cc`, modelled on `towr_ros_app.cc`: nominal stance initial state, GaitGenerator combos, `OptimizePhaseDurations()` on/off, MUMPS, exact Jacobians. For each scenario it reports IPOPT status, iterations, time, max constraint violation, final base x,y error, max contact-foot height error versus terrain, and the optimized phase durations of foot 0.
4. First build: linking the demo with a raw `g++ ... $(pkg-config --libs ipopt)` failed (`cannot find -lblas / -llapack / -lgfortran`, because the Ubuntu ipopt `.pc` lists libraries whose dev symlinks are not installed). Switched to `docker/CMakeLists.txt` with `find_package(towr)` + `towr::towr ifopt::ifopt_ipopt`, which is the usage documented in the README. That works.
5. First run: all 11 IPOPT solves returned status 0, but 7 were flagged FAILED by my 3-D goal check. The cause is that towr constrains only the final base x,y (`bounds_final_lin_pos_ = {X,Y}`) and leaves z free by design. Changed the check to an x,y error < 1 cm. Rerun: 11/11 OK.

## Result

```
[demo] === 1/3 upstream unit tests (towr-test: dynamic model/constraint derivatives) ===
[  PASSED  ] 4 tests.
[demo] === 2/3 upstream example (towr-example: one-legged hopper, IPOPT) ===
Number of Iterations....: 6
EXIT: Optimal Solution Found.
[demo] hopper example OK
[demo] === 3/3 gait + trajectory optimization over robots and terrains ===
[demo] monoped_hop_flat       robot=Monoped ee=1 vars= 407 cons= 473 | ipopt_status=0 iters=  9 time= 0.110s | max_viol=1.4e-12 goal_xy_err=0.000m ... | OK
[demo] monoped_hop_flat_optT  robot=Monoped ee=1 vars= 415 cons= 474 | ipopt_status=0 iters= 15 time= 0.291s | max_viol=9.1e-09 ... ee0 phases[s]: 0.50 0.23 0.26 0.21 0.27 0.20 0.22 0.23 0.30 | OK
[demo] biped_walk_flat        robot=Biped   ee=2 ... iters= 15 time= 0.206s | max_viol=1.1e-12 ... | OK
[demo] biped_walk_flat_optT   robot=Biped   ee=2 ... iters= 19 time= 0.723s | max_viol=1.3e-05 ... | OK
[demo] hyq_walk_flat          robot=Hyq     ee=4 ... iters=  9 time= 0.194s | max_viol=2.8e-09 ... | OK
[demo] hyq_trot_flat_optT     robot=Hyq     ee=4 ... iters= 15 time= 0.922s | max_viol=8.6e-08 ... | OK
[demo] anymal_walk_flat       robot=Anymal  ee=4 ... iters= 12 time= 0.248s | max_viol=1.4e-12 ... | OK
[demo] hyq_block_C0           robot=Hyq     ee=4 ... iters= 22 time= 0.471s | max_viol=4.2e-06 ... base_end=(1.50,0.00,1.04) | OK
[demo] hyq_stairs_C0          robot=Hyq     ee=4 ... iters= 16 time= 0.445s | max_viol=4.2e-08 ... base_end=(2.00,0.00,0.96) | OK
[demo] hyq_gap_C0_optT        robot=Hyq     ee=4 ... iters=141 time=13.854s | max_viol=2.5e-05 ... ee0 phases[s]: 0.23 0.38 0.22 0.24 0.24 0.24 0.25 0.24 0.35 | OK
[demo] biped_slope_C0         robot=Biped   ee=2 ... iters= 52 time= 1.204s | max_viol=3.4e-10 ... base_end=(2.00,0.00,1.23) | OK
[demo] 11/11 scenarios solved and verified
[demo] RESULT: PASS
[demo] OVERALL RESULT: PASS
```
(lines shortened; the full output is in the scratch dir `run.log`.)

Flat-ground solves take 0.1 to 0.9 s with MUMPS. The paper reports < 100 ms for some cases with the HSL MA57 solver, which is licensed and not used here. The order of magnitude is consistent.

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/ethz-adrl__towr.git
cd ethz-adrl__towr
docker build --progress=plain -t osrr/ethz-adrl__towr:demo .
docker run --rm --name osrr_towr osrr/ethz-adrl__towr:demo
```

## Limitations / notes

- The ROS wrapper `towr_ros` (keyboard xterm UI, rviz/xpp visualization, rosbag output) was not built or run. It is interactive and GUI-based, and the core method is fully exercised without it.
- MUMPS is used instead of HSL MA27/MA57 (licensed), so timings are slower than the paper's.
- The demo verifies feasibility and consistency of the solutions, not a numeric comparison against the paper's figures (the paper gives no tabular benchmark to match).
- No GPU used; none needed.
