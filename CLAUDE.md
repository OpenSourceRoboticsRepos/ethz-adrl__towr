# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Overview

TOWR — Trajectory Optimization for Walking Robots (Winkler et al., "Gait and Trajectory Optimization for Legged Systems Through Phase-Based End-Effector Parameterization", RA-L 2018). A light-weight C++11 library that formulates legged-robot motion planning as a nonlinear program (NLP) over a single-rigid-body dynamics model, with **phase-based end-effector parameterization**: each foot alternates stance/swing phases whose durations can themselves be optimization variables, so gait timing and trajectory are optimized together. Problems are modelled with [ifopt] and solved with IPOPT (or SNOPT).

Two packages:
- `towr/` — core library (pure CMake, also a catkin package). Depends only on Eigen + ifopt (+ IPOPT for the example).
- `towr_ros/` — ROS 1 (catkin) wrapper: ncurses keyboard UI in xterm (`towr_user_interface`), app node (`towr_ros_app.cc`), rviz visualization via `xpp`, rosbag output. Interactive; not built in Docker.
- `towr/matlab/` — auxiliary MATLAB scripts (derivations, rosbag plotting); not needed to run anything.

## Architecture (towr/)

- `include/towr/nlp_formulation.h`, `src/nlp_formulation.cc` — `NlpFormulation` assembles variable sets, constraints and costs from `Parameters` (`terrain_`, `model_`, `initial_base_`, `initial_ee_W_`, `final_base_`, `params_`). Entry points: `GetVariableSets(SplineHolder&)`, `GetConstraints(...)`, `GetCosts()`.
- `parameters.h/.cc` — discretization, constraint list, `ee_phase_durations_`, `ee_in_contact_at_start_`, `OptimizePhaseDurations()`; final base constrains only x,y position (`bounds_final_lin_pos_ = {X,Y}`).
- `variables/` — base nodes (Hermite splines), phase-based EE motion/force nodes (`nodes_variables_phase_based`), `phase_durations`; `SplineHolder` exposes the solution as splines (`base_linear_`, `base_angular_`, `ee_motion_`, `ee_force_`, `phase_durations_`).
- `constraints/` — dynamic (single rigid body), range of motion, terrain, force (friction cone / unilateral), swing, base motion, total duration, spline acceleration.
- `models/` — `RobotModel::{Monoped, Biped, Hyq, Anymal}` (kinematic box + dynamic model) in `models/examples/`.
- `terrain/` — `HeightMap::MakeTerrain({FlatID, BlockID, StairsID, GapID, SlopeID, ChimneyID, ChimneyLRID})`.
- `initialization/` — `GaitGenerator::MakeGaitGenerator(n_ee)`, `SetCombo(C0..C4)` gives initial phase durations (walk/trot/pace/bound/hop...).
- `test/hopper_example.cc` — minimal example (`towr-example`); `test/dynamic_*_test.cc` — gtest unit tests (`towr-test`, built only if GTest targets are found).

## Build (native)

```bash
# deps: cmake, libeigen3-dev, coinor-libipopt-dev, ifopt (>=2.0.1, built from source)
cd towr && cmake -B build -DCMAKE_BUILD_TYPE=Release && cmake --build build
./build/towr-example   # hopper; ./build/towr-test if gtest present
```
ROS: put `ifopt` and `towr` in a catkin workspace, `catkin_make_isolated`, `roslaunch towr_ros towr_ros.launch`, press `o` in the xterm.

## Docker (replication)

Added files (untracked): `Dockerfile`, `CLAUDE.md`, `docker/towr_demo.cc`, `docker/CMakeLists.txt`, `docker/run_demo.sh`.

```bash
docker build --progress=plain -t osrr/ethz-adrl__towr:demo .
docker run --rm --name osrr_towr osrr/ethz-adrl__towr:demo
```
- Base `ubuntu:20.04`, apt IPOPT 3.11.9 (MUMPS), ifopt 2.0.7 from source, towr built with its unmodified CMakeLists (example + gtest), installed to `/usr/local`.
- `docker/towr_demo.cc` is built against the installed `towr::towr` package (`find_package(towr)`) and solves 11 scenarios (monoped/biped/HyQ/ANYmal; flat/block/stairs/gap/slope; with and without phase-duration optimization), checking IPOPT status, constraint violation < 1e-3, final base x,y at goal, feet on terrain during contact.
- `docker/run_demo.sh` (default CMD) runs `towr-test`, `towr-example`, `towr-demo`; ends with `[demo] OVERALL RESULT: PASS|FAIL`. CPU only, ~20 s.

<!-- osrr-prebuilt-image -->
- Prebuilt image (instead of building): the fork's GitHub Actions workflow (`.github/workflows/osrr-docker.yml`)
  builds this Dockerfile on every push to `osrr-replication` and publishes it as a public package (linux/amd64):
  `docker pull ghcr.io/opensourceroboticsrepos/ethz-adrl__towr:demo`
  `docker tag ghcr.io/opensourceroboticsrepos/ethz-adrl__towr:demo osrr/ethz-adrl__towr:demo`
  then use the same `docker run` command as above. The demo itself still runs locally (data/GPU as noted above).
