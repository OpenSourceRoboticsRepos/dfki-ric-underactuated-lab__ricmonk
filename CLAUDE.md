# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Overview

RicMonk (ICRA 2024, Grama et al.): an open-source three-link underactuated brachiation robot (support arm, tail, swing arm; two QDD motors on tail and swing arm, passive grippers). The repo contains hardware docs (CAD, BOM), a Drake-based software pipeline (trajectory optimisation + trajectory stabilisation in simulation), Raspberry-Pi hardware scripts, and recorded data.

Brachiation is split into four atomic behaviours: **ZB** (zero->back), **ZF** (zero->front), **BF** (back->front), **FB** (front->back). Fixed-base model: the support arm is a passive revolute joint on the bar. State `x = [theta1 (arm1, passive), theta2 (tail), phi (swing arm rel. tail), dots]`, input `u = [tau_tail, tau_phi]`. The swing-arm absolute angle is `theta3 = theta2 + phi`; gripper position via `utilities/utils.forward_kinematics(theta1, theta3, "arm")` (link length 0.314645 m). Ladder bar distance 0.34 m.

## Layout

```
data/simulation_models/finalRicMonkCurrent.urdf (+ meshes)  robot model used by both pipelines
data/trajectories/direct_collocation/{ZB,ZF,BF,FB}/          optimised trajectories: <M>_traj.csv (used by the controllers),
                                                             <M>_ref_traj.csv (warm start for trajopt), hyperparameters_<M>.txt
data/trajectories/closed_loop/<M>_{tvlqr,pid}.csv            simulated closed-loop results (Sep 2023)
data/simulation/<M>_<ctrl>/<date>/                           plots of those simulations
results/{single,multiple}Brachiation_tvlqr/*/measured.csv   recorded HARDWARE runs (state_machine_flag==1 during swing)
software/python/utilities/        utils.py (FK/IK, save_trajectory, create_acromonk_plant, drake_visualizer), utils_plot.py, utils_polynomials.py
software/python/simulation/behavior_generation/trajectory_optimization/
    simulateTrajOpt.py            interactive: asks maneuver + ladder distance; DirectCollocation (SNOPT), warm-started from <M>_ref_traj.csv
    direct_collocation/trajopt_utils.py   constraints/costs + per-maneuver hyperparameters (traj_opt_hyper)
software/python/simulation/behavior_control/
    trajStabilization.py          interactive: asks maneuver + controller (tvlqr|pid); TVLQR gains (Q,R,Qf) hard-coded per maneuver
    controllers/tvlqr/tvlqr_utils.py, controllers/pid/pid_utils.py
software/python/realSystemTests/  hardware-only (moteus motors, IMU on Raspberry Pi)
```

Scripts resolve paths by walking up a fixed number of directories from the CWD (`generate_path(..., up_directory)`), so they must be run from their own directory. They **overwrite** `data/trajectories/...` outputs and write plots to `results/simulation/`. They call `plt.show()` and start a Meshcat server (port 7000); use `MPLBACKEND=Agg` when headless.

## Environment notes

- Needs Drake ~1.21 (Sep 2023) with SNOPT (pip wheel includes it), pandas 2.0.3, **numpy < 1.24** (`utils.save_data` does `np.vstack(dict.values())`).
- Drake 1.21 wheels fail to import on glibc 2.41 (Debian 13: "cannot enable executable stack" for libmosek); use Debian 12 / Ubuntu 22.04. Needs libx11-6 libsm6 libxt6 libglib2.0-0.

## Docker (replication)

```bash
docker build --progress=plain -t osrr/dfki-ric-underactuated-lab__ricmonk:demo .
docker run --rm --name osrr_ricmonk osrr/dfki-ric-underactuated-lab__ricmonk:demo          # full headless demo
docker run --rm --name osrr_ricmonk -e DEMO_STAGES=1 osrr/dfki-ric-underactuated-lab__ricmonk:demo   # only stabilisation
docker run --rm --name osrr_ricmonk -e DEMO_OUT=/out -v $PWD/out:/out osrr/dfki-ric-underactuated-lab__ricmonk:demo  # keep CSV/PDF
```

`docker/demo/run_demo.py` drives the unmodified upstream scripts through stdin and evaluates their CSVs:
1. TVLQR + PID stabilisation of the bundled trajectories, compared with the bundled closed-loop CSVs;
2. trajectory optimisation of ZB/ZF/BF/FB, compared with bundled trajectories;
3. TVLQR on the new trajectories;
4. hardware logs in `results/` (tracking RMSE, mechanical energy, CoT vs paper Table III).
Prints `[demo] RESULT: PASS|FAIL` (PASS = all 4 trajopts solve and TVLQR brings the gripper within 3 cm of the planned catch point on the bundled trajectories). CPU only.

<!-- osrr-prebuilt-image -->
- Prebuilt image (instead of building): the fork's GitHub Actions workflow (`.github/workflows/osrr-docker.yml`)
  builds this Dockerfile on every push to `osrr-replication` and publishes it as a public package (linux/amd64):
  `docker pull ghcr.io/opensourceroboticsrepos/dfki-ric-underactuated-lab__ricmonk:demo`
  `docker tag ghcr.io/opensourceroboticsrepos/dfki-ric-underactuated-lab__ricmonk:demo osrr/dfki-ric-underactuated-lab__ricmonk:demo`
  then use the same `docker run` command as above. The demo itself still runs locally (data/GPU as noted above).
