# glim-dev: GLIM without ROS, on fastmq

[GLIM](https://github.com/koide3/glim) (Koide et al., *GLIM: 3D Range-Inertial Localization and Mapping with
GPU-Accelerated Scan Matching Factors*, RAS 2024, [arXiv 2407.10344](https://arxiv.org/abs/2407.10344)) built and run
without ROS. It is the reference back end of the lio pipeline (slam-dev `docs/lio_design.md`, L5). GLIM's library and
modules are compiled unchanged. `glim_fastmq` feeds them from the lio topics and does what `glim_ros` does:
- the same modules and order: preprocessing, odometry, sub mapping, global mapping;
- the same throttle, end of sequence and output.

The sensors come over [fastmq](https://github.com/waxz/fastmq) shared-memory topics, replayed from a LID1 recording
(any ROS 1 / ROS 2 bag, converted without ROS).

## Reproduction check (Newer College 2021, OS0-128, GLIM's stock GPU configuration)

ATE RMSE (m), SE(3) alignment, the estimated IMU pose against the ground truth directly (the paper's protocol, see
below). GLIM: three runs each (GPU, multi-threaded: runs differ slightly).

| | quad-easy: paper | ours | math-hard: paper | ours |
|---|---|---|---|---|
| FAST-LIO2 (fastlio-dev) | 0.068 | 0.0689 | 0.058 | 0.0593 |
| GLIM odometry | 0.070 | 0.0704 (0.0703–0.0706) | 0.064 | 0.0606 (0.048–0.071) |
| GLIM + global mapping | 0.070 | **0.0691** (0.0691–0.0692) | 0.048 | **0.0478** (0.0471–0.0491) |

Paper values: its Table V (and Table VIII for the odometry alone). Speed with the RTX 3070: quad-easy (198 s)
in 32 s, math-hard (244 s) in 44 s. Results under [`results/`](results).

**The frame.** Newer College's ground truth is said to be the base frame. Moving the estimate there with the lever
arm from the halo URDF makes both systems worse on math-hard (FAST-LIO2 0.078 m, GLIM 0.068 m), while comparing the IMU
directly gives the published numbers. A translation fitted to minimise ATE, on two sequences and with both systems,
puts the ground truth's origin at about (0.00, 0.015, −0.08) m in the IMU frame. The URDF's base would be at
(0.053, 0.012, −0.059) m. The ground truth's frame is still open.

## Build (everything from source)

Structure after [waxz/cmake-template](https://github.com/waxz/cmake-template). At configure time each dependency is
built from source into `build/_superbuild/<name>`, checked by hash:
- Eigen 3.4.0;
- Boost 1.86.0 (serialization, filesystem, graph, timer, ...);
- fmt 11.1.4 and spdlog 1.15.3;
- GTSAM 4.3a0 (GLIM's documented version; its `-Werror` dropped: GCC 16 warns falsely inside Eigen);
- gtsam_points at `8e94654`, with CUDA when `nvcc` is found;
- GLIM at `1a197c9`, without viewer, OpenCV or ROS;
- fastmq at `8a7b10f`, or `../fastmq` when present.

```
cmake -P cmake/build.cmake -- -S . -B build      # -> build/bin/glim_fastmq, build/bin/loader3d
```

CUDA: nvcc 13.1 with GCC 15 as its host compiler (`GLIM_REF_CUDA_HOST_COMPILER`), for this machine's GPU
(`GLIM_REF_CUDA_ARCH=native`). Without CUDA (`-DGLIM_REF_CUDA=OFF`), use `config/cpu`.

## Run

```
build/bin/glim_fastmq --config config/gpu --prefix lio --out out/
build/bin/loader3d my.lid --prefix lio --speed 0      # 0: as fast as GLIM takes it
```

- **Configurations:**
  - `config/gpu`: GLIM's stock configuration, as in its paper.
  - `config/cpu`: its documented CPU variant (CPU odometry, pass-through sub mapping, pose-graph global mapping).
  - `config/gpu_*`: variants of `config/gpu` from the Newer College experiments (slam-dev `docs/glim_lessons.md`):
    `gpu_adaptive` (odometry voxels from 0.1 m near to 0.5 m far, by range 1-13 m), `gpu_fine` (0.1 m voxels, 0.25 m input
    downsampling), `gpu_2024` (loose initialisation, voxels up to 0.25 m), `gpu_near1` (points under 1 m dropped),
    `gpu_ncdfile` (the dataset file's lidar-IMU extrinsic; use with `--extrinsic config`).
- **Options:** `--odometry-only` (no mapping), `--imu-offset S` (added to the IMU stamps), `--pub OUT` (live poses, scans and
  diagnostics on fastmq, as lio_ref publishes them).
- **Extrinsic:** the recording's T_imu_lidar is inverted into `T_lidar_imu` in the run's copy of the configuration
  (`out/config`). `--extrinsic config` keeps the file's value.
- **Outputs:** in `out/dump`, GLIM's own save:
  - `odom_imu.txt`: the odometry alone (TUM);
  - `traj_imu.txt`: after the global optimisation (TUM);
  - the sub maps and the factor graph.

Scoring: slam-dev's `lio/tools/eval_ref.py --kind glim` (both trajectories; `--no-lever-arm` for the paper's protocol).

## Licence

MIT ([LICENSE](LICENSE)), as GLIM and gtsam_points. `third_party/lio` is MIT.
