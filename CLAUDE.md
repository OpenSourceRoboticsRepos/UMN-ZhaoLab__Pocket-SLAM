# CLAUDE.md

Guidance for working in this repository.

## What it is

Pocket-SLAM (ICRA 2026, arXiv 2606.24796): stereo 3D Gaussian Splatting SLAM. It is LSG-SLAM (which
is built on SplaTAM) plus a pruning step that keeps, per 16x16 pixel tile of the current view, a
number of Gaussians that depends on the gradients seen in tracking. The aim is less GPU memory at
similar trajectory error and image quality. Python 3.10, PyTorch 1.12.1, CUDA 11.6, no ROS.

No neural network is trained: every optimiser works on the Gaussians or the camera pose. Networks
are used with released weights (SuperPoint + LightGlue, TransVPR, IGEV-Stereo, AlexNet for LPIPS).

## Pipeline

1. `tools/euroc_parser/operate_euroc_data.py`: rectification, poses (`traj.txt`), TransVPR features,
   IGEV depth. The sequence and the steps are constants in the file.
   `tools/euroc_parser/generate_igev_depth.py` computes only the depth and can continue.
2. `scripts/splatam.py <config>`: odometry and mapping of one chunk (200 images, stride 5 = 40
   frames). Tracking 50 iterations, mapping 100; `pocket_slam` in the config switches the pruning.
3. `scripts/loop_closure.py <config>`: finds loops and registers each pair with a two-frame run.
4. `tools/loop_closure/pose_graph_part_optim.py`: GTSAM pose graph (ATE), then 5000 iterations of map
   refinement per chunk (PSNR, MS-SSIM, LPIPS).

`run_lsg_pipeline_v2.py` calls 2 to 4 for the baseline and the method;
`reproduce_v2_lsg_baseline_vs_pocket.py` adds the check of the inputs and the result table.
Pruning: `compute_tile_budgets` and `pocket_slam_prune` in `utils/slam_external.py`, called at the end
of the mapping of each frame in `scripts/splatam.py`.

Run every script from the repository root: weights and configs are found by relative paths, and results
go into folders of the root.

## Docker

- `Dockerfile`: builds the CUDA rasteriser in `nvidia/cuda:11.6.2-cudnn8-devel-ubuntu20.04`, final image
  on `ubuntu:20.04`; includes the released weights. Do not publish the image (SuperPoint weights, Inria
  rasteriser licence).
- `docker/run_demo.sh`: default command; data in `/data/euroc`, results in `/work/<sequence>`.
- `docker/fetch_euroc.py` (V2_01_easy, 0.9 GB), `docker/bag_to_asl.py` (rosbag to ASL folders),
  `docker/prepare_euroc.py` (step 1), `docker/run_pipeline.py` (steps 2 to 4 for one method, with logs
  and `docker/peak_memory.py` around each script), `docker/measure.py` (all numbers),
  `docker/check_result.py` (comparison and PASS/FAIL).

```bash
docker build -t pocket-slam:demo .
docker run --rm --gpus all --shm-size=2g --user "$(id -u):$(id -g)" \
  -v "$PWD/data:/data" -v "$PWD/work:/work" pocket-slam:demo
```

An NVIDIA GPU is needed for everything but `STEPS="fetch cpu"`; there is no CPU path for the rasteriser.
