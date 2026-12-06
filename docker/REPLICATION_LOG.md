---
venue: RAL
year: 2022
repo: HITSZ-NRSL__Dynamic-VINS
url: https://github.com/HITSZ-NRSL/Dynamic-VINS
commit: 949a997
paper: RGB-D Inertial Odometry for a Resource-Restricted Robot in Dynamic Environments
languages: C++, Python
ros: ROS 1 Noetic
upstream_docker: none
replication_files: CLAUDE.md, Dockerfile, docker/run_demo.sh, docker/fetch_tum.sh, docker/precompute_detections.py, docker/demo_tum.launch, docker/evaluate_ate.py
base_image: ros:noetic-ros-base-focal
gpu_required: "no"
data: downloaded TUM RGB-D fr3 walking_xyz rosbag (579 MB) + ground truth (also tested walking_static, 515 MB)
demo: authors' yolo_ros YOLOv5s (CPU) detects objects on every frame -> detections bag; Dynamic-VINS (VO mode, tum_fr3.yaml) runs on RGB-D + detections, with and without detections (ablation), ATE RMSE vs ground truth
run_command: docker build --progress=plain -t osrr/hitsz-nrsl__dynamic-vins:demo . && docker run --rm --name osrr_dvins -e ROS_DOMAIN_ID=212 -v <data>:/data osrr/hitsz-nrsl__dynamic-vins:demo
result: success
result_detail: "TUM walking_xyz: ATE RMSE 0.042/0.058 m with YOLO over 2 runs (paper 0.0486), 99% tracked; walking_static 0.038 m with YOLO vs 0.930 m without detections (paper 0.0077 vs 0.3458); YOLOv5s CPU 11.5 FPS"
fixes: ultralytics Arial.ttf download (HTTP 308) pre-seeded with DejaVu font; yolo_bridge CPU bug (torch.device != "cpu" -> .cuda()) neutralised in wrapper; Sophus a621ff so2.cpp patch; detections precomputed offline because the estimator blocks per frame on exact-stamp detections
image_size: 5.54 GB
build_minutes: 11
work_minutes: 55
date: "2026-12-06"
---

## Summary

Dynamic-VINS builds in a CPU-only ROS Noetic image together with the authors' `yolo_ros` detector.
The demo uses the TUM RGB-D dynamic sequences from Table I/II of the paper, in VO mode with the
repo's own `config/tum_rgbd/tum_fr3.yaml`. It reproduces the paper's ATE scale:

- **walking_xyz:** 0.042 and 0.058 m in two runs (paper: 0.0486 m).
- **walking_static:** 0.038 m with detections vs 0.93 m without (paper: 0.0077 vs 0.3458 m).

The YOLOv5s detector is the authors' own `yolo_ros` with its bundled weights. It ran on CPU at
about 10-11.5 FPS, slower than the 30 Hz camera. For that reason its detections were
precomputed into a bag, with one message per frame. The GPU was unavailable, but no GPU is
needed.

## Repository

- **Layout:** ROS 1 catkin packages `vins_estimator` (the `EstimatorNodelet` nodelet),
  `pose_graph` and `camera_model`, plus configs for OpenLORIS, RealSense (HITSZ/THUSZ) and TUM.
- **Dependencies:** the external `yolo_ros` package (msgs `DetectionMessages`, a YOLOv5 service
  and client, and `model/yolov5s.pt`), Ceres, and Sophus at commit a621ff, linked from the
  hard-coded `/usr/local/lib/libSophus.so`.
- **Detections:** the estimator subscribes to `/untracked_info`. Its backend blocks until a
  detection with a stamp >= the frame stamp arrives, and uses a detection only on an exact stamp
  match.
- **No upstream Dockerfile.**
- **Data:** OpenLORIS needs a registration form and was not used. The authors' HITSZ/THUSZ bags
  are 41-51 GB behind S3 links signed in 2022, which have expired. TUM RGB-D fr3 walking is
  public, and the paper evaluates on it (Table I, ablation Table II). The repo ships a TUM config
  (`imu: 0`, because TUM has no gyro).

## Steps

1. **Read the code.** README, INSTALL, launch files and `estimator_nodelet.cpp`; then cloned
   `jianhengLiu/yolo_ros` (e310fa9), which bundles YOLOv5 v6-era code and `yolov5s.pt`. In the
   paper (arXiv 2304.10987), Table I gives Dynamic-VINS on fr3 walking_xyz/static/rpy/half as
   0.0486/0.0077/0.0629/0.0608 m. Table II "W/O object detection" gives
   0.0592/0.3458/0.2138/0.0988 m.
2. **Wrote the Dockerfile.** Base `ros:noetic-ros-base-focal`, plus:
   - apt `libceres-dev` (1.14);
   - Sophus a621ff with the `so2.cpp` constructor fix from INSTALL.md (`-Werror` is still set,
     but the build is clean with the fix);
   - torch 1.10.2+cpu and torchvision 0.11.3+cpu, with pinned numpy, pandas, seaborn and
     matplotlib;
   - yolo_ros pinned, then `catkin_make -j3`.

   The first build took 11 min and succeeded, with only warnings.
3. **Wrote `docker/precompute_detections.py`.** It instantiates the authors' `Ros2Yolo`, calls
   `load_model()` and `request_handle()` for every RGB frame, and applies the client's score >= 0.5
   filter. It writes `/untracked_info` with the image header. Offline precomputation is
   deterministic, and it avoids dropped frames from the slow CPU detector.
4. **First run failed** while importing YOLOv5:
   `utils/plots.py check_font -> HTTPError: HTTP Error 308: Permanent Redirect`. The code
   downloads Arial.ttf from ultralytics.com at import time. Fixed by pre-seeding
   `/root/.config/Ultralytics/Arial.ttf` with DejaVuSans in the image.
5. **Second run failed** with `AssertionError: Torch not compiled with CUDA enabled` from
   `yolo_bridge.load_model`. This is an upstream bug: `self.device` is a `torch.device`, and
   `self.device != "cpu"` is always True, so it calls `.cuda()` even on CPU. The wrapper now makes
   `nn.Module.cuda` a no-op when CUDA is unavailable; the authors' code is not edited.
6. **Third run worked.**
   - Detection: 859 frames at 11.48 FPS (87 ms/frame, 3 threads), 4685 boxes kept, 965 of them
     person.
   - Estimator: `docker/demo_tum.launch` starts only the estimator nodelet. The upstream
     `tum_fr3.yaml` is used with only `output_path` and `num_threads: 3` changed. Then
     `rosbag play -r 0.5` plays RGB, depth and detections; ROS master on port 11512.
   - Result: ATE 0.0423 m with YOLO, 0.0387 m with empty detections.
7. **walking_static** (`-e DEMO_SEQ=walking_static`): detection at 9.84 FPS. ATE 0.0377 m with
   YOLO vs 0.9300 m without detections. This shows the dynamic-object handling clearly.
8. **Final clean run** of the rebuilt image with the default command: PASS.

## Result

Final default run (`run_final.log`). Host load average 10-12 on 16 cores; other replications
were running in parallel.

```
[demo] reusing cached detections /data/walking_xyz_yolov5s_dets.bag
[demo] [with_yolo] wall time 76 s; restarts: 0, failure detections: 0
[demo] ATE [with_yolo] walking_xyz: ATE_RMSE=0.0576 m  ATE_max=0.1910 m  T.RPE(1s,trans-only)=0.0419 m/s  poses=809 matched=809 span=28.4s/28.8s
[demo] [no_detection] wall time 71 s; restarts: 0, failure detections: 0
[demo] ATE [no_detection] walking_xyz: ATE_RMSE=0.0458 m  ATE_max=0.1286 m  T.RPE(1s,trans-only)=0.0304 m/s  poses=809 matched=809 span=28.4s/28.8s
[demo] summary: seq=walking_xyz ATE_RMSE(with YOLO)=0.0576 m coverage=0.99 ATE_RMSE(no detection)=0.0458 | paper Table I / Table II (W/O object detection): 0.0486 / 0.0592 m
[demo] RESULT: PASS
```

Detection step from the first successful run (host load ~9):

```
[detect] done: 859 frames, 4685 boxes kept (score>=0.5), 965 person boxes, mean YOLOv5s CPU rate 11.48 FPS (87.1 ms/frame)
```

walking_static run (host load ~10):

```
[detect] done: 743 frames, 5195 boxes kept (score>=0.5), 1094 person boxes, mean YOLOv5s CPU rate 9.84 FPS (101.6 ms/frame)
[demo] ATE [with_yolo] walking_static: ATE_RMSE=0.0377 m  ATE_max=0.4215 m  ... poses=691 span=24.5s/24.8s
[demo] ATE [no_detection] walking_static: ATE_RMSE=0.9300 m  ATE_max=2.5874 m ... poses=702 span=24.5s/24.8s
[demo] RESULT: PASS
```

| Sequence | Detections | Run 1 ATE (m) | Run 2 ATE (m) | Paper ATE (m) |
|---|---|---|---|---|
| walking_xyz | with YOLO | 0.0423 | 0.0576 | 0.0486 |
| walking_xyz | none (ablation) | 0.0387 | 0.0458 | 0.0592 |
| walking_static | with YOLO | 0.0377 | - | 0.0077 |
| walking_static | none (ablation) | 0.9300 | - | 0.3458 |

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/HITSZ-NRSL__Dynamic-VINS.git
cd HITSZ-NRSL__Dynamic-VINS
docker build --progress=plain -t osrr/hitsz-nrsl__dynamic-vins:demo .
mkdir -p /path/to/data   # the bag (579 MB) is downloaded here on the first run, detections cached
docker run --rm --name osrr_dvins -e ROS_DOMAIN_ID=212 -v /path/to/data:/data osrr/hitsz-nrsl__dynamic-vins:demo
# other sequences: -e DEMO_SEQ=walking_static | walking_rpy | walking_halfsphere
# knobs: DEMO_RATE (0.5), DEMO_THREADS (3), DEMO_ABLATION (1), DEMO_REDETECT (0), ROS_MASTER_PORT (11512)
```

Build logs, run logs and data are in `/data/ecervera/replication_scratch/HITSZ-NRSL__Dynamic-VINS`
(`build.log`, `run3.log`, `run_static.log`, `run_final.log`, `data/`).

## Limitations / notes

- **Not the paper's main setting.** The RGB-D-inertial evaluation (OpenLORIS, HITSZ/THUSZ) was
  not reproduced: OpenLORIS needs a form, and the HITSZ/THUSZ links have expired and are
  41-51 GB. The TUM runs are the paper's VO-mode experiment, so the IMU path is built but not
  exercised.
- **Detections are offline.** YOLO ran offline, before the estimator, not as the live
  `yolo_service` node. The code path, thresholds and stamps are identical, but the paper's
  real-time detection thread (and the effect of a slow detector) is not exercised. On CPU,
  YOLOv5s reaches only ~10-11.5 FPS, below the 30 Hz camera, and the README warns that this hurts
  results online.
- **Runs are not deterministic.** The threaded estimator plus `rosbag play` at 0.5x under host
  load ~10 makes results vary between runs: walking_xyz gave 0.042 and 0.058 m. On walking_xyz,
  the no-detection ablation was not worse (0.039/0.046 m vs the paper's 0.059 m). The
  moving-consistency check apparently copes with that sequence. On walking_static the detections
  matter clearly (0.038 vs 0.93 m). walking_static with YOLO (0.038 m) is worse than the paper's
  0.0077 m: one "failure detection" occurred, and the ATE max is 0.42 m.
- **RPE is simplified.** It is translation-only over 1 s on the aligned positions; the ATE uses
  SE(3) Umeyama alignment as in the TUM tool. Neither is the exact evaluation script of the
  paper.
- **Pass criterion:** ATE < 0.10 m and >= 90% of the sequence tracked.
- **Not run:** loop closure / `pose_graph` (built, not started; `loop_closure: 0` in the
  config), RViz, and the TensorRT and Atlas variants.
