# CLAUDE.md

## What this is

Dynamic-VINS (Liu et al., RA-L 2022, "RGB-D Inertial Odometry for a Resource-Restricted Robot in
Dynamic Environments"). A VINS-Mono/VINS-RGBD derived RGB-D(-inertial) odometry in ROS 1 that rejects
features on dynamic objects. It combines YOLO bounding boxes with depth to build a segmentation-like
mask, compensates missed detections and runs a moving-consistency check. It also uses grid-based
FAST feature detection to stay cheap on embedded boards (Atlas200 DK, Jetson AGX Xavier).

## Layout

- `vins_estimator/`: the `vins_estimator/EstimatorNodelet` nodelet (`src/estimator_nodelet.cpp`).
  It runs two threads: a tracker (grid FAST + KLT) and the optimization (Ceres sliding window).
  Its inputs are `image_topic`, `depth_topic` and `imu_topic` (when `imu: 1`), plus
  `/untracked_info` (`yolo_ros/DetectionMessages`). The backend **blocks** until a detection
  message with a stamp >= the frame stamp arrives, and uses it only when the stamps are equal. So
  one detection message per image (it may be empty) is mandatory.
  - `src/feature_manager/`: semantic mask, `compensateMissedDetection`, the moving-consistency check.
  - `src/feature_tracker/`: grid detector (`num_grid_rows/cols`, `num_threads`).
  - Output: `<output_path>/vins_result_no_loop.csv` (`t[ns],p,q(wxyz),v`).
- `pose_graph/`: loop closure nodelet (DBoW2/BRIEF), optional (`loop_closure`).
- `camera_model/`: camodocal camera models.
- `config/`: `openloris/`, `realsense/`, `tum_rgbd/tum_fr3.yaml` (VO mode, `imu: 0`).
  `dynamic_label` lists the YOLO classes treated as dynamic.
- `vins_estimator/launch/`: per dataset/platform. `*_pytorch.launch` includes
  `yolo_ros/launch/yolo_service.launch` (YOLOv5s service + client publishing `/untracked_info`).
- External packages: the authors' `yolo_ros` (https://github.com/jianhengLiu/yolo_ros: msgs,
  bundled YOLOv5 code and `model/yolov5s.pt`), Ceres, and Sophus a621ff (non-templated, with the
  so2.cpp patch).

## Build (native)

Ubuntu 18.04/20.04 + ROS Melodic/Noetic. Put `Dynamic-VINS` and `yolo_ros` in a catkin workspace
and run `catkin_make`. Sophus must be installed in `/usr/local/lib/libSophus.so`, which is
hard-coded in `vins_estimator/CMakeLists.txt`.

## Run (native)

`roslaunch vins_estimator tum_rgbd_pytorch.launch` (or `openloris_vio_pytorch.launch`), then
`rosbag play <bag>`.

## Docker (replication)

- `Dockerfile`: `ros:noetic-ros-base-focal`, apt Ceres 1.14, Sophus a621ff, torch 1.10.2+cpu,
  yolo_ros pinned at e310fa9, and `catkin_make -j3`.
- `docker/run_demo.sh` (default CMD) runs a headless demo on TUM RGB-D fr3/walking_xyz (the
  paper's Table I). Its steps:
  1. `docker/fetch_tum.sh` downloads the bag and ground truth into `/data`.
  2. `docker/precompute_detections.py` runs the authors' `Ros2Yolo.request_handle` (YOLOv5s,
     CPU) over every frame and writes a `/untracked_info` bag, cached in `/data`. It applies the
     same thresholds as `service_client.cpp`.
  3. `docker/demo_tum.launch` starts the estimator nodelet with `config/tum_rgbd/tum_fr3.yaml`.
     Only `output_path` and `num_threads` are changed. `rosbag play -r 0.5` then feeds it.
  4. The same run is repeated with empty detections (the "W/O object detection" ablation).
  5. `docker/evaluate_ate.py` computes the ATE RMSE (SE(3) alignment).

  The demo prints `[demo] RESULT: PASS|FAIL`.

```
docker build --progress=plain -t osrr/hitsz-nrsl__dynamic-vins:demo .
docker run --rm --name osrr_dvins -e ROS_DOMAIN_ID=212 -v /path/to/data:/data osrr/hitsz-nrsl__dynamic-vins:demo
```

The ROS master runs on port `ROS_MASTER_PORT`, 11512 by default. OpenLORIS (needs a form) and the
HITSZ/THUSZ bags (expired S3 links, 41-51 GB) are not used.

<!-- osrr-prebuilt-image -->
- Prebuilt image (instead of building): the fork's GitHub Actions workflow (`.github/workflows/osrr-docker.yml`)
  builds this Dockerfile on every push to `osrr-replication` and publishes it as a public package (linux/amd64):
  `docker pull ghcr.io/opensourceroboticsrepos/hitsz-nrsl__dynamic-vins:demo`
  `docker tag ghcr.io/opensourceroboticsrepos/hitsz-nrsl__dynamic-vins:demo osrr/hitsz-nrsl__dynamic-vins:demo`
  then use the same `docker run` command as above. The demo itself still runs locally (data/GPU as noted above).
