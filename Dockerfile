# Dynamic-VINS (RAL 2022) -- RGB-D(-inertial) odometry with YOLOv5 dynamic-feature rejection.
# CPU-only replication image: ROS 1 Noetic (Ubuntu 20.04), Ceres (apt), Sophus a621ff,
# the authors' yolo_ros (YOLOv5s, pinned commit, PyTorch 1.10 CPU wheels) and Dynamic-VINS.
#
# Build:
#   docker build --progress=plain -t osrr/hitsz-nrsl__dynamic-vins:demo .
#
# Data (public, no registration): TUM RGB-D fr3/walking_xyz rosbag (579 MB) + ground truth,
# the dynamic sequence used in Table I/II of the paper (VO mode, TUM has no gyro):
#   docker/fetch_tum.sh /path/to/data          # host side, or let run_demo.sh download it
#
# Run the headless demo (YOLOv5s on CPU over every frame -> detections bag, then
# Dynamic-VINS with detections and without them (ablation), ATE RMSE vs ground truth):
#   docker run --rm --name osrr_dvins -e ROS_DOMAIN_ID=212 \
#       -v /path/to/data:/data osrr/hitsz-nrsl__dynamic-vins:demo
#   -> prints "[demo] ATE ..." lines and "[demo] RESULT: PASS|FAIL"
#
# Env knobs: DEMO_SEQ [walking_xyz]  DEMO_RATE [0.5] (rosbag play rate)
#            DEMO_THREADS [3] (torch / grid-detector threads)  ROS_MASTER_PORT [11512]
#            DEMO_ABLATION [1] (also run with empty detections = "W/O object detection")
#
# Interactive / RViz (X11):  docker run --rm -it --name osrr_dvins -e DISPLAY=$DISPLAY \
#       -v /tmp/.X11-unix:/tmp/.X11-unix -v /path/to/data:/data osrr/hitsz-nrsl__dynamic-vins:demo bash

FROM ros:noetic-ros-base-focal

ENV DEBIAN_FRONTEND=noninteractive \
    PIP_NO_CACHE_DIR=1 \
    MAKEFLAGS=-j3

RUN apt-get update && apt-get install -y --no-install-recommends \
        build-essential cmake git wget curl ca-certificates \
        libgoogle-glog-dev libgflags-dev libatlas-base-dev libeigen3-dev libsuitesparse-dev \
        libceres-dev \
        ros-noetic-cv-bridge ros-noetic-tf ros-noetic-message-filters ros-noetic-image-transport \
        ros-noetic-nav-msgs ros-noetic-visualization-msgs ros-noetic-nodelet ros-noetic-pluginlib \
        ros-noetic-actionlib ros-noetic-actionlib-msgs ros-noetic-ros-numpy ros-noetic-rosbag \
        python3-pip python3-catkin-tools python3-opencv \
    && rm -rf /var/lib/apt/lists/*

# Sophus (non-templated, commit a621ff) with the so2.cpp constructor fix from doc/INSTALL.md
RUN git clone https://github.com/strasdat/Sophus.git /opt/Sophus && cd /opt/Sophus \
    && git checkout a621ff \
    && sed -i 's/unit_complex_.real() = 1.;/unit_complex_.real(1.);/; s/unit_complex_.imag() = 0.;/unit_complex_.imag(0.);/' sophus/so2.cpp \
    && grep -n "unit_complex_.real\|unit_complex_.imag" sophus/so2.cpp | head -4 \
    && mkdir build && cd build && cmake .. -DCMAKE_BUILD_TYPE=Release -DCMAKE_CXX_FLAGS="-Wno-error" \
    && make -j3 && make install

# PyTorch CPU (era-appropriate for the bundled YOLOv5 v6.x code) + YOLOv5 runtime deps
RUN pip3 install --upgrade "pip<24" \
    && pip3 install torch==1.10.2+cpu torchvision==0.11.3+cpu \
        -f https://download.pytorch.org/whl/cpu/torch_stable.html \
    && pip3 install "numpy==1.23.5" "pandas==1.5.3" "matplotlib==3.6.3" "seaborn==0.12.2" \
        "scipy==1.10.1" "tqdm" "PyYAML>=5.3.1" "requests" "Pillow" "rospkg"

# The bundled YOLOv5 utils/plots.py downloads Arial.ttf at import time from
# ultralytics.com/assets (now answers HTTP 308 -> urllib fails). Pre-seed it with DejaVu Sans
# (only used for drawing labels, never for detection).
RUN apt-get update && apt-get install -y --no-install-recommends fonts-dejavu-core \
    && rm -rf /var/lib/apt/lists/* && mkdir -p /root/.config/Ultralytics \
    && cp /usr/share/fonts/truetype/dejavu/DejaVuSans.ttf /root/.config/Ultralytics/Arial.ttf

# Catkin workspace: the authors' yolo_ros (messages + YOLOv5 service, pinned) + this repo
RUN mkdir -p /catkin_ws/src && cd /catkin_ws/src \
    && git clone https://github.com/jianhengLiu/yolo_ros.git && cd yolo_ros \
    && git checkout e310fa9 && ls -la model/yolov5s.pt
COPY . /catkin_ws/src/Dynamic-VINS
RUN . /opt/ros/noetic/setup.sh && cd /catkin_ws \
    && catkin_make -DCMAKE_BUILD_TYPE=Release -j3 \
    && chmod +x /catkin_ws/src/Dynamic-VINS/docker/*.sh

ENV ROS_MASTER_PORT=11512 \
    DEMO_DATA=/data
WORKDIR /catkin_ws
CMD ["/catkin_ws/src/Dynamic-VINS/docker/run_demo.sh"]
