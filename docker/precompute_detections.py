#!/usr/bin/env python3
"""Run the authors' yolo_ros YOLOv5s detector (CPU) over every RGB frame of a rosbag and
write the results as yolo_ros/DetectionMessages on /untracked_info into a new bag.

This replays exactly what yolo_ros' service pair does online
(demo_service_server.py -> Ros2Yolo.request_handle, service_client.cpp):
  * the image is passed as-is (the client re-labels it "bgr8" without conversion),
  * NMS conf 0.25 / IoU 0.45 inside request_handle, then the client drops score < 0.5,
  * the output header is the image header (Dynamic-VINS matches detections by exact stamp).
Doing it offline makes the demo deterministic regardless of the CPU detector frame rate.

usage: precompute_detections.py in.bag out.bag [image_topic] [--empty]
  --empty : write one empty DetectionMessages per frame ("W/O object detection" ablation)
"""
import sys
import time
import warnings

warnings.filterwarnings("ignore", message=".*CUDA is not available.*")

import rosbag
import rospkg
from sensor_msgs.msg import Image

args = [a for a in sys.argv[1:] if not a.startswith("--")]
EMPTY = "--empty" in sys.argv
in_bag, out_bag = args[0], args[1]
topic = args[2] if len(args) > 2 else "/camera/rgb/image_color"

yolo_pkg = rospkg.RosPack().get_path("yolo_ros")
sys.path.insert(0, yolo_pkg + "/src")  # yolo_bridge package
from yolo_ros.msg import DetectionMessage, DetectionMessages  # noqa: E402

model = None
if not EMPTY:
    import torch
    from yolo_bridge import yolo_bridge as yb  # authors' code (imports torch, utils)

    torch.set_num_threads(int(__import__("os").environ.get("DEMO_THREADS", "3")))
    # Ros2Yolo.load_model() resolves files relative to sys.path[0] (= .../yolo_ros/src)
    sys.path[0] = yolo_pkg + "/src"
    model = yb.Ros2Yolo.__new__(yb.Ros2Yolo)
    model.isaction = False
    model.device = "cpu"
    model.img_size = 640
    model.stride = 32
    model.half = False
    model.names = []
    # yolo_bridge.load_model() bug: it compares torch.device("cpu") != "cpu" (always True) and
    # calls .cuda() even on CPU -> "Torch not compiled with CUDA enabled". Make .cuda() a no-op
    # when CUDA is unavailable instead of editing the authors' code.
    if not torch.cuda.is_available():
        torch.nn.Module.cuda = lambda self, *a, **k: self
    model.load_model()

    class Req:
        pass

n = n_obj = n_person = 0
t_det = 0.0
with rosbag.Bag(in_bag) as ib, rosbag.Bag(out_bag, "w") as ob:
    total = ib.get_message_count(topic)
    for _, raw, t in ib.read_messages(topics=[topic], raw=True):
        img = Image()
        img.deserialize(raw[1])
        out = DetectionMessages()
        out.header = img.header
        if model is not None:
            req = Req()
            req.image = img
            t0 = time.time()
            resp = model.request_handle(req)
            t_det += time.time() - t0
            for r in resp.results:
                if r.prob < 0.5:  # service_client.cpp threshold
                    continue
                d = DetectionMessage()
                d.x1, d.y1, d.x2, d.y2 = [max(0, int(v)) for v in r.bbox.xyxy]
                d.class_pred = r.id
                d.score = r.prob
                d.label = r.label
                out.data.append(d)
                out.detection_num += 1
                n_obj += 1
                n_person += r.label == "person"
        ob.write("/untracked_info", out, t)
        n += 1
        if n % 100 == 0:
            fps = n / t_det if t_det > 0 else float("inf")
            print(f"[detect] {n}/{total} frames, {n_obj} boxes ({n_person} person), "
                  f"{fps:.2f} FPS", flush=True)

fps = n / t_det if t_det > 0 else float("inf")
print(f"[detect] done: {n} frames, {n_obj} boxes kept (score>=0.5), {n_person} person boxes, "
      f"mean YOLOv5s CPU rate {fps:.2f} FPS ({1000.0 / fps if t_det > 0 else 0:.1f} ms/frame)"
      + (" [EMPTY detections]" if EMPTY else ""), flush=True)
