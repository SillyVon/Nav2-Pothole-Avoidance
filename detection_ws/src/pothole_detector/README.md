# pothole_detector

The **detection node**: a ROS 2 node that runs a YOLOv8 pothole segmentation model on the camera image and publishes the 2D bounding boxes.

It lives in its own workspace (`detection_ws`) because it needs a CUDA-enabled PyTorch build and Python dependencies that conflicted with the rest of the ROS 2 environment on the Jetson.

## What it does

1. Loads the pre-trained model [`keremberke/yolov8n-pothole-segmentation`](https://huggingface.co/keremberke/yolov8n-pothole-segmentation) with `ultralyticsplus` and moves it to the GPU
2. Subscribes to the camera image
3. Runs inference at most once per second
4. Keeps detections above the confidence threshold and publishes their bounding boxes. Nothing is published for a frame without a pothole, and the tracker uses each message only once, so no old boxes are reused

The model is used as it is, without further training. The node uses the boxes only: the segmentation masks are not used.

## Interfaces

| Direction | Topic | Type | Content |
|---|---|---|---|
| Subscribes | `/zed/custom/image_rect_color` | `sensor_msgs/Image` | Left camera image (`rgb8`), published by the tracker |
| Publishes | `/pothole_detection/detections` | `std_msgs/Float32MultiArray` | 5 floats per detection: `xmin, ymin, xmax, ymax, confidence` (pixel coordinates) |

## Settings

They are constants in `detection_model_node.py`.

| Setting | Value | Meaning |
|---|---|---|
| `CONF_MIN` | 0.50 | Minimum confidence to keep a detection |
| `IOU_NMS` | 0.35 | IoU threshold of the non-maximum suppression (lower means fewer duplicate boxes) |
| `inference_period` | 1.0 s | Minimum time between two inferences |

## Requirements

- ROS 2 Foxy, Python 3.8
- An NVIDIA GPU with a CUDA build of PyTorch for the Jetson
- `ultralyticsplus` (installs `ultralytics`), `cv_bridge`

## Build and run

```bash
cd detection_ws
colcon build --packages-select pothole_detector
source install/setup.bash

ros2 run pothole_detector detection_model_node
```

The node needs the image from the tracker (see [`pothole_detection_ros2_pkg`](../../../ros2_ws/src/pothole_detection_ros2_pkg/README.md)), so start the tracker first.

### Troubleshooting on the Jetson

PyTorch can crash at start-up on aarch64 with a static TLS error when it loads `libgomp`. Preloading the `libgomp` that ships with PyTorch fixes it:

```bash
export LD_PRELOAD=<path to PyTorch's libgomp>
```

Add the line to `~/.bashrc` to make it permanent.

## Files

```
pothole_detector/
├── pothole_detector/
│   └── detection_model_node.py   # the detection node (entry point: detection_model_node)
├── package.xml
├── setup.py
└── setup.cfg
```
