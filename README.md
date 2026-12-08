# Nav2 Pothole Avoidance

Real-time pothole detection and avoidance for a mobile robot, built on **ROS 2 Nav2**. A stereo camera and a YOLOv8 segmentation model find potholes, a tracker estimates their 3D position, and a **custom C++ costmap layer for Nav2** turns them into obstacles so the planner routes around them.

Master's thesis project, Robotics Engineering, University of Genoa.

<!-- Add a demo GIF or an RViz screenshot here, for example:
![Pothole in the local costmap](docs/images/costmap-rviz.png)
-->

![Pothole in the local costmap](docs/images/rviz.png)

## Why

A 2D LiDAR cannot see a pothole: it is a depression, not an obstacle, so the scan looks like flat ground. A stereo camera gives the depth needed to locate the pothole in 3D, and the navigation stack can then treat it like any other obstacle.

## How it works

```mermaid
flowchart LR
    CAM["ZED Mini<br/>stereo camera"] --> TRK["Pothole tracker<br/>(ZED SDK, 20 Hz)"]
    TRK -- "image" --> DET["Detection node<br/>(YOLOv8n-seg, 1 Hz)"]
    DET -- "2D boxes + confidence" --> TRK
    TRK -- "3D tracks" --> LAYER["PotholeLayer<br/>(Nav2 costmap plugin)"]
    LAYER --> LCM["Local costmap"]
    LCM --> DWB["DWB local planner"]
    GP["NavFn global planner"] --> DWB
    DWB -- "/cmd_vel" --> BASE["ROSbot"]
```

1. **Detect.** A YOLOv8n segmentation model finds potholes in the left camera image and publishes 2D boxes with a confidence score.
2. **Localize and track.** The tracker feeds the boxes to the ZED SDK's custom object API, which returns a 3D position for each pothole. Positions are smoothed with an exponential moving average, and tracks that are not refreshed expire.
3. **Mark.** `PotholeLayer`, a Nav2 costmap plugin, paints a Gaussian cost footprint around each pothole in the local costmap. The cost fades with the track's age and grows as the robot gets closer.
4. **Plan.** Nav2 plans and drives around the marked area.

More detail, with the node graph, the TF tree and the layer internals, is in [`docs/architecture.md`](docs/architecture.md).

## What is in this repo

```
nav2-pothole-avoidance/
├── ros2_ws/src/                    # main ROS 2 workspace
│   ├── pothole_costmap_layer/      # custom Nav2 costmap plugin (C++)
│   ├── pothole_detection_ros2_pkg/ # ZED tracker node (Python)
│   └── nav2_config_pkg/            # Nav2, SLAM and map configuration, launch files
├── detection_ws/src/               # separate workspace for the YOLO node
│   └── pothole_detector/           # detection node (Python, PyTorch, CUDA)
├── docs/                           # architecture and diagrams
└── README.md
```

| Package | What it does | README |
|---|---|---|
| `pothole_costmap_layer` | The main contribution: a Nav2 costmap layer that marks potholes | [README](ros2_ws/src/pothole_costmap_layer/README.md) |
| `pothole_detection_ros2_pkg` | Tracks detections in 3D with the ZED SDK and publishes them | [README](ros2_ws/src/pothole_detection_ros2_pkg/README.md) |
| `pothole_detector` | Runs the YOLOv8 model on the camera image | [README](detection_ws/src/pothole_detector/README.md) |
| `nav2_config_pkg` | Tuned Nav2 parameters, SLAM and localization settings, launch files | [README](ros2_ws/src/nav2_config_pkg/README.md) |

### Why two workspaces?

The detection node needs a CUDA-enabled PyTorch build with its own set of Python dependencies, and these conflicted with the rest of the ROS 2 environment on the Jetson. Keeping it in its own workspace isolates that setup. The nodes only talk through ROS 2 topics, so they can be built and run separately.

## Hardware and software

| | |
|---|---|
| Compute | NVIDIA Jetson (aarch64) |
| Robot base | ROSbot (ROS 1 Noetic), connected through `ros1_bridge` |
| Camera | ZED Mini stereo camera |
| Middleware | ROS 2 Foxy, Nav2 (NavFn global planner, DWB local planner, AMCL, SLAM Toolbox) |
| Detection model | [`keremberke/yolov8n-pothole-segmentation`](https://huggingface.co/keremberke/yolov8n-pothole-segmentation), loaded with `ultralyticsplus` |
| Other | ZED SDK with `pyzed`, PyTorch, Spatio-Temporal Voxel Layer |

## Quick start

> The setup below was developed and tested on a Jetson with ROS 2 Foxy. The ZED camera, the CUDA build of PyTorch and the ROSbot are required to run the full system.

**1. Main workspace**

```bash
cd ros2_ws
colcon build --packages-select pothole_costmap_layer pothole_detection_ros2_pkg nav2_config_pkg
source install/setup.bash
```

Nav2 itself must already be installed, from the Foxy packages or from source. The costmap plugin only needs the Nav2 libraries to be sourced, so it can also be built in a small separate workspace on top of an existing Nav2 install.

**2. Detection workspace**

```bash
cd detection_ws
colcon build
source install/setup.bash
```

**3. Build a map of your environment (once)**

The repo includes `room_map`, the author's test room, only as an example. For your own environment, build a map with SLAM Toolbox, drive the robot around, and save it:

```bash
ros2 launch nav2_config_pkg slam_server.launch.py
# drive the robot around the area, then save the map:
ros2 run nav2_map_server map_saver_cli -f ~/my_map
```

**4. Run the perception nodes**

```bash
# terminal 1: tracker (opens the ZED camera, publishes the image)
ros2 run pothole_detection_ros2_pkg tracking_node

# terminal 2: detection (subscribes to the image, runs YOLO)
ros2 run pothole_detector detection_model_node

# terminal 3: check the output
ros2 topic echo /pothole_tracker/objects
```

**5. Start navigation**

Localize the robot in your map and start Nav2 with the launch files of `nav2_config_pkg`, for example `ros2 launch nav2_config_pkg map_server.launch.py map:=$HOME/my_map.yaml` (see its [README](ros2_ws/src/nav2_config_pkg/README.md) for the full list). The costmaps then handle the avoidance, with the pothole layer on top of the map. The layer needs no launch file of its own: the local costmap loads it when the controller server starts, as long as `pothole_costmap_layer` is built and sourced in that terminal.

## Testing

The system was validated step by step, so each part can be checked without the full robot:

1. The YOLO model alone, on recorded video
2. The full detection and tracking pipeline with the physical ZED camera, using a static TF tree and no robot motion
3. The costmap layer, using synthetic pothole messages published by hand and viewed in RViz
4. Replay of recorded ROS bag files from a real corridor run

To test the costmap layer without a camera, publish a fake pothole and watch the local costmap in RViz:

```bash
ros2 topic pub /pothole_tracker/objects std_msgs/msg/Float32MultiArray \
  "{data: [1.0, 0.0, 0.9, 1.5, 0.0, 0.0, 0.0, 0.0, 0.0]}" --rate 1
```

## Results

<!-- Fill this section with your own measurements, for example:
- Position error against tape-measured ground truth at several distances (mean error, RMSE, bias), with a plot
- Path clearance around the pothole with and without avoidance, for the local and the global plan
- Detection range where the error stays acceptable
-->

## Limitations

- The detection model runs at 1 Hz, so a fast-moving robot can reach a pothole before it is marked.
- Potholes are treated as 2D obstacles on the ground plane: depth and shape are not modelled.
- Position and radius estimates are noisy, so clearances of a few centimetres are within sensor noise.
- Tested with ROS 2 Foxy on one robot and in indoor and corridor environments.

## Author

Yazan Kayali, Master's thesis in Robotics Engineering, University of Genoa.

## License

<!-- Add a LICENSE file (for example Apache-2.0, as used by Nav2) and name it here. -->
