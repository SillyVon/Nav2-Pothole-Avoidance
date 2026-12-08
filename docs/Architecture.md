# Architecture

This document describes how the system is organised: the machines and workspaces, the nodes and topics, the coordinate frames, and the internals of the two nodes written for this project.

## 1. Deployment: machines and workspaces

The robot base runs ROS 1 and the Jetson runs ROS 2. A `ros1_bridge` node relays the topics that Nav2 needs, so Nav2 sees them as native ROS 2 topics. The code is split into separate workspaces so that the heavy CUDA/PyTorch environment of the detection node does not interfere with the rest.

```mermaid
flowchart LR
    subgraph ROSBOT["ROSbot (ROS 1 Noetic)"]
        DRV["ROS 1 drivers<br/>/odom, /scan, /cmd_vel"]
    end

    subgraph JETSON["NVIDIA Jetson (ROS 2 Foxy)"]
        BRIDGE["bridge_workspace<br/>ros1_bridge dynamic_bridge"]

        subgraph DETWS["detection_ws (own Python / CUDA environment)"]
            DET["pothole_detector<br/>detection_model_node"]
        end

        subgraph MAINWS["ros2_ws"]
            TRK["pothole_detection_ros2_pkg<br/>tracking_node (pyzed)"]
            NAV["Nav2 + nav2_config_pkg"]
            LAYER["pothole_costmap_layer<br/>PotholeLayer plugin"]
        end
    end

    ZED["ZED Mini camera"] --> TRK
    DRV <--> BRIDGE
    BRIDGE <--> NAV
    LAYER -. "loaded by the local costmap" .-> NAV
```

| Workspace | Contents | Why separate |
|---|---|---|
| `ros2_ws` | Tracker, costmap plugin, Nav2 configuration | Main ROS 2 environment |
| `detection_ws` | YOLO detection node | CUDA and PyTorch dependencies on the Jetson |
| bridge workspace (not in this repo) | `ros1_bridge` | Built against both ROS distributions |
| ROS 1 workspace (not in this repo) | ROSbot drivers | Runs on the robot base |

## 2. Nodes and topics

```mermaid
flowchart LR
    TRK["tracking_node<br/>(ZED Mini, 20 Hz)"]
    DET["detection_model_node<br/>(YOLOv8n-seg, 1 Hz)"]
    LAYER["PotholeLayer<br/>(inside local_costmap)"]
    RVIZ["RViz"]

    TRK -- "/zed/custom/image_rect_color<br/>sensor_msgs/Image" --> DET
    DET -- "/pothole_detection/detections<br/>Float32MultiArray" --> TRK
    TRK -- "/pothole_tracker/objects<br/>Float32MultiArray" --> LAYER
    TRK -- "/pothole_tracker/markers<br/>MarkerArray" --> RVIZ
    TRK -- "/pothole_tracker/pointcloud<br/>PointCloud2" --> RVIZ
    LAYER -- "local costmap" --> RVIZ
```

### Message formats

Both messages are flat `std_msgs/Float32MultiArray` lists with a fixed number of floats per pothole.

**`/pothole_detection/detections`** (from the detection node to the tracker: 5 floats per detection, in image pixel coordinates):

| Index | Field |
|---|---|
| 0 to 3 | `xmin`, `ymin`, `xmax`, `ymax` |
| 4 | YOLO confidence |

**`/pothole_tracker/objects`** (one block per tracked pothole, in the `zed_left_camera_frame` frame):

| Index | Field |
|---|---|
| 0 | Track ID |
| 1 | Unused (0) |
| 2 | Confidence, from 0 to 1 |
| 3 to 5 | `x`, `y`, `z` position in metres |
| 6 to 8 | Unused (0) |

## 3. Coordinate frames

The tracker publishes positions in the camera frame. The costmap layer converts each position into the costmap's global frame with TF, so no frame conversion is needed in the tracker.

```mermaid
flowchart TD
    MAP["map"] -- "AMCL" --> ODOM["odom"]
    ODOM -- "wheel odometry" --> BASE["base_link"]
    BASE -- "static: camera mounting, about 15 degrees pitch" --> CAM["camera_link"]
    CAM -- "static" --> ZL["zed_left_camera_frame"]
    ZL -- "static" --> ZO["zed_left_camera_optical_frame"]
    BASE -- "static" --> LASER["laser"]
```

- The ZED SDK is configured with a right-handed, Z-up, X-forward coordinate system and returns positions in the camera frame.
- The costmap layer's `pothole_frame` parameter names the frame of the incoming positions (`zed_left_camera_frame`).
- The local costmap runs in the `odom` frame, and AMCL provides `map` to `odom`.

## 4. Tracker internals (`tracking_node`)

The ZED camera is opened directly through the `pyzed` SDK, not through the ZED ROS wrapper. The grab, object ingestion and object retrieval calls must happen in order inside one process for the SDK's internal tracking to work.

```mermaid
flowchart TD
    A["Timer, 20 Hz"] --> B["Grab frame from the ZED camera"]
    B --> C["Publish left image"]
    C --> D{"New detections<br/>received?"}
    D -- yes --> E["Match boxes to previous boxes by IoU<br/>to keep stable IDs"]
    E --> F["Ingest boxes into the ZED SDK<br/>(custom box objects)"]
    D -- no --> G
    F --> G["Retrieve tracked objects<br/>(3D position per object)"]
    G --> H["Smooth positions with an EMA"]
    H --> I["Drop tracks not refreshed within the TTL"]
    I --> J["Publish objects, markers and point cloud"]
```

## 5. Costmap layer internals (`PotholeLayer`)

`PotholeLayer` is a `nav2_costmap_2d::Layer` plugin loaded with `pluginlib`. It is placed in the local costmap before the inflation layer.

```mermaid
flowchart TD
    SUB["Subscribe to /pothole_tracker/objects"] --> UPD["Create or update a track per ID<br/>(smooth the confidence with an EMA)"]
    UPD --> TRACKS[("Active tracks")]

    CYC["Costmap update cycle"] --> PRUNE["Remove tracks older than TTL + 3 tau"]
    PRUNE --> TF["Transform each position<br/>to the costmap frame with TF"]
    TF --> DECAY["Apply time decay:<br/>confidence fades after the TTL"]
    DECAY --> RISK["Risk = weighted confidence + proximity to the robot"]
    RISK --> SIZE["Radius from confidence,<br/>peak cost from risk"]
    SIZE --> PAINT["Paint a Gaussian footprint<br/>and keep the maximum with the existing cost"]
    TRACKS --> PRUNE
```

Design decisions:

- **Smooth cost gradient.** A pothole is painted as a Gaussian blob, so the local planner sees the cost rise towards the centre instead of meeting a hard edge.
- **Non-lethal cost.** The peak cost is capped at 252, below the lethal value (254), as a design choice. A pothole is a high-cost region that the planners avoid when they can, but not a wall. The inflation layer only inflates around lethal cells, so it adds no extra clearance zone; raising the cap to 254 would add one.
- **Confidence and distance in the cost.** A confident, nearby pothole gets a larger footprint and a higher cost than an uncertain, distant one.
- **Time decay.** A pothole that is no longer seen fades out gradually instead of disappearing at once.
- **Ground-plane obstacles.** Only the `x` and `y` of each position are used, so every pothole is a 2D obstacle on the ground.

See the [`pothole_costmap_layer` README](../ros2_ws/src/pothole_costmap_layer/README.md) for the parameters.
