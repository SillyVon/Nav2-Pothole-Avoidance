# pothole_detection_ros2_pkg

The **pothole tracker**: a ROS 2 node that opens the ZED Mini camera, feeds the 2D detections from the YOLO node into the ZED SDK, and publishes the 3D position of each pothole in real time.

## What it does

Every 20 Hz cycle, the node:

1. Grabs a frame from the ZED Mini and publishes the left image, which the detection node subscribes to
2. Takes the latest 2D boxes from the detection node and matches them to the previous boxes by IoU, so each pothole keeps a stable ID
3. Ingests the boxes into the ZED SDK's custom object API (`ingest_custom_box_objects`)
4. Retrieves the tracked objects from the SDK (`retrieve_objects`), which gives a 3D position for each one
5. Smooths the position of each track with an exponential moving average (alpha 0.30), and keeps the latest confidence of the track, rescaled from the ZED range of 0 to 100 to the range 0 to 1
6. Holds the last known position of a track for 1 second if it is briefly lost, then drops it
7. Publishes the tracks, RViz markers and a point cloud

If the SDK returns no valid position for an object, the node falls back to sampling the depth map at the bottom centre of the box.

### Why not the ZED ROS wrapper?

Grabbing, ingesting and retrieving objects have to run in that order inside one process for the SDK's internal tracking to stay consistent. Splitting them across ROS nodes would break the tracking state, so the node uses the `pyzed` SDK directly.

## Interfaces

| Direction | Topic | Type | Content |
|---|---|---|---|
| Subscribes | `/pothole_detection/detections` | `Float32MultiArray` | 5 floats per box: `xmin, ymin, xmax, ymax, confidence` |
| Publishes | `/pothole_tracker/objects` | `Float32MultiArray` | 9 floats per pothole: `[id, 0, confidence, x, y, z, 0, 0, 0]`, with the confidence in the range 0 to 1 |
| Publishes | `/pothole_tracker/markers` | `MarkerArray` | One sphere per pothole, for RViz |
| Publishes | `/pothole_tracker/pointcloud` | `PointCloud2` | One point per pothole, for RViz |
| Publishes | `/zed/custom/image_rect_color` | `Image` | Left camera image (`rgb8`) |

Positions are in the `zed_left_camera_frame` frame, in metres. The costmap layer converts them to the costmap frame with TF.


## ZED configuration

| Setting | Value |
|---|---|
| Resolution | HD1080 |
| Depth mode | PERFORMANCE |
| Units | Metres |
| Coordinate system | Right-handed, Z up, X forward |
| Reference frame for measures | Camera |
| Positional tracking | Enabled, with IMU fusion |
| Object detection | `CUSTOM_BOX_OBJECTS`, with tracking |

## Requirements

- ROS 2 Foxy
- ZED SDK and its Python API (`pyzed`)
- `cv_bridge`, NumPy

## Build and run

```bash
cd ros2_ws
colcon build --packages-select pothole_detection_ros2_pkg
source install/setup.bash

ros2 run pothole_detection_ros2_pkg tracking_node
```

The detection node (see [`pothole_detector`](../../../detection_ws/src/pothole_detector/README.md)) must be running to produce detections.

## Files

```
pothole_detection_ros2_pkg/
├── pothole_detection_ros2_pkg/
│   ├── pothole_tracker_zed.py   # the tracker node (entry point: tracking_node)
│   └── tf.py                    # static TF publisher for testing without the robot
├── package.xml
├── setup.py
└── CMakeLists.txt
```

`tf.py` publishes a fixed transform from `map` to `zed_left_camera_frame` (camera upright, 0.5 m above the ground). It is used to test the pipeline with the camera alone, without the robot's TF tree.
