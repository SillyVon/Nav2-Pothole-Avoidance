# nav2_config_pkg

The Nav2, SLAM and map configuration used on the robot, with the launch files that start each part. It holds the parameters tuned for this project, including the costmap setup with the pothole layer.

The stack is **ROS 2 Foxy**, with AMCL for localization, NavFn as the global planner, DWB as the local planner, and SLAM Toolbox for mapping.

## Contents

```
nav2_config_pkg/
├── config/
│   ├── nav2_params.yaml                          # all Nav2 parameters (below)
│   ├── slam_toolbox.yaml                         # mapping parameters
│   ├── navigate_w_recovery.xml                   # behavior tree: plan, follow, spin
│   └── navigate_w_replanning_and_recovery.xml    # behavior tree: replan at 1 Hz, with recoveries
├── launch/                                       # see the table below
└── maps/
    ├── room_map.pgm
    └── room_map.yaml                             # example map: the author's test room
```

## Main settings (`nav2_params.yaml`)

| Component | Setting |
|---|---|
| Localization | AMCL on `/scan`, frames `map`, `odom`, `base_link` |
| Global planner | NavFn with A\*, tolerance 0.5 m, path smoothing, unknown space allowed |
| Local planner | DWB, max speed 0.26 m/s, max rotation 1.0 rad/s, 1.7 s simulation horizon, goal tolerance 0.25 m |
| Controller rate | 10 Hz |

**Costmaps**

| | Global costmap | Local costmap |
|---|---|---|
| Frame | `map` | `odom` |
| Size and resolution | 10 m by 10 m, 0.05 m | 6 m by 6 m rolling window, 0.05 m |
| Update rate | 1 Hz | 5 Hz |
| Layers | static, STVL, inflation | STVL, **pothole layer**, inflation |
| Inflation radius | 0.55 m | 0.40 m |

The STVL (Spatio-Temporal Voxel Layer) uses two sources: the LiDAR scan on `/scan`, and the ZED point cloud on `/zed/zed_node/point_cloud/cloud_registered`.

The pothole layer is configured in the `local_costmap` section. Its parameters are explained in the [`pothole_costmap_layer` README](../pothole_costmap_layer/README.md).

## Launch files

| File | What it starts |
|---|---|
| `slam_server.launch.py` | SLAM Toolbox in mapping mode, to build a map |
| `map_server.launch.py` | Map server and its lifecycle manager. It loads the example room map by default; use your own map with `map:=/path/to/my_map.yaml` |
| `nav2_bringup.launch.py` | AMCL localization, and its lifecycle manager |
| `nav2_bringup2.launch.py` | Planner, controller, behavior tree navigator and recoveries, started one after the other with delays, then a lifecycle manager |
| `costmap_server.launch.py` | Only the local costmap, to test the pothole layer without the full stack |

### Typical order

1. Build a map of your own environment once with `slam_server.launch.py`, and save it (the included `room_map` is only the author's test room).
2. Start the perception nodes: the tracker, which opens the camera, and the detector (see the [main README](../../../README.md)).
3. Start the Nav2 launch files: the map server and localization (`map_server.launch.py`, `nav2_bringup.launch.py`), then the navigation servers (`nav2_bringup2.launch.py`).
4. Send a goal from RViz.

The pothole layer is not launched separately. The local costmap loads it when the controller server starts, because `pothole_layer` is in the costmap's plugin list, so `pothole_costmap_layer` must be built and sourced in the terminal that launches Nav2.

## Building and using your own map

The robot has to be localized in a map before Nav2 can plan. Build one first, then localize in it:

```bash
# 1. Mapping: start SLAM Toolbox, drive the robot around, then save the map
ros2 launch nav2_config_pkg slam_server.launch.py
ros2 run nav2_map_server map_saver_cli -f ~/my_map

# 2. Navigation: stop SLAM, load your map and localize with AMCL
ros2 launch nav2_config_pkg map_server.launch.py map:=$HOME/my_map.yaml
ros2 launch nav2_config_pkg nav2_bringup.launch.py
```

Once the robot is localized, the local and global costmaps, with the pothole layer, take care of the avoidance.

## Testing the costmap layer alone

Run the map server and a fake laser scan, then the costmap-only launch file, and inject a fake pothole. The full procedure is in the [main README](../../../README.md#testing).

## Requirements

- ROS 2 Foxy with Nav2 (`nav2_bringup`)
- SLAM Toolbox
- Spatio-Temporal Voxel Layer
- `pothole_costmap_layer` built and sourced
