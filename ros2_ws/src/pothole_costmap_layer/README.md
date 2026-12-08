# pothole_costmap_layer

A custom **Nav2 costmap layer** (C++ plugin) that marks potholes in the costmap. It subscribes to the pothole tracks published by the tracker and paints a Gaussian cost footprint around each one, so the Nav2 planners route around them.

This is the main software contribution of the thesis.

## What it does

For each tracked pothole, the layer:

1. Keeps a track per ID and smooths its confidence with an exponential moving average
2. Transforms the position from the incoming frame to the costmap's global frame with TF
3. Fades the track out over time once it stops being updated
4. Computes a **radius** from the confidence and a **peak cost** from a risk score that combines confidence and distance to the robot
5. Paints a Gaussian blob of that radius and peak cost, keeping the higher value where it overlaps existing cost

The peak cost is capped at **252**, just below the lethal value (254). This is a design choice: a pothole is marked as a high-cost region with a smooth gradient, so the planners avoid it when they can, but it is not treated as a wall. The blob radius is the safety margin.

Nav2's inflation layer only inflates around lethal cells, so with the cap at 252 it does not add an extra clearance zone around potholes. If you want that extra protection, raise the cap to 254 (see [Changing the cost cap](#changing-the-cost-cap)).

## Input

| Topic | Type | Content |
|---|---|---|
| `/pothole_tracker/objects` (configurable) | `std_msgs/Float32MultiArray` | 9 floats per pothole: `[id, 0, confidence, x, y, z, 0, 0, 0]` |

The `z` value is ignored: every pothole is treated as a ground-level 2D obstacle. Confidence is clamped to the range 0 to 1.

The confidence comes from the tracker: the ZED object confidence, rescaled to the range 0 to 1.

## How the cost is computed

```
age       = time since the track was last updated
ttl       = ttl_min + confidence * (ttl_max - ttl_min)
fade      = 1                               if age <= ttl
            exp(-(age - ttl) / tau)         if age > ttl
c_eff     = confidence * fade               (the track is removed after ttl + 3 * tau)

f_dist    = clamp((d1 - d) / (d1 - d0), 0, 1)     d = distance from the robot
risk      = w_conf * c_eff + w_dist * f_dist

radius    = r_min + c_eff * (r_max - r_min)
sigma     = sigma_factor * radius
peak cost = cost_min + risk * (cost_max - cost_min)      (capped at 252)

cost(cell) = peak cost * exp(-d_cell^2 / (2 * sigma^2))   for d_cell <= radius
```

## Parameters

Set them under the layer name in the costmap section of the Nav2 parameter file. The defaults below are the ones in the source code.

| Parameter | Default | Meaning |
|---|---|---|
| `topic` | `/pothole_tracker/objects` | Topic with the pothole tracks |
| `pothole_frame` | `zed_left_camera_frame` | Frame of the incoming positions |
| `alpha` | 0.30 | Smoothing factor of the confidence EMA |
| `ttl_min`, `ttl_max` | 1.0, 8.0 | Time to live in seconds for a low and for a high confidence track |
| `tau` | 1.5 | Fade-out time constant in seconds |
| `use_distance_factor` | true | Raise the cost of potholes close to the robot |
| `d0`, `d1` | 1.5, 5.0 | Distances in metres where the distance factor is 1 and 0 |
| `w_conf`, `w_dist` | 0.7, 0.3 | Weights of confidence and distance in the risk score |
| `r_min`, `r_max` | 0.10, 0.40 | Footprint radius in metres for low and high confidence |
| `cost_min`, `cost_max` | 50, 180 | Peak cost for low and high risk |
| `sigma_factor` | 0.30 | Gaussian width as a fraction of the radius |
| `clamp_cost_below_inscribed` | true | Redundant in the current code: the cost is capped at 252 whatever its value |

The values used for the experiments are in the `local_costmap` section of [`nav2_config_pkg/config/nav2_params.yaml`](../nav2_config_pkg/config/nav2_params.yaml): radius 0.05 to 0.10 m, `cost_min` and `cost_max` both 254 (so the peak cost is the 252 cap), and `sigma_factor` 0.15.

## Changing the cost cap

The 252 limit is written in `updateCosts()` in `src/pothole_layer.cpp`. Two `std::min(252, ...)` calls apply it unconditionally: one limits the peak cost of a pothole, the other limits the cost of each painted cell. (A third, inside `if (clamp_cost_below_inscribed_)`, repeats the first.) To let the layer paint lethal cells, change the two unconditional limits to 254 and set `cost_max: 254` in the parameters, then rebuild.

The effect is that the inflation layer inflates around the potholes, adding a clearance zone of its `inflation_radius`, and the planners treat the pothole centre as an obstacle. Retest the avoidance behaviour after changing it.

## Use it in Nav2

Add the layer to the plugin list of the local costmap, **before** the inflation layer:

```yaml
local_costmap:
  local_costmap:
    ros__parameters:
      plugins: ["stvl_layer", "pothole_layer", "inflation_layer"]

      pothole_layer:
        plugin: "pothole_costmap_layer::PotholeLayer"
        enabled: true
        topic: "/pothole_tracker/objects"
        pothole_frame: "zed_left_camera_frame"
```

## Build

The package needs the Nav2 libraries (`nav2_costmap_2d`), `pluginlib` and the TF packages. Source your Nav2 install first, then:

```bash
cd ros2_ws
colcon build --packages-select pothole_costmap_layer
source install/setup.bash
```

The plugin was written for ROS 2 Foxy.

## Test it without a camera

Publish a fake pothole and look at the local costmap in RViz:

```bash
ros2 topic pub /pothole_tracker/objects std_msgs/msg/Float32MultiArray \
  "{data: [1.0, 0.0, 0.9, 1.5, 0.0, 0.0, 0.0, 0.0, 0.0]}" --rate 1
```

The position is relative to `pothole_frame`, so make sure TF connects that frame to the costmap frame.

## Files

```
pothole_costmap_layer/
├── include/pothole_costmap_layer/pothole_layer.hpp
├── src/pothole_layer.cpp
├── plugins.xml                       # pluginlib registration
├── config/pothole_layer_params.yaml  # example parameters
├── CMakeLists.txt
└── package.xml
```
