# RogMap_2D

ROG-Map local map package for ground robots.

This repository is modified from the ROS 2 version of `rog_map` in [SUPER](https://github.com/hku-mars/SUPER) by HKU-MaRS;
the underlying 3D sliding-window probabilistic map, ray casting, and ESDF algorithms come from [ROG-Map](https://github.com/hku-mars/ROG-Map).
The current build only enables ROS 2 (`CMakeLists.txt` defines `USE_ROS2`, `ORIGIN_AT_CORNER`);
the ROS 1 build files under `ros/` and `include/rog_map_ros/rog_map_ros1.hpp` are not part of the current compilation.

## Changes Relative to Upstream

1. **Slicing by robot odom height**
   `projection.z_min` / `z_max` are defined in the odom frame (relative to the robot); the actual sampling interval is
   `cur_odom.z + [z_min, z_max]`, intersected with `esdf.local_update_box`.
   The slicing band moves up and down with the robot, performing only a z translation, with no rotation or TF transform.
   Implementation: `ProbMap::projectionZRange()`, `queryCell2D()`.

2. **2D projection of ESDF / gridmap**
   The 3D signed distance of `ESDFMap` is reduced with min-over-z to produce a 2D `Field2D`.
   `projection.output_esdf: false` publishes `nav_msgs/OccupancyGrid` (`rog_map/proj2d`);
   `true` publishes a 2D distance field as `sensor_msgs/PointCloud2` (`rog_map/proj2d_sdf`, where `intensity` = signed distance).
   Implementation: `include/rog_map/projection2d.h`, `src/projection2d.cpp`,
   `ProbMap::buildField2D()`, `ROGMapROS::publishProj2D()`.

3. **Gridmap time decay**
   Obstacles decay according to the last hit time `last_hit_time_` of each voxel:
   unchanged within `keep_time`; linearly pushed toward free between `keep_time` and `clear_time`;
   pushed back to free directly beyond `clear_time`. An optional active list iterates only over voxels that have been hit.
   Implementation: `ProbMap::applyDecay()`. Default `decay.enable: false`.

## Dependencies

- ROS 2 (`rclcpp`, `nav_msgs`, `sensor_msgs`, `visualization_msgs`, `tf2_ros`, `message_filters`, `pcl_ros`, `pcl_conversions`)
- PCL, Eigen3, yaml-cpp
- `libdw` (used by `backward.hpp` in `Apps/rog_map_node.cpp`)

## Build

```bash
cd ~/ros2_ws/src
git clone <this-repo> rog_map
cd ~/ros2_ws
colcon build --packages-select rog_map
source install/setup.bash
```

## Run (launch version)

```bash
ros2 launch rog_map rog_map.launch.py
```

Optional arguments:

```bash
# Specify a yaml under config/
ros2 launch rog_map rog_map.launch.py config_name:=rog_map.yaml

# Simulated clock
ros2 launch rog_map rog_map.launch.py use_sim_time:=true
```

Notes:

- `config_name` is just a filename; the entry point reads `<package source root>/config/<config_name>`,
  so editing the yaml does not require reinstalling.
- The input point cloud must already be transformed into the odom / world frame; this package does not look up TF.
- `visualization.frame_id` only labels the message and must match the actual upstream frame (default `camera_init`).
- The node internally uses several `MutuallyExclusive` callback groups; the entry point uses a `MultiThreadedExecutor`.
- `visualization.enable` controls whether publishers are created; `projection.enable` only controls whether computation happens.
- `pub_odom_tf` is disabled by default to avoid conflicting with upstream TF broadcasters such as FAST-LIO.

## Interfaces

### Subscriptions

| Topic | Type | QoS |
|---|---|---|
| `ros_callback.cloud_topic` (default `/cloud_registered`) | `sensor_msgs/msg/PointCloud2` | best_effort, keep_last 1 |
| `ros_callback.odom_topic` (default `/Odometry`) | `nav_msgs/msg/Odometry` | best_effort, keep_last 1 |

### Publications

Publication QoS is reliable, keep_last 1, volatile.

| Topic | Type | Condition / Meaning |
|---|---|---|
| `rog_map/occ` | `PointCloud2` | 3D occupied voxels |
| `rog_map/unk` | `PointCloud2` | `visualization.pub_unknown_map_en` |
| `rog_map/inf_occ` | `PointCloud2` | Inflated occupied voxels |
| `rog_map/inf_unk` | `PointCloud2` | `pub_unknown_map_en && unk_inflation_en` |
| `rog_map/esdf` | `PointCloud2` | `esdf.enable`, published once per generated map frame |
| `rog_map/proj2d` | `nav_msgs/OccupancyGrid` | `projection.enable && !projection.output_esdf` |
| `rog_map/proj2d_sdf` | `PointCloud2` | `projection.enable && projection.output_esdf` |
| `rog_map/frontier` | `PointCloud2` | `frontier_extraction_en` |
| `rog_map/map_bound` | `MarkerArray` | Visualization of the local map / update range / ESDF range |

`rog_map/proj2d` values: `-1` unknown, `0` free, `99` inner inflation band, `0~99` linear outer inflation band, `100` occupied.

### Main Parameters

```yaml
resolution: 0.1
map_size: [50, 50, 6]
map_sliding:
  enable: true
  threshold: 0.3

raycasting:
  ray_range: [0.03, 10]
  local_update_box: [10, 10, 2.5]
  p_hit: 0.9
  p_miss: 0.45

esdf:
  enable: true
  resolution: 0.1
  local_update_box: [12, 12, 1.6]   # Also constrains the z range of the 2D projection

projection:
  enable: true
  z_min: -0.5        # odom frame, relative to the robot
  z_max: 0.2
  max_distance: 6.0
  min_distance: -3.0
  output_esdf: false # false -> proj2d; true -> proj2d_sdf

decay:
  enable: false
  keep_time: 0.5
  clear_time: 1.2
  active_list_enable: false

visualization:
  enable: true
  frame_id: "camera_init"
  time_rate: 2
  range: [15, 15, 4]
```

### C++ Interface

```cpp
#include <rog_map_ros/rog_map_ros2.hpp>

auto map = std::make_shared<rog_map::ROGMapROS>(node, cfg_path);
```

Query interfaces are inherited from `ROGMap` / `ProbMap`:

```cpp
map->isLineFree(start, end);                 // ray traversability
map->getNearestCellIs(type, pos, out, max_d);// nearest cell of a given type
map->getGridType(pos);                       // KNOWN_FREE / OCCUPIED / UNKNOWN / OUT_OF_MAP
map->getField2D();                           // 2D projection field
```

`ROGMap::updateMap(cloud, pose)` is only used for the manual update mode with `ros_callback.enable: false`.

## Directory Layout

```text
Apps/                  # ROS 2 entry point rog_map_node
include/rog_map/       # map core, ESDF, 2D projection, ray casting
include/rog_map_ros/   # ROGMapROS wrapper (currently active ros2.hpp)
src/                   # map implementations
launch/                # rog_map.launch.py
config/rog_map.yaml    # parameters and switches
docs/                  # design docs and refactor records
```

## License

The core code follows the upstream ROG-Map LGPL-3.0 (or later) license; use and redistribution must comply with the upstream license.
