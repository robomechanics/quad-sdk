# Onboard Terrain Perception

Build the terrain map from a LiDAR on the robot instead of a pre-loaded mesh,
using [elevation_mapping_cupy](https://github.com/leggedrobotics/elevation_mapping_cupy)
(GPU elevation mapping, `ros2` branch) on the Go2's Jetson.

## Data flow

```
Mid-360 ── livox_ros_driver2 ──▶ /<ns>/perception/livox/lidar (PointCloud2)
                                        │
state/estimate ── terrain_map_bridge ──▶ /tf  map → body
static transform ─────────────────────▶ /tf  body → livox_frame
                                        ▼
                         elevation_mapping_cupy (GPU)
                                        │ /elevation_mapping_node/elevation_map_raw  [elevation]
                                        ▼
                               terrain_map_bridge
                                        │ /mapping/terrain_map_raw  [z]
                                        ▼
            grid_map filter chain (remote_driver.py) ──▶ /mapping/terrain_map ──▶ planners
```

Everything above the filter chain runs on the robot (`launch/perception.py`).
The filter chain and planners are unchanged; only the source of
`/mapping/terrain_map_raw` differs.

| Piece | Where |
|---|---|
| Mapper (submodule, pinned) | `external/elevation_mapping_cupy` |
| PointCloud2 helper the mapper imports (submodule) | `external/ros2_numpy` |
| Mid-360 driver (submodule) | `external/livox_ros_driver2` |
| Robot-side launch | `quad_utils/launch/perception.py` |
| Go2 mapper parameters | `quad_utils/config/elevation_mapping_go2.yaml` |
| LiDAR network config | `quad_utils/config/mid360_config.json` |
| TF + topic/layer/QoS glue | `quad_utils/src/terrain_map_bridge_node.cpp` |
| Mapper entry point | `quad_utils/scripts/elevation_mapping_cupy_node.py` |

## Requirements

- Jetson on JetPack 6 (L4T R36) with the `arm-learned` container (CUDA 12).
- The mapper's Python packages, installed into their own directory
  (`/opt/emc_pydeps`) so they cannot disturb the learned-policy stack:

  ```bash
  # inside the robot container; pass a wheel directory when the robot is offline
  scripts/install_perception_deps.sh [wheel_dir]
  ```

  The script ends with an import check and a small GPU kernel test. A rebuilt
  `arm-learned` image already contains these packages.

## Build

```bash
git submodule update --init external/elevation_mapping_cupy external/ros2_numpy external/livox_ros_driver2
cd external && ./setup_deps.sh && cd ..      # prepares the Livox package, skips unused mapper packages
colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release
```

New packages built: `elevation_map_msgs`, `elevation_mapping_cupy`, `ros2_numpy`,
`livox_ros_driver2`.

## Run

Same procedure as a normal hardware run, with one extra flag on each side.

On the robot:

```bash
ros2 launch quad_utils robot_driver.py \
    use_sim_time:=false is_hardware:=true mocap:=true perception:=true
```

On the remote machine:

```bash
ros2 launch quad_utils remote_driver.py terrain_source:=perception
```

Then stand and run `quad_plan.py` as usual. `perception:=true` includes
`launch/perception.py`, which can also be launched on its own to pass any of
its arguments.

Useful `perception.py` arguments:

| Argument | Default | Meaning |
|---|---|---|
| `lidar` | `true` | Start the Mid-360 driver. `false` to feed another cloud via `cloud_topic`. |
| `lidar_x/y/z`, `lidar_roll/pitch/yaw` | Go2 EDU bracket | Mounting transform body → LiDAR. Measure your mount. |
| `mapper_config` | `elevation_mapping_go2.yaml` | Mapper parameter overrides (resolution, map size, gating). |
| `unknown_fill_enabled` | `false` | Treat unobserved cells as flat ground at `unknown_fill_height`. |
| `publish_body_tf` | `true` | Broadcast map → body from `state/estimate`. |
| `pydeps_dir` | `/opt/emc_pydeps` | Where the mapper's Python packages live. |

## Things to know

- **Blind zone.** An upright Mid-360 sees about 7° below horizontal, so from
  the Go2's back the ground is first observed roughly 3 m ahead. Cells near
  the robot stay empty until the robot has looked at them from a distance, and
  empty cells are not valid footholds. On a floor that is known to be flat,
  `unknown_fill_enabled:=true` fills them.
- **Pose source.** The map is only as good as `state/estimate`. Indoors this
  is mocap; without mocap there is no global pose and the map will smear.
- **Traversability filter.** Upstream evaluates its small traversability
  network with CUDA PyTorch. The robot image carries CPU PyTorch only, so
  `elevation_mapping_cupy_node.py` evaluates the same network with CuPy.
- **First start is slow.** CuPy compiles its GPU kernels on first use and
  caches them. Start the mapper and wait for maps to appear before standing
  the robot up.
- **Check the load.** Watch `tegrastats` and the control-loop timing with the
  mapper running before walking; the mapper shares the Jetson's CPU, GPU and
  power budget with the controller.
