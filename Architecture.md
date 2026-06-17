# Architecture summary

## Module map

### `prune_core` (ROS-agnostic)

- `types/observations.py`: NumPy dataclasses
- `utils/validation.py`: shape/dtype/SE(3) validation helpers
- `utils/masks.py`: invalid-mask sampling and suppression helpers
- `projection/depth.py`: depth image → 3D points (with optional `max_depth_m`)
- `projection/lidar_projection.py`: LiDAR → image projection
- `transforms/se3.py`: SE(3) point transforms
- `colored_pcl/fusion.py`: public fusion entry points

### `prune_ros` (ROS wrappers)

- `scripts/prune_node.py`: roslaunch entrypoint
- `prune_ros/node/prune_node.py`: main ROS node
- `prune_ros/conversions.py`: fast `sensor_msgs` → NumPy conversion
- `prune_ros/pc2.py`: NumPy → `PointCloud2` packing
- `prune_ros/ply.py`: async PLY export
- `prune_ros/tf_utils.py`: TF → matrix utilities
- `prune_ros/status.py`: periodic status reporting

## Data flow (single frame)

1. Subscribed inputs:
   - semantic image
   - geometry (depth image or LiDAR cloud)
   - camera info
   - optional confidence image
   - optional invalid-mask image from PRUNE Perception
2. Temporal pairing: candidate semantic/geometry pairs outside
   `~pair_max_dt_sec` are logged and dropped before projection.
3. Optional motion pre-correction:
   - semantic undistort
   - rolling-shutter correction (IMU-based, per-row)
   - LiDAR deskew (rotation and/or translation)
4. Core fusion:
   - depth mode: `fuse_depth_semantics(...)`
   - LiDAR mode: `fuse_lidar_semantics(...)`
5. Sequential evidence gates (LiDAR mode):
   - **G1** invalid-mask rejection (patch-based, with majority-vote label
     sampling)
   - **G2** depth-edge rejection (Sobel-based boundary-risk detection)
   - **G3** occlusion consistency (z-buffer-style nearest-depth check)
   - **G4** confidence threshold (suppression)
   - A point rejected by an active gate is not passed to later gates.
     Suppression-mode gates keep the 3D point but reset label/confidence.
6. Optional projection-health diagnostics and adaptive gate tightening.
   - Each gate computes a [[Glossary#would-hit-counter|would-hit counter]]
     regardless of whether it is active, so a disabled gate's potential
     impact can still be measured without changing the output cloud.
7. Publish semantic `PointCloud2`.

## Configuration entry points

- **YAML defaults**: `config/core.yaml` + `config/expert.yaml` loaded via
  `rosparam` under `prune_node/*`
- **Launch overrides**: `<param>` overrides YAML if set (avoid empty-string
  overrides)
- **Project overrides**: optional site-specific YAML layered after
  core/expert in launch
- **Extrinsics**:
  - preferred: TF/URDF (read at init / first callback)
  - bag replay / fixed rigs: static `~static_*` matrices to avoid TF waits

See [[Parameters]] for the full list of gate and motion-correction knobs.
