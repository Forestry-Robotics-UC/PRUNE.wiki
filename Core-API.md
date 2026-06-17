# Core API reference

`prune_core` is ROS-agnostic, NumPy-only, and stateless: every function below
processes a single frame and performs no temporal fusion or mapping.

## Fusion functions

### `prune_core.colored_pcl.fuse_depth_semantics`

```python
fuse_depth_semantics(
    semantic: SemanticObservation,
    depth: DepthObservation,
    intrinsics: np.ndarray,
    target_T_depth: np.ndarray,
    include_unlabeled: bool = False,
    max_depth_m: Optional[float] = None,
) -> SemanticPointCloud
```

Fuse aligned semantic + depth into a semantic point cloud in the target frame.

- `semantic`: labels (and optional confidence), shape `(H, W)`.
- `depth`: depth image aligned with `semantic.labels`, shape `(H, W)`, meters.
- `intrinsics`: camera matrix `K`, shape `(3, 3)`.
- `target_T_depth`: homogeneous transform `(4, 4)` mapping depth-frame points
  into the output frame.
- `include_unlabeled`: keep points with negative label (e.g. `-1`) if true.
- `max_depth_m`: optional max depth in meters; values beyond are dropped.

Returns a `SemanticPointCloud` (`points_xyz` shape `(N, 3)`, `labels` shape
`(N,)` int64, `confidence` shape `(N,)` float32 or `None`).

Raises `ValueError` on invalid shapes/dtypes/transforms.

### `prune_core.colored_pcl.fuse_lidar_semantics`

```python
fuse_lidar_semantics(
    semantic: SemanticObservation,
    lidar_points: PointObservation,
    intrinsics: np.ndarray,
    camera_T_lidar: np.ndarray,
    target_T_lidar: np.ndarray,
    include_unlabeled: bool = False,
    patch_size: int = 1,
) -> SemanticPointCloud
```

Project LiDAR into an image, sample semantics, and emit a semantic point
cloud.

- `lidar_points`: shape `(N, 3)` in the LiDAR frame.
- `camera_T_lidar` / `target_T_lidar`: homogeneous transforms `(4, 4)`.
- `include_unlabeled`: if true, also output out-of-image points with label
  `-1` (and confidence `0` if enabled); otherwise drop them.
- `patch_size`: odd patch size for robust label sampling around each
  projected pixel (1=center, 3=3x3, 5=5x5, ...).

Raises `ValueError` on invalid shapes/dtypes/transforms, `RuntimeError` if
internal projection bookkeeping becomes inconsistent.

## Dataclasses (`prune_core.types.observations`)

- **`SemanticObservation`** — per-frame semantic labels (+ optional
  confidence) from perception. `labels: (H, W)` int, unknown may be `-1`.
  `confidence: (H, W)` optional, any numeric dtype.
- **`DepthObservation`** — `depth: (H, W)`, meters.
- **`PointObservation`** — `points_xyz: (N, 3)` in the source sensor frame.
- **`SemanticPointCloud`** — output measurement, not a map: `points_xyz: (N, 3)`
  in the target frame, `labels: (N,)` aligned with `points_xyz`, `confidence:
  (N,)` optional.

## Validation helpers (`prune_core.utils.validation`)

- **`ensure_float_matrix(mat, shape)`** — ensure shape/dtype, returns
  `float64`. Raises `ValueError` if shape is wrong or values aren't finite.
- **`require_homogeneous_transform(transform)`** — validate a 4x4 SE(3)
  transform (last row `[0,0,0,1]`, top-left 3x3 orthonormal with `det(R)=+1`).
  Raises `ValueError` if invalid.
- **`flatten_masked(values, mask)`** — flatten `values` using a same-shape
  boolean `mask`. Raises `ValueError` on shape/dtype mismatch.

## Mask helpers (`prune_core.utils.masks`)

- **`invalid_image_to_mask(image, *, invalid_value=255, dilate_px=0)`** —
  convert an invalid-mask image to a boolean mask (`True` = invalid/rejected),
  with optional dilation.
- **`sample_invalid_mask(mask, u, v, *, default_invalid=True)`** — sample
  mask values at projected pixel coordinates; out-of-bounds defaults to
  invalid.
- **`apply_invalid_projection_samples(invalid, *, labels=None,
  confidence=None, rgb_values=None)`** — suppress projected samples marked
  invalid: geometry is kept, label becomes `-1`, confidence/RGB become zero.

See [[Public API]] for what's considered stable in v1.0.
