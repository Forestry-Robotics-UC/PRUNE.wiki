# PRUNE (ROS 1 Noetic) — v1.0

PRUNE is a stateless sensor fusion module that turns single-frame semantic
perception outputs plus geometry into semantic point cloud measurements.
Mapping and temporal fusion live elsewhere — PRUNE maintains **no semantic
map, object map, or accumulated voxel state**.

It replaces standard geometric LiDAR-to-camera projection with temporal input
validation, optional motion pre-correction, and a sequence of point-level
evidence gates (G1 invalid-mask, G2 depth-edge, G3 occlusion, G4 confidence).

## Demo

PRUNE functions live walkthrough:

<video src="https://raw.githubusercontent.com/wiki/Forestry-Robotics-UC/PRUNE/prune_functions_live_demo.mp4" controls width="800"></video>

## Start here

- [[Quickstart]] — build, run, test
- [[Architecture]] — module map and data flow
- [[ROS Contract]] — topics, services, TF requirements
- [[Parameters]] — full parameter reference (auto-generated)
- [[TF Cheatsheet]] — frame requirements and resolution order
- [[Failure Modes]] — startup/runtime troubleshooting playbook
- [[Core API]] — `prune_core` fusion functions and data types
- [[Public API]] — what's considered stable (v1.0)
- [[Glossary]] — terminology

## Responsibilities

- **Input**: semantic labels (+ optional confidence), depth image or LiDAR
  points, camera intrinsics, frame transforms, and optional invalid masks
  from PRUNE Perception.
- **Output**: a `SemanticPointCloud` in a target frame with per-point label
  and optional confidence. No map state is stored.
- **Modes**: depth-based fusion (RGB-D) and LiDAR projection fusion
  (LiDAR + camera).
- **Boundary**: neural inference and GPU model execution belong in the
  perception stack; PRUNE remains model-agnostic and consumes already-
  published image products.

## Repository layout

- `prune_core/`: catkin Python package; NumPy-only, ROS-agnostic core.
- `prune_ros/`: catkin ROS wrapper package (node, config, launch).
- `tests/`: pytest coverage for core fusion paths.
- `tools/`: offline diagnostics, ablation-suite, and validation utilities.

## Attribution and license

PRUNE is a derivative work based on **Semantic SLAM** by **Xuan Zhang**, with
subsequent contributions by **David Russell**.

Original project: https://github.com/floatlazer/semantic_slam

License: **GPL-3.0** — see `LICENSE` in the repository root.
