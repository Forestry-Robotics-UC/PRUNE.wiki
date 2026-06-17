# Quickstart

## Core (NumPy-only)

```bash
pip install -r requirements.txt
pytest -q
```

## ROS (Noetic)

In a catkin workspace:

```bash
rosdep update
rosdep install --from-paths src --ignore-src -r -y
catkin_make
source devel/setup.bash
roslaunch prune_ros prune.launch
```

Node defaults are split into:

- `prune_ros/config/core.yaml`
- `prune_ros/config/expert.yaml`

## Offline time sync (rosbag)

```bash
# Fast skew stats (nearest-neighbor deltas)
python tools/diagnostics/rosbag_time_skew.py /data/*.bag /camera/image /os_cloud_node/points

# Analyze all .bag files under a directory
python tools/diagnostics/rosbag_time_skew.py /data/bags /camera/image /os_cloud_node/points
```

## Docker

```bash
docker build -t ros-prune -f Docker/prune-noetic.Dockerfile .
docker run --rm -it ros-prune
```

See [[Architecture]] for the data-flow overview and [[Parameters]] for the
full tuning surface.
