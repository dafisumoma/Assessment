# Docker — Reproducible Build Environment

Docker provides a reproducible ROS 2 Jazzy environment with all dependencies pre-installed. This is the chosen bonus deliverable for the assessment.

## What the Image Provides

- ROS 2 Jazzy base (`ros:jazzy-ros-base`)
- Nav2, Nav2 bringup, Nav2 messages
- TurtleBot3 and TurtleBot3 Gazebo simulation
- `ros_gz` for ROS–Gazebo bridge
- SLAM Toolbox (optional map generation)
- `tf_transformations` for quaternion math
- colcon, rosdep, vcstool
- `TURTLEBOT3_MODEL=burger` pre-set
- ROS setup automatically sourced in interactive shells

## Build

From the repository root:

```bash
docker build -f docker/Dockerfile -t greenhouse-nav:jazzy .
```

The `.dockerignore` file excludes `build/`, `install/`, `log/`, and PDFs from the build context for faster builds.

## Run

### Interactive shell (bind-mount workspace)

```bash
docker run --rm -it \
  --net=host \
  -v "$PWD:/workspace" \
  greenhouse-nav:jazzy
```

Inside the container:

```bash
# ROS is already sourced; build the workspace
colcon build --symlink-install
source install/setup.bash

# Run tests
colcon test --packages-select greenhouse_nav
colcon test-result --verbose

# Dry-run the mission (no Gazebo needed)
ros2 run greenhouse_nav greenhouse_mission --ros-args -p dry_run:=true
```

### Headless simulation

Headless Gazebo Sim may work inside Docker if GPU/DRI passthrough is configured:

```bash
docker run --rm -it \
  --net=host \
  -v "$PWD:/workspace" \
  --device=/dev/dri \
  greenhouse-nav:jazzy

# Inside:
export TURTLEBOT3_MODEL=burger
export ROS_LOG_DIR="/workspace/log/ros"
world="$(ros2 pkg prefix --share greenhouse_nav)/worlds/greenhouse_minimal.sdf"
ros2 launch greenhouse_nav greenhouse_world.launch.py gz_args:="$world -r -s"
```

## Gazebo GUI

Gazebo GUI from Docker requires additional host-specific configuration:

- X11: `-e DISPLAY=$DISPLAY -v /tmp/.X11-unix:/tmp/.X11-unix`
- Wayland: `-e WAYLAND_DISPLAY=$WAYLAND_DISPLAY -v $XDG_RUNTIME_DIR/$WAYLAND:$XDG_RUNTIME_DIR/$WAYLAND`
- NVIDIA GPU: `--gpus all -e NVIDIA_DRIVER_CAPABILITIES=all`

Exact flags depend on the host display server and GPU. For the assessment, Docker is most useful for dependency reproducibility, workspace builds, and dry-run validation. Full GUI simulation is best run on the host.

## What Docker Validates

- All ROS 2 / Nav2 / TurtleBot3 / Gazebo dependencies install cleanly
- The workspace builds from source with `colcon build`
- Code-style tests pass
- The mission node dry-run works (waypoint loading, boustrophedon sequence)

## Limitations

- GPU-accelerated Gazebo rendering inside Docker is host-dependent
- Gazebo GUI and RViz need display socket sharing (not configured)
- Full navigation mission inside Docker is not yet validated
- Image size: ~2–3 GB (typical for ROS + Gazebo)
