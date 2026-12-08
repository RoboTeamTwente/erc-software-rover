# rtt_cv_rock

ROS 2 Python node for running Ultralytics YOLO on the camera image stream and
publishing annotated images.

## Package structure

- `rtt_cv_rock/cv_node.py`: ROS 2 node and `cv_rock_node` command.
- `models/best.pt`: model weights.
- `package.xml`: ROS dependencies.
- `setup.py`: Python dependencies and console entry point.

## Install and build

From the repository root, with ROS 2 and `colcon` installed:

```bash
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -r -y

python3 -m venv --system-site-packages .venv  # create once
source .venv/bin/activate
python -m pip install 'setuptools>=30.3,<80' 'ultralytics' 'numpy<2'

python3 "$(command -v colcon)" build --packages-select rtt_cv_rock \
  --build-base build-venv --install-base install-venv
source install-venv/setup.bash
```

The virtual environment uses `--system-site-packages` so the node can access
ROS Python packages installed by `rosdep`. Build into the separate
`build-venv`/`install-venv` overlay so its ROS executable uses the venv Python
that has Ultralytics installed.

## Run

From the repository root, source ROS, activate `.venv`, and source the overlay
in each new terminal:

```bash
source /opt/ros/$ROS_DISTRO/setup.bash
source .venv/bin/activate
source install-venv/setup.bash

ros2 run rtt_cv_rock cv_rock_node --ros-args \
  --params-file src/rtt_cv_rock/config/cv_rock.yaml \
  -p weights:=src/rtt_cv_rock/models/best.pt
```

The node subscribes to `/camera/camera/color/image_raw` and publishes
`/CvRockNode/image_annotated`. Its input topic, confidence threshold, and image
size are configured in `config/cv_rock.yaml`; the weights path is supplied on
the command line.

## Run the camera and view images

Start the RealSense camera in a separate terminal from the repository root:

```bash
source /opt/ros/jazzy/setup.bash
source install-venv/setup.bash
ros2 launch realsense2_camera rs_launch.py \
  rgb_camera.color_profile:=640x480x15 \
  align_depth.enable:=false \
  enable_depth:=false
```

In another terminal, launch the detector using the same ROS and workspace
overlays as above:

```bash
source /opt/ros/jazzy/setup.bash
source .venv/bin/activate
source install-venv/setup.bash

ros2 run rtt_cv_rock cv_rock_node --ros-args \
  --params-file src/rtt_cv_rock/config/cv_rock.yaml \
  -p weights:=src/rtt_cv_rock/models/best.pt
```

To inspect an image topic with the RQT viewer, open another terminal:

```bash
source /opt/ros/jazzy/setup.bash
ros2 run rqt_image_view rqt_image_view
```

Select `/CvRockNode/image_annotated` in the viewer to see the detector output.
