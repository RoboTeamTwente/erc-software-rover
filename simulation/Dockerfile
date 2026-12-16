FROM docker.io/osrf/ros:jazzy-desktop-full@sha256:ae7ad3ac243da1dfd8bd402a2fa08e149ffbf7a385013bd8ef798d0800accdc8

ENV DEBIAN_FRONTEND=noninteractive \
    LIBGL_ALWAYS_SOFTWARE=1 \
    ROS_WS=/opt/ros_ws

RUN apt-get update && apt-get install -y --no-install-recommends \
      dbus-x11 \
      libgl1-mesa-dri \
      novnc \
      ros-jazzy-nav2-bringup \
      ros-jazzy-robot-localization \
      ros-jazzy-ros-gz \
      ros-jazzy-rtabmap-ros \
      ros-jazzy-teleop-twist-keyboard \
      ros-jazzy-tf2-tools \
      ros-jazzy-xacro \
      xfce4 \
      x11-utils \
      x11vnc \
      xvfb \
    && rm -rf /var/lib/apt/lists/*

WORKDIR ${ROS_WS}
COPY src/rtt_gazebo_sim src/rtt_gazebo_sim
COPY src/rtt_slam src/rtt_slam
COPY src/rtt_navigation src/rtt_navigation
COPY simulation/start-desktop.sh /usr/local/bin/start-desktop.sh
COPY simulation/start-simulation.sh /usr/local/bin/start-simulation.sh
COPY simulation/entrypoint.sh /usr/local/bin/simulation-entrypoint.sh

RUN sed -i 's/\r$//' /usr/local/bin/start-desktop.sh \
      /usr/local/bin/start-simulation.sh /usr/local/bin/simulation-entrypoint.sh && \
    chmod +x /usr/local/bin/start-desktop.sh \
      /usr/local/bin/start-simulation.sh /usr/local/bin/simulation-entrypoint.sh

RUN sed -i 's/\r$//' src/rtt_gazebo_sim/scripts/*.py && \
    . /opt/ros/jazzy/setup.sh && \
    colcon build --packages-select rtt_gazebo_sim rtt_slam rtt_navigation

WORKDIR /data
EXPOSE 6080
ENTRYPOINT ["/usr/local/bin/simulation-entrypoint.sh"]
