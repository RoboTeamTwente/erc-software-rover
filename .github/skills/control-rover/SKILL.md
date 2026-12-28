---
name: control-rover
description: ROS 2 and Gazebo endpoints for inspecting and controlling the simulated rover in a running simulation.
---

Compose service: `simulation` in `compose.sim.yaml`. ROS environment: `/opt/ros/jazzy/setup.bash`. Startup is separate: `start-simulation`.

- ROS `/cmd_vel` (`geometry_msgs/msg/Twist`): `linear.x` in m/s, `angular.z` in rad/s (positive left). Timeout: 0.5 s of simulation time.
- ROS `/actuators` (`actuator_msgs/msg/Actuators`): steering positions (rad) and wheel velocities (rad/s), ordered FL, FR, RL, RR.
- ROS `/joint_states`, `/wheel/odom`, `/imu/data`, `/clock`: joint feedback, wheel odometry, IMU and simulation time.
- Gazebo `/world/mars_yard/dynamic_pose/info` (`gz.msgs.Pose_V`): ground-truth world pose of `rtt_rover`.
- SLAM stack only: ROS `/odometry/filtered`, `/rtabmap/map` and Nav2 action `/navigate_to_pose`.
