# Autonomous Mobile Manipulator Using ROS 2 (`mmbot`)

**Course:** STET302 IoT & Robotics (Vijaybhoomi University)  
**Title:** Design and Simulation of an Autonomous Mobile Manipulator Using ROS 2

## Environment

- **OS:** Ubuntu 24.04 LTS (WSL2)
- **Middleware:** ROS 2 Jazzy
- **Simulator:** Gazebo Harmonic (`gz sim` 8.x)
- **Navigation:** Nav2 + SLAM Toolbox + `robot_localization` (EKF)
- **Manipulation:** MoveIt 2 + `ros2_control` + `gz_ros2_control`

## Workspace Layout

- `ros2_ws/src/` — ROS 2 packages (`mmbot_description`, `mmbot_bringup`, `mmbot_moveit_config`, `mmbot_mission`)
- `scripts/` — automated test runner scripts
- `docs/` — agent handoff logs (`docs/agent_log/`) and runtime test evidence (`docs/test_logs/`)

## Quick Build & Run

```bash
source /opt/ros/jazzy/setup.bash
cd ros2_ws
colcon build --symlink-install
source install/setup.bash
ros2 launch mmbot_bringup full_demo.launch.yaml
```
