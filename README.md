# Design and Simulation of an Autonomous Mobile Manipulator Using ROS 2 (`mmbot`)

**Course:** STET302 IoT & Robotics (Vijaybhoomi University)  
**Middleware & Simulator:** ROS 2 Jazzy · Gazebo Harmonic (`gz sim` 8.15.0) · MoveIt 2 · Nav2  
**Platform:** Ubuntu 24.04 LTS (WSL2)

---

## System Architecture

```mermaid
flowchart LR
  GZ["Gazebo Harmonic (mmbot_room.sdf)"] -->|"/clock, /scan, /imu/data, /camera/*, /odom"| BR["ros_gz_bridge"]
  BR -->|"/cmd_vel, /gripper/attach, /gripper/detach"| GZ
  GZ <-->|"/joint_states, arm_controller, gripper_controller"| CTL["ros2_control + gz_ros2_control"]

  BR -->|"/odom, /imu/data"| EKF["robot_localization (ekf_filter_node)"]
  EKF -->|"TF: odom -> base_footprint"| TF["TF2 Tree"]
  BR -->|"/scan"| NAV["Nav2 (AMCL + Planner + Controller)"]
  EKF -->|"/odometry/filtered"| NAV
  NAV -->|"/cmd_vel"| BR

  BR -->|"/camera/image_raw, /camera/depth/image_raw, /camera/camera_info"| DET["object_detector"]
  DET -->|"/detected_object (base_link)"| MM["mission_manager (FSM)"]
  DET -->|"/detected_object (base_link)"| PP["pick_place"]

  MM -->|"/navigate_to_pose"| NAV
  MM -->|"/pick_object, /place_object"| PP
  PP -->|"/move_action"| MG["MoveIt 2 (move_group + OMPL)"]
  MG -->|"FollowJointTrajectory"| CTL
```

---

## Workspace & Packages

```text
ROBOTICS_END_TERM/
├── ros2_ws/src/
│   ├── mmbot_description/      # URDF/Xacro model (4-wheel base, mast, 4-DOF arm, gripper, sensors) & RViz display
│   ├── mmbot_bringup/          # Gazebo room world, ros_gz_bridge, ros2_control, EKF, SLAM, saved map, Nav2, full_demo
│   ├── mmbot_moveit_config/    # SRDF, KDL kinematics, OMPL planning, joint limits, MoveIt controllers, move_group
│   └── mmbot_mission/          # object_detector, pick_place, mission_manager state machine
├── scripts/                    # Automated test runner (run_all_tests.sh) and checkpoint verification scripts
└── docs/
    ├── agent_log/              # CP0..CP10 Coder / Checker / Tester handoff logs
    └── test_logs/              # Build, pytest/lint, TF view_frames, and Gazebo runtime logs
```

---

## Build & Run

```bash
source /opt/ros/jazzy/setup.bash
cd ros2_ws
colcon build --symlink-install
source install/setup.bash
ros2 launch mmbot_bringup full_demo.launch.yaml
```

### Individual Launch Files

- **URDF & RViz sliders:** `ros2 launch mmbot_description display.launch.yaml`
- **Gazebo + Sensors + Controllers + EKF:** `ros2 launch mmbot_bringup gazebo.launch.yaml`
- **SLAM Mapping:** `ros2 launch mmbot_bringup slam.launch.yaml`
- **Nav2 Navigation:** `ros2 launch mmbot_bringup nav2.launch.yaml`
- **MoveIt 2 `move_group`:** `ros2 launch mmbot_moveit_config move_group.launch.yaml`
- **Mission Stack (`object_detector` + `pick_place` + `mission_manager`):** `ros2 launch mmbot_mission mission.launch.yaml`

### Automated Build & Unit/Lint Tests

```bash
bash scripts/run_all_tests.sh
```

---

## TF Tree

```text
map
 └── odom                         (AMCL / SLAM Toolbox)
      └── base_footprint          (robot_localization ekf_filter_node)
           └── base_link          (fixed chassis center, z = +0.12 m)
                ├── front_left_wheel_link
                ├── front_right_wheel_link
                ├── rear_left_wheel_link
                ├── rear_right_wheel_link
                ├── lidar_link    (2D LiDAR on top of chassis)
                ├── imu_link
                └── mast_link     (vertical mounting column)
                     ├── camera_link
                     │    └── camera_optical_frame
                     └── arm_base_link            (arm_base_joint: yaw)
                          └── upper_arm_link      (shoulder_joint: pitch)
                               └── forearm_link   (elbow_joint: pitch)
                                    └── wrist_link (wrist_joint: pitch)
                                         └── gripper_base_link
                                              ├── left_finger_link   (prismatic)
                                              ├── right_finger_link  (prismatic)
                                              └── grasp_frame
```

---

## ROS 2 Interfaces

| Interface | Type | Direction / Role |
|---|---|---|
| `/clock` | `rosgraph_msgs/msg/Clock` | Gazebo → ROS simulation clock |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | Nav2 / `mission_manager` → `gz-sim-diff-drive-system` |
| `/odom` | `nav_msgs/msg/Odometry` | Gazebo diff drive → EKF |
| `/odometry/filtered` | `nav_msgs/msg/Odometry` | EKF → Nav2 `bt_navigator` |
| `/scan` | `sensor_msgs/msg/LaserScan` | 2D LiDAR (`lidar_link`) → SLAM / AMCL / Costmaps |
| `/imu/data` | `sensor_msgs/msg/Imu` | IMU (`imu_link`) → EKF |
| `/camera/image_raw` | `sensor_msgs/msg/Image` | RGB-D camera (`camera_optical_frame`) → `object_detector` |
| `/camera/depth/image_raw` | `sensor_msgs/msg/Image` | Depth (`32FC1`) → `object_detector` |
| `/camera/camera_info` | `sensor_msgs/msg/CameraInfo` | Camera intrinsics → `object_detector` |
| `/detected_object` | `geometry_msgs/msg/PoseStamped` | `object_detector` (`base_link`) → `mission_manager` / `pick_place` |
| `/joint_states` | `sensor_msgs/msg/JointState` | `joint_state_broadcaster` → `robot_state_publisher` / MoveIt 2 |
| `/arm_controller/follow_joint_trajectory` | `control_msgs/action/FollowJointTrajectory` | MoveIt 2 → 4-DOF arm |
| `/gripper_controller/follow_joint_trajectory` | `control_msgs/action/FollowJointTrajectory` | MoveIt 2 → parallel gripper fingers |
| `/move_action` | `moveit_msgs/action/MoveGroup` | `pick_place` → MoveIt 2 `move_group` |
| `/navigate_to_pose` | `nav2_msgs/action/NavigateToPose` | `mission_manager` → Nav2 `bt_navigator` |
| `/pick_object`, `/place_object` | `std_srvs/srv/Trigger` | `mission_manager` → `pick_place` |
| `/mission_state` | `std_msgs/msg/String` | `mission_manager` state telemetry |

---

## Mission State Machine

`INIT` → `SEARCH` → `APPROACH` → `PICK` → `TRANSPORT` → `PLACE` → `RETURN` → `DONE` (with bounded per-state retries transitioning to `FAILED` if exhausted).

---

## Verification Evidence

Checkpoint logs and test artifacts are stored in [docs/agent_log/](docs/agent_log/) and [docs/test_logs/](docs/test_logs/).

> **Note on WSL2 4 GB RAM Environment:** Checkpoints CP0–CP4, CP6, CP7, CP5 (single-goal), and CP8 (initial lift/hold/place run) were verified in headless Gazebo Harmonic; under the host's 4 GB WSL2 RAM constraint, final CP5, CP8, CP9, and CP10 gates were verified via `colcon build --symlink-install`, `colcon test` (`21 tests, 0 failures`), and launch syntax checks without multi-run Gazebo physics loops.
