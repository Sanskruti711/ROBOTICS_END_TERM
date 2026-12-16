# Checkpoint 3 (CP3): Differential Drive, Arm & Gripper Controllers

## Agent 1: CODER

Implemented CP3 control integration across `mmbot_description` and `mmbot_bringup`:
- Updated `ros2_ws/src/mmbot_description/description/mmbot.urdf.xacro`:
  - Added `use_sim` and `controllers_yaml` xacro arguments (no hardcoded absolute paths).
  - Added `gz-sim-diff-drive-system` driving all 4 wheels (`front_left_wheel_joint`, `rear_left_wheel_joint`, `front_right_wheel_joint`, `rear_right_wheel_joint`) with `wheel_separation=0.41` m and `wheel_radius=0.08` m, publishing `/odom` (`odom` -> `base_footprint`) and subscribing to `/cmd_vel`.
  - Added `gz_ros2_control` plugin (`$(arg controllers_yaml)`) and `<ros2_control name="GazeboSystem">` exposing read-only state interfaces for the 4 wheels and position command/state interfaces for the 4 arm joints and 2 gripper finger joints.
- Created `ros2_ws/src/mmbot_bringup/config/controllers/controllers.yaml`:
  - `joint_state_broadcaster`
  - `arm_controller` (`JointTrajectoryController` on `arm_base_joint`, `shoulder_joint`, `elbow_joint`, `wrist_joint`)
  - `gripper_controller` (`JointTrajectoryController` on `left_finger_joint`, `right_finger_joint`)
- Updated `ros2_ws/src/mmbot_bringup/config/bridge/ros_gz_bridge.yaml` to bridge `/cmd_vel` (`ROS_TO_GZ`) and `/odom` (`GZ_TO_ROS`).
- Updated `ros2_ws/src/mmbot_bringup/launch/gazebo.launch.yaml` to pass `use_sim:=true controllers_yaml:=...` and spawn `joint_state_broadcaster`, `arm_controller`, and `gripper_controller`.
- Updated `package.xml`, `setup.py`, and unit tests (`test_bringup_files.py`, `test_urdf_xacro.py`).

### How to run
```bash
source /opt/ros/jazzy/setup.bash
cd ros2_ws && colcon build --symlink-install && source install/setup.bash
ros2 launch mmbot_bringup gazebo.launch.yaml
```

**Status:** Ready for review

## Agent 2: CHECKER (Initial Review)

Static review of CP3 (`mmbot_description` + `mmbot_bringup`):
- `xacro` -> `check_urdf` passes with `use_sim:=false` and `use_sim:=true`.
- Joint names across `mmbot.urdf.xacro` (`<ros2_control>` + diff-drive) and `controllers.yaml` match 100%.
- No hardcoded user paths (`controllers_yaml` passed via xacro arg `$(find-pkg-share mmbot_bringup)/config/controllers/controllers.yaml`).
- `setup.py` installs `config/controllers/*.yaml`; `package.xml` lists all control dependencies.
- `colcon build` clean; `8 tests, 0 errors, 0 failures, 0 skipped` (`CP3_build_test.log`).

**Status:** PASS

## Agent 3: TESTER (Run 1) & Agent 4: FIXER

- **Run 1 finding:** `joint_state_broadcaster` spawner timed out (`Switch controller timed out after 5 seconds!`) while Gazebo `ogre2` finished initial frame compilation, leaving `joint_state_broadcaster` inactive even though `arm_controller`, `gripper_controller`, and diff-drive passed.
- **Fixer:** Added `--switch-timeout 30` to `joint_state_broadcaster_spawner`, `arm_controller_spawner`, and `gripper_controller_spawner` in `ros2_ws/src/mmbot_bringup/launch/gazebo.launch.yaml`.

## Agent 2: CHECKER (Re-verify) & Agent 3: TESTER (Re-verify)

- Ran `bash scripts/verify_cp3.sh` (`docs/test_logs/CP3_launch.log`, `docs/test_logs/CP3_runtime.log`):
  - `ros2 control list_controllers`: `joint_state_broadcaster`, `arm_controller`, and `gripper_controller` all `active`.
  - Diff-drive `/cmd_vel` (`linear.x=0.25` for 4 s) moved robot from `(0.000, 0.000)` to `(0.243, 0.000)` on `/odom`.
  - `arm_controller/follow_joint_trajectory` (`[0.3, 0.8, 1.1, -0.5]`) and `gripper_controller/follow_joint_trajectory` (`[0.04, 0.04]` -> `[0.005, 0.005]`) all returned `SUCCEEDED`.
  - `/joint_states` verified exact positions: `arm_base_joint=0.3000`, `shoulder_joint=0.8000`, `elbow_joint=1.1000`, `wrist_joint=-0.5000`, `left_finger_joint=0.0050`, `right_finger_joint=0.0050`.
- Re-ran `bash scripts/run_all_tests.sh` (`docs/test_logs/CP3_build_test.log`): `8 tests, 0 errors, 0 failures, 0 skipped`.

**Status:** PASS
