# Checkpoint 1 (CP1): `mmbot_description` Xacro & RViz Display Launch

## Agent 1: CODER

Implemented `ros2_ws/src/mmbot_description` (`ament_python` package following `r3bot` conventions without its bugs):
- `description/mmbot.urdf.xacro`:
  - `base_footprint` -> `base_link` chassis (`0.50 x 0.36 x 0.12` m)
  - 4 differential-drive wheel links (`front_left`, `front_right`, `rear_left`, `rear_right`) via xacro macro
  - Vertical mounting column (`mast_link`, `0.34` m tall)
  - 4-DOF revolute arm (`arm_base_joint` yaw, `shoulder_joint` pitch, `elbow_joint` pitch, `wrist_joint` pitch)
  - Two-finger parallel gripper (`gripper_base_link`, `left_finger_joint`, `right_finger_joint`, `grasp_frame`)
  - Sensors: 2D LiDAR (`lidar_link` on top of chassis), IMU (`imu_link`), RGB-D camera (`camera_link` + `camera_optical_frame`)
- `config/rviz/display.rviz`: Grid, RobotModel (`/robot_description`), and TF displays on `base_footprint` fixed frame
- `launch/display.launch.yaml`: `%YAML 1.2` launch starting `robot_state_publisher` (expanding xacro), `joint_state_publisher_gui`, and `rviz2`
- `setup.py` & `package.xml`: proper `glob()` paths for `description/`, `launch/`, `config/rviz/`, complete `<depend>`/`<test_depend>` tags, Apache-2.0 license, no `TODO`s
- `test/test_urdf_xacro.py` & `test/test_linters.py`: URDF/Xacro + `check_urdf` + forward-kinematics reach check + `ament_flake8` + `ament_pep257`

### How to run
```bash
source /opt/ros/jazzy/setup.bash
cd ros2_ws && colcon build --symlink-install && source install/setup.bash
ros2 launch mmbot_description display.launch.yaml
```

**Status:** Ready for review

## Agent 2: CHECKER (Initial Review)

Static review of `mmbot_description`:
- `xacro` -> `check_urdf`: valid XML, root `base_footprint` with all 19 links connected.
- Joint names consistent across URDF/Xacro and unit tests.
- No hardcoded user paths or `TODO`s; `package.xml` metadata and `Apache-2.0` license filled.
- `setup.py` `glob()` rules correctly target `description/*.xacro`, `launch/*.launch.yaml`, and `config/rviz/*.rviz`.
- `colcon build --symlink-install` clean; `ament_flake8`, `ament_pep257`, `test_xacro_and_check_urdf`, and `test_arm_reach_check` all pass (`4 passed`).

**Status:** PASS

## Agent 3: TESTER (Run 1) & Agent 4: FIXER

- **Run 1 finding:** `display.launch.yaml` failed in `launch_yaml` (`yaml.safe_load() failed` on `<!--Arm Base (DOF 1: Yaw)-->` because `type: str` was omitted on `robot_description`).
- **Fixer:** Added `type: str` to the `robot_description` parameter in `ros2_ws/src/mmbot_description/launch/display.launch.yaml`.

## Agent 2: CHECKER (Re-verify) & Agent 3: TESTER (Re-verify)

- Re-ran `bash scripts/run_all_tests.sh` (`docs/test_logs/CP1_build_test.log`): `colcon build` clean, `4 tests, 0 errors, 0 failures, 0 skipped`.
- Ran `bash scripts/verify_cp1.sh` (`docs/test_logs/CP1_launch.log`, `docs/test_logs/CP1_runtime.log`, `docs/test_logs/CP1_frames.pdf`):
  - `/robot_state_publisher`, `/joint_state_publisher_gui`, and `/rviz2` started cleanly under `xvfb-run` + `LIBGL_ALWAYS_SOFTWARE=1`.
  - `/joint_states` published all 10 actuated joints.
  - `view_frames` verified all 19 TF frames in one connected tree.
  - `tf2_echo` verified `base_footprint -> grasp_frame` moved from `[-0.040, 0.000, 1.290]` (zero pose) to `[0.450, 0.000, 0.480]` (reach pose) and `gripper_base_link -> left_finger_link` moved to `y = 0.054` m (`0.014 + 0.04`).

**Status:** PASS
