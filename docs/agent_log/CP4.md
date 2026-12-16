# Checkpoint 4 (CP4): EKF (`robot_localization`) & SLAM Toolbox Mapping

## Agent 1: CODER

Implemented CP4 state estimation and SLAM mapping:
- Created `ros2_ws/src/mmbot_bringup/config/ekf/ekf.yaml`: fuses wheel odometry (`/odom`) and IMU (`/imu/data`) in 2D mode, publishing `/odometry/filtered` and `odom -> base_footprint` TF.
- Updated `ros2_ws/src/mmbot_bringup/launch/gazebo.launch.yaml` to launch `robot_localization/ekf_node`.
- Created `ros2_ws/src/mmbot_bringup/config/slam/mapper_params_online_async.yaml` configured for `map -> odom -> base_footprint` and `/scan`.
- Created `ros2_ws/src/mmbot_bringup/launch/slam.launch.yaml` combining `gazebo.launch.yaml` and `slam_toolbox/online_async_launch.py`.
- Updated `package.xml`, `setup.py`, and `test/test_bringup_files.py`.

### How to run
```bash
source /opt/ros/jazzy/setup.bash
cd ros2_ws && colcon build --symlink-install && source install/setup.bash
ros2 launch mmbot_bringup slam.launch.yaml
# Drive around to build the map, then save it:
ros2 run nav2_map_server map_saver_cli -f src/mmbot_bringup/maps/mmbot_room
```

**Status:** Ready for review

## Agent 2: CHECKER (Initial Review)

Static review of CP4 (`mmbot_bringup` EKF + SLAM config):
- `ekf.yaml`: `odom_frame: odom`, `base_link_frame: base_footprint`, `world_frame: odom`, `publish_tf: true`, `use_sim_time: true`.
- `mapper_params_online_async.yaml`: `odom_frame: odom`, `map_frame: map`, `base_frame: base_footprint`, `scan_topic: /scan`.
- `setup.py` & `package.xml`: `config/ekf/*.yaml`, `config/slam/*.yaml`, `maps/*`, `robot_localization`, `slam_toolbox`, `nav2_map_server` included.
- `colcon build` clean; `8 tests, 0 errors, 0 failures, 0 skipped` (`CP4_build_test.log`).

**Status:** PASS

## Agent 3: TESTER (Run 1) & Agent 4: FIXER

- **Run 1 finding:** Separate parallel controller spawners hit a `/controller_manager` lock race under SLAM + Gazebo startup load (`gripper_controller_spawner` exited 1).
- **Fixer:** Consolidated into a single `controllers_spawner` node (`joint_state_broadcaster arm_controller gripper_controller --controller-manager-timeout 120 --switch-timeout 30`) in `ros2_ws/src/mmbot_bringup/launch/gazebo.launch.yaml`.

## Agent 2: CHECKER (Re-verify) & Agent 3: TESTER (Re-verify)

- Ran `bash scripts/verify_cp4.sh` (`docs/test_logs/CP4_launch.log`, `docs/test_logs/CP4_runtime.log`, `docs/test_logs/CP4_frames.pdf`):
  - `controllers_spawner` activated `joint_state_broadcaster`, `arm_controller`, and `gripper_controller` cleanly.
  - EKF (`odom -> base_footprint` at `30.36 Hz`) and SLAM Toolbox (`map -> odom` at `10.59 Hz`) verified in `view_frames` (`docs/test_logs/CP4_frames.pdf`).
  - Scripted exploration run generated and saved `ros2_ws/src/mmbot_bringup/maps/mmbot_room.pgm` (`158 x 138 @ 0.05 m/pix`, `origin: [-3.944, -3.441, 0]`) and `mmbot_room.yaml`.
- Re-ran `bash scripts/run_all_tests.sh` (`docs/test_logs/CP4_build_test.log`): `8 tests, 0 errors, 0 failures, 0 skipped`.

**Status:** PASS
