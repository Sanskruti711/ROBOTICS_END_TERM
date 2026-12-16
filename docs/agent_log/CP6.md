# Checkpoint 6 (CP6): `object_detector` (HSV Segmentation + Depth Deprojection + TF)

## Agent 1: CODER

Implemented `ros2_ws/src/mmbot_mission` (`ament_python`) with `object_detector`:
- `mmbot_mission/object_detector.py`:
  - Subscribes to `/camera/image_raw`, `/camera/depth/image_raw`, and `/camera/camera_info`.
  - Segments the red target box in HSV space, filters noise with morphological open/close, computes median valid depth on the eroded contour mask plus `object_half_depth` (`0.025` m), deprojects to `camera_optical_frame`, transforms via TF2 into `output_frame` (`base_link` by default, or `map`), and publishes `geometry_msgs/msg/PoseStamped` on `/detected_object`.
  - Registered via `entry_points` console script `object_detector`.
- `launch/object_detector.launch.yaml`: `%YAML 1.2` launch file with `use_sim_time: true` and configurable `output_frame`.
- `test/test_object_detector.py` & `test/test_linters.py`.

### How to run
```bash
source /opt/ros/jazzy/setup.bash
cd ros2_ws && colcon build --symlink-install && source install/setup.bash
ros2 launch mmbot_bringup gazebo.launch.yaml
ros2 launch mmbot_mission object_detector.launch.yaml
```

**Status:** Ready for review

## Agent 2: CHECKER

Static review of `mmbot_mission` (`object_detector`):
- `package.xml` & `setup.py`: `entry_points` console script `object_detector` registered cleanly; `launch/*.launch.yaml` installed via `glob()`; Apache-2.0 license and dependencies complete; no `TODO`s or hardcoded paths.
- `colcon build` clean; `12 tests, 0 errors, 0 failures, 0 skipped` (`ament_flake8`, `ament_pep257`, `test_object_detector.py`, plus `mmbot_description` and `mmbot_bringup` suites).

**Status:** PASS

## Agent 3: TESTER

- Ran `bash scripts/verify_cp6.sh` (`docs/test_logs/CP6_gazebo.log`, `docs/test_logs/CP6_detector.log`, `docs/test_logs/CP6_runtime.log`):
  - `Approach_Pose_1_Start`: `mmbot=(-0.000, -0.000)`, `det_base_link=(2.021, 0.002, 0.362)`, `gt_base_link=(2.020, -0.000, 0.360)`, **error = 0.27 cm**
  - `Approach_Pose_2_Mid`: `mmbot=(0.659, -0.000)`, `det_base_link=(1.361, 0.001, 0.362)`, `gt_base_link=(1.361, -0.000, 0.360)`, **error = 0.21 cm**
  - `Approach_Pose_3_Offset_Yaw`: `mmbot=(1.083, 0.110)`, `det_base_link=(0.868, -0.377, 0.362)`, `gt_base_link=(0.866, -0.375, 0.360)`, **error = 0.32 cm**
  - All 3 distinct approach poses passed `<= 3.0 cm` vs Gazebo ground truth (`CP6_OBJECT_DETECTOR_3_POSES_PASSED`).

**Status:** PASS
