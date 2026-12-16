# Checkpoint 2 (CP2): Gazebo World, Spawn, `ros_gz_bridge`, and Sensors

## Agent 1: CODER

Implemented CP2 simulation bringup and robot sensors:
- Updated `ros2_ws/src/mmbot_description/description/mmbot.urdf.xacro`:
  - Added wheel and gripper finger Gazebo surface friction tags.
  - Added Gazebo Harmonic sensors on `lidar_link` (`gpu_lidar` -> `scan`), `imu_link` (`imu` -> `imu/data`), and `camera_link` (`rgbd_camera` -> `camera`, `gz_frame_id=camera_optical_frame`).
- Created `ros2_ws/src/mmbot_bringup` (`ament_python`):
  - `worlds/mmbot_room.sdf`: 8m x 7m indoor room with walls, interior obstacle pillar, `pickup_table`, red `target_box`, and green marked `drop_zone`.
  - `config/bridge/ros_gz_bridge.yaml`: bridges `/clock`, `/scan`, `/imu/data`, `/camera/image_raw`, `/camera/depth/image_raw`, `/camera/camera_info`.
  - `launch/gazebo.launch.yaml`: `%YAML 1.2` launch starting `robot_state_publisher`, `gz sim`, `ros_gz_sim create`, and `ros_gz_bridge`.
  - `test/test_bringup_files.py` & `test/test_linters.py`.

### How to run
```bash
source /opt/ros/jazzy/setup.bash
cd ros2_ws && colcon build --symlink-install && source install/setup.bash
ros2 launch mmbot_bringup gazebo.launch.yaml
```

**Status:** Ready for review

## Agent 2: CHECKER (Initial Review)

Static review of CP2 (`mmbot_description` sensor additions + `mmbot_bringup`):
- `xacro` -> `check_urdf`: valid XML, all 19 links intact.
- `mmbot_bringup/setup.py`: `glob()` rules cover `launch/*.launch.yaml`, `worlds/*.sdf`, `config/bridge/*.yaml`.
- `mmbot_bringup/package.xml`: dependencies complete, Apache-2.0 license, no `TODO`s, no hardcoded paths.
- `colcon build` clean; `8 tests, 0 errors, 0 failures, 0 skipped` (`CP2_build_test.log`).

**Status:** PASS

## Agent 3: TESTER (Run 1) & Agent 4: FIXER

- **Run 1 finding:** `gazebo.launch.yaml` used `executable: cmd: "gz sim $(var gz_args)"`, which caused `launch_yaml` to pass `gz_args` as a single argv token to `gz sim` (`OptionParser::InvalidOption`).
- **Fixer:** Replaced the `executable` block with `include: file: "$(find-pkg-share ros_gz_sim)/launch/gz_sim.launch.py"` passing `gz_args: "$(var gz_args)"`.

## Agent 2: CHECKER (Re-verify) & Agent 3: TESTER (Re-verify)

- Ran `bash scripts/verify_cp2.sh` (`docs/test_logs/CP2_launch.log`, `docs/test_logs/CP2_runtime.log`):
  - `spawn_mmbot` (`ros_gz_sim create`) succeeded cleanly.
  - All 6 bridged topics active with exact `frame_id`s over 12 s sampling:
    - `/clock`: `455.31 Hz` (`sim_sec=53`)
    - `/scan`: `4.83 Hz`, `frame_id=lidar_link`, `ranges=360`
    - `/imu/data`: `23.08 Hz`, `frame_id=imu_link`
    - `/camera/image_raw`: `3.75 Hz`, `frame_id=camera_optical_frame`, `640x480`, `rgb8`
    - `/camera/depth/image_raw`: `4.17 Hz`, `frame_id=camera_optical_frame`, `640x480`, `32FC1`
    - `/camera/camera_info`: `7.00 Hz`, `frame_id=camera_optical_frame`, `640x480`
  - 60 s soak check passed (`ELAPSED_SEC=150`, `ALIVE_AT_60S=true`).
- Re-ran `bash scripts/run_all_tests.sh` (`docs/test_logs/CP2_build_test.log`): `8 tests, 0 errors, 0 failures, 0 skipped`.

**Status:** PASS
