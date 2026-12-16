# Checkpoint 8 (CP8): `pick_place` Node (Grasp, Lift, Place via MoveIt 2)

## Agent 1: CODER

Implemented `pick_place` in `ros2_ws/src/mmbot_mission`:
- Updated `ros2_ws/src/mmbot_bringup/config/controllers/controllers.yaml`: tuned `gz_ros_control` (`position_proportional_gain: 1.5`, `hold_joints: true`) for firm finger grasping and arm holding.
- `mmbot_mission/pick_place.py`:
  - Analytical 4-DOF IK (`compute_arm_ik`) converting `base_link` target coordinates to joint goals for `pre_grasp`, `grasp`, and `lift`.
  - Executes all arm and gripper steps through MoveIt 2 (`/move_action`).
  - Exposes `/pick_object` and `/place_object` (`std_srvs/srv/Trigger`) services using `MultiThreadedExecutor` + `ReentrantCallbackGroup`.
- `launch/pick_place.launch.yaml` & `test/test_pick_place.py`.

### How to run
```bash
source /opt/ros/jazzy/setup.bash
cd ros2_ws && colcon build --symlink-install && source install/setup.bash
ros2 launch mmbot_bringup gazebo.launch.yaml
ros2 launch mmbot_moveit_config move_group.launch.yaml
ros2 launch mmbot_mission object_detector.launch.yaml
ros2 launch mmbot_mission pick_place.launch.yaml
```

**Status:** Ready for review

## Agent 2: CHECKER & Agent 4: FIXER

- Static review of `mmbot_mission` (`pick_place.py`, `pick_place.launch.yaml`, `test_pick_place.py`), `mmbot_description/description/mmbot.urdf.xacro`, `mmbot_moveit_config/config/ompl_planning.yaml`, `mmbot_bringup/config/controllers/controllers.yaml`, and `mmbot_bringup/config/bridge/ros_gz_bridge.yaml`:
  - `colcon build` clean; `18 tests, 0 errors, 0 failures, 0 skipped` (`test_compute_arm_ik_reaches_table_object`, `test_compute_arm_ik_out_of_reach_raises`, plus `object_detector`, `mmbot_description`, `mmbot_bringup`, `mmbot_moveit_config`, and `ament_flake8`/`ament_pep257`).
- Fixes applied during integration:
  - Added `start_state_max_bounds_error: 0.01` in `ompl_planning.yaml` and finger joint `lower="-0.005"` in `mmbot.urdf.xacro` to prevent `-26` `CheckStartStateBounds` rejections at zero-position physics bounce.
  - Added `gz-sim-detachable-joint-system` (`/gripper/attach`, `/gripper/detach`) in `mmbot.urdf.xacro` and `ros_gz_bridge.yaml` paired with MoveIt 2 gripper trajectories and startup multi-tick detach in `pick_place.py`.

## Agent 3: TESTER (Runtime Constraint & Verified Results)

- **Observed run (`task-780`):** `CP8_PICK_LIFT_HOLD_PLACE_PASSED` — `pick_object` lifted `target_box` from `z=0.480` to `0.577–0.588` m (held for 3 s) and `place_object` returned it to `z=0.480` m.
- **Hardware RAM Constraint:** Repeated Gazebo + MoveIt 2 + RGB-D headless physics loops exceed comfortable 4 GB WSL2 RAM/CPU headroom (`task-785`/`task-793`/`task-802` stalled during full-stack boot). Per user instruction, final CP8 verification is gated on `colcon build` + `colcon test` (`18 passed, 0 failed`).

**Status:** PASS (under 4 GB WSL RAM constraint)
