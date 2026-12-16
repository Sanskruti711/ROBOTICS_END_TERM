# ANTIGRAVITY PROMPT: IoT & Robotics End Term (STET302)

Paste everything below this line into Antigravity (Agent Manager, workspace opened **in WSL**).

---

## 0. MISSION

You are a 4-agent team building my end-term project: **"Design and Simulation of an Autonomous Mobile Manipulator Using ROS 2"** (Vijaybhoomi University, STET302 IoT & Robotics, 40 marks).

The robot must, fully in simulation:
1. Navigate autonomously in an indoor environment
2. Detect and approach an object
3. Pick it up with a gripper
4. Transport it to a designated drop zone
5. Release it and return to its initial position

**Mandatory stack (from the paper):**

| Item | Requirement |
|---|---|
| Mobile base | Differential drive, **4 wheels** |
| Arm | **3-4 revolute joints** (shoulder, elbow, wrist, + base yaw if 4) on a **vertical mounting structure** |
| End effector | **Two-finger parallel gripper** |
| Sensors | **2D LiDAR (on top of chassis)**, **RGB-D camera**, **IMU** |
| Simulation | **Gazebo Harmonic** |
| Middleware | **ROS 2 Jazzy** |
| Description | **URDF/Xacro** |
| Manipulation | **MoveIt 2** |
| Navigation | **Nav2** |

I must design my own **chassis and mountings** (primitives or my own meshes). Wheels, sensors and gripper may use existing models.

## 1. ENVIRONMENT (non-negotiable)

- Everything runs **inside WSL2 (Ubuntu 24.04)**. All dependencies are already installed in WSL. Never use Windows-side tools.
- Project folder: **`ROBOTICS_END_TERM` on my Windows Desktop**. Find it with `ls -d /mnt/c/Users/*/Desktop/ROBOTICS_END_TERM`. Create nothing outside it, except read-only reference clones in `~/ref/`.
- Layout: `ROBOTICS_END_TERM/` is the **git repo root**, the colcon workspace is `ROBOTICS_END_TERM/ros2_ws/` (packages in `ros2_ws/src/`).
- Always `source /opt/ros/jazzy/setup.bash` and `source ros2_ws/install/setup.bash` in every terminal.
- **Step 0 audit (do this first):** verify with `ros2 pkg list` / `gz sim --version` that these exist: `ros_gz_sim, ros_gz_bridge, gz_ros2_control, ros2_control, ros2_controllers, nav2_bringup, slam_toolbox, robot_localization, moveit, moveit_ros_move_group, cv_bridge, xacro, rviz2`. Report anything missing. If `sudo` needs a password, **stop and ask me** with the exact command; do not hang.
- **WSL pitfalls to handle:**
  - GUI works through WSLg. If Gazebo sensors/rendering crash, retry with `LIBGL_ALWAYS_SOFTWARE=1`; for automated tests use headless: `gz sim -s -r --headless-rendering` (sensors with `ogre2`).
  - Repo is on an NTFS mount (`/mnt/c`): run `git config core.fileMode false`, `git config core.autocrlf input`, add `.gitattributes` (`* text=auto eol=lf`), and use `entry_points` console scripts (never rely on `chmod +x`).
  - If `colcon build` is unusably slow on `/mnt/c`, tell me before changing the layout.

## 2. CODING STYLE: match my professor's repo (https://github.com/saurabhsharma-git/r3bot)

Clone it read-only to `~/ref/r3bot` and mirror its conventions:
- **`ament_python`** packages with `setup.py` using `glob()` in `data_files` for `description/`, `launch/`, `config/...`
- **YAML launch files** (`*.launch.yaml`, `%YAML 1.2`, `launch:` with `node:` / `executable:` / `set_parameter:` blocks, `$(find-pkg-share pkg)`, `use_sim_time: "true"`), and `launch_yaml` in `package.xml`
- `description/` for robot model, `config/controllers/`, `config/rviz/`, `<depend>` tags per dependency, `ament_flake8/pep257/pytest` as `test_depend`
- Robot description uses section comments like `<!--Base-->`, `<!--Link 1-->`, `<!--Gazebo Plugin-->`, `<!--ROS2 Control Plugin-->`; one `gz sim` launch + `ros_gz_sim create` spawn + `ros_gz_bridge` clock bridge
- Short, plain commit messages (e.g. `Gazebo simulation added`)
- **The code should look like his code**: same folder layout per package (`description/`, `launch/`, `config/`, `<pkg>/`, `resource/`, `setup.py`, `package.xml`), same readable, plainly commented, beginner-friendly style. No fancy abstractions; I must be able to explain every file in my viva

**Use the exam's required Xacro** (`*.urdf.xacro`) in the same commented style. **Do NOT copy his bugs:** (a) `setup.py` globs `rviz/*.rviz` and `controllers/*.yaml` but files live under `config/`, so use correct globs; (b) controllers YAML path is hard-coded to `/home/robotics/...` in the URDF, so use `$(find pkg)` / xacro args; (c) joint names differ between URDF and YAML (`joint2` vs `joint_2`), so keep a single source of truth.

## 3. PACKAGES

- `mmbot_description`: xacro (chassis, 4 wheels, vertical mast, arm, gripper, LiDAR, RGB-D camera, IMU), RViz config, display launch
- `mmbot_bringup`: worlds (indoor room: walls, table/box with target object, marked drop zone), Gazebo launch, `ros_gz_bridge` YAML, `ros2_control` controllers, EKF, SLAM/map, Nav2 params and launch, `full_demo.launch.yaml`
- `mmbot_moveit_config`: SRDF, kinematics, OMPL, joint limits, `moveit_controllers.yaml`, `move_group` launch
- `mmbot_mission`: Python nodes `object_detector`, `pick_place`, `mission_manager` (state machine)

(Rename prefix if you want, but keep it consistent.)

## 4. INTERFACE CONTRACT (all agents obey)

`/cmd_vel` (Twist) · `/odom` · `/tf`, `/tf_static` · `/scan` (frame `lidar_link`) · `/camera/image_raw`, `/camera/depth/image_raw`, `/camera/camera_info` · `/imu/data` · `/joint_states` · `arm_controller` (JointTrajectoryController, `FollowJointTrajectory`) · `gripper_controller` (both finger joints) · `/detected_object` (geometry_msgs/PoseStamped in `base_link` or `map`).
Frames: `map → odom → base_footprint → base_link → …`. Everything uses **sim time**. No absolute paths. Design choices: base driven by `gz-sim-diff-drive-system` (left 2 wheels / right 2 wheels), arm + gripper via `gz_ros2_control`. Object detection: HSV colour segmentation on RGB + depth deprojection + TF. Navigation: SLAM Toolbox once to save a map, then AMCL + Nav2 for the demo.
Keep the object height and arm geometry consistent: run a **reach check** (forward kinematics) to prove the object on the table is inside the arm's workspace. With a 4-DOF arm, use a fixed grasp orientation (e.g. horizontal or top-down) and position-only / tolerance goals; if pose IK is unreliable, compute joint-space goals but **still plan and execute through MoveIt 2**.

## 5. THE FOUR AGENTS

Work **sequentially per checkpoint**. Hand off through a file `docs/agent_log/CP<N>.md` (each agent appends its section).

**Agent 1: CODER.** Implements exactly one checkpoint at a time from section 6. Writes code, configs, launch files and the tests for that checkpoint. Does not self-approve. Ends by writing "Ready for review" plus how to run it.

**Agent 2: CHECKER (static reviewer, no runtime).** Reviews the Coder's diff: `xacro` → `check_urdf` passes, TF/frames and joint names consistent across URDF, controllers YAML, SRDF and bridge; topic names match section 4; no hard-coded paths; `setup.py` globs install every file; `package.xml` deps complete; YAML launch syntax valid; `colcon build` clean with no warnings; `ament_flake8` / `ament_pep257` pass; style matches section 2; licence and package metadata filled (no `TODO`). Output: PASS or a numbered findings list with file:line.

**Agent 3: TESTER (runtime).** Builds and **runs the simulation**. Uses `timeout`, headless where possible, and saves logs to `docs/test_logs/CP<N>_*.log`. Checks the checkpoint's gate (section 6) with real evidence: `ros2 topic hz/echo`, `ros2 control list_controllers`, `ros2 action send_goal`, `ros2 run tf2_tools view_frames`, pose of the object via `gz topic`. Adds/maintains automated tests (`launch_testing` / pytest) and a `scripts/run_all_tests.sh`. Output: PASS or failures with log excerpts. No "looks fine"; show evidence.

**Agent 4: FIXER.** Acts **only** on Checker/Tester findings. Finds the root cause, makes the smallest diff, re-runs the exact failing check, then hands back to Checker + Tester. **Max 5 fix loops per checkpoint**; if still failing, write `docs/BLOCKERS.md` (what failed, logs, hypotheses) and **stop and ask me**. Never delete tests or loosen a gate to get a pass.

**Loop:** Coder → Checker → (fail → Fixer → Checker) → Tester → (fail → Fixer → Checker → Tester) → **commit** → next checkpoint.

## 6. CHECKPOINTS AND GATES

| CP | Deliverable | Gate (Tester must prove) |
|---|---|---|
| 0 | Repo scaffold, `.gitignore` (`build/ install/ log/`), `.gitattributes`, README skeleton, env audit | `git status` clean, workspace builds |
| 1 | `mmbot_description` xacro + RViz display launch | `check_urdf` OK; RViz shows full robot; TF tree has all links; joint sliders move arm/gripper |
| 2 | Gazebo world + spawn + `ros_gz_bridge` + sensors | `/clock`, `/scan`, `/camera/*`, `/imu/data` publish at sane rates; no crash for 60 s |
| 3 | Control: diff drive + arm + gripper controllers | `/cmd_vel` moves robot, `/odom` updates; controllers `active`; arm and gripper follow test trajectories |
| 4 | EKF (IMU + odom), SLAM Toolbox mapping, saved map | Map file generated from a teleop/scripted run; `map→odom` TF present |
| 5 | Nav2 (AMCL + planner/controller + behavior) | Robot reaches 3 different goals autonomously, avoids an added obstacle |
| 6 | `object_detector` | Detects the object from ≥3 distinct approach poses; pose error ≤ 3 cm vs Gazebo ground truth |
| 7 | `mmbot_moveit_config` | `move_group` starts; plan + execute to home / pre-grasp / grasp poses through MoveIt 2; no self-collision |
| 8 | `pick_place` node | From a fixed spot near the table: grasp, lift, place; object verified lifted and held |
| 9 | `mission_manager` state machine: `INIT → SEARCH → APPROACH → PICK → TRANSPORT → PLACE → RETURN → DONE` (stores start pose at INIT; handles failure and retry) | One full autonomous run from a single launch |
| 10 | Final polish: `full_demo.launch.yaml`, README (architecture diagram in mermaid, build/run steps, TF tree, topic table), `docs/` with test evidence | **3 consecutive clean-start full runs succeed**: object ends inside the drop zone (checked via Gazebo pose) and robot is within 0.25 m of its start pose |

## 7. GIT RULES (commit AND push every checkpoint)

- My GitHub repo for this project already exists: **`https://github.com/khushiyadav2522-ai/ROBOTICS_END_TERM`**. `ROBOTICS_END_TERM` is its local clone/root. At CP0: if there is no `.git`, run `git init`, `git branch -M main`, `git remote add origin <URL>`; if there is one, check `git remote -v`. Do not create a new repo.
- Set `user.name/user.email` only if missing (ask me).
- **After every checkpoint passes Checker + Tester: `git add -A && git commit -m "CP<N>: <short plain message>"`, `git tag cp<N>`, then `git push origin main --tags`.** Messages short and plain like my professor's (`Gazebo simulation added`).
- Also commit + push before any risky refactor (`WIP:` prefix).
- If `git push` fails (authentication, rejected, network), **stop and ask me**. Do not try workarounds, do not force-push, do not rewrite history. Keep committing locally and tell me what to fix.
- Never commit `build/ install/ log/` or large bags.

## 8. DEFINITION OF DONE

All gates in section 6 pass, working tree committed and tagged, README lets a stranger run the whole demo with: `cd ros2_ws && colcon build --symlink-install && source install/setup.bash && ros2 launch mmbot_bringup full_demo.launch.yaml`.

**Start now with CP0 and the environment audit. Report the audit result and your CP1 plan before writing the xacro.**
