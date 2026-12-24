# Dingo-X Portfolio Demonstration Video Plan (2:50 Runtime)

> **Purpose:** Shot-by-shot production script, OBS capture configuration, exact runnable ROS 2 Humble / Gazebo Fortress commands, voiceover cues, and verified on-screen KPI callouts for the **Dingo-X** 12-DOF Adaptive Quadruped portfolio video.  
> **Target Runtime:** `2:50` (`170 s`, within the `2.5–3.0 min` engineering showcase sweet spot).  
> **Metric Source of Truth:** Every numeric callout below matches [`docs/results/benchmark_summary.json`](results/benchmark_summary.json) and the locked `78/78` unit/integration test suite verbatim.

---

## 1. Recording & Capture Setup (OBS Studio + Gazebo Fortress + RViz2)

| Setting | Specification | Notes |
| :--- | :--- | :--- |
| **Canvas / Output Resolution** | `1920 × 1080` (`16:9`), `60 fps`, NVENC/x264 `CRF 18` (`MP4/MKV`) | Crisp text readability for RViz2 TF labels & KPI lower-thirds |
| **Primary Split-Screen Layout** | **Left 60% (`1152 × 1080`):** Gazebo Fortress 6.18 GUI (`-r`)<br>**Right 40% (`768 × 1080`):** RViz2 (`dingo_x_display.rviz`) | RViz2 displays live `base_link` TF, projected CoM marker, and green/amber/red Support Polygon HUD (`/quadruped/stability_markers`) |
| **Scene Lighting & Staging** | Built-in studio 3-point lighting across all 6 SDF worlds (`flat`, `ramp`, `cross_slope`, `obstacles`, `uneven`, `friction`) | Hide Gazebo right-hand inspector panel (`Ctrl+Shift+H` or collapse dock) and use follow-camera on `dingo_x::base_link` |
| **Terminal Overlay / Shell Env** | Pre-source workspace in 2 terminal tabs before recording | `cd /home/mar/ros2_portfolio/adaptive_quadruped_ws && source /opt/ros/humble/setup.bash && source install/setup.bash` |
| **Audio / Narration** | Clean voiceover track (`-14 LUFS`, subtle `-28 dB` instrumental bed) | Keep narration crisp, technical, and synchronized to visual transitions |

---

## 2. Shot-by-Shot Production Script (`0:00 → 2:50`)

### Scene 1 (`0:00–0:20`) — Hero Intro & Mechanical Engineering
* **Duration:** `20 s`
* **Visuals:**
  1. `0:00–0:07`: Slow orbital turntable of the full **Dingo-X** CAD assembly (Fusion 360 / SolidWorks dark-studio viewport) transitioning to an exploded view of one 3-DOF leg module.
  2. `0:07–0:14`: Close-up cut showing the coaxial `28T:32T` (`i_gear = 1.143`) spur gear train driving the parallel **4-bar knee linkage** (`r_crank = 44 mm`, `r_bellcrank = 38 mm`, `l_rod = 138 mm`), paired with the linkage transmission-angle / torque-envelope plots (`docs/calculations/four_bar_transmission.png` & `docs/calculations/actuator_envelope.png`).
  3. `0:14–0:20`: Callout overlay of the **Feetech STS3250 (12 V)** smart serial-bus actuators (`4.90 N·m` stall, `3.68 N·m` usable peak, `1.57 N·m` continuous, replacing stock open-loop PWM servos) and CoM-centered `2.93 kg` nominal / `3.18 kg` gross payload chassis.
* **Voiceover Cue:**
  > *"Meet Dingo-X—a 12-DOF adaptive quadruped engineered from first-principles mechanics to closed-loop ROS 2 control. Moving the knee actuator proximally via a 28-to-32-tooth spur stage and parallel 4-bar linkage cuts distal leg inertia, while 12-volt Feetech STS3250 smart servos deliver closed-loop torque margin across a CoM-centered 3-kilogram chassis."*
* **On-Screen Callouts:**
  * `DINGO-X | 12-DOF Adaptive Quadruped (ROS 2 Humble · Gazebo Fortress)`
  * `Coaxial 28T:32T (1.143:1) + Parallel 4-Bar Knee Linkage`
  * `12× Feetech STS3250 (12 V) · 3.68 N·m Peak · 1.57 N·m Cont.`

---

### Scene 2 (`0:20–0:40`) — URDF/Xacro, Analytical 3-DOF IK & SE(3) Body Pose Showcase
* **Duration:** `20 s`
* **Visuals:**
  1. `0:20–0:28`: RViz2 full-screen view showing the modular Xacro robot model, REP-103 TF tree (`odom → base_link → *_haa → *_hfe → *_kfe → *_foot`), and trailing-knee (`<<`) nominal stand (`H_nom = 0.215 m`).
  2. `0:28–0:40`: Split-screen Gazebo + RViz2 demonstrating live **SE(3) body pose control** with all 4 feet pinned to the ground: smooth crouch (`-40 mm` to `H = 0.175 m`), then `±8°` pitch (`±0.14 rad`) and `±8°` roll (`±0.14 rad`) sweeps solved analytically at `100 Hz`.
* **Exact Runnable ROS 2 Commands:**
  ```bash
  # Terminal 1 — Launch flat world with Gazebo GUI + RViz2 (balance disabled for manual SE(3) showcase)
  ros2 launch quadruped_bringup sim.launch.py \
    world:=flat headless:=false use_rviz:=true enable_balance:=false

  # Terminal 2 — Live SE(3) pose commands (wait ~4 s after spawn)
  # 1) Crouch -40 mm (H = 0.215 m -> 0.175 m)
  ros2 topic pub --once /quadruped/body_pose_cmd quadruped_interfaces/msg/BodyPoseCmd \
    "{z_height: 0.175, roll: 0.0, pitch: 0.0, yaw: 0.0}"

  # 2) Pitch +8 deg (+0.1396 rad) then -8 deg (-0.1396 rad)
  ros2 topic pub --once /quadruped/body_pose_cmd quadruped_interfaces/msg/BodyPoseCmd \
    "{z_height: 0.215, roll: 0.0, pitch: 0.1396, yaw: 0.0}"
  ros2 topic pub --once /quadruped/body_pose_cmd quadruped_interfaces/msg/BodyPoseCmd \
    "{z_height: 0.215, roll: 0.0, pitch: -0.1396, yaw: 0.0}"

  # 3) Roll +8 deg (+0.1396 rad) then -8 deg (-0.1396 rad), then return level
  ros2 topic pub --once /quadruped/body_pose_cmd quadruped_interfaces/msg/BodyPoseCmd \
    "{z_height: 0.215, roll: 0.1396, pitch: 0.0, yaw: 0.0}"
  ros2 topic pub --once /quadruped/body_pose_cmd quadruped_interfaces/msg/BodyPoseCmd \
    "{z_height: 0.215, roll: -0.1396, pitch: 0.0, yaw: 0.0}"
  ros2 topic pub --once /quadruped/body_pose_cmd quadruped_interfaces/msg/BodyPoseCmd \
    "{z_height: 0.215, roll: 0.0, pitch: 0.0, yaw: 0.0}"
  ```
* **Voiceover Cue:**
  > *"The modular Xacro description feeds an analytical 3-DOF inverse kinematics solver running at 100 Hz with workspace clamping and closed-form 4-bar mapping. Commanding full SE(3) torso translations and ±8-degree roll-pitch sweeps keeps all four hemispherical feet locked cleanly in place."*
* **On-Screen Callouts:**
  * `Analytical 3-DOF IK + SE(3) Body Kinematics @ 100 Hz`
  * `Live Pose Sweep: Δz = -40 mm | Pitch ±8° | Roll ±8°`

---

### Scene 3 (`0:40–1:05`) — Multi-Gait Locomotion on Flat Ground (Crawl → Trot)
* **Duration:** `25 s`
* **Visuals:**
  1. `0:40–0:52`: Split-screen Gazebo + RViz2 starting in **Static Crawl** (`β = 0.75`, `0.65 Hz`). Highlight the live **green Support Polygon HUD** in RViz2 tracking the 3-foot stance triangle and CoM projection margin.
  2. `0:52–1:05`: Execute a smooth `C¹` mid-stride transition via `/quadruped/set_gait` into **Dynamic Trot** (`β = 0.50`, `1.60 Hz`), demonstrating forward walk (`vx = +0.16 m/s`), reverse (`vx = -0.10 m/s`), and in-place yaw turn (`wz = +0.50 rad/s`).
* **Exact Runnable ROS 2 Commands:**
  ```bash
  # Terminal 1 — Full stack on flat world (GUI + RViz2)
  ros2 launch quadruped_bringup sim.launch.py \
    world:=flat headless:=false use_rviz:=true

  # Terminal 2 — 1) Enable Static Crawl (mode=1, beta=0.75) & walk forward
  ros2 service call /quadruped/set_gait quadruped_interfaces/srv/SetGait \
    "{mode: 1, frequency_hz: 0.0, step_height_m: 0.0}"
  ros2 topic pub -r 20 /cmd_vel geometry_msgs/msg/Twist \
    "{linear: {x: 0.08, y: 0.0, z: 0.0}, angular: {z: 0.0}}"
  # (Ctrl+C after ~8 s)

  # 2) Smooth C1 transition to Dynamic Trot (mode=2, beta=0.50) — forward, reverse, yaw turn
  ros2 service call /quadruped/set_gait quadruped_interfaces/srv/SetGait \
    "{mode: 2, frequency_hz: 0.0, step_height_m: 0.0}"
  ros2 topic pub -r 20 /cmd_vel geometry_msgs/msg/Twist \
    "{linear: {x: 0.16, y: 0.0, z: 0.0}, angular: {z: 0.0}}"
  # (Ctrl+C after ~6 s, then reverse & turn)
  ros2 topic pub -r 20 /cmd_vel geometry_msgs/msg/Twist \
    "{linear: {x: -0.10, y: 0.0, z: 0.0}, angular: {z: 0.50}}"
  ```
* **Voiceover Cue:**
  > *"On flat ground, Dingo-X begins in a statically stable Crawl gait at 0.75 duty factor—shown in real time by the green support-polygon margin in RViz2—before transitioning smoothly into a 1.6-hertz dynamic Trot with omnidirectional velocity and yaw control."*
* **On-Screen Callouts:**
  * `Static Crawl (β = 0.75, 0.65 Hz) → Dynamic Trot (β = 0.50, 1.60 Hz)`
  * `Live RViz2 Support Polygon HUD & CoM Stability Margin`

---

### Scene 4 (`1:05–1:35`) — Active IMU Body-Leveling A/B Split-Screen (`12°` Ramp & `10°` Cross-Slope)
* **Duration:** `30 s`
* **Visuals:**
  1. `1:05–1:20`: Side-by-side A/B split-screen on **`ramp.sdf` (`12°` incline)**: Left pane shows Stabilization **OFF** (torso tilted `-12.00°`), Right pane shows Stabilization **ON** (torso actively leveled to `0.39°` Pitch RMSE by the acceleration-gated IMU filter + decoupled Roll/Pitch PID).
  2. `1:20–1:35`: Side-by-side A/B split-screen on **`cross_slope.sdf` (`10°` lateral slope)**: Left pane shows Stabilization **OFF** (`10.00°` roll), Right pane shows Stabilization **ON** (torso actively leveled to `0.21°` Roll RMSE).
* **Exact Runnable ROS 2 Commands:**
  ```bash
  # --- Clip 4A: 12° Ramp (record once with OFF, once with ON, composite side-by-side) ---
  ros2 launch quadruped_bringup sim.launch.py \
    world:=ramp headless:=false use_rviz:=false \
    spawn_x:=0.9 spawn_y:=0.0 spawn_z:=0.322 spawn_pitch:=-0.20944

  # Take 1 (Stabilization OFF):
  ros2 service call /quadruped/set_stabilization quadruped_interfaces/srv/SetStabilization \
    "{enable_body_leveling: false, enable_contact_reflex: false}"

  # Take 2 (Stabilization ON):
  ros2 service call /quadruped/set_stabilization quadruped_interfaces/srv/SetStabilization \
    "{enable_body_leveling: true, enable_contact_reflex: false}"

  # --- Clip 4B: 10° Cross-Slope (record once with OFF, once with ON, composite side-by-side) ---
  ros2 launch quadruped_bringup sim.launch.py \
    world:=cross_slope headless:=false use_rviz:=false \
    spawn_x:=1.2 spawn_y:=0.0 spawn_z:=0.226 spawn_roll:=0.17453

  # Toggle OFF vs ON using the exact /quadruped/set_stabilization service calls above
  ```
* **Voiceover Cue:**
  > *"Next, we evaluate closed-loop attitude control driven by our 200-hertz acceleration-gated complementary IMU estimator and decoupled Roll-Pitch PID. On a 12-degree ramp, active leveling cuts torso pitch error from 12.00 degrees down to 0.39 degrees—a 96.8% reduction. On a 10-degree cross-slope, roll error drops from 10.00 degrees to 0.21 degrees—97.9% attenuation."*
* **On-Screen Callouts:**
  * `12° Ramp Pitch RMSE: 12.00° (OFF) → 0.39° (ON)  |  96.8% Reduction (96.75%)`
  * `10° Cross-Slope Roll RMSE: 10.00° (OFF) → 0.21° (ON)  |  97.9% Reduction (97.86%)`

---

### Scene 5 (`1:35–2:00`) — Repeatable External Roll Push Recovery (`0.38 N·m·s` Impulse)
* **Duration:** `25 s`
* **Visuals:**
  1. `1:35–1:48`: Side-by-side A/B real-time + `0.25×` slow-motion replay of the identical single-step lateral roll impulse (`190 N·m` × `0.002 s` = `0.38 N·m·s`) applied to `base_link` via `push_disturbance_node.py` (Stabilization **OFF** vs. **ON**).
  2. `1:48–2:00`: Picture-in-picture overlay of [`docs/results/phase11_push_recovery.png`](results/phase11_push_recovery.png) showing the exact time-series deflection curve, `±2.0°` settling band, and `34.0%` peak roll reduction.
* **Exact Runnable ROS 2 Commands:**
  ```bash
  # Terminal 1 — Flat world GUI
  ros2 launch quadruped_bringup sim.launch.py \
    world:=flat headless:=false use_rviz:=false

  # Terminal 2 — Take 1 (Stabilization OFF) -> inject repeatable 0.38 N*m*s roll impulse
  ros2 service call /quadruped/set_stabilization quadruped_interfaces/srv/SetStabilization \
    "{enable_body_leveling: false, enable_contact_reflex: false}"
  ros2 run quadruped_gazebo push_disturbance_node.py \
    --world flat --entity base_link --entity-type LINK \
    --mode instantaneous --fy 0.000 --tx 190.000 --duration 0.150

  # Take 2 (Stabilization ON) -> inject identical impulse
  ros2 service call /quadruped/set_stabilization quadruped_interfaces/srv/SetStabilization \
    "{enable_body_leveling: true, enable_contact_reflex: false}"
  ros2 run quadruped_gazebo push_disturbance_node.py \
    --world flat --entity base_link --entity-type LINK \
    --mode instantaneous --fy 0.000 --tx 190.000 --duration 0.150
  ```
* **Voiceover Cue:**
  > *"To test transient disturbance rejection, we inject a repeatable 0.38 Newton-meter-second lateral roll impulse directly into base_link. Active balance cuts peak torso roll from 8.94 degrees to 5.90 degrees—a 34.0% reduction—recovering cleanly inside the 2-degree settling band in 0.39 seconds."*
* **On-Screen Callouts:**
  * `External Roll Impulse: 0.38 N·m·s (190 N·m @ 500 Hz DART)`
  * `Peak |Roll|: 8.94° (OFF) → 5.90° (ON)  |  -34.0% Reduction (33.99%)`
  * `Settling Time (±2.0° band): 0.388 s | Overlay: phase11_push_recovery.png`

---

### Scene 6 (`2:00–2:30`) — Rough Terrain, Low-Friction Ice & Active `12°` Ramp Climb
* **Duration:** `30 s`
* **Visuals:**
  1. `2:00–2:10`: **`uneven.sdf` (randomized cobbles)** Crawl traversal with Stabilization + Contact Reflexes ON—highlight foot-contact early-touchdown arrests (`4` events) and late-touchdown step-down reflexes (`32` events) cutting peak roll by **`-34.5%`** (`12.05° → 7.89°`).
  2. `2:10–2:20`: **`friction.sdf` (`μ = 0.25` ice patch)** Crawl traversal retaining **`96.9%`** of commanded forward speed (`0.0775 m/s` vs `0.08 m/s` cmd, `dx = 0.542 m`) with zero slip-induced falls.
  3. `2:20–2:30`: **`ramp.sdf` active flat-to-`12°` incline Trot climb** (`vx = 0.14 m/s`, `mode: 2`) with live pitch compensation (`+6.83°` mean pitch cmd) and `0.24°` IMU pitch RMSE.
* **Exact Runnable ROS 2 Commands:**
  ```bash
  # --- Clip 6A: Uneven Cobbles (Crawl + Body Leveling + Contact Reflexes) ---
  ros2 launch quadruped_bringup sim.launch.py \
    world:=uneven headless:=false use_rviz:=true
  ros2 service call /quadruped/set_stabilization quadruped_interfaces/srv/SetStabilization \
    "{enable_body_leveling: true, enable_contact_reflex: true}"
  ros2 service call /quadruped/set_gait quadruped_interfaces/srv/SetGait \
    "{mode: 1, frequency_hz: 0.0, step_height_m: 0.0}"
  ros2 topic pub -r 20 /cmd_vel geometry_msgs/msg/Twist \
    "{linear: {x: 0.08, y: 0.0, z: 0.0}, angular: {z: 0.0}}"

  # --- Clip 6B: Low-Friction Ice (mu = 0.25, Crawl) ---
  ros2 launch quadruped_bringup sim.launch.py \
    world:=friction headless:=false use_rviz:=false spawn_x:=0.35
  ros2 service call /quadruped/set_stabilization quadruped_interfaces/srv/SetStabilization \
    "{enable_body_leveling: true, enable_contact_reflex: true}"
  ros2 service call /quadruped/set_gait quadruped_interfaces/srv/SetGait \
    "{mode: 1, frequency_hz: 0.0, step_height_m: 0.0}"
  ros2 topic pub -r 20 /cmd_vel geometry_msgs/msg/Twist \
    "{linear: {x: 0.08, y: 0.0, z: 0.0}, angular: {z: 0.0}}"

  # --- Clip 6C: Active 12° Ramp Flat-to-Incline Climb (Trot) ---
  ros2 launch quadruped_bringup sim.launch.py \
    world:=ramp headless:=false use_rviz:=false spawn_x:=0.25
  ros2 service call /quadruped/set_stabilization quadruped_interfaces/srv/SetStabilization \
    "{enable_body_leveling: true, enable_contact_reflex: false}"
  ros2 service call /quadruped/set_gait quadruped_interfaces/srv/SetGait \
    "{mode: 2, frequency_hz: 0.0, step_height_m: 0.0}"
  ros2 topic pub -r 20 /cmd_vel geometry_msgs/msg/Twist \
    "{linear: {x: 0.14, y: 0.0, z: 0.0}, angular: {z: 0.0}}"
  ```
* **Voiceover Cue:**
  > *"Across unstructured terrain, foot-contact sensors trigger real-time early-touchdown arrest and late-touchdown step-down reflexes. On uneven cobbles, peak roll drops 34.5% from 12.05 to 7.89 degrees. On a low-friction 0.25-mu ice surface, Dingo-X retains 96.9% of commanded speed, and transitions from flat ground onto a 12-degree ramp in an active dynamic Trot."*
* **On-Screen Callouts:**
  * `Uneven Cobbles: Peak |Roll| 12.05° → 7.89° (-34.5%) | 4 Early / 32 Late Reflexes`
  * `Low-Friction Ice (μ = 0.25): 96.9% Speed Retention (0.542 m traversed)`
  * `12° Ramp Flat-to-Incline Trot Climb: Active Pitch Comp (+6.83° mean) · 0 Falls`

---

### Scene 7 (`2:30–2:50`) — Software Architecture, C++17 `ros2_control` HAL & Executive KPI Finale
* **Duration:** `20 s`
* **Visuals:**
  1. `2:30–2:38`: Clean node-graph / architecture slide showing the 11 modular ROS 2 packages (`quadruped_interfaces` → `quadruped_description` → `quadruped_kinematics` → `quadruped_gait_controller` → `quadruped_state_estimation` → `quadruped_balance_controller` → `quadruped_contact_monitor` → `quadruped_tests`) and the sim-to-real **C++17 `ros2_control` Hardware Interface (`quadruped_hardware_interface`)** targeting Feetech `STS3250` dual-1 Mbps UART `SYNC_WRITE`/`SYNC_READ` with `mock_hardware` verification.
  2. `2:38–2:46`: Full-screen display of [`docs/results/phase11_kpi_summary.png`](results/phase11_kpi_summary.png) alongside a crisp terminal badge showing **`78/78` pytest + GoogleTest checks passing**.
  3. `2:46–2:50`: End card with project title, author credit (**Omar Mwafy**), MIT License badge, and GitHub repository URL.
* **Exact Verification Command (optional terminal insert):**
  ```bash
  # Re-run full automated verification & Phase 11 headless benchmark suite
  python3 -m pytest -q src/*/test && colcon test --packages-select quadruped_hardware_interface
  ros2 run quadruped_tests benchmark_runner --scenarios all
  ```
* **Voiceover Cue:**
  > *"Under the hood, Dingo-X runs an 11-package ROS 2 Humble architecture backed by a C++17 ros2_control hardware interface for Feetech STS3250 buses and 78 automated unit and integration tests—all passing. Full CAD, simulation worlds, and reproducible benchmarks are open-sourced on GitHub."*
* **On-Screen Callouts:**
  * `11 Modular ROS 2 Humble Packages + C++17 ros2_control Hardware Interface`
  * `Automated Verification: 78 / 78 Tests Passing (69 pytest + 9 C++17 GoogleTest)`
  * `Executive KPI Dashboard: docs/results/phase11_kpi_summary.png`
  * `Dingo-X — Omar Mwafy | MIT License | github.com/Oomar666`

---

## 3. Post-Production & Quality Checklist

- [ ] Verify every on-screen metric matches [`docs/results/benchmark_summary.json`](results/benchmark_summary.json) verbatim (`12.00° → 0.39°` / `96.8%`, `10.00° → 0.21°` / `97.9%`, `8.94° → 5.90°` / `-34.0%`, `12.05° → 7.89°` / `-34.5%`, `96.9%` ice speed retention, `78/78` tests).
- [ ] Sync A/B split-screen clips (`Scene 4` & `Scene 5`) to exact spawn/impulse frame `t = 0.00 s`.
- [ ] Export `1080p60` master (`dingo_x_demo_1080p60.mp4`) plus a `6–8 s` looping hero GIF for `README.md` (`12°` ramp split-screen or push recovery).
