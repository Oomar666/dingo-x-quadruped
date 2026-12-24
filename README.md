# Dingo-X — 12-DOF Adaptive Quadruped Robot

[![ROS 2 Humble](https://img.shields.io/badge/ROS%202-Humble-22314E?logo=ros&logoColor=white)](https://docs.ros.org/en/humble/)
[![Gazebo Fortress](https://img.shields.io/badge/Gazebo-Fortress%206.18-F58113?logo=gazebo&logoColor=white)](https://gazebosim.org/docs/fortress)
[![Python 3 & C++17](https://img.shields.io/badge/Code-Python%203%20%26%20C%2B%2B17-3776AB?logo=cplusplus&logoColor=white)](src/quadruped_hardware_interface)
[![11 Packages](https://img.shields.io/badge/Architecture-11%20ROS%202%20Packages-0E7490)](#system-architecture)
[![Tests Passing](https://img.shields.io/badge/Tests-78%2F78%20Passing-2E7D32)](#verified-performance-benchmarks-live-gazebo-fortress-618)
[![License: MIT](https://img.shields.io/badge/License-MIT-yellow.svg)](LICENSE)

> **Flagship Mechatronics & Robotics Portfolio Project** by **Omar Mwafy** ([`@Oomar666`](https://github.com/Oomar666))  
> **End-to-End 12-DOF Quadruped Engineering:** First-principles actuator & 4-bar linkage sizing · CAD/URDF inertia auditing · Closed-form analytical IK (`1.13e-16 m` round-trip) · Multi-gait trajectory generation · Dual-gated IMU attitude estimation · Decoupled Roll/Pitch active body leveling · Proprioceptive foot-contact reflexes · C++17 `ros2_control` Hardware Interface · Automated 6-world Gazebo Fortress A/B benchmarking.

**Dingo-X** re-engineers the open-source MIT-licensed [Dingo Quadruped](https://github.com/Yerbert/DingoQuadruped) into a closed-loop, terrain-adaptive 12-DOF quadruped robotics stack built natively on **ROS 2 Humble**, **Gazebo Fortress 6.18**, and **`ros2_control`**. Every parameter—from `Feetech STS3250` thermal safety factors and coaxial `28T:32T` 4-bar pushrod Jacobians to `500 Hz` DART physics and `100 Hz` closed-loop balance control—is governed by a single-source-of-truth contract ([`docs/ARCHITECTURE_CONTRACT.md`](docs/ARCHITECTURE_CONTRACT.md)) and quantitatively validated across **6 SDF terrain worlds** and **78 automated unit/integration tests** with **zero fabricated metrics**.

---

## Visual Showcase

### Active Push-Disturbance Recovery & Terrain Leveling (Live Gazebo Fortress 6.18)

| Repeatable Roll Push-Disturbance Recovery (`0.38 N·m·s` @ `base_link`) | Active Balance OFF vs. ON Across Slopes & Rough Terrain |
| :---: | :---: |
| ![Phase 11 Push Disturbance Recovery](docs/results/phase11_push_recovery.png) | ![Phase 11 Benchmark Comparison](docs/results/phase11_benchmark_comparison.png) |
| *Within `50 ms` of impulse onset, `balance_controller_node` drives `BodyPoseCmd.roll` to `-4.9°`, cutting peak chassis roll from **`8.94°` → `5.90°` (`-34.0%`)**.* | *Eliminates **`96.8%`** of `12°` ramp pitch error (`12.00° → 0.39°`), **`97.9%`** of `10°` cross-slope roll error (`10.00° → 0.21°`), and **`34.5%`** of peak roll on uneven cobbles.* |

### Executive KPI Dashboard, 4-Bar Transmission & Proprioceptive Contact Reflexes

![Phase 11 Executive KPI Summary Dashboard](docs/results/phase11_kpi_summary.png)
*Figure: Automated 7-scenario headless benchmark summary (`199.5 s` total wall time, `0.83×` mean RTF). **Caption Note:** `Min Base World Z` reports world-frame `base_link` elevation (`0.315 m` while standing on the elevated `12°` ramp deck vs. `~0.215 m` on flat ground).*

| Coaxial `28T:32T` + 4-Bar Pushrod Kinematics & Jacobian | Proprioceptive Early/Late Touchdown Reflexes (Phase 10) |
| :---: | :---: |
| ![4-Bar Transmission Analysis](docs/calculations/four_bar_transmission.png) | ![Phase 10 Terrain Adaptation](docs/validation/phase10_terrain_adaptation.png) |
| *Nonlinear 4-bar mapping `q ↔ θ_srv` with `r_crank = 44 mm`, `r_bellcrank = 38 mm`, `L_rod = 138 mm`, and external-gear inversion (`i_gear = 32/28`, `rotation_sign = -1.0`).* | *Debounced `100 Hz` early-touchdown arrest (raised slats) and bounded late-touchdown step-down extension (`-0.10 m/s`, clamped at `-25 mm`) on rough terrain.* |

---

## Verified Performance Benchmarks (Live Gazebo Fortress 6.18)

All metrics below are reproduced verbatim from [`docs/results/benchmark_summary.json`](docs/results/benchmark_summary.json) and [`docs/PHASE11_BENCHMARK_REPORT.md`](docs/PHASE11_BENCHMARK_REPORT.md) via `ros2 run quadruped_tests benchmark_runner --scenarios all --output-dir docs/results` (`overall_status: PASS`, `12` isolated headless trials, `0.72×–0.93×` RTF / `0.83×` mean on WSL2 CPU at `500 Hz` DART physics).

| Scenario | World / Terrain | Gait & Mode | Stabilization OFF | Stabilization ON | Verified Improvement / Outcome |
| :--- | :--- | :--- | :---: | :---: | :--- |
| **1. `12°` Ramp Leveling** | `ramp.sdf` (`12°` pitch) | `MODE_STAND` (`4.0 s`) | Pitch RMSE **`12.00°`** | Pitch RMSE **`0.39°`** (`max 0.67°`) | **`96.8%` Pitch RMSE reduction** (`0.010°` joint RMSE, `0.04 mm` foot RMSE, `min Z = 0.315 m` on ramp deck) |
| **2. `10°` Cross-Slope** | `cross_slope.sdf` (`10°` roll) | `MODE_STAND` (`4.0 s`) | Roll RMSE **`10.00°`** | Roll RMSE **`0.21°`** (`max 0.35°`) | **`97.9%` Roll RMSE reduction** (`0.004°` joint RMSE, `0.02 mm` foot RMSE) |
| **3. Lateral Roll Push** | `flat.sdf` (`0.38 N·m·s` @ `base_link`) | `MODE_STAND` (`3.6 s`) | Peak **`8.94°`**, RMSE **`1.89°`**, Settle `0.36 s` | Peak **`5.90°`**, RMSE **`1.38°`**, Settle `0.39 s` | **`34.0%` peak roll reduction**, **`27.0%` Roll RMSE reduction** (`-4.9°` active `BodyPoseCmd`) |
| **4. Discrete Slats** | `obstacles.sdf` (`14/20/24 mm` slats) | `MODE_CRAWL` (`0.08 m/s`, `7.0 s`) | Tilt RMSE `1.20°`, `dx = +0.468 m`, `min Z = 0.215 m` | Tilt RMSE `3.01°`, `dx = +0.447 m`, `min Z = 0.215 m` | Upright traversal; `1` early / `30` late reflex triggers *(quantifies blind flat-approach trade-off)* |
| **5. Uneven Cobbles** | `uneven.sdf` (`10–25 mm` slabs) | `MODE_CRAWL` (`0.08 m/s`, `7.0 s`) | `max\|R\| = 12.05°`, Pitch RMSE `2.69°` (`mean -1.66°`) | **`max\|R\| = 7.89°`**, Pitch RMSE **`2.39°`** (`mean -0.20°`) | **`34.5%` peak roll reduction**, **`88.0%` pitch bias reduction**, **`11.4%` Pitch RMSE reduction** (`4` early / `32` late) |
| **6. Low-Friction Ice** | `friction.sdf` (`μ = 0.95 → 0.25`) | `MODE_CRAWL` (`0.08 m/s`, `7.0 s`) | *(ON-only endurance)* | `dx = +0.542 m` (`0.0775 m/s`), `R/P RMSE = 1.34° / 1.91°` | **`96.9%` commanded speed retention** across `μ = 0.25` ice strip (`min Z = 0.215 m`, no slip collapse) |
| **7. Active `12°` Ramp Climb** | `ramp.sdf` (flat `x=0.25` → `12°` incline) | `MODE_TROT` (`0.14 m/s`, `7.0 s`) | *(ON-only climb)* | `dx = +0.157 m`, `mean pitch = -4.42°`, `Z ∈ [0.210, 0.247] m` | Upright flat-to-`12°` uphill climb (**`63%` slope pitch compensation** while trotting) |
| **8. Automated Test Suite** | All 11 packages (`pytest` + GTest) | Unit + Integration + C++17 HAL | — | **`78 / 78 PASS`** (`69` Python + `9` C++17) | **`100%` pass rate** (`1.70 s` Python + `0.32 s` C++17; `-Wall -Wextra` zero warnings) |

---

## System Architecture

### 1. Closed-Loop Control & Estimation Pipeline (`500 / 200 / 100 / 20 Hz`)

```mermaid
flowchart LR
    CMD["Operator Teleop / Benchmark Runner (/cmd_vel, Services)"]
    GAIT["gait_controller_node (100 Hz)"]
    EST["imu_estimator_node (200 Hz in -> 100 Hz out)"]
    BAL["balance_controller_node (100 Hz + 20 Hz HUD)"]
    CONT["contact_monitor_node (100 Hz)"]
    IK["ik_solver_node (100 Hz, Analytical 3-DOF IK)"]
    CTRL["ros2_control (200 Hz: forward_position_controller)"]
    SIM["Gazebo Fortress 6.18 (500 Hz DART + gz_ros2_control)"]
    HAL["C++17 DingoXHardwareInterface (200 Hz, Dual 1 Mbps UART)"]
    HUD["RViz2 Support Polygon & Stability HUD (20 Hz)"]

    CMD -->|"/cmd_vel, /quadruped/set_gait"| GAIT
    CMD -->|"/quadruped/set_stabilization"| BAL
    GAIT -->|"/quadruped/foot_targets (100 Hz)"| IK
    GAIT -->|"/quadruped/gait_state (100 Hz)"| CONT
    GAIT -->|"/quadruped/gait_state (100 Hz)"| BAL
    CONT -->|"/quadruped/foot_contacts (100 Hz)"| GAIT
    CONT -->|"/quadruped/foot_contacts (100 Hz)"| BAL
    EST -->|"/imu/data_filtered, /quadruped/body_rpy (100 Hz)"| BAL
    BAL -->|"/quadruped/body_pose_cmd (100 Hz)"| IK
    BAL -->|"/quadruped/stability_markers (20 Hz)"| HUD
    IK -->|"/position_controller/commands (100 Hz, 12-DOF)"| CTRL
    CTRL -->|"Sim Mode (200 Hz)"| SIM
    CTRL -->|"Hardware Mode (200 Hz)"| HAL
    SIM -->|"/imu/data_raw (200 Hz)"| EST
    SIM -->|"/quadruped/gz_contacts/* (200 Hz)"| CONT
    SIM -->|"/joint_states (200 Hz)"| IK
    HAL -->|"/imu/data_raw & /quadruped/servo_telemetry"| EST
    HAL -->|"/joint_states (200 Hz)"| IK
```

### 2. 11-Package ROS 2 Modular Architecture

```mermaid
flowchart TD
    IFACE["quadruped_interfaces (ament_cmake: 6 .msg + 2 .srv)"]
    DESC["quadruped_description (URDF/Xacro, 18 links, 12 joints)"]
    GAZ["quadruped_gazebo (6 SDF worlds, push_disturbance_node)"]
    KIN["quadruped_kinematics (ik_solver_node, 4-bar mapping)"]
    GAIT["quadruped_gait_controller (gait_controller_node)"]
    EST["quadruped_state_estimation (imu_estimator_node)"]
    BAL["quadruped_balance_controller (balance_controller_node)"]
    CONT["quadruped_contact_monitor (contact_monitor_node)"]
    HAL["quadruped_hardware_interface (C++17 ros2_control HAL)"]
    BRING["quadruped_bringup (sim.launch.py, dingo_x_params.yaml)"]
    TEST["quadruped_tests (78 tests + benchmark_runner)"]

    IFACE --> KIN
    IFACE --> GAIT
    IFACE --> EST
    IFACE --> BAL
    IFACE --> CONT
    IFACE --> HAL
    DESC --> GAZ
    DESC --> BRING
    GAZ --> BRING
    KIN --> BRING
    GAIT --> BRING
    EST --> BRING
    BAL --> BRING
    CONT --> BRING
    HAL --> BRING
    BRING --> TEST
    KIN --> TEST
    GAIT --> TEST
    EST --> TEST
    BAL --> TEST
    CONT --> TEST
```

---

## What Differentiates Dingo-X Beyond Stock Dingo

| Engineering Dimension | Stock `Yerbert/DingoQuadruped` | **Dingo-X (`adaptive_quadruped_ws`)** |
| :--- | :--- | :--- |
| **Actuators & Thermal Safety** | Open-loop PWM `DS3235SG` (`7.4 V`, `τ_cont = 0.75 N·m`, `SF_cont = 0.71` — requires cooling fans, no feedback) | **`Feetech STS3250`** (`12 V` coreless bus servo, `τ_cont = 1.57 N·m`, `τ_peak = 3.68 N·m`, `SF_cont = 1.49` gross / `1.63` nom, `SF_peak = 1.40` gross / `1.53` nom, 12-bit pos/vel/load/V/I/T telemetry) |
| **Knee Transmission & Torque Mapping** | Simplified open-chain approximation without pushrod reaction torque accounting | Exact **coaxial `28T:32T` (`i_gear = 32/28`, `rotation_sign = -1.0`) + 4-bar pushrod** kinematics & Jacobian $\boldsymbol{\tau}_{\text{srv}} = \mathbf{J}_{\text{act}}^{-T}\boldsymbol{\tau}_{\text{joint}}$ (`η = 0.90`) |
| **CoM Layout & Inertia Fidelity** | Rear-biased CoM (`x_CoM ≈ -40 mm`) and empty-shell URDF `base_link` inertia (`Iyy = 0.000297 kg·m²`) | Centered 4S 2200 mAh LiPo (`x_CoM = +0.4 mm` nom / `+1.1 mm` gross) + **Parallel-Axis Theorem** 18-link inertia audit (`Iyy = 0.008833 kg·m²`, `2.93 kg` nom / `3.18 kg` gross) |
| **Kinematics Solver** | Basic per-leg geometry without workspace/ROM clamping or SE(3) body composition | Exact closed-form **analytical 3-DOF FK/IK & Jacobian** (`1.13e-16 m` Monte Carlo round-trip), trailing-knee (`<<`) lock, incremental SE(3) `BodyPoseCmd` & workspace clamping |
| **State Estimation** | Raw IMU / minimal filtering | **`200 → 100 Hz` dual-gated Complementary IMU Filter** (`α = 0.996`, `0.92–1.08 g` accel gate + `0.80 rad/s` gyro gate + online gyro bias tracking) |
| **Active Balance & Leveling** | Static open-loop posture | **Decoupled Roll/Pitch PID** (`Kp = 0.40, Ki = 2.20, Kd = 0.035`), conditional anti-windup, direct gyro D-term, `-33 dB` dynamic trot gain scheduling (`96.8%` ramp / `97.9%` cross-slope reduction) |
| **Foot-Contact Terrain Reflexes** | No closed-loop foot contact adaptation | **`100 Hz` debounced `contact_monitor_node`** (`1.5 N`, `2`-cycle debounce) with **early-touchdown arrest** and bounded **late-touchdown step-down** (`-0.10 m/s`, `-25 mm` max) |
| **Real-Time Stability Visualization** | None | **`20 Hz` RViz2 Support Polygon & Stability Margin HUD** (`MarkerArray` convex hull, gravity-projected CoM ray, signed margin) |
| **Hardware Interface (`ros2_control`)** | Python serial / PWM scripts | **C++17 `DingoXHardwareInterface` (`SystemInterface`, `200 Hz`)** with dual 1 Mbps UART `SYNC_WRITE (0x83)` / `SYNC_READ (0x82)`, 4-bar `J_act` conversion, thermal & E-stop (`0x28=0`) interlocks |
| **Verification & Benchmarking** | Manual qualitative tests | **78/78 automated tests** (`69` `pytest` + `9` C++17 GTest) + **6-world headless Gazebo Fortress benchmark harness** with deterministic `ApplyLinkWrench` roll pushes |

---

## Quick Start & Reproducible Commands

### Prerequisites
* **OS & Middleware:** Ubuntu 22.04 LTS · **ROS 2 Humble Hawksbill** · **Gazebo Fortress 6.18** (`ros-humble-ros-gz`, `ros-humble-gz-ros2-control`, `ros-humble-ros2-control`, `ros-humble-ros2-controllers`)
* **Python / Build:** Python 3.10+, `colcon`, `pytest`, `numpy`, `matplotlib`, `pyyaml`

### 1. Clean Workspace Build (All 11 Packages)
```bash
source /opt/ros/humble/setup.bash
cd ~/ros2_portfolio/adaptive_quadruped_ws
colcon build --symlink-install
source install/setup.bash
```

### 2. Launch Interactive Simulation (All 6 Benchmark Worlds)
Available `world` presets: `flat`, `ramp`, `cross_slope`, `uneven`, `obstacles`, `friction`.
```bash
# Flat world with Gazebo GUI + RViz2 Support Polygon HUD + full closed-loop stack
ros2 launch quadruped_bringup sim.launch.py world:=flat headless:=false use_rviz:=true

# 12° uphill ramp world (spawned on the ramp deck)
ros2 launch quadruped_bringup sim.launch.py world:=ramp headless:=false use_rviz:=true \
  spawn_x:=0.9 spawn_z:=0.322 spawn_pitch:=-0.20944

# 10° lateral cross-slope world
ros2 launch quadruped_bringup sim.launch.py world:=cross_slope headless:=false use_rviz:=true \
  spawn_x:=1.2 spawn_z:=0.226 spawn_roll:=0.17453

# Uneven cobbles (10–25 mm slabs), discrete slats (14/20/24 mm), or low-friction ice (μ=0.25)
ros2 launch quadruped_bringup sim.launch.py world:=uneven headless:=false use_rviz:=true
ros2 launch quadruped_bringup sim.launch.py world:=obstacles headless:=false use_rviz:=true
ros2 launch quadruped_bringup sim.launch.py world:=friction headless:=false use_rviz:=true spawn_x:=0.35
```

### 3. Live Gait Switching, Stabilization Toggle & Repeatable Roll Pushes (Terminal 2)
```bash
source ~/ros2_portfolio/adaptive_quadruped_ws/install/setup.bash

# Switch gait mode: 0=STAND, 1=CRAWL, 2=TROT, 3=CROUCH
ros2 service call /quadruped/set_gait quadruped_interfaces/srv/SetGait \
  "{mode: 1, frequency_hz: 0.0, step_height_m: 0.0}"

# Command forward velocity (0.08 m/s crawl or 0.14 m/s trot)
ros2 topic pub -r 20 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.08}}"

# Toggle active body-leveling PID & contact reflexes independently (for live A/B demos)
ros2 service call /quadruped/set_stabilization quadruped_interfaces/srv/SetStabilization \
  "{enable_body_leveling: true, enable_contact_reflex: true}"

# Trigger deterministic 0.38 N·m·s roll impulse on base_link (±0.01° repeatability)
ros2 run quadruped_gazebo push_disturbance_node.py --world flat
```

### 4. Run All 78 Automated Tests (`69` Python `pytest` + `9` C++17 GoogleTest)
```bash
source ~/ros2_portfolio/adaptive_quadruped_ws/install/setup.bash

# Python unit + full-stack closed-loop integration tests (69 tests)
python3 -m pytest src/quadruped_kinematics/test \
  src/quadruped_gait_controller/test \
  src/quadruped_state_estimation/test \
  src/quadruped_balance_controller/test \
  src/quadruped_contact_monitor/test \
  src/quadruped_tests/test -v

# C++17 ros2_control HAL GoogleTest suite (9 tests)
colcon test --packages-select quadruped_hardware_interface
colcon test-result --test-result-base build/quadruped_hardware_interface --verbose
```

### 5. Reproduce Full 6-World Headless Benchmark Suite & Plots
```bash
source ~/ros2_portfolio/adaptive_quadruped_ws/install/setup.bash
ros2 run quadruped_tests benchmark_runner --scenarios all --output-dir docs/results
```

---

## Key Engineering Insights & Interview Highlights

1. **First-Principles Crawl Slope Limit (`~6.2°`) vs. Dynamic `12°` Trot Climbing:**
   At `H_nom = 215 mm`, a `12°` uphill incline shifts the gravity-projected CoM rearward by $H_{\text{nom}}\sin(12^\circ) = 44.7\ \text{mm}$—exceeding Dingo-X's flat-ground 3-leg crawl rear support-triangle margin (`+23.3 mm`) by `-21.4 mm`. Rigid-body statics thus fixes the quasi-static crawl slope limit at $\arctan(23.3 / 215) \approx 6.2^\circ$. Switching uphill `12°` climbs to **dynamic `MODE_TROT`** (`0.14 m/s`) eliminates the static 3-leg pause and climbs upright from flat ground onto the `12°` incline with `63%` active pitch compensation.
2. **Unity-Gain Kinematic Slope Plant PID Sizing & `-33 dB` Dynamic Trot Gain Scheduling:**
   Because SE(3) inverse foot rotation tilts the torso with **unity DC gain** (`+1`) and `~35 ms` combined ZOH/servo lag (no natural integrator), proportional gain must remain strictly $K_p < 0.7$ (`Kp = 0.40`) to prevent contact limit cycles, while integral action (`Ki = 2.20 s⁻¹`) eliminates steady slope error with first-order time constant $\tau_{\text{cl}} = (1 + K_p)/K_i \approx 0.64\ \text{s}$. During `1.6 Hz` 2-leg trotting, a `0.50 s` low-pass filter paired with `0.25×` gain scaling (`Kp_eff = 0.10`, `Ki_eff = 0.55`) provides **`-33 dB` attenuation at the `1.6 Hz` gait frequency** so the PID tracks macro terrain slopes without fighting natural diagonal rocking.
3. **Blind Proprioceptive Reflexes vs. Exteroceptive Terrain Mapping:**
   Live A/B benchmarks quantify the exact trade-off of blind contact adaptation: on continuously irregular `10–25 mm` cobbles (`uneven.sdf`), proprioceptive reflexes cut peak roll by **`34.5%`** (`12.05° → 7.89°`) and mean pitch bias by **`88.0%`** (`-1.66° → -0.20°`). Conversely, on flat-approach discrete slats (`obstacles.sdf`), unloading-edge contact losses during stance shifts trigger downward probing (`30` events) that add `~1.8°` ripple before reaching the first slat—motivating exteroceptive RGB-D elevation mapping as the natural next layer.
4. **Coaxial `28T:32T` + 4-Bar Jacobian Mapping in C++17 `ros2_control`:**
   Mounting the KFE servo coaxially on `hip_link` cuts distal leg inertia, but introduces coupled pushrod reaction torque ($\boldsymbol{\tau}_{\text{srv}} = \mathbf{J}_{\text{act}}^{-T}\boldsymbol{\tau}_{\text{joint}}$) and external spur-gear sign inversion (`i_gear = 32/28`, `rotation_sign = -1.0`). Implementing the exact nonlinear mapping and Jacobian directly inside the `200 Hz` C++17 `DingoXHardwareInterface` (`SYNC_WRITE 0x83` / `SYNC_READ 0x82`) keeps the entire upstream ROS 2 stack cleanly decoupled in serial `(HAA, HFE, KFE)` coordinates.

---

## Complete Documentation & CAD Index

| Document / Artifact | Phase / Role | Description |
| :--- | :---: | :--- |
| [`PROJECT_LOG.md`](PROJECT_LOG.md) | Master Log | Phase-by-phase engineering log, design decisions, and validation outcomes |
| [`docs/ARCHITECTURE_CONTRACT.md`](docs/ARCHITECTURE_CONTRACT.md) | Contract | Single-Source-of-Truth REP-103 frames, 18 links, 12 joints, topics, services, QoS & loop rates |
| [`docs/PHASE2_MECHANICAL_AND_ACTUATOR_SPEC.md`](docs/PHASE2_MECHANICAL_AND_ACTUATOR_SPEC.md) | Phase 2 | Parallel-Axis inertia audit, 8-case Jacobian torque envelope, 6-actuator selection (`STS3250`) |
| [`docs/PHASE3_CAD_ADAPTATION_GUIDE.md`](docs/PHASE3_CAD_ADAPTATION_GUIDE.md) | Phase 3 | DingoCAD adaptation guide, coaxial `28T:32T` + 4-bar synthesis, mesh audit & BOM |
| [`docs/PHASE5_GAZEBO_PHYSICS_REPORT.md`](docs/PHASE5_GAZEBO_PHYSICS_REPORT.md) | Phase 5 | `500 Hz` DART physics, `gz_ros2_control` tuning, 6 SDF worlds & standing validation |
| [`docs/PHASE6_ANALYTICAL_IK_DERIVATION.md`](docs/PHASE6_ANALYTICAL_IK_DERIVATION.md) | Phase 6 | Closed-form 3-DOF trailing-knee (`<<`) FK/IK derivation, workspace clamp & 4-bar round-trip |
| [`docs/PHASE7_GAIT_GENERATION_REPORT.md`](docs/PHASE7_GAIT_GENERATION_REPORT.md) | Phase 7 | Multi-gait scheduler (`STAND`, `CRAWL`, `TROT`, `CROUCH`), cycloidal swing & mode blending |
| [`docs/PHASE8_IMU_ESTIMATION_REPORT.md`](docs/PHASE8_IMU_ESTIMATION_REPORT.md) | Phase 8 | Dual-gated Complementary IMU filter (`200 → 100 Hz`), bias tracking & dynamic tilt rejection |
| [`docs/PHASE9_BALANCE_CONTROL_REPORT.md`](docs/PHASE9_BALANCE_CONTROL_REPORT.md) | Phase 9 | Unity-gain slope plant PID sizing, conditional anti-windup & RViz2 Support Polygon HUD |
| [`docs/PHASE10_CONTACT_AND_HAL_REPORT.md`](docs/PHASE10_CONTACT_AND_HAL_REPORT.md) | Phase 10 | Debounced foot-contact reflex state machine & C++17 `DingoXHardwareInterface` (`ros2_control`) |
| [`docs/PHASE11_BENCHMARK_REPORT.md`](docs/PHASE11_BENCHMARK_REPORT.md) | Phase 11 | Automated 6-world headless Gazebo A/B benchmark report, push recovery & `78/78` test audit |
| [`docs/DEMO_VIDEO_PLAN.md`](docs/DEMO_VIDEO_PLAN.md) | Phase 12 | Structured portfolio demo video storyboard, shot list & live ROS 2 capture script |
| [`cad/specs/dingo_x_cad_params.yaml`](cad/specs/dingo_x_cad_params.yaml) | CAD Spec | Locked parametric geometry, 4-bar linkage dimensions & actuator envelope parameters |
| [`cad/fetch_full_step_cad.sh`](cad/fetch_full_step_cad.sh) | CAD Script | Reproducible script to fetch upstream `DingoCAD` full STEP assemblies |

---

## License & Upstream Attribution

This repository is released under the **MIT License** — see [`LICENSE`](LICENSE).

* **Mechanical & CAD Foundation:** Adapted from [`Yerbert/DingoQuadruped`](https://github.com/Yerbert/DingoQuadruped) and [`Yerbert/DingoCAD`](https://github.com/Yerbert/DingoCAD) by Nathan Ferguson & Alexander Calvert (**MIT License**; original license & attribution preserved in [`cad/reference_dingo/ATTRIBUTION_AND_LICENSE.md`](cad/reference_dingo/ATTRIBUTION_AND_LICENSE.md) and [`cad/reference_dingo/DINGO_MIT_LICENSE.txt`](cad/reference_dingo/DINGO_MIT_LICENSE.txt)).
* **Control & Benchmarking Methodology Reference:** Inspired by open-source quadruped research conventions including the Open Dynamic Robot Initiative (**ODRI Solo-12**, BSD-3-Clause License).
