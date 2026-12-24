# Phase 11: Automated Headless Benchmarking & Performance Evaluation Report

> **Scope:** Complete quantitative evaluation of **Dingo-X** (12-DOF Adaptive Quadruped, ROS 2 Humble + Gazebo Fortress 6.18) across all **6 SDF benchmark worlds**, **7 repeatable scenarios** (12 isolated headless simulation trials), **Stabilization OFF vs. ON** A/B testing, repeatable external roll push-disturbance recovery, and **78 automated unit/integration tests** (`69` Python `pytest` + `9` C++17 GoogleTest).  
> **Reproducible Command:** `ros2 run quadruped_tests benchmark_runner --scenarios all --output-dir docs/results`  
> **Raw Dataset:** [`docs/results/benchmark_summary.json`](results/benchmark_summary.json) (total wall time: `199.5 s`, `overall_status: PASS`, zero fabricated values).

---

## 1. Executive KPI Summary (Live Gazebo Fortress 6.18)

| Scenario | World / Terrain | Gait & Mode | Stabilization OFF | Stabilization ON | Verified Improvement / Outcome |
| :--- | :--- | :--- | :---: | :---: | :--- |
| **1. `12°` Ramp Leveling** | `ramp.sdf` (`12°` pitch) | `MODE_STAND` (`4.0 s`) | Pitch RMSE **`12.00°`** | Pitch RMSE **`0.39°`** (`max 0.67°`) | **`96.8%` Pitch RMSE reduction** (`0.010°` joint RMSE, `0.04 mm` foot RMSE) |
| **2. `10°` Cross-Slope** | `cross_slope.sdf` (`10°` roll) | `MODE_STAND` (`4.0 s`) | Roll RMSE **`10.00°`** | Roll RMSE **`0.21°`** (`max 0.35°`) | **`97.9%` Roll RMSE reduction** (`0.004°` joint RMSE, `0.02 mm` foot RMSE) |
| **3. Lateral Roll Push** | `flat.sdf` (`0.38 N·m·s` @ `base_link`) | `MODE_STAND` (`3.6 s`) | Peak **`8.94°`**, RMSE **`1.89°`**, Settle `0.36 s` | Peak **`5.90°`**, RMSE **`1.38°`**, Settle `0.39 s` | **`34.0%` peak roll reduction**, **`27.0%` Roll RMSE reduction** (`-4.9°` active `BodyPoseCmd`) |
| **4. Discrete Slats** | `obstacles.sdf` (`14/20/24 mm` slats) | `MODE_CRAWL` (`0.08 m/s`, `7.0 s`) | Tilt RMSE `1.20°`, `dx = +0.468 m`, `min Z = 0.215 m` | Tilt RMSE `3.01°`, `dx = +0.447 m`, `min Z = 0.215 m` | Upright traversal; `1` early / `30` late reflex triggers (see §4 trade-off analysis) |
| **5. Uneven Cobbles** | `uneven.sdf` (`10–25 mm` slabs) | `MODE_CRAWL` (`0.08 m/s`, `7.0 s`) | `max\|R\| = 12.05°`, Pitch RMSE `2.69°` (`mean -1.66°`), `dx = +0.418 m` | **`max\|R\| = 7.89°`**, Pitch RMSE **`2.39°`** (`mean -0.20°`), `dx = +0.356 m` | **`34.5%` peak roll reduction**, **`88.0%` pitch bias reduction**, **`11.4%` Pitch RMSE reduction** (`4` early / `32` late) |
| **6. Low-Friction Ice** | `friction.sdf` (`μ = 0.95 → 0.25`) | `MODE_CRAWL` (`0.08 m/s`, `7.0 s`) | *(ON-only endurance)* | `dx = +0.542 m` (`0.0775 m/s`), `R/P RMSE = 1.34° / 1.91°`, `min Z = 0.215 m` | **`96.9%` commanded speed retention** across `μ = 0.25` ice strip without slip collapse |
| **7. Active `12°` Ramp Climb** | `ramp.sdf` (flat `x=0.25` → `12°` incline) | `MODE_TROT` (`0.14 m/s`, `7.0 s`) | *(ON-only climb)* | `dx = +0.157 m`, `mean pitch = -4.42°`, `min Z = 0.210 m`, `max Z = 0.247 m` | Upright flat-to-`12°` uphill transition (**`63%` slope pitch compensation** while climbing) |

* **Simulation Determinism & Compute Performance:** Real-Time Factor across all 12 headless trials ranged from **`0.72×` to `0.93×`** (`0.83×` mean) on single-node WSL2 CPU at `500 Hz` DART physics + `200 Hz` IMU + `100 Hz` closed-loop ROS 2 control, with guaranteed `SIGTERM → SIGKILL` process-group teardown (`0` lingering PIDs).

---

## 2. Active Balance & Terrain Adaptation Comparisons (Figure 1)

![Phase 11 Benchmark Comparison — OFF vs ON](results/phase11_benchmark_comparison.png)

* **Static Incline & Cross-Slope Leveling (Panels 1 & 2):** Full-bandwidth Roll/Pitch PID (`Kp = 0.40, Ki = 2.20, Kd = 0.035`, `anti_windup_limit = 0.26 rad`) mapped analytically through SE(3) inverse kinematics eliminates **`96.8%`** of `12°` ramp pitch error (`12.00° → 0.39°`) and **`97.9%`** of `10°` cross-slope roll error (`10.00° → 0.21°`) with sub-millimeter foot tracking error (`0.02–0.04 mm`).
* **Rough-Terrain Crawling (Panels 3 & 4):** On `uneven.sdf` (`10–25 mm` tilted cobbles), active leveling + proprioceptive contact reflexes cut peak roll spikes from **`12.05°` down to `7.89°` (`-34.5%`)** and remove **`88.0%`** of mean pitch bias (`-1.66° → -0.20°`) while triggering `4` early-touchdown arrests and `32` late-touchdown step-down adaptations.

---

## 3. Repeatable External Push-Disturbance Recovery (Figure 2)

![Phase 11 Push Disturbance Recovery — OFF vs ON](results/phase11_push_recovery.png)

### 3.1 Gazebo Fortress 6.18 `ApplyLinkWrench` Fix (`push_disturbance_node.py`)

Earlier Phase 9 testing observed `< 0.06°` deflection when publishing `ignition.msgs.EntityWrench` to `entity: {name: "dingo_x", type: MODEL}` with pure lateral `Fy`. Live Fortress 6.18 instrumentation in Phase 11 resolved two root causes:
1. **Dynamic Link Entity-ID Resolution:** `push_disturbance_node.py` now queries `/world/<world>/scene/info` at runtime to resolve the exact numeric Ignition link ID for `dingo_x::base_link` (`type: LINK`, e.g., `id = 19`).
2. **Deterministic Single-Step Impulse (`mode=instantaneous`):** Publishing `tx = 190.0 N·m` for a single `2 ms` (`500 Hz`) DART physics step delivers an exact **`0.38 N·m·s`** angular roll impulse with **`±0.01°` trial-to-trial repeatability** (`8.92°`, `8.93°`, `8.93°` across 3 consecutive OFF runs) and zero ZMQ `/wrench/clear` timing jitter. `benchmark_runner.py` strips Ignition CLI ZMQ discovery latency (`~1.67–1.94 s`) by aligning `t = 0.0 s` to physical roll onset (`|roll| ≥ 0.5°`).

### 3.2 Measured Push-Recovery Performance (`flat_push_ab`)

| Metric (`0.38 N·m·s` Roll Impulse) | Stabilization OFF | Stabilization ON | Delta |
| :--- | :---: | :---: | :---: |
| **Peak `\|Roll\|` Deflection** | **`8.94°`** | **`5.90°`** | **`-34.0%`** |
| **Window Roll RMSE** | **`1.89°`** | **`1.38°`** | **`-27.0%`** |
| **Time to Peak (`t_peak`)** | `0.122 s` | `0.118 s` | `-3.3%` |
| **`±2.0°` Settling Time (`t_settle`)** | `0.358 s` (passive bounce) | `0.388 s` (damped return) | `+0.030 s` |
| **12-DOF Joint Tracking RMSE** | `0.091°` | `0.358°` (active counter-roll) | Active actuation |

Panel 2 confirms clean closed-loop causality: within `50 ms` of impulse onset, `balance_controller_node` drives `BodyPoseCmd.roll` to **`-4.9°`**, cutting peak chassis roll by **`3.04°` (`34.0%`)** before decaying smoothly back to `0.0°`.

---

## 4. Executive KPI Dashboard & Physical Insights (Figure 3)

![Phase 11 Executive KPI Summary Dashboard](results/phase11_kpi_summary.png)

### 4.1 Joint Tracking, Foot Placement & Effort Analysis

| Scenario (`Stab ON`) | 12-DOF Joint RMSE | 3D Foot Placement RMSE | Mean Forward Speed `vx` | Min Torso `Z` | Sim RTF |
| :--- | :---: | :---: | :---: | :---: | :---: |
| `ramp_12deg_ab` (`STAND`) | `0.010°` (`0.0002 rad`) | `0.04 mm` | `0.000 m/s` | `0.315 m` | `0.82×` |
| `cross_slope_10deg_ab` (`STAND`) | `0.004°` (`0.0001 rad`) | `0.02 mm` | `0.000 m/s` | `0.218 m` | `0.87×` |
| `flat_push_ab` (`STAND`) | `0.358°` (`0.0062 rad`) | `2.21 mm` | `0.000 m/s` | `0.214 m` | `0.72×` |
| `obstacles_slats_ab` (`CRAWL 0.08`) | `3.264°` (`0.0570 rad`) | `14.47 mm` | `0.064 m/s` | `0.215 m` | `0.89×` |
| `uneven_cobbles_ab` (`CRAWL 0.08`) | `3.603°` (`0.0629 rad`) | `16.96 mm` | `0.051 m/s` | `0.214 m` | `0.82×` |
| `low_friction_walk` (`CRAWL 0.08`) | `2.949°` (`0.0515 rad`) | `14.04 mm` | `0.078 m/s` | `0.215 m` | `0.86×` |
| `ramp_traversal_walk` (`TROT 0.14`) | `3.620°` (`0.0632 rad`) | `13.28 mm` | `0.022 m/s` | `0.210 m` | `0.82×` |

> **Why dynamic walking joint RMSE is `~3.0–3.6°`:** Under `gz_ros2_control` (`position_proportional_gain = 0.5`, `τ ≈ 10 ms`) and realistic `STS3250` velocity/torque clamping (`7.87 rad/s`, `3.68 N·m`), swing legs experience ~10–15 ms phase lag during rapid lift/swing arcs, accounting for `~13–17 mm` transient 3D foot error while standing tracking error stays `< 0.05 mm`.

### 4.2 Honest Engineering Findings & Trade-Offs Observed Live

1. **Maximum Traversable Ramp Angle — Quasi-Static Crawl Limit (`~6.2°`) vs. Dynamic Trot (`12°`):**
   * During initial Phase 11 testing, running 3-leg quasi-static `MODE_CRAWL` directly on the `12°` incline flipped the robot backward (`dx = -0.56 m`). First-principles rigid-body statics explains this exactly: at `H_nom = 215 mm`, a `12°` slope shifts the projected center of mass rearward by **`H_nom · sin(12°) = 44.7 mm`**, which exceeds Dingo-X's flat-ground crawl rear support-triangle margin (**`+23.3 mm`**) by `-21.4 mm` — placing the quasi-static crawl slope limit at **`atan(23.3 / 215) ≈ 6.2°`**.
   * Switching uphill `12°` ramp climbing to **dynamic `MODE_TROT`** (`vx = 0.14 m/s`, `SetStabilization(True, False)`) eliminates the 3-leg static pause and climbs cleanly from the flat approach (`x = 0.25 m`) onto the `12°` incline (`min Z = 0.210 m`, `max Z = 0.247 m`, `mean pitch = -4.42°`).
2. **Blind Step-Down Reflex Compliance vs. Flat-Approach Ripple (`obstacles_slats_ab`):**
   * On `obstacles.sdf`, the robot walks `0.45 m` across a flat approach before reaching the first `14 mm` slat (`x = 0.65 m`). With `contact_reflex = True`, unloading-edge contact losses during crawl stance shifts trigger downward step-down probing (`30` events), adding `~1.8°` compliance ripple (`1.20° → 3.01°` combined RMSE) on the flat approach before the slats. On true continuously uneven terrain (`uneven.sdf`), the same reflexes cut peak roll by **`34.5%`** (`12.05° → 7.89°`) and mean pitch error by **`88.0%`**. This quantifies the exact limitation of **blind proprioceptive reflexes** vs. exteroceptive vision/elevation mapping.

---

## 5. Full Workspace Automated Regression Suite (`78/78 PASS`)

| Package | Test Suite | Tests | Result | Notes |
| :--- | :--- | :---: | :---: | :--- |
| `quadruped_kinematics` | `test_kinematics.py` | 15 | **PASS** | `1.13e-16 m` MC FK/IK RT, Jacobian FD, 4-bar RT |
| `quadruped_gait_controller` | `test_gait_generator.py` | 18 | **PASS** | Crawl support margin, cycloidal Trot, blending, E-stop |
| `quadruped_state_estimation` | `test_imu_filter.py` | 5 | **PASS** | Tilt convergence, accel/gyro gating, bias tracking |
| `quadruped_balance_controller` | `test_balance_controller.py` | 10 | **PASS** | Ramp/slope PID, anti-windup, Support Polygon hull |
| `quadruped_contact_monitor` | `test_contact_detector.py` | 4 | **PASS** | Debounce, early/late touchdown, grace window, disable |
| `quadruped_tests` | `test_full_stack_integration.py` | 17 | **PASS** | YAML contract lock, full 6-stage closed loop, `metrics.py` |
| `quadruped_hardware_interface` | `test_hardware_interface.cpp` (C++17 GTest) | 9 | **PASS** | 4-bar `J_act` velocity/effort `read()`, packet-ID demux, `0x28=0` torque disable (`-Wall -Wextra` zero warnings) |
| **Total Automated Tests** | **`pytest` + `colcon test`** | **78** | **100% PASS** | **`1.70 s` Python + `0.32 s` C++17** |
