# `Dingo-X` Master Architecture, Coordinate & Interface Contract

> **Governance Scope:** Single-Source-of-Truth engineering contract governing **Phases 4–12** of the `Dingo-X` 12-DOF Adaptive Quadruped (`ROS 2 Humble` + `Gazebo Fortress 6.18` + `ros2_control`).  
> **Mechanical & Actuator Baseline:** Locked verbatim to [`PHASE2_MECHANICAL_AND_ACTUATOR_SPEC.md`](PHASE2_MECHANICAL_AND_ACTUATOR_SPEC.md) and [`docs/calculations/actuator_sizing.py`](calculations/actuator_sizing.py).  
> **CAD Adaptation Reference:** [`PHASE3_CAD_ADAPTATION_GUIDE.md`](PHASE3_CAD_ADAPTATION_GUIDE.md) and [`cad/specs/dingo_x_cad_params.yaml`](../cad/specs/dingo_x_cad_params.yaml).  
> **Rule:** Every URDF/Xacro macro, Gazebo plugin, analytical IK/FK solver, gait generator, IMU filter, balance PID, contact reflex, C++ HAL driver, and automated test **MUST** obey this contract with zero sign, naming, ordering, or rate deviations.

---

## 1. REP-103 Coordinate Frames & Link Hierarchy

All rigid bodies, CAD exports, URDF links, TF2 transforms, sensor frames, and control equations strictly follow the **ROS REP-103 right-handed coordinate convention**:

* **`+X` Forward** (toward front hips `fl`, `fr`)
* **`+Y` Left** (toward left hips `fl`, `rl`)
* **`+Z` Up** (opposing gravity $\mathbf{g} = [0, 0, -9.81]^T\ \text{m/s}^2$)
* **Positive Rotations:** Right-hand rule — `+Roll` about `+X` (right side dips), `+Pitch` about `+Y` (nose pitches down), `+Yaw` about `+Z` (counter-clockwise from above).

### 1.1 Leg Identifier & Sign Convention

| Leg Index | Prefix (`<leg>`) | Full Name | Longitudinal Sign (`x_sign`) | Lateral Sign (`y_sign` / `side`) | Diagonal Pair |
| :---: | :---: | :--- | :---: | :---: | :---: |
| `0` | `fl` | Front-Left | `+1` (`+111.65 mm`) | `+1` (`+61.0 mm`, `+L1`) | Pair A (`fl` + `rr`) |
| `1` | `fr` | Front-Right | `+1` (`+111.65 mm`) | `-1` (`-61.0 mm`, `-L1`) | Pair B (`fr` + `rl`) |
| `2` | `rl` | Rear-Left | `-1` (`-111.65 mm`) | `+1` (`+61.0 mm`, `+L1`) | Pair B (`fr` + `rl`) |
| `3` | `rr` | Rear-Right | `-1` (`-111.65 mm`) | `-1` (`-61.0 mm`, `-L1`) | Pair A (`fl` + `rr`) |

### 1.2 Complete 18-Link Specification

| Link Name | Count | Origin Definition (Local Frame) |
| :--- | :---: | :--- |
| `base_link` | 1 | Geometric centroid of the four HAA joint pivots (`Z = 0` plane contains all four HAA axes; nominal CoM at `(+0.0004, 0.0, -0.0018) m`). |
| `imu_link` | 1 | Center of BMI088/BNO085 IMU die on top rigid electronics plate at `(0.0, 0.0, +0.024) m` in `base_link`, axes aligned with REP-103 (`rpy = [0, 0, 0]`). |
| `<leg>_hip_link` | 4 | Intersection of the `<leg>_haa_joint` roll axis with the lateral hip mounting plane (`(x_sign * 0.11165, y_sign * 0.0610, 0.0) m` in `base_link`). Houses **both** HFE & KFE `STS3250` servos (`0.149 kg`). |
| `<leg>_thigh_link` | 4 | Center of `<leg>_hfe_joint` pitch axis, laterally offset by `y_sign * 0.0520 m` from `<leg>_hip_link`. Thigh extends along `-Z` in zero pose. |
| `<leg>_shin_link` | 4 | Center of `<leg>_kfe_joint` pitch axis, offset `(0.0, 0.0, -0.1300) m` from `<leg>_thigh_link`. Shin extends along `-Z` in zero pose. |
| `<leg>_foot_link` | 4 | Geometric center of the `r_foot = 0.0140 m` (`Ø28.0 mm`) compliant hemispherical TPU foot, offset `(0.0, 0.0, -0.1381) m` from `<leg>_shin_link`. Ground contact tangent lies at `-0.0140 m` below `<leg>_foot_link` along world `-Z`. |

---

## 2. Kinematic Chains, Joint Definitions, Poses & Locked Limits

### 2.1 Parent → Child Joint Table (Zero Pose `q = [0, 0, 0]`)

| Joint Name | Type | Parent Link | Child Link | Origin `xyz` (m) | Origin `rpy` (rad) | Axis (Local) | Locked ROM (rad / deg) | Nominal `q_nom` (rad / deg) |
| :--- | :---: | :--- | :--- | :--- | :---: | :---: | :---: | :---: |
| `imu_joint` | `fixed` | `base_link` | `imu_link` | `0.0 0.0 0.024` | `0 0 0` | — | — | — |
| `<leg>_haa_joint` | `revolute` | `base_link` | `<leg>_hip_link` | `${x_sign * 0.11165} ${y_sign * 0.0610} 0.0` | `0 0 0` | `1 0 0` (`+X`) | `[-0.61, +0.61]` (`±35°`) | `0.0000` (`0.00°`) |
| `<leg>_hfe_joint` | `revolute` | `<leg>_hip_link` | `<leg>_thigh_link` | `0.0 ${y_sign * 0.0520} 0.0` | `0 0 0` | `0 1 0` (`+Y`) | `[-0.70, +1.57]` (`-40°..+90°`) | `+0.7503` (`+42.99°`) |
| `<leg>_kfe_joint` | `revolute` | `<leg>_thigh_link` | `<leg>_shin_link` | `0.0 0.0 -0.1300` | `0 0 0` | `0 1 0` (`+Y`) | `[-2.53, -0.52]` (`-145°..-30°`) | `-1.4470` (`-82.91°`) |
| `<leg>_foot_joint` | `fixed` | `<leg>_shin_link` | `<leg>_foot_link` | `0.0 0.0 -0.1381` | `0 0 0` | — | — | — |

> **Mandatory Phase 4/5 Gazebo Fortress Sensor & Mesh-Alignment Rules:**
> 1. **Fixed-Joint Preservation (`sdformat` Lumping Prevention):** Both `imu_joint` and every `<leg>_foot_joint` **MUST** include `<gazebo reference="..."><preserveFixedJoint>true</preserveFixedJoint></gazebo>` (and an explicit `<collision name="${prefix}_foot_collision">` sphere `r = 0.014 m` on `<leg>_foot_link`) so `sdformat` does not lump `<leg>_foot_link` into `<leg>_shin_link` and silently break Gazebo Fortress `gz-sim-contact-system` sensors.
> 2. **Reference Mesh Frame Compensation (`cad/reference_dingo/meshes/`):** Upstream Dingo STL/DAE meshes are in meters (`scale="1 1 1"`) but **not** aligned to REP-103 zero pose (`base_link` HAA sockets sit at `z = -0.0144 m`, `link1` has local `+Z → +X_base`, and `link2`/`link3` extend along local `+X` instead of `-Z`). Phase 4 Xacro **MUST** either apply exact verified `<visual><origin xyz="..." rpy="..."/>` compensations (`z = +0.0144 m` on `base_link`, `-90°` pitch on thigh/shin, centered analytic `r = 0.014 m` foot sphere) or generate pre-aligned REP-103 visual meshes while using clean analytic/decimated collision primitives.

### 2.2 Locked Geometric Constants & Trailing-Knee (`<<`) Pose Contract

* **Core Dimensions:**
  * Longitudinal hip spacing: `L_body_x = 0.2233 m` (`±0.11165 m`)
  * Lateral HAA spacing: `W_body_y = 0.1220 m` (`±0.0610 m`)
  * Lateral hip offset (HAA → sagittal leg plane): `L1 = 0.0520 m` (`52.0 mm`)
  * Thigh length (HFE → KFE): `L2 = 0.1300 m` (`130.0 mm`)
  * Shin length (KFE → foot sphere center): `L3 = 0.1381 m` (`138.1 mm`)
  * Compliant hemispherical foot radius: `r_foot = 0.0140 m` (`14.0 mm`)
  * Nominal standing height (ground → `base_link` origin): `H_nom = 0.2150 m` (`z_foot_center = -(H_nom - r_foot) = -0.2010 m`)
  * Deep crouch recovery height: `H_crouch = 0.1450 m` (`z_foot_center = -0.1310 m`, `70 mm` downward adaptation stroke)
* **Zero Pose (`q = [0, 0, 0]`):** All four legs hang straight down along `-Z`. Foot sphere center in `<leg>_hip_link` frame is `[0.0, y_sign * 0.0520, -0.2681] m`.
* **All-Trailing-Knee (`<<`) Sign Convention:** Under right-hand rotation about `+Y`, rotating `[0, 0, -L]^T` yields `[-L·sin(q), 0, -L·cos(q)]^T`:
  * **HFE (`q2 > 0`)** rotates the thigh backward (`-X`), placing every knee behind its hip (`x_knee < 0`).
  * **KFE (`q3 < 0`)** bends the shin forward (`+X`) underneath the hip.
* **Nominal Standing Pose (`H_nom = 0.2150 m`):**
  * **Contract nominal vector (all 4 legs identical):** `q_nom = [0.0, +0.7503, -1.4470] rad` (`[0.00°, +42.99°, -82.91°]`; double-precision analytical IK solution `[0.000000, +0.750243, -1.447121] rad`).
  * **Nominal knee position in `<leg>_hip_link` frame:** `[-0.0886, y_sign * 0.0520, -0.0951] m` (`x_knee = -88.6 mm < 0`, verifying trailing-knee `<<`).
  * **Nominal foot center in `<leg>_hip_link` frame:** `[0.0000, y_sign * 0.0520, -0.2010] m` (ground contact at `z = -0.2150 m`).
* **Locked URDF / `ros2_control` Actuator Dynamics (`Feetech STS3250`, `ST-3250-C001` @ 12 V):**
  * `effort_limit = 3.68 N·m` (short-duration usable peak; stall = `4.90 N·m`; continuous thermal warning threshold = `1.57 N·m` RMS)
  * `velocity_limit = 7.87 rad/s` (no-load @ 12 V)
  * `damping = 0.08 N·m·s/rad`, `friction = 0.05 N·m`
  * Target trot operating envelope: `f_gait ∈ [1.4, 1.8] Hz` (nominal `1.6 Hz`), `duty_factor β = 0.50`, `stride ≤ 0.11 m`, `clearance ≤ 0.038 m`.

### 2.3 Open-Chain URDF vs. Closed-Chain Coaxial 28T:32T + 4-Bar Linkage Split

* **URDF / Gazebo Fortress (`quadruped_description` & `quadruped_gazebo`):** Simulates the exact open serial tree `base_link → <leg>_hip_link → <leg>_thigh_link → <leg>_shin_link → <leg>_foot_link` (`HAA → HFE → KFE`) with **both HFE and KFE actuator masses (`0.149 kg`) accurately placed inside `<leg>_hip_link`'s inertial tensor** (CoM at `(0.0, y_sign * 0.0260, 0.0) m`).
* **Kinematics & Hardware HAL (`quadruped_kinematics` & `quadruped_hardware_interface`):** Provides both serial analytical IK `(q1, q2, q3)` and the **exact nonlinear coaxial `28T:32T` + 4-bar pushrod mapping** `q ↔ θ_srv` locked in `cad/specs/dingo_x_cad_params.yaml` (`r_crank = 0.044 m`, `r_bellcrank = 0.038 m`, `L_rod = 0.138 m`, `phi_bell = +174°`, `i_gear = 32/28 = 1.142857`, external-mesh **`rotation_sign = -1.0`**):
  $$\theta_{\text{srv},1} = q_1, \qquad \theta_{\text{srv},2} = q_2, \qquad \theta_{\text{srv},3}(q_2, q_3) = -\frac{32}{28}\Big(q_2 + \theta_{\text{rel}}(q_3)\Big)$$
  with exact 2×2 sagittal actuation Jacobian $\mathbf{J}_{\text{act}}(q_2, q_3) = \frac{\partial(\theta_{\text{srv},2}, \theta_{\text{srv},3})}{\partial(q_2, q_3)}$ mapping serial joint torques to physical hip-servo shaft torques via $\boldsymbol{\tau}_{\text{srv}} = \mathbf{J}_{\text{act}}^{-T}\boldsymbol{\tau}_{\text{joint}}$ (accounting for `η_linkage = 0.90` and the external-gear direction inversion so Phase 6 & Phase 10 HAL never command KFE backwards).

---

## 3. Canonical 12-Joint Ordering & Locked Mass/Inertia Properties

### 3.1 Canonical 12-Joint Vector Ordering

Every ROS 2 message, `ros2_control` joint array, YAML controller config, IK output, and test assertion **MUST** use this exact 12-element order (grouped by leg `[fl, fr, rl, rr]`, ordered proximal-to-distal `[haa, hfe, kfe]`):

| Index | Joint Name | Leg | Joint Role | Servo Bus Channel (HAL) | Servo ID (HAL) |
| :---: | :--- | :---: | :---: | :---: | :---: |
| `0` | `fl_haa_joint` | `fl` | HAA (`+X`) | Left UART (`/dev/ttyAMA1` or USB0) | `1` |
| `1` | `fl_hfe_joint` | `fl` | HFE (`+Y`) | Left UART | `2` |
| `2` | `fl_kfe_joint` | `fl` | KFE (`+Y`) | Left UART | `3` |
| `3` | `fr_haa_joint` | `fr` | HAA (`+X`) | Right UART (`/dev/ttyAMA2` or USB1) | `4` |
| `4` | `fr_hfe_joint` | `fr` | HFE (`+Y`) | Right UART | `5` |
| `5` | `fr_kfe_joint` | `fr` | KFE (`+Y`) | Right UART | `6` |
| `6` | `rl_haa_joint` | `rl` | HAA (`+X`) | Left UART | `7` |
| `7` | `rl_hfe_joint` | `rl` | HFE (`+Y`) | Left UART | `8` |
| `8` | `rl_kfe_joint` | `rl` | KFE (`+Y`) | Left UART | `9` |
| `9` | `rr_haa_joint` | `rr` | HAA (`+X`) | Right UART | `10` |
| `10` | `rr_hfe_joint` | `rr` | HFE (`+Y`) | Right UART | `11` |
| `11` | `rr_kfe_joint` | `rr` | KFE (`+Y`) | Right UART | `12` |

### 3.2 Locked Rigid-Body Mass & Inertia Table (Phase 2 Parallel-Axis Theorem Verified)

| Link | Mass (kg) | CoM `(x, y, z)` (m) | `Ixx` (kg·m²) | `Iyy` (kg·m²) | `Izz` (kg·m²) | `Ixz` (kg·m²) | `Ixy`, `Iyz` |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| `base_link` *(Nominal — default URDF)* | `1.390` | `(0.0004, 0.0, -0.0018)` | `0.002080` | `0.008833` | `0.010039` | `-0.000008` | `0.0` |
| `base_link` *(Gross w/ +0.25 kg payload)* | `1.640` | `(0.0011, 0.0, +0.0064)` | `0.002801` | `0.009653` | `0.010287` | `-0.000061` | `0.0` |
| `<leg>_hip_link` (×4) | `0.220` | `(0.0, y_sign * 0.0260, 0.0)` | `0.000101` | `0.000136` | `0.000145` | `0.0` | `0.0` |
| `<leg>_thigh_link` (×4) | `0.075` | `(0.0, 0.0, -0.0650)` | `0.000109` | `0.000111` | `0.000009` | `0.0` | `0.0` |
| `<leg>_shin_link` (×4) | `0.065` | `(0.0, 0.0, -0.06905)` | `0.000105` | `0.000106` | `0.000005` | `0.0` | `0.0` |
| `<leg>_foot_link` (×4) | `0.025` | `(0.0, 0.0, 0.0)` | `1.96e-6` | `1.96e-6` | `1.96e-6` | `0.0` | `0.0` |
| **Total Robot (Nominal / Gross)** | **`2.930` / `3.180`** | **`\|x_CoM\| < 1.5 mm`** | — | — | — | — | — |

*(Note: Xacro exposes `enable_payload:=false` by default for `2.930 kg` nominal simulation and `enable_payload:=true` for `3.180 kg` gross payload testing; all tensors satisfy symmetry, positive-definiteness, and triangle inequalities.)*

---

## 4. Exact 11 ROS 2 Packages & Node Responsibilities

All packages reside inside `/home/mar/ros2_portfolio/adaptive_quadruped_ws/src/`:

| # | Package Name | Build Type | Primary Nodes / Plugins | Core Responsibilities |
| :-: | :--- | :---: | :--- | :--- |
| 1 | `quadruped_interfaces` | `ament_cmake` | *(Messages & Services only)* | Defines all custom `.msg` and `.srv` types (`FootTargets`, `FootContacts`, `BodyPoseCmd`, `GaitState`, `BalanceStatus`, `ServoTelemetry`, `SetGait`, `SetStabilization`). Zero downstream dependency cycles. |
| 2 | `quadruped_description` | `ament_cmake` | `robot_state_publisher`, `joint_state_publisher_gui` (display only) | Parameterized Xacro/URDF (`dingo_x.urdf.xacro`), visual/collision meshes, `ros2_control` hardware/sim tags, `imu_link` & Gazebo foot contact sensor tags, RViz2 config (`display.launch.py`). |
| 3 | `quadruped_gazebo` | `ament_cmake` | `gz sim` (Fortress 6.18), `ros_gz_bridge`, `gz_ros2_control`, `push_disturbance_node` | 5 benchmark SDF worlds (`flat`, `ramp_10deg`, `ramp_20deg`, `cross_slope_15deg`, `uneven_cobbles`), `gz_ros2_control` YAML (`200 Hz`), physics config (`500 Hz`), robot spawner, repeatable impulse-push test harness. |
| 4 | `quadruped_bringup` | `ament_cmake` | *(Launch & Master YAML)* | Top-level launch files (`sim.launch.py`, `hardware.launch.py`, `benchmark.launch.py`), centralized parameter overrides, teleop (`cmd_vel`) integration, RViz2 stability HUD launch. |
| 5 | `quadruped_kinematics` | `ament_python` | `ik_solver_node` (`100 Hz`) | Exact analytical 3-DOF leg FK/IK & Jacobian, nonlinear 4-bar pushrod mapping `q ↔ θ_srv`, SE(3) body-pose to hip-frame transform, workspace/ROM clamping, publishes 12-joint commands in canonical order. |
| 6 | `quadruped_gait_controller` | `ament_python` | `gait_controller_node` (`100 Hz`) | Gait state machine (`STAND`, `CRAWL`, `TROT`, `CROUCH`, `ESTOP`), phase scheduler (`β = 0.75` crawl, `β = 0.50` trot), cycloidal swing trajectories, integrates foot-contact reflexes into nominal foot targets. |
| 7 | `quadruped_state_estimation` | `ament_python` | `imu_estimator_node` (`200 Hz` in / `100 Hz` state out) | Acceleration-gated Complementary/Mahony IMU attitude filter with online gyro-bias tracking, outputs filtered roll/pitch/yaw + angular rates + gravity-compensated linear acceleration and broadcasts `odom → base_link` orientation (or fuses Gazebo ground-truth in sim). |
| 8 | `quadruped_balance_controller` | `ament_python` | `balance_controller_node` (`100 Hz`) | Decoupled Roll/Pitch PID body-leveling with low-pass derivative filter & anti-windup clamping; computes body-pose corrections (`BodyPoseCmd`), live **Support Polygon & Stability Margin** metrics, and RViz2 `MarkerArray` HUD (`20 Hz`). |
| 9 | `quadruped_contact_monitor` | `ament_python` | `contact_monitor_node` (`100 Hz`) | Unifies Gazebo per-foot contact sensor messages and hardware D2F micro-switch / FSR400 readings; applies debounce & force threshold (`> 1.5 N`); triggers **early-touchdown arrest** and **late-touchdown step-down reflexes** per leg. |
| 10 | `quadruped_hardware_interface` | `ament_cmake` (C++17) | `DingoXHardwareInterface` (`ros2_control` `SystemInterface`, `200 Hz`) | Dual 1 Mbps UART `SYNC_WRITE (0x83)` / `SYNC_READ (0x82)` driver for 12× Feetech `STS3250` servos; executes 4-bar linkage `q ↔ θ_srv` conversion, monitors bus voltage/current/temperature, enforces thermal RMS (`1.57 N·m`) & E-stop interlocks. |
| 11 | `quadruped_tests` | `ament_python` | `pytest` suites + `benchmark_runner.py` | Unit tests (FK/IK round-trip, Jacobian FD, 4-bar mapping, gait symmetry, PID step response, IMU convergence), automated headless Gazebo benchmarks (Stabilization OFF vs. ON across all 5 terrains + push disturbance), quantitative CSV & Matplotlib report generation. |

---

## 5. Control Loop Rates, QoS Profiles & Interface Specification

### 5.1 Locked Timing & Loop Rates

| Layer | Component | Target Rate | Period (`dt`) | Notes |
| :--- | :--- | :---: | :---: | :--- |
| **Physics Engine** | Gazebo Fortress (`gz sim 6.18` DART solver) | **`500 Hz`** | `2.0 ms` | `max_step_size = 0.002`, `real_time_factor = 1.0` |
| **Low-Level I/O & Actuation** | IMU sensor (`imu_link`), `gz_ros2_control` / `quadruped_hardware_interface`, `joint_state_broadcaster`, `forward_position_controller` | **`200 Hz`** | `5.0 ms` | Dual 1 Mbps UART `SYNC_WRITE`/`SYNC_READ` achieves `< 2.5 ms` cycle (`> 250 Hz` headroom) |
| **High-Level Control Stack** | `quadruped_kinematics`, `quadruped_gait_controller`, `quadruped_balance_controller`, `quadruped_contact_monitor`, `quadruped_state_estimation` (fused output) | **`100 Hz`** | `10.0 ms` | Deterministic synchronous ROS 2 wall/sim timers (`use_sim_time`) |
| **Diagnostics & Visualization** | RViz2 Support Polygon & Stability Margin HUD (`MarkerArray`), Servo thermal telemetry | **`20 Hz`** | `50.0 ms` | Non-blocking visual/diagnostic publishing |

### 5.2 Standard QoS Profiles

| Profile Alias | Reliability | Durability | History / Depth | Applied To |
| :--- | :--- | :--- | :--- | :--- |
| `SENSOR_DATA` | `BEST_EFFORT` | `VOLATILE` | `KEEP_LAST (5)` | `/imu/data_raw`, `/joint_states`, `/quadruped/gz_contacts/*` |
| `CONTROL_CMD` | `RELIABLE` | `VOLATILE` | `KEEP_LAST (1)` | `/cmd_vel`, `/quadruped/foot_targets`, `/quadruped/body_pose_cmd`, `/position_controller/commands` |
| `STATE_PUB` | `RELIABLE` | `VOLATILE` | `KEEP_LAST (10)` | `/imu/data_filtered`, `/quadruped/foot_contacts`, `/quadruped/gait_state`, `/quadruped/balance_status`, `/quadruped/servo_telemetry` |
| `STATIC_DESC` | `RELIABLE` | `TRANSIENT_LOCAL` | `KEEP_LAST (1)` | `/robot_description`, `/tf_static` |

### 5.3 Complete ROS 2 Topic Contract

| Topic Name | Message Type | Publisher | Subscribers | Rate | QoS | Frame ID |
| :--- | :--- | :--- | :--- | :---: | :---: | :--- |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | Teleop / Benchmark | `gait_controller_node` | `10–50 Hz` | `CONTROL_CMD` | `base_link` |
| `/imu/data_raw` | `sensor_msgs/msg/Imu` | `ros_gz_bridge` / IMU HAL | `imu_estimator_node` | `200 Hz` | `SENSOR_DATA` | `imu_link` |
| `/imu/data_filtered` | `sensor_msgs/msg/Imu` | `imu_estimator_node` | `balance_controller_node`, `benchmark_runner` | `100 Hz` | `STATE_PUB` | `base_link` |
| `/quadruped/body_rpy` | `geometry_msgs/msg/Vector3Stamped` | `imu_estimator_node` | `balance_controller_node`, `benchmark_runner` | `100 Hz` | `STATE_PUB` | `base_link` |
| `/joint_states` | `sensor_msgs/msg/JointState` | `joint_state_broadcaster` | `robot_state_publisher`, `ik_solver_node`, `balance_controller_node`, `benchmark_runner` | `200 Hz` | `SENSOR_DATA` | — |
| `/quadruped/gz_contacts/<leg>` | `ros_gz_interfaces/msg/Contacts` | `ros_gz_bridge` | `contact_monitor_node` | `200 Hz` | `SENSOR_DATA` | `<leg>_foot_link` |
| `/quadruped/foot_contacts` | `quadruped_interfaces/msg/FootContacts` | `contact_monitor_node` | `gait_controller_node`, `balance_controller_node`, `benchmark_runner` | `100 Hz` | `STATE_PUB` | `base_link` |
| `/quadruped/gait_state` | `quadruped_interfaces/msg/GaitState` | `gait_controller_node` | `contact_monitor_node`, `balance_controller_node`, `benchmark_runner` | `100 Hz` | `STATE_PUB` | `base_link` |
| `/quadruped/foot_targets` | `quadruped_interfaces/msg/FootTargets` | `gait_controller_node` | `ik_solver_node`, `balance_controller_node` | `100 Hz` | `CONTROL_CMD` | `base_link` |
| `/quadruped/body_pose_cmd` | `quadruped_interfaces/msg/BodyPoseCmd` | `balance_controller_node` | `ik_solver_node` | `100 Hz` | `CONTROL_CMD` | `base_link` |
| `/quadruped/balance_status` | `quadruped_interfaces/msg/BalanceStatus` | `balance_controller_node` | `benchmark_runner`, diagnostics | `100 Hz` | `STATE_PUB` | `base_link` |
| `/quadruped/stability_markers` | `visualization_msgs/msg/MarkerArray` | `balance_controller_node` | RViz2 HUD | `20 Hz` | `STATE_PUB` | `base_link` |
| `/position_controller/commands` | `std_msgs/msg/Float64MultiArray` | `ik_solver_node` | `forward_position_controller` (`ros2_control`) | `100 Hz` | `CONTROL_CMD` | — |
| `/quadruped/servo_telemetry` | `quadruped_interfaces/msg/ServoTelemetry` | `DingoXHardwareInterface` (or sim monitor) | Diagnostics / thermal watchdog | `20 Hz` | `STATE_PUB` | — |
| `/odom/ground_truth` | `nav_msgs/msg/Odometry` | `ros_gz_bridge` (sim only) | `benchmark_runner` | `100 Hz` | `SENSOR_DATA` | `world` |

### 5.4 Complete ROS 2 Service Contract

| Service Name | Service Type | Server Node | Purpose |
| :--- | :--- | :--- | :--- |
| `/quadruped/set_gait` | `quadruped_interfaces/srv/SetGait` | `gait_controller_node` | Switch active gait mode (`STAND=0`, `CRAWL=1`, `TROT=2`, `CROUCH=3`), optional frequency `f_gait` & step height. |
| `/quadruped/set_stabilization` | `quadruped_interfaces/srv/SetStabilization` | `balance_controller_node` | Enable/disable Roll/Pitch PID body-leveling and/or contact reflex independently (required for Phase 11 OFF vs. ON benchmarks). |
| `/quadruped/emergency_stop` | `std_srvs/srv/SetBool` | `gait_controller_node` / HAL | Latches/clears software E-stop (holds safe damped pose or disables servo torque). |
| `/quadruped/reset_pose` | `std_srvs/srv/Trigger` | `gait_controller_node` | Smoothly interpolates all 12 joints to nominal stand `q_nom = [0.0, +0.7503, -1.4470] rad`. |
| `/quadruped/calibrate_imu` | `std_srvs/srv/Trigger` | `imu_estimator_node` | Re-estimates static gyro bias over 1.0 s stationary window and zeros roll/pitch trim. |

### 5.5 Custom Message & Service Schemas (`quadruped_interfaces`)

All 4-element arrays strictly use leg order `[0: fl, 1: fr, 2: rl, 3: rr]`; 12-element arrays use Section 3.1 canonical order.

```text
# FootTargets.msg
std_msgs/Header header
geometry_msgs/Point[4] foot_positions      # Target foot sphere centers in base_link frame (m)
bool[4] in_stance                          # True = stance leg, False = swing leg
float64[4] z_reflex_offset                 # Per-leg terrain-adaptation vertical offset (m)

# FootContacts.msg
std_msgs/Header header
bool[4] in_contact                         # Debounced binary ground contact per leg
float64[4] normal_force_n                  # Estimated vertical GRF (N); 0.0 if binary switch only
bool[4] early_touchdown                    # True if contact detected during late swing phase
bool[4] late_touchdown                     # True if no contact detected past expected touchdown
float64[4] contact_z_estimate              # Estimated ground height in base_link frame (m)

# BodyPoseCmd.msg
std_msgs/Header header
float64 x_offset                           # Body longitudinal CoM shift (m)
float64 y_offset                           # Body lateral CoM shift (m)
float64 z_height                           # Target body height H (m), nominal 0.215
float64 roll                               # Target body roll compensation (rad)
float64 pitch                              # Target body pitch compensation (rad)
float64 yaw                                # Target body yaw trim (rad)
```

> **SE(3) Body-Pose Composition Rule (Zero Double-Counting & Standalone Default):**
> * `FootTargets.foot_positions` are expressed in nominal `base_link` (already incorporating `H_nom = 0.215 m`, i.e., `z_nom = -0.201 m`).
> * When `/quadruped/body_pose_cmd` has no active publisher (standalone testing in Phases 6–8), `ik_solver_node` **MUST** default to neutral `BodyPoseCmd(x=0, y=0, z_height=H_nom=0.215, roll=0, pitch=0, yaw=0)`.
> * When composing `BodyPoseCmd` with `FootTargets`, `ik_solver_node` **MUST** apply the **incremental** height shift $\Delta z = z_{\text{height}} - H_{\text{nom}}$ (so `H_nom` is never subtracted twice):
>   $$\mathbf{p}_{\text{foot,body}}^{\text{corr}} = \mathbf{R}(\text{roll}, \text{pitch}, \text{yaw})^T \Big(\mathbf{p}_{\text{foot,nom}} - [x_{\text{offset}},\ y_{\text{offset}},\ \Delta z]^T\Big)$$

```text

# GaitState.msg
std_msgs/Header header
uint8 MODE_STAND = 0
uint8 MODE_CRAWL = 1
uint8 MODE_TROT = 2
uint8 MODE_CROUCH = 3
uint8 MODE_ESTOP = 4
uint8 mode
float64 cycle_phase                        # Normalized gait phase [0.0, 1.0)
float64[4] leg_phase                       # Per-leg phase [0.0, 1.0)
bool[4] expected_stance                    # Nominal scheduler stance flag per leg
float64 gait_frequency_hz
float64 duty_factor

# BalanceStatus.msg
std_msgs/Header header
bool stabilization_enabled
bool contact_reflex_enabled
float64 roll_rad
float64 pitch_rad
float64 roll_cmd_rad
float64 pitch_cmd_rad
float64 stability_margin_m                 # Signed distance from CoM projection to support polygon edge (m)
uint8 stance_leg_count

# ServoTelemetry.msg
std_msgs/Header header
string[12] joint_names
float64[12] position_rad
float64[12] velocity_rads
float64[12] torque_nm
float64[12] current_a
float64[12] voltage_v
float64[12] temperature_c
bool[12] thermal_warning                   # True if RMS torque > 1.57 N*m or temp > 65 C

# SetGait.srv
uint8 mode
float64 frequency_hz                       # 0.0 keeps default
float64 step_height_m                      # 0.0 keeps default
---
bool success
string message

# SetStabilization.srv
bool enable_body_leveling
bool enable_contact_reflex
---
bool success
string message
```

### 5.6 Shared ROS 2 Parameter Namespace (`/quadruped/...`)

Centralized in `quadruped_bringup/config/dingo_x_params.yaml` so zero magic constants are duplicated across nodes:

* `robot.l_body_x: 0.2233`, `robot.w_body_y: 0.1220`, `robot.l1: 0.0520`, `robot.l2: 0.1300`, `robot.l3: 0.1381`, `robot.r_foot: 0.0140`
* `robot.h_nom: 0.2150`, `robot.h_crouch: 0.1450`, `robot.q_nom: [0.0, 0.7503, -1.4470]`
* `robot.joint_limits.{haa: [-0.61, 0.61], hfe: [-0.70, 1.57], kfe: [-2.53, -0.52]}`
* `gait.trot.{frequency_hz: 1.6, duty_factor: 0.50, max_stride_m: 0.11, step_height_m: 0.038}`
* `gait.crawl.{frequency_hz: 0.65, duty_factor: 0.75, max_stride_m: 0.08, step_height_m: 0.035}`
* `imu_filter.{alpha: 0.996, accel_gate_min_g: 0.92, accel_gate_max_g: 1.08, max_accel_fusion_gyro_rads: 0.80, bias_learning_rate: 0.002}`
* `balance_pid.{roll_kp, roll_ki, roll_kd, pitch_kp, pitch_ki, pitch_kd, deriv_lpf_hz: 15.0, max_corr_rad: 0.26, anti_windup_limit: 0.15}`
* `contact_monitor.{force_threshold_n: 1.5, debounce_cycles: 2, early_phase_min: 0.55, max_stepdown_m: 0.045, stepdown_rate_mps: 0.18}`

---

## 6. Canonical TF2 Transform Tree

```text
world (Gazebo ground truth / static map, sim & benchmarks only)
 └── odom (imu_estimator_node / Gazebo odometry bridge)
      └── base_link (REP-103: +X fwd, +Y left, +Z up; origin at HAA centroid)
           ├── imu_link          [fixed: xyz=(0.0, 0.0, +0.024), rpy=(0,0,0)]
           ├── fl_hip_link       [fl_haa_joint (+X): xyz=(+0.11165, +0.0610, 0.0)]
           │    └── fl_thigh_link [fl_hfe_joint (+Y): xyz=(0.0, +0.0520, 0.0)]
           │         └── fl_shin_link [fl_kfe_joint (+Y): xyz=(0.0, 0.0, -0.1300)]
           │              └── fl_foot_link [fixed: xyz=(0.0, 0.0, -0.1381)]
           ├── fr_hip_link       [fr_haa_joint (+X): xyz=(+0.11165, -0.0610, 0.0)]
           │    └── fr_thigh_link [fr_hfe_joint (+Y): xyz=(0.0, -0.0520, 0.0)]
           │         └── fr_shin_link [fr_kfe_joint (+Y): xyz=(0.0, 0.0, -0.1300)]
           │              └── fr_foot_link [fixed: xyz=(0.0, 0.0, -0.1381)]
           ├── rl_hip_link       [rl_haa_joint (+X): xyz=(-0.11165, +0.0610, 0.0)]
           │    └── rl_thigh_link [rl_hfe_joint (+Y): xyz=(0.0, +0.0520, 0.0)]
           │         └── rl_shin_link [rl_kfe_joint (+Y): xyz=(0.0, 0.0, -0.1300)]
           │              └── rl_foot_link [fixed: xyz=(0.0, 0.0, -0.1381)]
           └── rr_hip_link       [rr_haa_joint (+X): xyz=(-0.11165, -0.0610, 0.0)]
                └── rr_thigh_link [rr_hfe_joint (+Y): xyz=(0.0, -0.0520, 0.0)]
                     └── rr_shin_link [rr_kfe_joint (+Y): xyz=(0.0, 0.0, -0.1300)]
                          └── rr_foot_link [fixed: xyz=(0.0, 0.0, -0.1381)]
```

* `robot_state_publisher` publishes all static transforms (`/tf_static`) and the 12 revolute joint transforms (`/tf` at `200 Hz` from `/joint_states`).
* `imu_estimator_node` (or Gazebo bridge in simulation) publishes `odom → base_link`.

---

## 7. System Control Architecture Diagram

```mermaid
flowchart LR
    CMD["Operator Teleop or Benchmark Runner (/cmd_vel, Services)"]
    GAIT["quadruped_gait_controller: gait_controller_node (100 Hz)"]
    CONT["quadruped_contact_monitor: contact_monitor_node (100 Hz)"]
    EST["quadruped_state_estimation: imu_estimator_node (200 Hz in, 100 Hz out)"]
    BAL["quadruped_balance_controller: balance_controller_node (100 Hz)"]
    IK["quadruped_kinematics: ik_solver_node (100 Hz)"]
    CTRL["ros2_control: forward_position_controller and joint_state_broadcaster (200 Hz)"]
    SIM["Gazebo Fortress Physics (500 Hz) + gz_ros2_control + ros_gz_bridge"]
    HAL["quadruped_hardware_interface: Dual 1 Mbps UART STS3250 + 4-Bar Mapping (200 Hz)"]
    HUD["RViz2 Support Polygon and Stability Margin HUD (20 Hz)"]

    CMD -->|"/cmd_vel and /quadruped/set_gait"| GAIT
    CMD -->|"/quadruped/set_stabilization"| BAL
    GAIT -->|"/quadruped/foot_targets (100 Hz)"| IK
    GAIT -->|"/quadruped/gait_state (100 Hz)"| CONT
    GAIT -->|"/quadruped/gait_state (100 Hz)"| BAL
    CONT -->|"/quadruped/foot_contacts (100 Hz)"| GAIT
    CONT -->|"/quadruped/foot_contacts (100 Hz)"| BAL
    EST -->|"/imu/data_filtered and /quadruped/body_rpy (100 Hz)"| BAL
    BAL -->|"/quadruped/body_pose_cmd (100 Hz)"| IK
    BAL -->|"/quadruped/stability_markers (20 Hz)"| HUD
    IK -->|"/position_controller/commands (100 Hz, 12-DOF canonical)"| CTRL
    CTRL -->|"Sim Mode (200 Hz)"| SIM
    CTRL -->|"Hardware Mode (200 Hz)"| HAL
    SIM -->|"/imu/data_raw (200 Hz)"| EST
    SIM -->|"/quadruped/gz_contacts/* (200 Hz)"| CONT
    SIM -->|"/joint_states (200 Hz)"| IK
    HAL -->|"/imu/data_raw and /quadruped/servo_telemetry"| EST
    HAL -->|"/joint_states (200 Hz)"| IK
```

---

## 8. Contract Verification Checklist (Gate Before Merging Any Phase 4–11 PR)

- [ ] All 18 link names and 12 revolute joint names match Section 1–3 character-for-character.
- [ ] All joint axes are `HAA: +X`, `HFE: +Y`, `KFE: +Y` with zero-pose legs along `-Z` and nominal trailing-knee pose `q_nom = [0.0, +0.7503, -1.4470] rad` (`x_knee = -88.6 mm < 0`).
- [ ] All 12-element arrays follow `[fl_haa..fl_kfe, fr_haa..fr_kfe, rl_haa..rl_kfe, rr_haa..rr_kfe]` and all 4-element arrays follow `[fl, fr, rl, rr]`.
- [ ] Link masses, CoMs (`<leg>_hip_link` CoM = `(0, y_sign * 0.0260, 0) m`), and inertia tensors match Section 3.2 and pass positive-definite + triangle-inequality checks.
- [ ] `<preserveFixedJoint>true</preserveFixedJoint>` is set on `imu_joint` and all four `<leg>_foot_joint` definitions, with explicit `<collision name="${prefix}_foot_collision">` sphere primitives (`r = 0.014 m`).
- [ ] `ik_solver_node` uses incremental $\Delta z = z_{\text{height}} - H_{\text{nom}}$ and neutral `BodyPoseCmd` default when `/quadruped/body_pose_cmd` is unsubscribed; HAL/kinematics applies `rotation_sign = -1.0`, `i_gear = 32/28`.
- [ ] Loop rates match `500 Hz` physics / `200 Hz` IMU & `ros2_control` / `100 Hz` high-level control stack with the specified QoS profiles.
