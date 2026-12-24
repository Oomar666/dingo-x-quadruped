# Phase 8: Acceleration-Gated IMU Attitude Estimation & Online Gyro-Bias Tracking Report

> **Scope:** First-principles mathematical derivation, REP-103 sign verification, acceleration-rejection gating, online gyroscope bias estimation, engineering limitations, and verification summary for `quadruped_state_estimation` (`imu_estimator_node`) on **Dingo-X** (12-DOF Adaptive Quadruped, ROS 2 Humble + Gazebo Fortress 6.18).  
> **Single Source of Truth:** Locked verbatim to [`ARCHITECTURE_CONTRACT.md`](ARCHITECTURE_CONTRACT.md) and [`src/quadruped_bringup/config/dingo_x_params.yaml`](../src/quadruped_bringup/config/dingo_x_params.yaml).  
> **Coordinate Convention:** ROS **REP-103** (`+X` Forward, `+Y` Left, `+Z` Up; right-hand rule rotations: `+Roll` about `+X` dips right side, `+Pitch` about `+Y` pitches nose down, `+Yaw` about `+Z` rotates CCW from above).

---

## 1. Sensor Frame Geometry & REP-103 Attitude Kinematics

### 1.1 IMU Mounting & Frame Alignment

Per Section 1.2 and Section 2.1 of `ARCHITECTURE_CONTRACT.md`, `imu_link` is rigidly attached to `base_link` via `imu_joint` (`<preserveFixedJoint>true</preserveFixedJoint>`) at:
$$\mathbf{p}_{\text{imu}}^{\text{base}} = [0.0,\ 0.0,\ +0.024]^T\ \text{m}, \qquad \mathbf{R}_{\text{imu}}^{\text{base}} = \mathbf{I}_3 \quad (\text{rpy} = [0, 0, 0])$$
Because the sensor axes are strictly co-aligned with `base_link`, raw angular velocity $\boldsymbol{\omega}_{\text{raw}} = [p, q, r]^T$ (`rad/s`) and specific force $\mathbf{a}_b = [a_x, a_y, a_z]^T$ (`m/s²`) measured in `imu_link` share identical orientation axes with `base_link`.

### 1.2 Intrinsic Z-Y-X Rotation & REP-103 Accelerometer Tilt Signs

Using the ROS REP-103 intrinsic Z-Y-X (equivalently extrinsic X-Y-Z) Euler angle sequence $(\phi, \theta, \psi) = (\text{roll}, \text{pitch}, \text{yaw})$, the rotation matrix transforming vectors from `base_link` to `world` is:
$$\mathbf{R}_b^w(\phi, \theta, \psi) = \mathbf{R}_z(\psi)\,\mathbf{R}_y(\theta)\,\mathbf{R}_x(\phi)$$

A MEMS accelerometer measures **specific force** $\mathbf{a}_b = \mathbf{R}_w^b\,(\mathbf{a}_{\text{lin}}^w - \mathbf{g}^w)$, where $\mathbf{g}^w = [0, 0, -g]^T$ ($g = 9.80665\ \text{m/s}^2$). Under quasi-static conditions ($\mathbf{a}_{\text{lin}}^w \approx \mathbf{0}$), the accelerometer measures the upward reaction vector $[0, 0, +g]^T$ expressed in `base_link`:
$$\mathbf{a}_b^{\text{static}} = \mathbf{R}_w^b \begin{bmatrix} 0 \\ 0 \\ +g \end{bmatrix} = \mathbf{R}_x(-\phi)\,\mathbf{R}_y(-\theta) \begin{bmatrix} 0 \\ 0 \\ g \end{bmatrix} = g \begin{bmatrix} -\sin\theta \\ \cos\theta \sin\phi \\ \cos\theta \cos\phi \end{bmatrix}$$

Inverting this relation yields the exact REP-103 static accelerometer tilt estimates:
$$\phi_{\text{acc}} = \operatorname{atan2}(a_y,\ a_z), \qquad \theta_{\text{acc}} = \operatorname{atan2}\!\left(-a_x,\ \sqrt{a_y^2 + a_z^2}\right)$$

| Physical Torso Pose (REP-103) | Expected Static $\mathbf{a}_b / g$ | $\phi_{\text{acc}}$ | $\theta_{\text{acc}}$ | Sign Check |
| :--- | :---: | :---: | :---: | :---: |
| Level stand ($\phi = 0^\circ, \theta = 0^\circ$) | $[0,\ 0,\ +1]^T$ | $0^\circ$ | $0^\circ$ | `+Z` up |
| Positive Roll ($\phi = +12^\circ$, right dips, `+Y` tilts up) | $[0,\ +\sin 12^\circ,\ +\cos 12^\circ]^T$ | $+12.0^\circ$ | $0.0^\circ$ | $a_y > 0 \implies \phi_{\text{acc}} > 0$ |
| Positive Pitch ($\theta = +15^\circ$, nose dips, `+X` tilts down) | $[-\sin 15^\circ,\ 0,\ +\cos 15^\circ]^T$ | $0.0^\circ$ | $+15.0^\circ$ | $a_x < 0 \implies \theta_{\text{acc}} > 0$ |

> **Critical Sign Pitfall Avoided:** Using $\theta_{\text{acc}} = \operatorname{atan2}(+a_x, \sqrt{a_y^2 + a_z^2})$ reverses pitch sign under REP-103 and destabilizes closed-loop Phase 9 body-leveling PID.

### 1.3 Coupled Euler-Rate Kinematic Integration

Body-frame angular rates $\boldsymbol{\omega} = [p, q, r]^T = \boldsymbol{\omega}_{\text{raw}} - \hat{\mathbf{b}}_g$ are **not** equal to Euler angle derivatives $[\dot{\phi}, \dot{\theta}, \dot{\psi}]^T$ whenever the torso is simultaneously rolled and pitched. The exact intrinsic Z-Y-X kinematic transformation is:
$$\begin{bmatrix} \dot{\phi} \\ \dot{\theta} \\ \dot{\psi} \end{bmatrix} = \begin{bmatrix} 1 & \sin\phi \tan\theta & \cos\phi \tan\theta \\ 0 & \cos\phi & -\sin\phi \\ 0 & \sin\phi \sec\theta & \cos\phi \sec\theta \end{bmatrix} \begin{bmatrix} p \\ q \\ r \end{bmatrix}$$

* **Why naive integration ($\dot{\phi} \approx p, \dot{\theta} \approx q$) fails:** During a coupled maneuver (e.g., pitching while rolled at $\phi = 15^\circ$ or yawing while pitched at $\theta = 15^\circ$), cross-coupling terms $\sin\phi\tan\theta \cdot q$, $\cos\phi\tan\theta \cdot r$, and $-\sin\phi \cdot r$ generate systematic drift of several degrees per second that the low-bandwidth accelerometer branch cannot immediately remove.
* **Singularity protection:** $\cos\theta$ is clamped away from zero near gimbal lock ($|\theta| \to \pm 90^\circ$), which lies far outside Dingo-X's nominal operating envelope ($|\theta| < 35^\circ$).

---

## 2. Acceleration-Gated Complementary Filter & Online Gyro-Bias Tracking

### 2.1 Locked Filter Parameters (`dingo_x_params.yaml`)

| Parameter | Contract Value | Physical Role |
| :--- | :---: | :--- |
| Input / Output Rate | `200 Hz` / `100 Hz` | `dt_in = 0.005 s` prediction/update; `100 Hz` state & TF publication |
| `imu_filter.alpha` ($\alpha$) | `0.996` | Complementary blend weight ($\tau = \frac{\alpha}{1-\alpha}\Delta t \approx 1.25\ \text{s}$, $f_c = \frac{1}{2\pi\tau} \approx 0.127\ \text{Hz}$ @ `200 Hz`) |
| `imu_filter.accel_gate_min_g` | `0.92` | Lower specific-force norm acceptance bound (`0.92 g`) |
| `imu_filter.accel_gate_max_g` | `1.08` | Upper specific-force norm acceptance bound (`1.08 g`) |
| `imu_filter.max_accel_fusion_gyro_rads` | `0.80` | Dual angular-rate gate ($\|\boldsymbol{\omega}\|_2 \le 0.80\ \text{rad/s}$) rejecting lever-arm accel during fast oscillations |
| `imu_filter.bias_learning_rate` ($\eta_b$) | `0.002` | Online stationary gyro-bias exponential adaptation gain (`bias_alpha = 0.002`) |
| `calibration_duration_s` | `1.0 s` | Static calibration buffer window for `/quadruped/calibrate_imu` |

### 2.2 Complementary Fusion & Gravity-Compensated Output

At each `200 Hz` IMU sample ($\Delta t = t_k - t_{k-1}$, guarded against non-finite or non-positive $\Delta t$):
1. **Input Sanitization:** Reject any sample containing `NaN` or `Inf` in $\mathbf{a}_b$, $\boldsymbol{\omega}_{\text{raw}}$, or $\Delta t$ without corrupting internal filter state.
2. **Bias-Corrected Gyro Prediction:**
   $$\boldsymbol{\omega}_k = \boldsymbol{\omega}_{\text{raw},k} - \hat{\mathbf{b}}_{g,k-1}, \qquad \begin{bmatrix} \hat{\phi}_k^- \\ \hat{\theta}_k^- \\ \hat{\psi}_k \end{bmatrix} = \begin{bmatrix} \hat{\phi}_{k-1} \\ \hat{\theta}_{k-1} \\ \hat{\psi}_{k-1} \end{bmatrix} + \mathbf{E}(\hat{\phi}_{k-1}, \hat{\theta}_{k-1})\,\boldsymbol{\omega}_k\,\Delta t$$
   with $\hat{\psi}_k$ wrapped cleanly to $(-\pi, \pi]$.
3. **Dual Acceleration- & Gyro-Rate-Rejection Gating:** Compute the normalized specific-force magnitude and body angular-rate norm:
   $$\rho_k = \frac{\|\mathbf{a}_{b,k}\|_2}{g}, \qquad \text{accel\_gated}_k = \neg\Big(\big(0.92 \le \rho_k \le 1.08\big) \land \big(\|\boldsymbol{\omega}_k\|_2 \le 0.80\ \text{rad/s}\big)\Big)$$
   * **Ungated ($\text{accel\_gated}_k = \text{False}$):** Fuse the high-pass gyro prediction with the low-pass accelerometer tilt estimate ($\alpha = 0.996$, $\tau = 1.25\ \text{s}$, $f_c = 0.127\ \text{Hz}$):
     $$\hat{\phi}_k = \alpha\,\hat{\phi}_k^- + (1 - \alpha)\,\phi_{\text{acc},k}, \qquad \hat{\theta}_k = \alpha\,\hat{\theta}_k^- + (1 - \alpha)\,\theta_{\text{acc},k}$$
   * **Gated ($\text{accel\_gated}_k = \text{True}$):** Foot touchdown impacts, trot vertical accelerations, fast torso oscillations, or external push impulses can easily exceed $1.5\text{–}3.0\,g$ or induce lever-arm accelerations. Suspending accelerometer fusion ($\hat{\phi}_k = \hat{\phi}_k^-$, $\hat{\theta}_k = \hat{\theta}_k^-$) prevents impulsive linear accelerations from masquerading as false gravity tilt.
4. **Gravity-Compensated Linear Acceleration:** Published in `/imu/data_filtered`:
   $$\mathbf{a}_{\text{lin},k} = \mathbf{a}_{b,k} - \mathbf{R}_w^b(\hat{\phi}_k, \hat{\theta}_k) \begin{bmatrix} 0 \\ 0 \\ g \end{bmatrix}$$

### 2.3 Online Gyro-Bias Tracking & Static Calibration

MEMS gyroscopes exhibit turn-on bias and slow thermal drift $\mathbf{b}_g = [b_x, b_y, b_z]^T$. Two complementary mechanisms suppress bias drift:
1. **Batch Static Calibration (`calibrate_from_buffer` / `/quadruped/calibrate_imu`):** Over a stationary `1.0 s` buffer ($\approx 200$ samples at `200 Hz`), computes the sample mean gyro bias $\hat{\mathbf{b}}_g = \frac{1}{N}\sum \boldsymbol{\omega}_{\text{raw},i}$ and initializes roll/pitch trim directly from the mean static gravity vector.
2. **Continuous Online Bias Tracking:** When the robot is quasi-stationary (accelerometer ungated, $\rho_k \in [0.92, 1.08]$, and angular rate norm below the stationary threshold), the filter updates the bias estimate via exponential moving average with gain $\eta_b = 0.002$ (`bias_alpha = 0.002`):
   $$\hat{\mathbf{b}}_{g,k} = (1 - \eta_b)\,\hat{\mathbf{b}}_{g,k-1} + \eta_b\,\boldsymbol{\omega}_{\text{raw},k}$$
   At `200 Hz`, $\eta_b = 0.002$ yields a bias tracking time constant of $\tau_b \approx \frac{\Delta t}{\eta_b} = 2.5\ \text{s}$, recovering $> 85\%$ of a constant step bias within $\sim 5\ \text{s}$ of stationary operation while keeping attitude error $< 0.3^\circ$ and ignoring transient motions.

---

## 3. ROS 2 Node Architecture & Interface Compliance

`quadruped_state_estimation/imu_estimator_node` implements the exact Phase 8 contract in `ARCHITECTURE_CONTRACT.md` Section 5:

| Interface | Name | Type | Rate / QoS | Notes |
| :--- | :--- | :--- | :---: | :--- |
| **Sub** | `/imu/data_raw` | `sensor_msgs/msg/Imu` | `200 Hz` / `SENSOR_DATA` | Raw IMU in `imu_link` |
| **Pub** | `/imu/data_filtered` | `sensor_msgs/msg/Imu` | `100 Hz` / `STATE_PUB` | Filtered orientation quaternion, bias-corrected $\boldsymbol{\omega}$, gravity-compensated $\mathbf{a}_{\text{lin}}$ in `base_link` |
| **Pub** | `/quadruped/body_rpy` | `geometry_msgs/msg/Vector3Stamped` | `100 Hz` / `STATE_PUB` | `(roll, pitch, yaw)` in rad (`base_link`) |
| **TF2** | `odom → base_link` | `tf2_msgs/msg/TFMessage` | `100 Hz` | Attitude-aligned transform (when `broadcast_odom_tf: true`) |
| **Srv** | `/quadruped/calibrate_imu` | `std_srvs/srv/Trigger` | On-demand | Re-estimates static gyro bias over `1.0 s` window |

---

## 4. Engineering Limitations & Architectural Boundaries

A production state estimator must explicitly document what an IMU-only complementary filter **cannot** observe:

1. **Unobservable Yaw Drift (No Magnetometer / Visual Odometry):**
   Gravity $\mathbf{g}^w = [0, 0, -g]^T$ is invariant under any rotation about the world $+Z$ axis ($\mathbf{R}_z(\psi)\mathbf{g}^w = \mathbf{g}^w$). Consequently, the accelerometer provides **zero yaw observability**. Yaw $\hat{\psi}$ relies exclusively on integrating the bias-corrected yaw gyro rate and will inevitably accumulate angular random walk and residual $b_z$ drift over extended runs. A magnetometer is intentionally omitted from the primary attitude loop because 12× high-current Feetech `STS3250` servos and 4S LiPo power rails create severe, pose-dependent magnetic interference inside the compact Dingo-X chassis; long-horizon heading stabilization requires exteroceptive fusion (visual/LiDAR odometry or AprilTag localization).
2. **Sustained Centripetal & Linear Acceleration Bias:**
   Magnitude gating (`0.92 ≤ ||a||/g ≤ 1.08`) cleanly rejects high-amplitude transient spikes (foot impacts, bumps, push impulses), but cannot distinguish gravity from a **sustained, moderate horizontal acceleration**. For example, during a prolonged constant-radius turn at $v = 0.35\ \text{m/s}$ and $\omega_z = 0.80\ \text{rad/s}$, the centripetal acceleration $a_c = v\,\omega_z = 0.28\ \text{m/s}^2$ yields $\|\mathbf{a}_b\|/g = \sqrt{1 + (a_c/g)^2} = 1.0004 \in [0.92, 1.08]$—passing the magnitude gate while tilting the apparent gravity vector by $\arctan(a_c/g) \approx 1.64^\circ$ (and up to $\sim 8.7^\circ$ at $a_c = 1.5\ \text{m/s}^2$). Eliminating this bias during sustained high-speed turns requires subtracting kinematic body acceleration $\boldsymbol{\omega} \times \mathbf{v}_{\text{body}}$ using leg odometry.
3. **Zero Terrain Height, Elevation, or Geometry Observability:**
   An IMU measures only local inertial acceleration and angular velocity at `imu_link`; it has **zero observability** of absolute torso height $z$, ground clearance, upcoming step/cobble height, or local slope geometry ahead of the feet. On slopes or uneven cobbles, an IMU-only attitude estimate tells the Phase 9 balance controller how tilted the torso is *relative to gravity*, not where the ground surface lies under each foot. Full terrain-adaptive locomotion therefore requires fusing IMU attitude with Phase 6 forward kinematics (`quadruped_kinematics`), Phase 9 foot-contact reflexes (`quadruped_contact_monitor`), and—for proactive foothold selection—exteroceptive terrain mapping.

---

## 5. Verification Summary

### 5.1 Unit Verification (`python3 -m pytest src/quadruped_state_estimation/test/test_imu_filter.py`)

| Test Case | Target Contract / Assertion | Status |
| :--- | :--- | :---: |
| Static REP-103 `+roll` (`+12°`) & `+pitch` (`+15°`) | Exact sign & magnitude recovery from static gravity vectors (`< 1e-6°`) | **PASS** |
| Coupled roll + pitch Euler-rate kinematics (`2.0 s`) | Exact coupled integration beats naive integration (`error < 0.2°`) | **PASS** |
| 3g linear-acceleration spike rejection | `accel_gated == True`, tilt error `< 0.5°` throughout 3g spike | **PASS** |
| Online gyro-bias convergence (`[+0.02, -0.015, +0.01] rad/s`) | Bias recovered within `15%`, roll/pitch error `< 0.3°` | **PASS** |
| `calibrate_from_buffer`, NaN/Inf rejection, quat round-trip | Clean buffer calibration, NaN/Inf rejected, RPY↔Quat `< 1e-12` | **PASS** |

### 5.2 Live Gazebo Fortress Verification (`docs/validation/validate_phase8_imu.py`)

Validation launches `ros2 launch quadruped_bringup sim.launch.py world:=flat headless:=true` and compares `/quadruped/body_rpy` and `/imu/data_filtered` against `/odom/ground_truth` across three deterministic stages:

| Stage | Test Profile | Contract Threshold | Measured RMSE (Roll / Pitch) | Accel-Gating (%) | Status |
| :--- | :--- | :---: | :---: | :---: | :---: |
| **1. Static Level Stand** | `2.0 s` sim, `MODE_STAND`, level `H_nom = 0.215 m` | `RMSE < 0.5°` (R & P) | **`0.012° / 0.063°`** | `0.25%` | **PASS** |
| **2. SE(3) Body Tilt** | `+8°` pitch (`2.0 s`), then `-8°` roll (`2.0 s`) via `/quadruped/body_pose_cmd` | `RMSE < 1.0°` (R & P) | **`0.064° / 0.214°`** | `2.50%` | **PASS** |
| **3. Dynamic Trot Forward** | `MODE_TROT`, `vx = +0.16 m/s` (`4.0 s` sim, peak `3.97 g`) | `RMSE < 2.0°` (R & P) | **`0.647° / 0.331°`** | `34.0%` | **PASS** |

> **Data-Driven Filter Tuning Note:** Initial live testing at `alpha = 0.98` (`τ = 0.245 s` at `200 Hz`, `f_c = 0.65 Hz`) with `[0.85, 1.15] g` accel gating yielded `2.86° / 3.42°` RMSE during `1.6 Hz` trotting due to walking-acceleration bleed-through. Tuning to `alpha = 0.996` (`τ = 1.25 s`, `f_c = 0.127 Hz`) plus dual linear-accel (`[0.92, 1.08] g`) and angular-rate (`≤ 0.80 rad/s`) gating cut Pitch RMSE **10.3×** (`3.42° → 0.331°`) and Roll RMSE **4.4×** (`2.86° → 0.647°`).

![Phase 8 Live Gazebo Fortress IMU Attitude Estimation Validation](validation/phase8_imu_validation.png)

*Artifacts generated by the live validation harness:*
- Quantitative JSON report: [`docs/validation/phase8_imu_report.json`](validation/phase8_imu_report.json)
- 3-panel validation plot: [`docs/validation/phase8_imu_validation.png`](validation/phase8_imu_validation.png)
