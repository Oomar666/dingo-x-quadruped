# Phase 2 — Mechanical Architecture & First-Principles Actuator Specification (`Dingo-X`)

> **Foundation:** Adapted from the MIT-licensed [Dingo Quadruped](https://github.com/Yerbert/DingoQuadruped) ([`DingoCAD`](https://github.com/Yerbert/DingoCAD)) by Nathan Ferguson & Alexander Calvert.  
> **Verification Script:** All numerical results, Parallel-Axis Theorem inertia tensors, serial & parallel 4-bar Jacobian torques, and plots below are generated deterministically by [`docs/calculations/actuator_sizing.py`](calculations/actuator_sizing.py).

---

## 1. Mechanical Architecture & Locked Coordinate Convention (REP-103)

To guarantee zero sign-inversion errors across Phases 3–12, all CAD exports, Xacro links, Gazebo joints, analytical IK, and controllers obey a single **REP-103 right-handed frame**:
* **Body Frame (`base_link`):** `+X` forward, `+Y` left, `+Z` up; origin at the geometric center of the four hip HAA pivots.
* **Leg Configuration Lock — All-Trailing-Knee (`<<`, matching stock `DingoCAD`):** At nominal standing pose (`H_nom = 215 mm`), every knee joint sits **behind** its hip (`x_knee = -88.6 mm < 0`).
* **Zero Pose (`q = [0, 0, 0]`):** All four legs hang straight down along `-Z`. Under right-hand rotation about `+Y`, rotating `[0, 0, -L]^T` yields `[-L·sin(q), 0, -L·cos(q)]^T`. Therefore:
  * **HFE (`q₂ > 0`)** swings the thigh backward (`-X`), placing the knee behind the hip (`q₂,nom = +42.99°`).
  * **KFE (`q₃ < 0`)** bends the shin forward (`+X`) back underneath the hip (`q₃,nom = -82.91°`).

### Joint Configuration & Locked Range of Motion (ROM)

| Joint | Name | Plane | Axis (`base_link`) | Mechanical Drive | Locked ROM (rad / deg) | Nominal Stand |
| :---: | :--- | :--- | :---: | :--- | :---: | :---: |
| **1** | **HAA** (Hip Abduction/Adduction) | Coronal (`Y–Z`) | `+X` (roll) | Direct servo shaft + `6705-2RS` (`25×32×4 mm`) bearing | `[-0.61, +0.61] rad` (`±35°`) | `0.00°` |
| **2** | **HFE** (Hip Flexion/Extension) | Sagittal (`X–Z`) | `+Y` (pitch) | Direct servo horn + `684ZZ` & `F4-10M` thrust bearings | `[-0.70, +1.57] rad` (`-40°` to `+90°`) | `+42.99°` |
| **3** | **KFE** (Knee Flexion/Extension) | Sagittal (`X–Z`) | `+Y` (pitch) | **Hip-mounted servo + M3 ball-joint 4-bar pushrod linkage** | `[-2.53, -0.52] rad` (`-145°` to `-30°`) | `-82.91°` |

### Verified Core Dimensions (`Dingo-X` vs. Stock Dingo)

| Parameter | Symbol | Stock Dingo (Verified URDF) | **Adapted `Dingo-X`** | Engineering Justification |
| :--- | :---: | :---: | :---: | :--- |
| Longitudinal Hip Spacing | `L_body_x` | `223.3 mm` (`±111.65 mm`) | **`223.3 mm`** | Preserves direct CAD compatibility |
| Lateral HAA Spacing | `W_body_y` | `122.0 mm` (`±61.0 mm`) | **`122.0 mm`** | Preserves direct CAD compatibility |
| Hip Lateral Offset (HAA → Sagittal) | `L1` | `49.6–51.6 mm` | **`52.0 mm`** | `+2.4 mm` clearance for wider STS3250 aluminum housing (`24.72 mm`) |
| Thigh Length (HFE → KFE) | `L2` | `130.0 mm` | **`130.0 mm`** | Verified Dingo geometry |
| Shin Length (KFE → Foot Center) | `L3` | `138.1 mm` | **`138.1 mm`** | Verified Dingo geometry |
| Foot Geometry | `r_foot` | Rigid TPU cap | **`14.0 mm` hemisphere** | Compliant rubber/TPU shell + internal micro-switch/FSR contact recess |
| Nominal Standing Height | `H_nom` | `~180–200 mm` | **`215.0 mm`** | Posture optimization: cuts KFE RMS torque ~25% while keeping `-70 / +39 mm` vertical adaptation stroke |
| Base CoM Longitudinal Offset | `x_CoM` | `≈ -40 mm` (rearward bias) | **`+0.4 mm` (nom) / `+1.1 mm` (gross)** | Centered 4S 2200 mAh LiPo tray at `X = 0` eliminates rear-leg torque bias on ramps |
| Nominal / Design Gross Mass | `m` | `2.90 kg` (URDF approx.) | **`2.93 kg` / `3.20 kg` gross** | Sized conservatively with `+0.25 kg` top RGB-D/LiDAR payload margin |

---

## 2. Physically Grounded Mass Budget & Rigid-Body Inertia Audit

Auditing `Yerbert/DingoQuadruped`'s `dingo.urdf` exposed an empty-shell `base_link` inertia (`m = 0.818 kg`, `Iyy = 0.000297 kg·m²`—~30× lower than a populated chassis). Modeling the **4 corner HAA actuators + `6705-2RS` bearings as discrete corner masses at `(±111.65, ±45.0, -8.0) mm`** via the Parallel-Axis Theorem yields accurate pitch/yaw inertias critical for Phase 9 PID tuning:

| Link / Subsystem | Mass (kg) | CoM `(x, y, z)` (m) | Principal Inertias `(Ixx, Iyy, Izz)` (kg·m²) | Composition |
| :--- | :---: | :---: | :---: | :--- |
| **`base_link` (Nominal)** | **`1.390`** | `(0.0004, 0.0, -0.0018)` | **`(0.002080, 0.008833, 0.010039)`** | Shell/plates (`0.510`) + **4× discrete corner HAA STS3250 & bearings** (`4 × 0.090`) + centered 4S 2200 mAh LiPo (`0.230`) + RPi4/dual bucks/hub (`0.245`) + IMU/E-stop (`0.045`) |
| **`base_link` (Gross +Payload)** | **`1.640`** | `(0.0011, 0.0, +0.0064)` | **`(0.002801, 0.009653, 0.010287)`** | Adds `+0.250 kg` top sensor payload centered at `(+5, 0, +52) mm` |
| **`hip_link` (×4)** | **`0.220`** | Centered on hip hub | `(0.000101, 0.000136, 0.000145)` | Houses **both** HFE & KFE STS3250 servos (`0.149 kg`) + ABS hub & bearings (`0.071 kg`) |
| **`thigh_link` (×4)** | **`0.075`** | Mid-thigh (`-L2/2`) | `(0.000109, 0.000111, 0.000009)` | ABS upper leg + M3 pushrod linkage hardware |
| **`shin_link` (×4)** | **`0.065`** | Mid-shin (`-L3/2`) | `(0.000105, 0.000106, 0.000005)` | ABS/PETG lower leg + contact-sensor wire channel |
| **`foot_link` (×4)** | **`0.025`** | Foot sphere center | `(1.96e-6, 1.96e-6, 1.96e-6)` | Solid sphere (`r = 14 mm`) + micro-switch/FSR |
| **Total Robot (Nominal / Gross)** | **`2.930` / `3.180`** | **Centered (`|x| < 1.5 mm`)** | **All pass symmetry, PD & triangle checks** | Actuators sized conservatively at **`m_design = 3.20 kg`** |

---

## 3. First-Principles Serial Joint vs. Parallel 4-Bar Servo Shaft Torques

Using the exact 3-DOF leg Jacobian $\mathbf{J}(\mathbf{q}) = \partial\mathbf{p}_{\text{foot}}/\partial\mathbf{q}$ (verified against central finite differences to `1.89e-10`), serial joint equilibrium requires:

$$\boldsymbol{\tau}_{\text{joint}} = -\mathbf{J}(\mathbf{q})^T \mathbf{F}_{\text{GRF}}$$

**Critical Mechatronics Insight (Parallel 4-Bar Reaction Torque):** Because both the HFE and KFE servos are grounded to `hip_link` (with the KFE servo driving shin angle $\theta_{\text{srv,3}} \approx q_2 + q_3$ via a 1:1 parallelogram pushrod, $\mathbf{J}_{\text{act}} = \begin{bmatrix}1&0&0\\0&1&0\\0&1&1\end{bmatrix}$), virtual work gives the **actual servo shaft torques**:

$$\boldsymbol{\tau}_{\text{srv}} = \mathbf{J}_{\text{act}}^{-T} \boldsymbol{\tau}_{\text{joint}} = \begin{bmatrix} \tau_{\text{HAA}} \\ \tau_{\text{HFE}} - \tau_{\text{KFE}} \\ \tau_{\text{KFE}} / \eta_{\text{linkage}} \end{bmatrix}, \qquad \eta_{\text{linkage}} = 0.90$$

In static standing directly under the hip (`x_foot = 0`), the serial HFE torque is `0.000 N·m`—**but the physical HFE servo must react the KFE pushrod reaction torque (`0.696 N·m`), and reaches `1.995 N·m` at trot touchdown impact and `1.974 N·m` during `20°` downhill braking!** Continuous thermal loads are governed by cycle-averaged RMS torque $\tau_{\text{RMS}} = \sqrt{\frac{1}{T}\int_0^T \tau(t)^2\,dt}$ (since copper heating scales as $I^2 R \propto \tau^2$).

### Verified Load-Case Results (`m_design = 3.20 kg`, Trailing Knee `<<`, `H_nom = 215 mm`)

| # | Operating Scenario | Serial `|J_HFE|` / `|J_KFE|` | **Servo `|S_HAA|`** | **Servo `|S_HFE|`** | **Servo `|S_KFE|`** | Max Thermal RMS (N·m) | Regime |
| :-: | :--- | :---: | :---: | :---: | :---: | :---: | :---: |
| 1 | Static Stand (4-leg flat, 100% duty) | `0.000 / 0.696` | `0.408` | `0.696` | `0.773` | `0.773` | Continuous |
| 2 | Crawl Tripod Stance (3-leg, exact 4-phase) | `0.330 / 0.975` | `0.686` | `1.304` | `1.083` | `0.892` | Continuous |
| 3 | **Trot Nominal Stance (2-leg flat, 50%)** | `0.092 / 1.332` | `0.816` | `1.424` | `1.480` | **`1.055`** | **Worst Continuous** |
| 4 | **Trot Touchdown Impact (`k_dyn = 1.6`)** | `0.373 / 2.368` | `1.306` | `1.995` | **`2.631`** | *(transient)* | **Worst Peak (KFE)** |
| 5 | **Ramp `20°` Uphill Climb (2-leg rear)** | `0.764 / 2.014` | `0.920` | `1.251` | **`2.238`** | *(transient)* | Peak (Uphill KFE) |
| 6 | **Ramp `20°` Downhill Brake (2-leg front)** | `0.764 / 1.210` | `0.920` | **`1.974`** | `1.345` | *(transient)* | Peak (Downhill HFE) |
| 7 | **Cross-Slope `15°` Roll (2-leg)** | `0.000 / 1.403` | **`2.016`** | `1.403` | `1.559` | *(transient)* | **Worst Peak (HAA)** |
| 8 | Deep Crouch Push-Up (`h = 145 mm`, 4-leg) | `0.000 / 1.283` | `0.571` | `1.283` | `1.425` | *(transient)* | Peak |

### Swing-Phase Kinematics (`f_trot = 1.6 Hz`, `β = 0.50`, `T_sw = 0.3125 s`, `stride = 0.11 m`, `clearance = 0.038 m`)
* **Serial Joint Peak Velocity:** `ω_HFE = 5.16 rad/s`, `ω_KFE = 4.76 rad/s`
* **Parallel Hip-Servo Shaft Peak Velocity:** `ω_HFE,srv = 5.16 rad/s`, `ω_KFE,srv = |q̇₂ + q̇₃| = 4.94 rad/s`
* **Swing Inertial + Gravity Torque:** `τ_sw,HFE = 0.398 N·m`, `τ_sw,KFE_srv = 0.186 N·m`

---

## 4. Torque Terminology: Stall vs. Peak vs. Continuous vs. Usable

| Torque Metric | Physical Meaning | Design Rule |
| :--- | :--- | :--- |
| **Stall Torque (`τ_stall`)** | Locked-rotor instantaneous torque (`ω = 0`, `0%` efficiency; 100% of electrical power becomes heat). | **Never size operating loads to `τ_stall`.** Useful only as upper bound on gear/winding limit. |
| **Peak Usable Torque (`τ_peak`)** | Short-duration (`< 1–2 s`) overload/gear-safe torque (`~65–75%` of `τ_stall` for metal-gear coreless servos). | Size dynamic shock (`k_dyn = 1.6`), `20°` ramps, and push-recovery against `τ_peak` (`SF_peak ≥ 1.35` gross / `≥ 1.50` nominal). |
| **Continuous Torque (`τ_cont`)** | Thermally sustainable indefinitely (`≤ 70°C` internal cutoff; official Feetech `ST-3250-C001` rating: `16 kg·cm = 1.57 N·m`). | Size cycle-averaged thermal **`τ_RMS`** against `τ_cont` (`SF_cont ≥ 1.40` gross / `≥ 1.55` nominal). |
| **Actual Usable Torque at Speed** | Linear DC curve $\tau(\omega) = \tau_{\text{stall}}(1 - \omega/\omega_0)$ minus voltage sag and `η_linkage = 0.90`. | Operating points must sit strictly inside the closed torque–speed envelope (Panel 3 below). |

---

## 5. Multi-Class Actuator Comparison & Selection

| Actuator | Class | Voltage | `τ_cont` / `τ_peak` / `τ_stall` (N·m) | `ω_max` (rad/s) | Mass (g) | Feedback & Bus | `SF_cont` | `SF_peak` | `SF_spd` | 12× Cost | Verdict |
| :--- | :--- | :---: | :---: | :---: | :---: | :--- | :---: | :---: | :---: | :---: | :--- |
| **DS3235SG** *(Stock Dingo)* | Hobby PWM Servo | `7.4 V` | `0.75 / 2.25 / 3.43` | `9.52` | `60.0` | **None (Open-loop)** | `0.71` | `0.86` | `1.85` | `\$264` | **FAIL** — Thermally undersized (explains stock Dingo's 60 mm fans) & open-loop |
| **Feetech STS3215** | Smart Bus Servo | `12 V` | `0.98 / 2.20 / 2.94` | `4.71` | `55.0` | 12-bit Pos/Vel/Load/I/T | `0.93` | `0.84` | `0.91` | `\$276` | **FAIL** — Insufficient torque & swing speed |
| **Feetech STS3250** (`ST-3250-C001`) | **Coreless Bus Servo** | **`12 V`** | **`1.57 / 3.68 / 4.90`** | **`7.87`** | **`74.5`** | **12-bit Pos/Vel/Load/V/I/T (1 Mbps TTL)** | **`1.49`** *(1.63 nom)* | **`1.40`** *(1.53 nom; 1.86 stall)* | **`1.53`** | **`\$540`** | **SELECTED** — Passes every thermal, peak, speed, feedback & envelope gate |
| **Dynamixel XM430-W350-T** | Industrial Smart Servo | `12 V` | `0.82 / 3.08 / 4.10` | `4.82` | `82.0` | 12-bit Pos/Vel/Current/T | `0.78` | `1.17` | `0.93` | `\$3,720` | **FAIL** — 6.9× cost, slower, lower thermal rating |
| **SteadyWin GIM4305-10** | Integrated BLDC QDD | `24 V` | `1.05 / 3.47 / 3.82` | `32.7` | `150.0` | 14-bit Enc + FOC CAN | `1.00` | `1.32` | `6.34` | `\$1,320` | **FAIL (Envelope)** — `Ø53 mm`, `+0.9 kg`, full chassis redesign |
| **Pololu 25D 12V HP 99:1** | Geared DC + Encoder | `12 V` | `0.39 / 1.18 / 2.84` | `10.5` | `105.0` | 48 CPR Enc (ext. driver) | `0.37` | `0.45` | `2.04` | `\$576` | **FAIL** — `0.39 N·m` gear-strip limit & `69 mm` length cannot fit hip |

![Actuator Sizing & Optimization](calculations/actuator_envelope.png)

---

## 6. Electrical Power Bus, Communication Latency & Mechanical Design Notes

* **12 V Power Architecture:** Official `ST-3250-C001` stall current is `4.2 A @ 12 V` (rated load current `~1.3 A`). Nominal trot draw across 12 servos is `~10–14 A`, with worst-case transient peaks up to `~25–28 A`. Rather than one overloaded buck, `Dingo-X` specifies **dual 15 A synchronous 12 V buck regulators** (split Left-6 / Right-6 legs from the 4S LiPo) paired with **2200 µF low-ESR bulk capacitors + 15 V TVS clamping diodes** to absorb regenerative coreless back-EMF spikes.
* **High-Rate Bus Protocol (`200–250 Hz` Closed Loop):** Sequential single-servo `READ` polling over 1 Mbps half-duplex TTL incurs `~7–8 ms/cycle` turnaround latency (`≤ 125 Hz`). `Dingo-X`'s hardware interface (Phase 10/11 HAL) specifies **dual independent 1 Mbps UART channels (6 servos per bus: Left & Right) using `SYNC_WRITE (0x83)` and `SYNC_READ (0x82)` bulk packets**, cutting full 12-DOF command+telemetry cycle time below **`2.5 ms` (`> 250 Hz`)**.
* **Non-Backdrivable Control Compromise:** High-ratio metal-geared smart servos (`~1:345`) cannot sense ground contact reliably via motor current alone. We compensate via compliant `14 mm` hemispherical TPU/rubber feet, dedicated foot-contact switches/sensors, and closed-loop IMU + contact-triggered IK compliance.
* **Structural & Cable Routing:** All motor-bearing parts specify **ABS or PETG** (`≥ 40%` gyroid infill, 4 perimeters; no PLA on structural mounts). Radial/axial leg loads route through Dingo's `6705-2RS`, `684ZZ`, and `F4-10M` bearings—never cantilevered off servo splines. Daisy-chained 3-pin serial cables pass through the hollow `25 mm` HAA bearing bore with strain-relief loops.

---

## 7. Locked Architectural Contract Carried Into Phases 3–12

1. **Closed-Chain CAD vs. Open-Chain URDF Split:** Standard URDF/SDF trees cannot natively simulate closed 4-bar loops cleanly in `gz_ros2_control`. Therefore:
   * **URDF / Gazebo (Phases 4–5):** Models the exact **open serial kinematic tree `base_link → hip_link → thigh_link → shin_link → foot_link`** (`HAA → HFE → KFE`) while **keeping both HFE and KFE actuator masses (`0.149 kg`) accurately inside `hip_link`'s inertial tensor** so dynamic inertias remain physically faithful.
   * **Kinematics & Hardware Interface (Phases 6 & 10):** `quadruped_kinematics` provides BOTH exact serial IK `(q₁, q₂, q₃)` **and** the explicit nonlinear 4-bar pushrod mapping `q ↔ θ_srv` + Jacobian $\mathbf{J}_{\text{act}}$ used by the `FeetechSTS3250` `ros2_control` HAL.
2. **Locked URDF / `ros2_control` Parameters:**
   * `effort_limit = 3.68 N·m` (usable peak; soft thermal warning at `1.57 N·m` RMS)
   * `velocity_limit = 7.87 rad/s` (no-load @ 12 V)
   * Joint `damping = 0.08 N·m·s/rad`, `friction = 0.05 N·m`
   * Nominal standing height `H_nom = 0.215 m` (`q_nom = [0.000, +0.7503, -1.4470] rad`)
   * Target trot envelope: `f = 1.4–1.8 Hz`, `stride ≤ 0.11 m`, `clearance ≤ 0.038 m` (`SF_speed = 1.53`)
