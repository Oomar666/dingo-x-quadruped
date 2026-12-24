# Phase 5 — Gazebo Fortress Rigid-Body Contact Physics, Solver Tuning & Terrain Design Report (`Dingo-X`)

> **Governance Contract:** Locked to [`ARCHITECTURE_CONTRACT.md`](ARCHITECTURE_CONTRACT.md), [`PHASE2_MECHANICAL_AND_ACTUATOR_SPEC.md`](PHASE2_MECHANICAL_AND_ACTUATOR_SPEC.md), and [`cad/specs/dingo_x_cad_params.yaml`](../cad/specs/dingo_x_cad_params.yaml).  
> **Live Validation Script:** [`docs/validation/validate_phase5_gazebo.py`](validation/validate_phase5_gazebo.py) (automated `ign sdf -k` schema check + live headless Gazebo Fortress standing, contact, IMU, and 12-DOF tracking verification).  
> **Simulator Target:** `ROS 2 Humble` + `Gazebo Fortress (gz sim 6.18)` + `DART` physics engine + `gz_ros2_control` (`200 Hz`) + `ros_gz_bridge`.

---

## 1. Contact Stiffness Design (`kp = 40,000 N/m`)

In rigid-body contact simulation of lightweight legged robots ($m_{\text{nom}} = 2.930\ \text{kg}$), foot-ground compliance governs both physical realism and numerical solver conditioning. Each of `Dingo-X`'s four `<leg>_foot_link` spherical collisions (`r_foot = 0.014 m`, `Ø28.0 mm`) is configured in [`leg.xacro`](../src/quadruped_description/urdf/leg.xacro) with:

```xml
<mu1>0.95</mu1>
<mu2>0.95</mu2>
<kp>40000.0</kp>
<kd>120.0</kd>
<minDepth>0.001</minDepth>
<maxVel>0.2</maxVel>
```

### 1.1 Static Equilibrium Compression vs. Shore 85A TPU Hardware Compliance

At nominal symmetric standing (`H_nom = 0.2150 m`, `q_nom = [0.0, +0.7503, -1.4470] rad`), gravity exerts:

* **Nominal configuration (`2.930 kg`):** $W_{\text{nom}} = 2.930 \times 9.81 = 28.743\ \text{N} \implies F_{\text{foot,nom}} = W_{\text{nom}} / 4 = \mathbf{7.186\ \text{N}}$ ($\approx 7.2\ \text{N}$ per foot).
* **Gross payload configuration (`3.180 kg`):** $W_{\text{gross}} = 3.180 \times 9.81 = 31.196\ \text{N} \implies F_{\text{foot,gross}} = W_{\text{gross}} / 4 = \mathbf{7.799\ \text{N}}$ per foot.

Under penalty contact stiffness $k_p = 40{,}000\ \text{N/m}$, the steady-state elastic foot compression is:

$$\delta_{\text{eq,nom}} = \frac{F_{\text{foot,nom}}}{k_p} = \frac{7.186\ \text{N}}{40{,}000\ \text{N/m}} = 1.796 \times 10^{-4}\ \text{m} \approx \mathbf{0.180\ \text{mm}}$$

$$\delta_{\text{eq,gross}} = \frac{7.799\ \text{N}}{40{,}000\ \text{N/m}} = 1.950 \times 10^{-4}\ \text{m} \approx \mathbf{0.195\ \text{mm}}$$

For comparison against physical Shore 85A TPU elastomer ($E \approx 20\text{--}35\ \text{MPa}$, Poisson ratio $\nu \approx 0.46$, effective modulus $E^* = E/(1-\nu^2) \approx 25\text{--}44\ \text{MPa}$):
* A **solid** `R = 14 mm` Hertzian sphere under `7.19 N` has tangent stiffness $k_{\text{Hertz}} = \frac{3F}{2\delta_H} \approx 73\text{--}106\ \text{kN/m}$ ($\delta_H \approx 0.10\text{--}0.15\ \text{mm}$).
* Because `Dingo-X`'s physical TPU foot is a **hollow hemispherical shell** housing an internal D2F micro-switch / FSR400 contact recess (`~2.5–3.0 mm` wall thickness), shell bending reduces its effective vertical stiffness by ~40–55% into the **`35–55 kN/m`** window. Setting **`kp = 40,000 N/m`** directly matches the real hollow 85A TPU foot compliance while keeping steady torso height $z_{\text{eq}} \approx 0.214\text{--}0.215\ \text{m}$ (within `< 1 mm` of kinematic $H_{\text{nom}} = 0.2150\ \text{m}$, including the `minDepth = 0.001 m` persistence margin).

### 1.2 Avoidance of Stiff-Equation Numerical Blowup at `500 Hz` (`dt = 2 ms`)

Default rigid-contact stiffnesses (`kp = 10^6–10^8 N/m`) create severe numerical stiffness for a `2.93 kg` robot (quarter-robot sprung mass $m_{\text{eff}} = 0.7325\ \text{kg}$):

| Contact Stiffness $k_p$ (N/m) | Static Compression $\delta_{\text{eq}}$ (`7.19 N`) | Undamped Natural Freq $f_n = \frac{1}{2\pi}\sqrt{k_p/m_{\text{eff}}}$ | Oscillation Period $T_n$ | Steps per Period ($T_n / \Delta t$, $\Delta t = 2\ \text{ms}$) | Dimensionless Step $\omega_n \Delta t$ | Solver Stability Regime |
| :---: | :---: | :---: | :---: | :---: | :---: | :--- |
| **`40,000` (Selected)** | **`0.180 mm`** | **`37.2 Hz`** | **`26.89 ms`** | **`13.4 steps`** | **`0.467`** | **Well-resolved, jitter-free** |
| `1,000,000` (Rigid default) | `0.007 mm` | `186.0 Hz` | `5.38 ms` | `2.69 steps` | `2.337` | **Under-resolved — contact chatter / bounce / energy injection** |

With `kp = 40,000 N/m`, each contact oscillation spans **`13.4` physics substeps** (`19.0` substeps during 2-leg trot stance), keeping $\omega_n \Delta t = 0.467 \ll 2$ and eliminating spurious contact-force spikes that would otherwise corrupt `/imu/data_raw` and trigger false foot-contact chatter.

### 1.3 Surface Persistence & Depenetration Guards (`minDepth` & `maxVel`)

* **`minDepth = 0.001 m` (`1.0 mm`):** Allows up to `1 mm` of non-impulsive penetration before depenetration bias activates, preventing single-step contact flicker on `/quadruped/gz_contacts/{fl,fr,rl,rr}` during steady standing and quiet stance.
* **`maxVel = 0.2 m/s`:** Caps constraint-based depenetration exit velocity so that sharp step edges or cobble landings (`uneven.sdf`, `obstacles.sdf`) never eject a foot unrealistically upward.

---

## 2. Contact Damping (`kd = 120 N·s/m`) & Critical Damping Ratio Analysis

Linear normal contact damping $k_d$ dissipates impact kinetic energy and suppresses artificial foot bounce. For an effective mass $m_{\text{eff}}$ landing on stiffness $k_p$, the damping ratio is:

$$\zeta = \frac{k_d}{2\sqrt{m_{\text{eff}}\,k_p}}$$

Evaluating `kd = 120 N·s/m` with `kp = 40,000 N/m` across every physical dynamic mode of `Dingo-X`:

| Dynamic Contact Mode | Effective Mass $m_{\text{eff}}$ (kg) | Undamped Freq $f_n$ (Hz) | Critical Damping $c_c = 2\sqrt{m_{\text{eff}} k_p}$ (N·s/m) | **Damping Ratio $\zeta$ (`kd = 120`)** | Physical Behavior |
| :--- | :---: | :---: | :---: | :---: | :--- |
| **Distal leg impact (`shin + foot`)** | **`0.0900`** | `106.1` | **`120.0`** | **`1.000`** | **Exact critical damping — zero swing-foot touchdown bounce!** |
| Foot sphere alone (`foot_link`) | `0.0250` | `201.3` | `63.2` | `1.897` | Overdamped — suppresses high-frequency micro-chatter |
| **4-leg stand (quarter-robot nominal)** | **`0.7325`** | `37.2` | `342.3` | **`0.351`** | Well-damped torso settling (augmented by joint viscous damping) |
| 4-leg stand (quarter-robot gross) | `0.7950` | `35.7` | `356.7` | `0.336` | Well-damped under `+0.25 kg` top sensor payload |
| **2-leg trot stance (half-robot nominal)** | **`1.4650`** | `26.3` | `484.1` | **`0.248`** | Compliant shock absorption + rapid stance settling (`< 50 ms`) |

### Engineering Significance

1. **Zero Touchdown Bounce ($\zeta = 1.000$ at Distal Impact):** When a swinging leg (`m_shin + m_foot = 0.065 + 0.025 = 0.090 kg`) strikes terrain at `~0.4–0.6 m/s`, the contact pair is **exactly critically damped** ($\zeta = 1.000$), absorbing the impact impulse in one monotonic compression with zero double-bounce false triggers in Phase 8's `contact_monitor_node`.
2. **Whole-Body Attitude Compliance:** Across the four standing feet at $(x_f, y_f) = (\pm 0.11165, \pm 0.1130)\ \text{m}$, vertical compliance produces rotational support stiffnesses $k_{\text{roll}} = 4 k_p y_f^2 = 2{,}043\ \text{N}\cdot\text{m/rad}$ and $k_{\text{pitch}} = 4 k_p x_f^2 = 1{,}995\ \text{N}\cdot\text{m/rad}$, yielding standing attitude frequencies $f_{\text{roll}} \approx 42.4\ \text{Hz}$ ($\zeta_{\text{roll}} \approx 0.40$) and $f_{\text{pitch}} \approx 37.8\ \text{Hz}$ ($\zeta_{\text{pitch}} \approx 0.36$)—well separated above the `1.6 Hz` trot gait and Phase 9 `~5–10 Hz` balance PID bandwidth.
3. **Additional Parallel Joint Damping:** Each revolute joint carries `damping = 0.08 N·m·s/rad` and `friction = 0.05 N·m`, providing additional kinematic dissipation along the leg vertical axis through $\mathbf{J}(\mathbf{q})^{-T}\mathbf{B}_q\mathbf{J}(\mathbf{q})^{-1}$.

---

## 3. Friction Coefficients & Coulomb Cone Analysis vs. Terrain Slopes

Dry isotropic Coulomb friction bounds tangential ground reaction force by $|\mathbf{F}_t| \le \mu_{\text{eff}} F_n$, defining a friction cone half-angle $\theta_{\text{slip}} = \tan^{-1}(\mu_{\text{eff}})$. In DART/Gazebo Fortress, colliding pair friction uses the conservative minimum $\mu_{\text{eff}} = \min(\mu_{\text{foot}}, \mu_{\text{terrain}})$:

* **Standard TPU foot on dry terrain:** $\mu_{\text{foot}} = 0.95$ paired against $\mu_{\text{terrain}} = 0.95$ (`ramp.sdf`, `cross_slope.sdf`, `friction.sdf` Zone 1) yields $\mu_{\text{eff}} = \mathbf{0.95}$ (friction cone half-angle **$\theta_{\text{slip}} = 43.53^\circ$**); on concrete/asphalt terrain with $\mu_{\text{terrain}} = 0.90$ (`flat.sdf`, `uneven.sdf`, `obstacles.sdf`, `friction.sdf` Zone 3), $\mu_{\text{eff}} = 0.90$ ($\theta_{\text{slip}} = 41.99^\circ$).
* **Low-friction ice/oil patch (`friction.sdf` Zone 2, $x \in [+0.45, +1.45]\ \text{m}$):** $\mu_{\text{terrain}} = \mathbf{0.25} \implies \mu_{\text{eff}} = \mathbf{0.25}$, friction cone half-angle **$\theta_{\text{slip}} = 14.04^\circ$**.

### Static & Dynamic Traction Margins Across Benchmark Slopes

To hold equilibrium on a slope of inclination $\alpha$, a foot requires $\mu_{\text{req,static}} = \tan(\alpha)$ (plus dynamic acceleration/braking headroom $\Delta\mu = \frac{a_t}{g\cos\alpha}$ during trotting):

| Terrain Slope $\alpha$ | Required $\tan(\alpha)$ | Dry TPU (`μ = 0.95`, cone `43.53°`) | Low-Friction Patch (`μ = 0.25`, cone `14.04°`) | Locomotion Regime |
| :---: | :---: | :---: | :---: | :--- |
| `10°` gentle ramp | `0.1763` | **SF = `5.39`** (ample trot headroom) | SF = `1.42` (marginal; slips under braking) | Nominal climb / stability check |
| `12°` moderate ramp | `0.2126` | **SF = `4.47`** (high grip) | SF = `1.18` (imminent slip at minimal accel) | Mid-grade ramp benchmark |
| **`15°` cross-slope** | **`0.2679`** | **SF = `3.55`** (strong lateral grip) | **SF = `0.93` (UNCONDITIONAL SLIP)** | Lateral roll-leveling & HAA torque test |
| **`20°` steep ramp** | **`0.3640`** | **SF = `2.61`** (`Δμ = 0.586` left for thrust) | **SF = `0.69` (UNCONDITIONAL SLIP)** | Peak uphill KFE (`2.24 N·m`) & downhill HFE (`1.97 N·m`) test |

On flat ground, peak tangential grip per foot drops from **`6.83 N`** (dry, `μ = 0.95`) to **`1.80 N`** (low-friction, `μ = 0.25`) during 4-leg standing, and from **`13.65 N`** to **`3.59 N`** during 2-leg trotting—directly exposing aggressive stride commands to realistic foot slippage during Phase 7–11 adaptive gait benchmarking.

---

## 4. Mass Distribution & Discrete-Corner Inertia Effects on Attitude Dynamics

Auditing the upstream stock Dingo URDF revealed a severely underestimated empty-shell `base_link` (`m = 0.818 kg`, `Iyy = 0.000297 kg·m²`—nearly **30× too low**). In `Dingo-X`, all link masses and inertias are locked via Parallel-Axis Theorem summation of discrete corner HAA servos (`4 × 0.090 kg` at `(±111.65, ±45.0, -8.0) mm`), centered 4S LiPo (`0.230 kg` at `X = 0`), RPi4 + dual 15 A bucks (`0.245 kg`), and dual hip-mounted HFE+KFE actuators (`0.149 kg` inside each `<leg>_hip_link`):

| Link | Mass (kg) | CoM `(x, y, z)` (m) | `Ixx` (kg·m²) | `Iyy` (kg·m²) | `Izz` (kg·m²) | Key Dynamic Effect |
| :--- | :---: | :---: | :---: | :---: | :---: | :--- |
| `base_link` (Nominal) | `1.390` | `(0.00035, 0.0, -0.00181)` | `0.002080` | **`0.008833`** | `0.010039` | **`29.74×` stock `Iyy`**; centered CoM eliminates rear bias |
| `base_link` (Gross +Payload) | `1.640` | `(0.00106, 0.0, +0.00640)` | `0.002801` | `0.009653` | `0.010287` | Realistic `+0.25 kg` top RGB-D/LiDAR inertia increase |
| `<leg>_hip_link` (×4) | `0.220` | `(0.0, ±0.0260, 0.0)` | `0.000101` | `0.000136` | `0.000145` | Keeps **both** HFE & KFE servo masses proximal (4-bar fidelity) |
| `<leg>_thigh_link` (×4) | `0.075` | `(0.0, 0.0, -0.0650)` | `0.000109` | `0.000111` | `0.000009` | Low sagittal swing inertia |
| `<leg>_shin_link` (×4) | `0.065` | `(0.0, 0.0, -0.06905)` | `0.000105` | `0.000106` | `0.000005` | Ultra-light distal leg (`0.090 kg` shin+foot) |
| `<leg>_foot_link` (×4) | `0.025` | `(0.0, 0.0, 0.0)` | `1.96e-6` | `1.96e-6` | `1.96e-6` | Preserved fixed-joint contact body |
| **Total (Nominal / Gross)** | **`2.930 / 3.180`** | **`\|x_CoM\| < 1.5 mm`** | — | — | — | **All 18 tensors pass symmetry, PD & triangle checks** |

### Attitude Dynamics & Sim-to-Real Consequences

1. **Accurate Pitch/Roll Bandwidth (`29.74×` `Iyy` Correction):** Angular acceleration obeys $\ddot{\theta} = \tau_{\text{net}} / I_{yy}$. An empty-shell `Iyy = 0.000297 kg·m²` exaggerates pitch disturbances by **~30×** (shrinking pitch natural period by $\sqrt{30} \approx 5.5\times$), causing violent numerical pitch chatter under `100 Hz` gait transitions and making Gazebo-tuned PID gains completely invalid on hardware. Including the discrete corner HAA masses (`4 × 0.090 × 0.11165^2 = 0.00449 kg·m²`—**51% of total `base_link` `Iyy` alone!**) restores true rigid-body pitch inertia.
2. **Symmetric Front/Rear Static Weight Distribution:** Centering the 4S LiPo at `X = 0` moves `x_CoM` from `-40 mm` (stock Dingo: `32.1%` front / `67.9%` rear) to **`+0.353 mm`** (`50.16%` front / `49.84%` rear), preventing rearward pitch-back during `20°` uphill climbs and equalizing front/rear thermal RMS torque.
3. **Minimal Swing-Leg Disturbance Coupling:** Each moving distal leg (`thigh + shin + foot = 0.165 kg`) represents only **`5.6%`** of total robot mass (`2.930 kg`), minimizing reactive roll/pitch momentum coupling during `1.6 Hz` trotting.

---

## 5. DART `500 Hz` (`dt = 2 ms`) Physics Step vs. `200 Hz` `gz_ros2_control` Servo Update Stability

`Dingo-X` enforces a deterministic multi-rate timing hierarchy across physics, low-level actuation/sensing, and high-level control:

| Layer | Component | Rate | Step Period ($\Delta t$) | Substeps per `10 ms` Control Frame |
| :--- | :--- | :---: | :---: | :---: |
| **Physics Engine** | Gazebo Fortress (`DART` solver) | **`500 Hz`** | **`2.0 ms`** | **`5` physics steps** |
| **Low-Level I/O & Servo Loop** | `gz_ros2_control` (`JointGroupPositionController`), `joint_state_broadcaster`, IMU, 4× Contact Sensors | **`200 Hz`** | **`5.0 ms`** | **`2` actuation/sensor ticks** |
| **High-Level Control Stack** | Kinematics IK, Gait Scheduler, IMU Filter, Balance PID, Contact Monitor | **`100 Hz`** | **`10.0 ms`** | **`1` high-level cycle** |

### Coupled Stability Properties

1. **Exact Harmonic Alignment (`5 : 2 : 1` Ratio):** Every `10 ms` (`100 Hz`) high-level control frame divides cleanly into `2` low-level `gz_ros2_control` cycles (`5 ms`) and `5` DART integration substeps (`2 ms`), eliminating beat-frequency jitter between contact resolution and servo command updates.
2. **Negligible Zero-Order Hold (ZOH) Phase Lag:** A `200 Hz` servo update introduces an average ZOH delay of $T_s / 2 = 2.5\ \text{ms}$, corresponding to only $\Delta\phi = 360^\circ \cdot f \cdot (T_s/2) = \mathbf{9.0^\circ}$ of phase lag at a `10 Hz` closed-loop balance crossover frequency (well inside a `> 45°` phase margin budget).
3. **Joint-Constraint Stability:** DART enforces the locked `STS3250` joint bounds (`effort = 3.68 N·m`, `velocity = 7.87 rad/s`, `damping = 0.08 N·m·s/rad`, `friction = 0.05 N·m`) implicitly inside its featherstone/LCP articulated-body solver, preventing the explicit-Euler instability common in naive high-gain spring-damper servo emulators.
4. **Preserved Fixed Joints & Mass-Ratio Conditioning:** Both `imu_joint` and all four `<leg>_foot_joint` definitions set `<preserveFixedJoint>true</preserveFixedJoint>` so `sdformat` does not lump `imu_link` or `<leg>_foot_link` into parent links (which would silently detach Gazebo's `gz-sim-contact-system` sensors). Giving `imu_link` a small non-zero physical inertial (`m = 1e-4 kg`, `I = 1e-8 kg·m²`) keeps DART's articulated-body mass matrix strictly positive-definite and well-conditioned.

---

## 6. Benchmark Terrain Worlds Summary (`src/quadruped_gazebo/worlds/`)

Phase 5 provides **6 standalone Gazebo Fortress SDF 1.8 worlds**, all sharing the `500 Hz` DART physics configuration (`max_step_size = 0.002`, `real_time_factor = 1.0`), headless-safe Ignition Fortress system plugins (`Physics`, `UserCommands`, `SceneBroadcaster`, `Imu`, `Contact`, `ApplyLinkWrench`—intentionally omitting `ogre2`/`sensors-system` so headless WSL2 runs never stall), terrain surface compliance (`kp = 100,000 N/m`, `kd = 200 N·s/m`), and selectable via `ros2 launch quadruped_bringup gazebo.launch.py world:=<name>`:

| # | World File | Launch Arg | Exact Verified SDF Geometry Summary | Terrain $\mu$ | Primary Benchmark & Downstream Phase Role |
| :-: | :--- | :---: | :--- | :---: | :--- |
| 1 | `flat.sdf` | `world:=flat` | `40 × 40 m` level ground plane at `z = 0.0 m` plus visual-only distance strips at `x = 0, 1, 2, 3 m` (`1.60 m` wide). | `0.90` | **Phase 5 standing physics baseline** (`spawn_z = 0.222 m`, `7 mm` settle), Phase 6/7 FK/IK & trot verification |
| 2 | `ramp.sdf` | `world:=ramp` | Seamless 3-slab course over `-0.10 m` safety floor: flat approach pad (`x ∈ [-1.55, +0.45] m`, `2.0 × 2.0 m`, `z = 0.0`), flush **`12°` incline ramp** (`L = 1.60 m`, `W = 2.00 m`, `t = 0.06 m`, `pitch = -0.20944 rad`, zero lip from `(0.450, 0, 0.000)` to `(2.015, 0, 0.333) m`), and flat top plateau (`L = 1.20 m`, `x ∈ [2.015, 3.215] m`, `z = 0.333 m`). | `0.95` | Longitudinal pitch body-leveling (Phase 9) & uphill KFE / downhill HFE load verification |
| 3 | `uneven.sdf` | `world:=uneven` | Flat spawn pad (`x ∈ [-0.50, +0.35] m`, `z = 0.0`), followed by **30 broad overlapping flat/tilted slabs** across `x ∈ [0.35, 2.80] m`, `y ∈ [-0.80, +0.80] m` with top surface heights **`10.1–25.4 mm`** and tilts **`±4°`** (safe for `r_foot = 14 mm` without snagging). | `0.90` | Continuous terrain-adaptation, foot-contact reflex & multi-axis body leveling (Phases 8, 9 & 11) |
| 4 | `obstacles.sdf` | `world:=obstacles` | Flat ground (`z = 0.0`) with unobstructed spawn pad (`x ∈ [-0.60, +0.45] m`), 4 discrete `1.80 m`-wide slats (`14 mm × 140 mm` at `x = 0.65 m`, `20 mm × 160 mm` at `x = 1.10 m`, `24 mm × 180 mm` at `x = 1.55 m`, `18 mm × 140 mm` at `x = 3.10 m`), plus a **`22 mm` high × `600 mm` long stepped platform** (`x ∈ [2.00, 2.60] m`) creating crisp `22 mm` step-up and drop-off edges. | `0.90` | Swing clearance (`38 mm`), early-touchdown arrest & late-touchdown step-down reflexes (Phase 8) |
| 5 | `friction.sdf` | `world:=friction` | 3 flush coplanar `10.0 m`-wide slabs (`z = 0.0`, zero step seams): Zone 1 high-grip launch pad (`x ∈ [-5.55, +0.45] m`, `μ = 0.95`), Zone 2 **low-friction ice/oil patch** (`x ∈ [+0.45, +1.45] m`, `1.00 m` long, **`μ = 0.25`**), and Zone 3 concrete recovery zone (`x ∈ [+1.45, +7.45] m`, `μ = 0.90`). | `0.95` / **`0.25`** / `0.90` | Tangential Coulomb cone limit (`14.04°` slick zone) & slip-resilient stride control |
| 6 | `cross_slope.sdf` | `world:=cross_slope` | Seamless `2.00 m`-wide roll course over `-0.35 m` safety floor (centerline flush at `z = 0.0`): flat spawn pad (`x ∈ [-1.20, +0.40] m`), 2-strip entry twist (`3.33°`, `6.67°` over `x ∈ [0.40, 0.60] m`, `≤ 6.6 mm` step at foot track `y = ±0.113 m`), main **`10.0°` lateral roll cross-slope** (`x ∈ [0.60, 2.40] m`, `L = 1.80 m`, `roll = +0.17453 rad`), symmetric 2-strip exit twist (`x ∈ [2.40, 2.60] m`), and flat exit pad (`x ∈ [2.60, 3.80] m`). | `0.95` | Lateral roll PID body-leveling & HAA roll-torque stability benchmark (Phases 9 & 11) |

> **Note:** Exact SDF schema compliance (`ign sdf -k` exit code `0`) and parsed per-world model/collision counts & `max_step_size` values are automatically verified and recorded by **Check 1** of [`validate_phase5_gazebo.py`](validation/validate_phase5_gazebo.py).

---

## 7. Measured Results (Live Headless `validate_phase5_gazebo.py` Execution)

> **Status: PASS (Verified Live)** — Measured directly from headless Gazebo Fortress (`ign gazebo 6.18.0`, DART `500 Hz`) on Ubuntu 22.04 WSL2 via [`validate_phase5_gazebo.py`](validation/validate_phase5_gazebo.py) and logged verbatim to [`phase5_gazebo_report.json`](validation/phase5_gazebo_report.json).

### 7.1 Check 1 — World SDF Schema Validation (`ign sdf -k`)

| World File | Exit Code | `max_step_size` (s) | Model Count | Status |
| :--- | :---: | :---: | :---: | :---: |
| `flat.sdf` | `0` | `0.002` | `2` | **PASS** |
| `ramp.sdf` | `0` | `0.002` | `2` | **PASS** |
| `uneven.sdf` | `0` | `0.002` | `2` | **PASS** |
| `obstacles.sdf` | `0` | `0.002` | `2` | **PASS** |
| `friction.sdf` | `0` | `0.002` | `1` | **PASS** |
| `cross_slope.sdf` | `0` | `0.002` | `2` | **PASS** |

### 7.2 Check 2 — Live Headless Gazebo Fortress Standing & Contact Physics (`world:=flat`, Settled Window `4.0 s`)

| Verification Metric | Contract Acceptance Criterion | Measured Value | Status |
| :--- | :---: | :---: | :---: |
| Topic Discovery & Bringup Latency | `< 35.0 s` wall time (all 9 topics) | **`4.83 s`** (`t0_sim = 1.522 s`) | **PASS** |
| 12-Joint Worst Mean Abs Error `max_j(MAE)` | `< 0.080 rad` (all 12 joints present) | **`0.00000 rad`** (`666` msgs) | **PASS** |
| 4-Foot Ground Contact Ratios (`fl / fr / rl / rr`) | `>= 0.85` on all 4 feet | **`100.0% / 100.0% / 100.0% / 100.0%`** | **PASS** |
| Ground-Truth Torso Height `z_mean` | `[0.195, 0.230] m` (target `0.2150 m`) | **`0.21501 m`** (`xy_drift = 0.0000 m`) | **PASS** |
| Ground-Truth Torso Height Jitter `z_std` | `< 0.005 m` | **`0.00000 m`** | **PASS** |
| Ground-Truth Attitude `max(\|roll\|)` / `max(\|pitch\|)` | `< 3.0 deg` (`< 0.052 rad`) | **`0.000° / 0.000°`** (`0.00000 rad`) | **PASS** |
| Raw IMU Gravity `mean(a_z)` | `[9.3, 10.3] m/s²` | **`+9.803 m/s²`** | **PASS** |
| Raw IMU Lateral Bias `\|mean(a_x)\|` / `\|mean(a_y)\|` | `< 0.6 m/s²` | **`-0.006 / -0.004 m/s²`** | **PASS** |
| Raw IMU Publishing Rate (sim time) | `>= 100 Hz` (target `200 Hz`) | **`200.0 Hz`** | **PASS** |
| Measured Real-Time Factor (RTF) & Topic Rates | `> 0.0` (diagnostic) | **`0.992x`** (`clock=499.3`, `js=166.5`, `odom=100.0 Hz`) | **PASS** |

### 7.3 Standing Validation Diagnostic Plot

![Phase 5 Gazebo Fortress Standing & Contact Physics Validation](validation/phase5_standing_check.png)
