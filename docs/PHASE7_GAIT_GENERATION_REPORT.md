# Phase 7: Parametric Gait Generation, Cycloidal Swing Kinematics & Static/Dynamic Stability Report

> **Scope:** Complete first-principles locomotion theory, trajectory mathematics, support-polygon stability analysis, and verification summary for the `quadruped_gait_controller` package of **Dingo-X** (12-DOF Adaptive Quadruped, ROS 2 Humble + Gazebo Fortress 6.18).  
> **Single Source of Truth:** Locked verbatim to [`ARCHITECTURE_CONTRACT.md`](ARCHITECTURE_CONTRACT.md) and [`src/quadruped_bringup/config/dingo_x_params.yaml`](../src/quadruped_bringup/config/dingo_x_params.yaml).  
> **Coordinate Convention:** ROS **REP-103** (`+X` Forward, `+Y` Left, `+Z` Up; right-hand rule rotations); canonical leg order `[0: fl, 1: fr, 2: rl, 3: rr]`; nominal standing foot plane $z_{\text{nom}} = -(H_{\text{nom}} - r_{\text{foot}}) = -0.2010\ \text{m}$; crouch plane $z_{\text{crouch}} = -(H_{\text{crouch}} - r_{\text{foot}}) = -0.1310\ \text{m}$.

---

## 1. Gait Timing Kinematics & Operating Envelope

### 1.1 Fundamental Gait Parameters & Closed-Form Relationships

A periodic quadruped gait is completely characterized by its **cycle frequency** $f$ (Hz), **duty factor** $\beta \in (0, 1)$, **per-leg phase offsets** $\Delta\phi_i \in [0, 1)$ ($i \in \{0,1,2,3\}$), **step clearance** $h_{\text{step}}$ (m), and commanded planar torso twist $\mathbf{v}_{\text{cmd}} = [v_x, v_y, \omega_z]^T$:

| Quantity | Symbol | Closed-Form Expression | Physical Meaning |
| :--- | :---: | :---: | :--- |
| Gait cycle period | $T$ | $T = \dfrac{1}{f}$ | Total duration of one complete stance + swing cycle (s) |
| Stance duration | $T_{\text{st}}$ | $T_{\text{st}} = \beta\, T = \dfrac{\beta}{f}$ | Time each foot remains on the ground propelling the torso (s) |
| Swing duration | $T_{\text{sw}}$ | $T_{\text{sw}} = (1 - \beta)\, T = \dfrac{1 - \beta}{f}$ | Time each foot is airborne advancing to the next foothold (s) |
| Translational stride length | $S$ | $S = \|\mathbf{v}\|\, T_{\text{st}} = \dfrac{\beta}{f}\,\|\mathbf{v}\|$ | Ground-contact sweep distance per step (m) |
| Maximum workspace-safe speed | $v_{\max}$ | $v_{\max} = \dfrac{S_{\max}}{T_{\text{st}}} = \dfrac{f\, S_{\max}}{\beta}$ | Peak torso speed before stride saturates at $S_{\max}$ (m/s) |
| Average stance legs on ground | $\bar{N}_{\text{st}}$ | $\bar{N}_{\text{st}} = 4\beta$ | Mean number of supporting feet (`3.0` for Crawl, `2.0` for Trot) |
| Mean swing-to-stance speed ratio | $\kappa$ | $\kappa = \dfrac{T_{\text{st}}}{T_{\text{sw}}} = \dfrac{\beta}{1 - \beta}$ | Swing foot must travel $\kappa\times$ faster than ground speed (`3.0` Crawl, `1.0` Trot) |

Notice the fundamental locomotion trade-off captured by $S = \frac{\beta}{f} v$ and $\kappa = \frac{\beta}{1-\beta}$:
1. **Increasing duty factor $\beta$** (e.g., `0.50 → 0.75`) increases the number of supporting feet ($2 \to 3$, enabling static stability), **but** shrinks swing duration $T_{\text{sw}} = (1-\beta)/f$, forcing the swing leg to recover $3\times$ faster ($\kappa = 3$) for a given body velocity. Consequently, static crawl operates at lower frequency ($f = 0.65\ \text{Hz}$) and lower body speed so swing joint rates stay comfortably inside the Feetech `STS3250` no-load limit (`7.87 rad/s`).
2. **Increasing gait frequency $f$** shortens stride length $S = \beta v / f$ at fixed speed $v$ (keeping foot sweeps closer to the hip center and reducing knee/hip ROM excursion), **but** increases vertical swing velocity ($\propto f\, h_{\text{step}} / (1 - \beta)$) and inertial swing torques.

### 1.2 Normalized Phase Scheduler

At simulation or wall timestep $\Delta t$ (`0.010 s` at `100 Hz`), the master cycle phase $\phi \in [0, 1)$ advances monotonically:
$$\phi(t + \Delta t) = \big(\phi(t) + f\,\Delta t\big) \bmod 1$$
Each leg $i \in \{\text{fl}, \text{fr}, \text{rl}, \text{rr}\}$ evaluates its local phase $\phi_i = (\phi + \Delta\phi_i) \bmod 1$ and splits the unit interval cleanly into stance and swing:
$$\begin{cases}
\text{Stance} \quad (\text{in\_stance}_i = \text{True}): & \phi_i < \beta, \qquad u_{\text{st}, i} = \dfrac{\phi_i}{\beta} \in [0, 1) \\[8pt]
\text{Swing} \quad (\text{in\_stance}_i = \text{False}): & \phi_i \ge \beta, \qquad u_{\text{sw}, i} = \dfrac{\phi_i - \beta}{1 - \beta} \in [0, 1)
\end{cases}$$

### 1.3 Locked Dingo-X Gait Operating Envelopes (`dingo_x_params.yaml`)

| Mode (`GaitState`) | Frequency $f$ (Hz) | Period $T$ (s) | Duty $\beta$ | $T_{\text{st}}$ (s) | $T_{\text{sw}}$ (s) | $S_{\max}$ (m) | $h_{\text{step}}$ (m) | Phase Offsets $\Delta\phi$ `[fl, fr, rl, rr]` | Foot Plane $z$ (m) |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| `MODE_STAND (0)` | `0.00` | — | `1.00` | $\infty$ | `0.000` | `0.00` | `0.000` | `[0, 0, 0, 0]` | `-0.2010` |
| `MODE_CRAWL (1)` | `0.65` | `1.5385` | `0.75` (`0.83` eff. w/ `0.08` 4-leg transfer) | `1.1538` (`1.2769` eff.) | `0.3846` (`0.2615` eff.) | `0.08` | `0.035` | `[0.50, 0.00, 0.75, 0.25]` (`rl→fl→rr→fr`) | `-0.2010` |
| `MODE_TROT (2)` | `1.60` | `0.6250` | `0.50` | `0.3125` | `0.3125` | `0.11` | `0.038` | `[0.00, 0.50, 0.50, 0.00]` | `-0.2010` |
| `MODE_CROUCH (3)` | `0.00` | — | `1.00` | $\infty$ | `0.000` | `0.00` | `0.000` | `[0, 0, 0, 0]` | `-0.1310` |
| `MODE_ESTOP (4)` | `0.00` | — | `1.00` | $\infty$ | `0.000` | `0.00` | `0.000` | Latched safe pose hold | Held |

*(In `MODE_TROT`, `v_max = 0.11 / 0.3125 = 0.352 m/s`, directly matching the contract `max_vx_mps: 0.35`. In `MODE_CRAWL`, `v_max = 0.08 / 1.1538 = 0.069 m/s` at default `0.65 Hz`.)*

---

## 2. $C^2$-Smooth Cycloidal Swing Trajectory Derivation

### 2.1 Motivation: Eliminating Impact Impulses & Torque Spikes

During stance ($u_{\text{st}} \in [0, 1)$), a foot travels smoothly at constant velocity $-\mathbf{v}_{\text{foot},i}$ relative to `base_link` from the anterior touchdown point $+\frac{1}{2}\mathbf{S}_i$ to the posterior liftoff point $-\frac{1}{2}\mathbf{S}_i$ along $z = z_{\text{nom}}$:
$$\mathbf{p}_{\text{st}, i}(u_{\text{st}}) = \mathbf{p}_{0, i} + \left(\frac{1}{2} - u_{\text{st}}\right)\mathbf{S}_i$$

At liftoff ($u_{\text{sw}} = 0$) and touchdown ($u_{\text{sw}} = 1$), naive triangular, parabolic, or half-sine ($\sin(\pi u)$) vertical trajectories possess non-zero vertical boundary velocities ($\dot{z}(0^+) > 0$, $\dot{z}(1^-) < 0$). Touching down with $\dot{z}(1^-) < 0$ produces an impulsive vertical ground reaction force $F_{\text{imp}} \propto m_{\text{leg}} |\dot{z}| / \Delta t_{\text{contact}}$, causing foot bounce, IMU attitude spikes, and instantaneous STS3250 torque surges.

### 2.2 Cycloidal Swing Basis Functions

Parameterizing the swing phase by $u = u_{\text{sw}} \in [0, 1]$ ($t = u\, T_{\text{sw}}$), the **cycloidal horizontal progression** is:
$$s(u) = u - \frac{\sin(2\pi u)}{2\pi}$$
Its derivatives with respect to normalized phase $u$ and physical time $t$ are:
$$\frac{ds}{du} = 1 - \cos(2\pi u), \qquad \frac{d^2 s}{du^2} = 2\pi \sin(2\pi u)$$
$$\dot{s}(t) = \frac{1 - \cos(2\pi u)}{T_{\text{sw}}}, \qquad \ddot{s}(t) = \frac{2\pi \sin(2\pi u)}{T_{\text{sw}}^2}$$

Evaluating at the liftoff ($u = 0$), mid-swing ($u = 0.5$), and touchdown ($u = 1$) boundaries confirms strict **$C^2$ zero-velocity and zero-acceleration continuity**:
* $s(0) = 0,\quad s(0.5) = 0.5,\quad s(1) = 1$
* $\dot{s}(0) = \dot{s}(1) = 0$ (zero horizontal scrub impulse at liftoff/touchdown), peak $\dot{s}(0.5) = \dfrac{2}{T_{\text{sw}}}$
* $\ddot{s}(0) = \ddot{s}(1) = 0$ (zero horizontal acceleration jump), extrema $\ddot{s}(0.25) = +\dfrac{2\pi}{T_{\text{sw}}^2}$, $\ddot{s}(0.75) = -\dfrac{2\pi}{T_{\text{sw}}^2}$

The horizontal swing coordinates interpolate smoothly from the posterior liftoff point $\mathbf{p}_{\text{liftoff},i} = \mathbf{p}_{0,i} - \frac{1}{2}\mathbf{S}_i$ to the anterior touchdown point $\mathbf{p}_{\text{touchdown},i} = \mathbf{p}_{0,i} + \frac{1}{2}\mathbf{S}_i$:
$$\mathbf{p}_{xy,\text{sw},i}(u) = \mathbf{p}_{0,xy,i} + \left(s(u) - \frac{1}{2}\right)\mathbf{S}_{xy,i}$$

For the **vertical clearance profile** $\Delta z_{\text{sw}}(u)$ reaching peak height $h_{\text{step}}$ at mid-swing ($u = 0.5$), `gait_generator.py` implements the symmetric cycloidal lift profile (`cycloidal_vertical`):
$$\Delta z_{\text{sw}}(u) = h_{\text{step}}\,\frac{1 - \cos(2\pi u)}{2}, \qquad \dot{z}_{\text{sw}}(t) = \frac{\pi h_{\text{step}}}{T_{\text{sw}}}\sin(2\pi u), \qquad \ddot{z}_{\text{sw}}(t) = \frac{2\pi^2 h_{\text{step}}}{T_{\text{sw}}^2}\cos(2\pi u)$$
Evaluating at the liftoff ($u = 0$), mid-swing ($u = 0.5$), and touchdown ($u = 1$) boundaries verifies:
* **Zero height at ground contact:** $\Delta z_{\text{sw}}(0) = \Delta z_{\text{sw}}(1) = 0$
* **Peak foot clearance at mid-swing:** $\Delta z_{\text{sw}}(0.5) = h_{\text{step}}$ (`38 mm` Trot, `35 mm` Crawl)
* **Zero vertical velocity at liftoff & touchdown ($C^1$):** $\dot{z}_{\text{sw}}(0) = \dot{z}_{\text{sw}}(1) = 0$, completely eliminating vertical impact velocity impulses and foot chatter on touchdown!
* Paired with the $C^2$-smooth horizontal cycloid $s(u) = u - \sin(2\pi u)/(2\pi)$ ($\dot{s}(0)=\dot{s}(1)=0$, $\ddot{s}(0)=\ddot{s}(1)=0$), both horizontal and vertical swing transitions are completely impulse-free.

### 2.3 Actuator Speed Envelope Verification

Through the analytical leg Jacobian $\mathbf{J}(\mathbf{q})$ from Phase 6, the required serial joint velocity vector is $\dot{\mathbf{q}} = \mathbf{J}(\mathbf{q})^{-1}\dot{\mathbf{p}}_{\text{foot}}^{\text{hip}}$. For Dingo-X's nominal trot ($f = 1.6\ \text{Hz}$, $T_{\text{sw}} = 0.3125\ \text{s}$, $S = 0.05\text{–}0.10\ \text{m}$, $h_{\text{step}} = 0.038\ \text{m}$), peak foot speed occurs near mid-swing ($u = 0.5$) and maps to serial HFE/KFE rates strictly below the Feetech `STS3250` no-load limit of **`7.87 rad/s`** while maintaining the 4-bar pushrod transmission angle strictly within **`35° ≤ γ ≤ 145°`**.

---

## 3. Omni-Directional & Yaw-Arc Foothold Kinematics

### 3.1 Rigid-Body Foot Velocity Field in `base_link`

Under a commanded planar body twist $\mathbf{v}_{\text{cmd}} = [v_x,\ v_y,\ \omega_z]^T$ in REP-103 (`+X` forward, `+Y` left, `+\omega_z` CCW yaw about `+Z`), a ground-fixed contact point located at nominal foothold $\mathbf{p}_{0,i} = [x_{0,i},\ y_{0,i},\ z_{\text{nom}}]^T$ moves relative to the torso at velocity $-\mathbf{v}_{i}$, where the forward stride velocity vector for leg $i$ is:
$$\mathbf{v}_i = \begin{bmatrix} v_x \\ v_y \\ 0 \end{bmatrix} + \begin{bmatrix} 0 \\ 0 \\ \omega_z \end{bmatrix} \times \begin{bmatrix} x_{0,i} \\ y_{0,i} \\ 0 \end{bmatrix} = \begin{bmatrix} v_x - \omega_z\, y_{0,i} \\ v_y + \omega_z\, x_{0,i} \\ 0 \end{bmatrix}$$

With Dingo-X nominal footholds $\mathbf{p}_{0,i} = [x_{\text{sign},i}\cdot 0.11165,\ y_{\text{sign},i}\cdot (0.0610 + 0.0520),\ -0.2010]^T = [\pm 0.11165,\ \pm 0.1130,\ -0.2010]^T\ \text{m}$ (radius $R_0 = \sqrt{0.11165^2 + 0.1130^2} = 0.15886\ \text{m}$ from the torso vertical axis), the exact finite-rotation **yaw-arc foothold sweep** over stance duration $T_{\text{st}}$ rotates each foothold by half-angle $\pm \frac{1}{2}\Delta\psi = \pm \frac{1}{2}\omega_z T_{\text{st}}$:
$$\mathbf{p}_{\text{touchdown},i}^{\text{xy}} = \mathbf{R}_z\!\left(+\frac{\omega_z T_{\text{st}}}{2}\right)\mathbf{p}_{0,i}^{\text{xy}} + \frac{T_{\text{st}}}{2}\begin{bmatrix} v_x \\ v_y \end{bmatrix}, \qquad \mathbf{p}_{\text{liftoff},i}^{\text{xy}} = \mathbf{R}_z\!\left(-\frac{\omega_z T_{\text{st}}}{2}\right)\mathbf{p}_{0,i}^{\text{xy}} - \frac{T_{\text{st}}}{2}\begin{bmatrix} v_x \\ v_y \end{bmatrix}$$
During stance ($u_{\text{st}} \in [0, 1)$), rotating continuously by $\psi(u_{\text{st}}) = (\frac{1}{2} - u_{\text{st}})\omega_z T_{\text{st}}$ traces an exact circular arc around the instantaneous center of rotation (ICR) rather than a secant chord, eliminating parasitic radial tire-scrub forces on the compliant TPU foot spheres.

### 3.2 Directional Sweep Sign Verification Matrix

| Locomotion Command | Input Twist $(v_x, v_y, \omega_z)$ | `fl` (`+x,+y`) Stance Sweep | `fr` (`+x,-y`) Stance Sweep | `rl` (`-x,+y`) Stance Sweep | `rr` (`-x,-y`) Stance Sweep | Physical Body Motion |
| :--- | :---: | :---: | :---: | :---: | :---: | :--- |
| **Forward** | $(+v_x, 0, 0)$ | $-X$ | $-X$ | $-X$ | $-X$ | Torso advances `+X` |
| **Backward** | $(-v_x, 0, 0)$ | $+X$ | $+X$ | $+X$ | $+X$ | Torso retreats `-X` |
| **Lateral Left** | $(0, +v_y, 0)$ | $-Y$ | $-Y$ | $-Y$ | $-Y$ | Torso strafes `+Y` |
| **Turn-in-Place (CCW)** | $(0, 0, +\omega_z)$ | `+X, -Y` | `-X, -Y` | `+X, +Y` | `-X, +Y` | Left vs. right opposite $X$; front vs. rear opposite $Y$ $\to$ `+Yaw` (CCW) |
| **Walk-in-Place** | $(0, 0, 0)$ | `0` (`z` lifts) | `0` (`z` lifts) | `0` (`z` lifts) | `0` (`z` lifts) | Rhythmic diagonal stepping with zero horizontal drift |

Every per-leg stride displacement $\mathbf{S}_i$ is clamped smoothly to $\|\mathbf{S}_i\| \le S_{\max}$ (`0.11 m` Trot, `0.08 m` Crawl) so combined forward + lateral + yaw commands never drive any leg outside the singularity-free analytical IK workspace.

---

## 4. Static Crawl ($\beta = 0.75$) vs. Dynamic Trot ($\beta = 0.50$) Stability Analysis

### 4.1 Static Crawl: Support-Polygon Geometry & CoM-Sway Compensation

A quadruped gait is **statically stable** if and only if the vertical projection of the robot's Center of Mass $\mathbf{c}_{xy} = (x_{\text{CoM}}, y_{\text{CoM}})$ lies strictly inside the convex hull $\mathcal{P}_{\text{st}}$ of all stance feet at every instant, with positive signed **static stability margin** (McGhee–Frank criterion):
$$d_{\text{margin}}(t) = \min_{e \in \partial \mathcal{P}_{\text{st}}(t)} \operatorname{dist}\!\big(\mathbf{c}_{xy}(t),\, e\big) > 0$$

With duty factor $\beta = 0.75$ and $0.25$ phase separation between the 4 legs, at most **one leg is in swing at any time** ($\sum_{i=0}^{3} \text{in\_stance}_i \ge 3$), so the active support polygon is always a **3-leg triangle** (or the full 4-leg rectangle during brief transition instants).

#### Why Uncompensated Crawl Has Zero Stability Margin
Consider Dingo-X's nominal rectangular stance footprint of half-length $a = 0.11165\ \text{m}$ and half-width $b = 0.1130\ \text{m}$:
* Lifting any single leg (e.g., `fl` at $(+a, +b)$) leaves the active support triangle formed by `fr` $(+a, -b)$, `rl` $(-a, +b)$, and `rr` $(-a, -b)$.
* The hypotenuse connecting `fr` and `rl` passes directly through the geometric origin $(0, 0)$!
* Consequently, without body CoM sway, the torso CoM $(0.0004, 0.0)\ \text{m}$ sits **directly on the triangle boundary** ($d_{\text{margin}} \approx 0\ \text{mm}$), causing the robot to tip diagonally toward the lifted corner immediately upon liftoff!

#### Analytical CoM-Sway Compensation
To guarantee a generous positive static stability margin ($d_{\text{margin}} > 10\ \text{mm}$) throughout the entire crawl cycle, the gait generator applies a smooth periodic **CoM sway trajectory** $\mathbf{c}_{\text{sway}}(\phi) = [x_{\text{sway}}(\phi),\, y_{\text{sway}}(\phi)]^T$ in world/ground coordinates — implemented equivalently in `base_link` by offsetting all four foot targets by $-\mathbf{c}_{\text{sway}}(\phi)$:
$$\mathbf{p}_{\text{foot}, i}^{\text{base}}(\phi) = \mathbf{p}_{\text{foot,nom}, i}^{\text{base}}(\phi) - \begin{bmatrix} x_{\text{sway}}(\phi) \\ y_{\text{sway}}(\phi) \\ 0 \end{bmatrix}$$

When leg $k$ lifts, the diagonally opposite stance leg is $k_{\text{opp}} = 3 - k$ (with sign $(x_{\text{opp}}, y_{\text{opp}})$) and the remaining two stance feet form the support triangle's hypotenuse diagonal with midpoint $\mathbf{m}_{\text{diag}}$. `gait_generator.py` shifts the torso CoM to $\mathbf{c}_{\text{sway}} = \mathbf{m}_{\text{diag}} + [x_{\text{opp}} A_x,\ y_{\text{opp}} A_y]^T$ with locked amplitudes **`A_x = 12.0 mm`** and **`A_y = 22.0 mm`**, preceded by a **`0.08`-phase 4-leg double-support weight-transfer window** (`effective_crawl_duty_factor = 0.83`) using a $C^1$ cosine blend (`w(u) = 0.5*(1 - cos(π u))`). For the hypotenuse connecting $(-a, +b)$ and $(+a, -b)$, the perpendicular distance to the diagonal edge is:
$$d_{\text{diag}} = \frac{b\,A_x + a\,A_y}{\sqrt{a^2 + b^2}} = \frac{0.1130\cdot 0.012 + 0.11165\cdot 0.022}{0.15886} = 24.0\ \text{mm} \gg 10\ \text{mm}$$
Using the McGhee–Frank optimal creeping wave order `rl (2) → fl (0) → rr (3) → fr (1)` (`crawl_phase_offsets = (0.50, 0.00, 0.75, 0.25)`), lateral CoM reversal occurs only once per half-cycle while guaranteeing **`min d_margin = 23.27 mm`** across the full forward crawl cycle!

```text
   Top-Down Support Polygon (Crawl, FL in Swing)
                  +X (Forward)
                       ^
        FL (SWING) o   |   * FR (+111.7, -113.0 mm)
                       |  /|
                       | / |   Active 3-Leg Support Triangle:
   +Y (Left) <---------+---+   {FR, RL, RR}
                      /|   |
                     / | x | <-- Shifted CoM (-dx, -dy)
                    /  |   |     strictly inside triangle
        RL         *---+---+     with d_margin > 10 mm
  (-111.7, +113.0)         * RR (-111.7, -113.0 mm)
```

### 4.2 Dynamic Trot ($\beta = 0.50$): Line-of-Support Dynamics

In `MODE_TROT` ($\beta = 0.50$, $f = 1.6\ \text{Hz}$, $T_{\text{sw}} = 0.3125\ \text{s}$), diagonal pairs alternate strictly in anti-phase:
* **Pair A (`fl`, `rr`):** $\Delta\phi_0 = \Delta\phi_3 = 0.00$
* **Pair B (`fr`, `rl`):** $\Delta\phi_1 = \Delta\phi_2 = 0.50$

At any instant during trot, only two diagonally opposite feet support the robot, collapsing the static support polygon to a **zero-area line segment** ($d_{\text{margin}} = 0$). Dynamic stability is maintained because:
1. **Centered Diagonal Support Line:** Because the Dingo-X nominal CoM lies within `< 1.5 mm` of the geometric centroid of all four HAA pivots, both diagonal support lines (`fl–rr` and `fr–rl`) pass directly beneath the CoM, minimizing roll/pitch gravitational tipping moments.
2. **Fast Alternating Recovery vs. Inverted-Pendulum Time Constant:** The linear inverted-pendulum natural time constant at $H_{\text{nom}} = 0.215\ \text{m}$ is:
   $$\tau_{\text{LIP}} = \sqrt{\frac{H_{\text{nom}}}{g}} = \sqrt{\frac{0.215}{9.81}} = 0.148\ \text{s}$$
   Switching diagonal support every $T_{\text{sw}} = 0.3125\ \text{s}$ intercepts incipient roll/pitch perturbations on the opposing diagonal before attitude diverges, yielding symmetric, low-amplitude roll/pitch oscillations (`< 15°`) even open-loop on flat terrain prior to Phase 8 IMU PID body-leveling!

---

## 5. Smooth Mode Transitions, Safety Interlocks & ROS 2 Integration

To protect physical `STS3250` gears and prevent simulation contact impulses when switching between `STAND`, `CRAWL`, `TROT`, `CROUCH`, and `ESTOP`:
1. **Smooth Transition Blending:** Every mode transition (e.g., `STAND → TROT → CRAWL → CROUCH → STAND`) smoothly interpolates foot targets from the pre-transition snapshot to the target gait trajectory over a finite blend window so per-tick foot displacement obeys $\max \|\Delta \mathbf{p}_i\| < 8\ \text{mm}$ per `10 ms` tick (`100 Hz`), keeping instantaneous joint velocities safely inside `7.87 rad/s`.
2. **Velocity Command Dead-Man Watchdog:** `gait_controller_node` monitors the age of `/cmd_vel` messages; if no message arrives within `cmd_vel_timeout_s` (`1.0 s`), commanded velocity decays safely to `(0, 0, 0)` (preventing runaway locomotion on teleop drop).
3. **E-Stop & Reset Services:** `/quadruped/emergency_stop` (`std_srvs/SetBool`) latches `MODE_ESTOP`, holding the safe pose until explicitly cleared; `/quadruped/reset_pose` (`std_srvs/Trigger`) smoothly returns all four feet to nominal stand (`z = -0.201 m`).
4. **Phase 9 Reflex Hook:** `gait_controller_node` subscribes to `/quadruped/foot_contacts` (`FootContacts`) and integrates per-leg `z_reflex_offset` into `FootTargets` without altering the Phase 7 nominal interface contract.

---

## 6. Verification Summary

> **Status: PASS (Offline `18/18 pytest` + `4/4` checks + Live Headless Gazebo Fortress 5-Scenario Locomotion Verified)** — Generated verbatim by `docs/validation/validate_phase7_gaits.py` and logged to `docs/validation/phase7_gait_report.json`.

### 6.1 Offline Gait Generator & Kinematics Integration (`test_gait_generator.py` & Part 1)

| Verification Gate | Requirement / Threshold | Measured Result | Status |
| :--- | :--- | :---: | :---: |
| `STAND` & `CROUCH` exact foot heights | `z_stand = -0.2010 m`, `z_crouch = -0.1310 m` | `z_stand = -0.201000 m`, `z_crouch = -0.131000 m` (E-STOP freeze verified) | **PASS** |
| `TROT` diagonal sync & cycloidal swing | `fl==rr`, `fr==rl` (`Δφ=0.50`), `β=0.50`, `z(0)=z(1)=0`, `ż(0)=ż(1)=0`, peak `h_step` | Exact diagonal sync, `β=0.50`, `z(0)=z(1)=0`, `ż(0)=ż(1)=0`, peak `38.0 mm` at `u=0.5` | **PASS** |
| `CRAWL` 3-leg support & stability margin | `β=0.75`, `sum(in_stance) >= 3`, sequential 4-leg wave, `d_margin > 10 mm` | `min stance = 3`, `rl→fl→rr→fr` wave, `min d_margin = 23.27 mm` (`> 10 mm`) | **PASS** |
| Omni-directional & yaw-arc kinematics | `+vx`, `-vx`, `+vy`, `+wz` (opp. L/R X & F/R Y), walk-in-place (`v=0` w/ lift) | All 5 motion directions + exact L/R X & F/R Y yaw-arc signs verified | **PASS** |
| Smooth mode transitions (`100 Hz`) | `STAND→TROT→CRAWL→CROUCH→STAND`: `max |Δp| < 8 mm` / `10 ms` tick | `max |Δp| = 6.45 mm` per `10 ms` tick (`< 8.0 mm`, `0.35 s` C1 cosine blend) | **PASS** |
| Full Crawl + Trot IK & 4-bar integration | `100%` reachable, strict ROM, `max(|dq/dt|) <= 7.87 rad/s`, `35° <= γ <= 145°` | `100%` reachable, `max |dq/dt| = 5.006 rad/s` (`trot=4.070`), `γ ∈ [72.16°, 100.88°]` | **PASS** |

### 6.2 Live Headless Gazebo Fortress 5-Scenario Locomotion Validation (Part 2)

| # | Scenario (`sim.launch.py`, flat world) | Command | Duration (sim) | Acceptance Gate | Measured Result | Status |
| :-: | :--- | :--- | :---: | :--- | :---: | :---: |
| 1 | **Trot Forward** | `MODE_TROT`, `vx = +0.16 m/s` | `6.0 s` | `Δx > +0.35 m`, `|r|,|p| < 15°`, `min z > 0.15 m` | **`Δx = +0.448 m`**, `max|r|=8.40°`, `max|p|=7.91°`, `min z=0.2098 m` | **PASS** |
| 2 | **Trot Backward** | `MODE_TROT`, `vx = -0.14 m/s` | `4.0 s` | `Δx < -0.20 m`, `|r|,|p| < 15°`, `min z > 0.15 m` | **`Δx = -0.436 m`**, `max|r|=3.37°`, `max|p|=3.37°`, `min z=0.2116 m` | **PASS** |
| 3 | **Trot Turn-in-Place** | `MODE_TROT`, `wz = +0.55 rad/s` | `4.0 s` | `Δyaw > +0.60 rad (>34°)`, upright | **`Δyaw = +1.893 rad (+108.4°)`**, `max|r|=6.35°`, `max|p|=5.96°`, `min z=0.2092 m` | **PASS** |
| 4 | **Trot Walk-in-Place** | `MODE_TROT`, `v = 0` | `2.5 s` | Rhythmic diagonal contact, `|Δx|,|Δy| < 0.15 m` | **`drift = (-5, -15) mm`**, contacts `[7,7,14,16]`, `max|r|=4.77°`, `min z=0.2103 m` | **PASS** |
| 5 | **Crawl Forward** | `MODE_CRAWL`, `vx = +0.06 m/s` | `6.0 s` | `Δx > +0.12 m`, `|r|,|p| < 10°`, `min z > 0.17 m` | **`Δx = +0.355 m`**, `max|r|=1.88°`, `max|p|=1.96°`, `min z=0.2147 m` | **PASS** |

![Phase 7 Offline Gait Trajectories, Phase Diagram & Joint Velocity Envelope](validation/phase7_gait_trajectories.png)

![Phase 7 Live Gazebo Fortress 5-Scenario Locomotion Validation](validation/phase7_gazebo_locomotion.png)

*Artifacts generated by Phase 7 verification:*
* Unit Test Suite: [`src/quadruped_gait_controller/test/test_gait_generator.py`](../src/quadruped_gait_controller/test/test_gait_generator.py)
* Validation & Plotting Script: [`docs/validation/validate_phase7_gaits.py`](validation/validate_phase7_gaits.py)
* Offline 3-Panel Trajectory & Kinematics Figure: [`docs/validation/phase7_gait_trajectories.png`](validation/phase7_gait_trajectories.png)
* Live Gazebo 3-Panel Locomotion Figure: [`docs/validation/phase7_gazebo_locomotion.png`](validation/phase7_gazebo_locomotion.png)
* Machine-Readable Validation Report: [`docs/validation/phase7_gait_report.json`](validation/phase7_gait_report.json)
