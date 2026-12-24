# Phase 6: Analytical 3-DOF Leg Kinematics, SE(3) Body-Pose Transform & Coaxial 4-Bar Linkage Derivation

> **Scope:** Complete first-principles mathematical derivation for the `quadruped_kinematics` package of **Dingo-X** (12-DOF Adaptive Quadruped, ROS 2 Humble + Gazebo Fortress 6.18).  
> **Single Source of Truth:** Locked verbatim to [`ARCHITECTURE_CONTRACT.md`](ARCHITECTURE_CONTRACT.md) and [`cad/specs/dingo_x_cad_params.yaml`](../cad/specs/dingo_x_cad_params.yaml).  
> **Coordinate Convention:** ROS **REP-103** (`+X` Forward, `+Y` Left, `+Z` Up; right-hand rule rotations); **All-Trailing-Knee (`<<`)** posture ($x_{\text{knee}} < 0$, $q_2 > 0$, $q_3 < 0$).

---

## 1. REP-103 Coordinate Frames & Kinematic Chain

### 1.1 Leg Ordering, Sign Conventions & Locked Constants

All 4-element arrays follow `[fl, fr, rl, rr]` and all 12-element joint arrays follow canonical proximal-to-distal order:
$$\mathbf{q}_{12} = \big[q_{\text{fl,haa}}, q_{\text{fl,hfe}}, q_{\text{fl,kfe}},\ q_{\text{fr,haa}}, q_{\text{fr,hfe}}, q_{\text{fr,kfe}},\ q_{\text{rl,haa}}, q_{\text{rl,hfe}}, q_{\text{rl,kfe}},\ q_{\text{rr,haa}}, q_{\text{rr,hfe}}, q_{\text{rr,kfe}}\big]^T$$

| Leg Index | Prefix | `x_sign` | `side` ($s_i$) | Hip Mount $\mathbf{p}_{\text{hip},i}^{\text{base}}$ (m) | Signed Hip Offset $l_1 = s_i L_1$ (m) |
| :---: | :---: | :---: | :---: | :---: | :---: |
| `0` | `fl` | $+1$ | $+1$ | $(+0.11165,\ +0.06100,\ 0.0)$ | $+0.0520$ |
| `1` | `fr` | $+1$ | $-1$ | $(+0.11165,\ -0.06100,\ 0.0)$ | $-0.0520$ |
| `2` | `rl` | $-1$ | $+1$ | $(-0.11165,\ +0.06100,\ 0.0)$ | $+0.0520$ |
| `3` | `rr` | $-1$ | $-1$ | $(-0.11165,\ -0.06100,\ 0.0)$ | $-0.0520$ |

| Constant | Symbol | Value | Physical Definition |
| :--- | :---: | :---: | :--- |
| Longitudinal hip spacing | $L_{\text{body},x}$ | `0.2233 m` | Front-to-rear HAA pivot distance ($\pm 0.11165\ \text{m}$) |
| Lateral HAA spacing | $W_{\text{body},y}$ | `0.1220 m` | Left-to-right HAA pivot distance ($\pm 0.06100\ \text{m}$) |
| Lateral hip offset | $L_1$ | `0.0520 m` | HAA roll axis to sagittal leg centerline |
| Thigh length | $L_2$ | `0.1300 m` | HFE pitch axis to KFE pitch axis |
| Shin length | $L_3$ | `0.1381 m` | KFE pitch axis to hemispherical foot sphere center |
| Foot sphere radius | $r_{\text{foot}}$ | `0.0140 m` | Compliant TPU/rubber hemisphere radius ($\varnothing 28.0\ \text{mm}$) |
| Nominal standing height | $H_{\text{nom}}$ | `0.2150 m` | Ground plane to `base_link` origin ($z_{\text{foot,nom}} = -0.2010\ \text{m}$) |
| Deep crouch height | $H_{\text{crouch}}$ | `0.1450 m` | Deep crouch recovery height ($z_{\text{foot,crouch}} = -0.1310\ \text{m}$) |
| HAA locked ROM | $[q_{1,\min}, q_{1,\max}]$ | `[-0.61, +0.61] rad` | $\pm 34.95^\circ$ about `+X` |
| HFE locked ROM | $[q_{2,\min}, q_{2,\max}]$ | `[-0.70, +1.57] rad` | $-40.1^\circ \dots +90.0^\circ$ about `+Y` |
| KFE locked ROM | $[q_{3,\min}, q_{3,\max}]$ | `[-2.53, -0.52] rad` | $-145.0^\circ \dots -29.8^\circ$ about `+Y` (strictly negative, `<<`) |

### 1.2 Kinematic Chain Diagrams

```mermaid
flowchart LR
    B["base_link (REP-103: +X fwd, +Y left, +Z up)"] -->|"HAA q1 (+X) at (±0.11165, ±0.0610, 0)"| H["<leg>_hip_link"]
    H -->|"HFE q2 (+Y) at (0, side*0.0520, 0)"| T["<leg>_thigh_link"]
    T -->|"KFE q3 (+Y) at (0, 0, -0.1300)"| S["<leg>_shin_link"]
    S -->|"Fixed at (0, 0, -0.1381)"| F["<leg>_foot_link (r_foot = 0.0140 m)"]
```

```text
  Sagittal Plane (X-Z, Left View: +X Right, +Z Up, +Y Out of Page)        Frontal Plane (Y-Z, Rear View: +Y Left, +Z Up)

             +Z                                                                          +Z
              ^                                                                           ^
              |                                                                           |
      O (HFE) o-------> +X (Forward)                                        +Y <---  HAA  o----(l1 = s*L1)----> O (HFE)
             / \  q2 > 0 (CCW about +Y -> backward -X)                                    |  \  q1 (+X)         |
            /   \                                                                         |   \                 |
        L2 /     |                                                                        v    \ d = -z'        | -z
          /      | H_nom - r_foot = 0.2010 m                                             -Z     \               |
   (KFE) o       |   (x_knee = -88.6 mm < 0)                                                     \              v
          \      |                                                                                o------------ o Foot (y, z)
        L3 \ q3 < 0 (CW about +Y -> forward +X)                                                       r_yz = sqrt(y^2 + z^2)
            \    |
             \   |
       Foot   o  v  Ground tangent at z = -H_nom = -0.2150 m
             (r = 14 mm)
```

---

## 2. Closed-Form Forward Kinematics (FK)

### 2.1 Elementary Rotations & Zero-Pose Convention

At zero joint angles $\mathbf{q} = [0, 0, 0]^T$, each leg hangs vertically downward along $-Z$. Using standard right-handed REP-103 rotation matrices:
$$\mathbf{R}_x(q_1) = \begin{bmatrix} 1 & 0 & 0 \\ 0 & c_1 & -s_1 \\ 0 & s_1 & c_1 \end{bmatrix}, \qquad \mathbf{R}_y(\theta) = \begin{bmatrix} \cos\theta & 0 & \sin\theta \\ 0 & 1 & 0 \\ -\sin\theta & 0 & \cos\theta \end{bmatrix}$$
where $c_1 = \cos q_1$, $s_1 = \sin q_1$, $c_2 = \cos q_2$, $s_2 = \sin q_2$, $c_{23} = \cos(q_2 + q_3)$, and $s_{23} = \sin(q_2 + q_3)$.

Rotating a downward link vector $[0, 0, -L]^T$ about $+Y$ yields:
$$\mathbf{R}_y(\theta)\begin{bmatrix} 0 \\ 0 \\ -L \end{bmatrix} = \begin{bmatrix} -L\sin\theta \\ 0 \\ -L\cos\theta \end{bmatrix}$$
Consequently, $q_2 > 0$ sweeps the thigh backward ($-X$, trailing knee `<<`), and $q_3 < 0$ flexes the shin forward ($+X$) back underneath the hip.

### 2.2 Homogeneous Transform Chain (`hip_link` $\to$ `foot_link`)

Let $l_1 = s L_1$ with $s = +1$ for left legs (`fl`, `rl`) and $s = -1$ for right legs (`fr`, `rr`). In the hip-rotated frame (after $\mathbf{R}_x(q_1)$ has been factored out):

1. **HFE pivot (thigh origin):** $\mathbf{p}_{\text{hfe}}' = [0,\ l_1,\ 0]^T$
2. **KFE pivot (knee position):**
   $$\mathbf{p}_{\text{knee}}' = \begin{bmatrix} 0 \\ l_1 \\ 0 \end{bmatrix} + \mathbf{R}_y(q_2)\begin{bmatrix} 0 \\ 0 \\ -L_2 \end{bmatrix} = \begin{bmatrix} -L_2 s_2 \\ l_1 \\ -L_2 c_2 \end{bmatrix}$$
3. **Foot sphere center in rotated sagittal frame:**
   $$\mathbf{p}' = \begin{bmatrix} x' \\ y' \\ z' \end{bmatrix} = \mathbf{p}_{\text{knee}}' + \mathbf{R}_y(q_2 + q_3)\begin{bmatrix} 0 \\ 0 \\ -L_3 \end{bmatrix} = \begin{bmatrix} -L_2 s_2 - L_3 s_{23} \\ l_1 \\ -L_2 c_2 - L_3 c_{23} \end{bmatrix}$$

Applying the HAA roll rotation $\mathbf{R}_x(q_1)$ gives the closed-form foot sphere center in `<leg>_hip_link` frame:
$$\mathbf{p}_{\text{foot}}^{\text{hip}}(\mathbf{q}) = \mathbf{R}_x(q_1)\mathbf{p}' = \begin{bmatrix} -L_2 s_2 - L_3 s_{23} \\ l_1 c_1 - z' s_1 \\ l_1 s_1 + z' c_1 \end{bmatrix} = \begin{bmatrix} -L_2 s_2 - L_3 s_{23} \\ l_1 c_1 + (L_2 c_2 + L_3 c_{23}) s_1 \\ l_1 s_1 - (L_2 c_2 + L_3 c_{23}) c_1 \end{bmatrix}$$

Similarly, the knee position in `<leg>_hip_link` frame is $\mathbf{p}_{\text{knee}}^{\text{hip}}(\mathbf{q}) = \mathbf{R}_x(q_1)\mathbf{p}_{\text{knee}}'$, and the foot sphere center in `base_link` frame is:
$$\mathbf{p}_{\text{foot}, i}^{\text{base}}(\mathbf{q}_i) = \mathbf{p}_{\text{hip}, i}^{\text{base}} + \mathbf{p}_{\text{foot}, i}^{\text{hip}}(\mathbf{q}_i)$$

### 2.3 Nominal Standing Pose Verification ($H_{\text{nom}} = 0.2150\ \text{m}$)

Evaluating at exact double-precision nominal standing angles $\mathbf{q}_{\text{nom}} = [0.0,\ +0.750243,\ -1.447121]^T\ \text{rad}$ ($[0.00^\circ,\ +42.99^\circ,\ -82.91^\circ]$):
* **Knee position (`hip_link`):** $x_{\text{knee}} = -0.1300 \sin(0.750243) = -0.088643\ \text{m} = -88.6\ \text{mm} < 0$ (strictly trailing knee `<<`), $z_{\text{knee}} = -0.095092\ \text{m}$.
* **Foot sphere center (`hip_link`):** $\mathbf{p}_{\text{foot}}^{\text{hip}} = [0.000000,\ s \cdot 0.052000,\ -0.201000]^T\ \text{m}$.
* **Ground contact tangent:** $z_{\text{ground}} = z_{\text{foot}} - r_{\text{foot}} = -0.2010 - 0.0140 = -0.2150\ \text{m} = -H_{\text{nom}}$.

---

## 3. Closed-Form 3-DOF Analytical Inverse Kinematics (IK)

Given a target foot sphere center $\mathbf{p} = [x, y, z]^T$ expressed in `<leg>_hip_link` frame and leg lateral sign $s \in \{+1, -1\}$ ($l_1 = s L_1$):

### Step 1: Frontal-Plane ($Y$–$Z$) Decoupling for HAA ($q_1$)

From the $y$ and $z$ FK equations:
$$y = l_1 c_1 - z' s_1, \qquad z = l_1 s_1 + z' c_1$$
Summing their squares eliminates $q_1$:
$$y^2 + z^2 = l_1^2 + (z')^2$$
Because the leg extends downward in the rotated sagittal plane ($z' < 0$), define the positive sagittal reach depth $d = -z'$:
$$d = \sqrt{y^2 + z^2 - L_1^2} > 0$$
This immediately defines the frontal-plane **lateral dead-zone cylinder** $y^2 + z^2 < L_1^2$, which is physically unreachable because the foot lies at perpendicular distance $L_1$ from the HAA axis.

Substituting $z' = -d$ gives the linear system:
$$y = l_1 c_1 + d s_1, \qquad -z = d c_1 - l_1 s_1$$
Setting $R_{yz} = \sqrt{y^2 + z^2} = \sqrt{l_1^2 + d^2}$ and $\alpha = \operatorname{atan2}(l_1, d)$ so that $l_1 = R_{yz}\sin\alpha$ and $d = R_{yz}\cos\alpha$:
$$y = R_{yz}\sin(q_1 + \alpha), \qquad -z = R_{yz}\cos(q_1 + \alpha)$$
Taking the four-quadrant arctangent yields the exact closed-form HAA angle valid identically for both left ($s = +1$) and right ($s = -1$) legs:
$$q_1 = \operatorname{atan2}(y,\ -z) - \operatorname{atan2}(l_1,\ d)$$

### Step 2: Sagittal-Plane ($X$–$Z'$) Law of Cosines for KFE ($q_3$)

In the rotated sagittal plane, the target coordinates are $(x, -d)$ with:
$$-x = L_2 s_2 + L_3 s_{23}, \qquad d = L_2 c_2 + L_3 c_{23}$$
Squaring and summing eliminates $q_2$ via the Law of Cosines:
$$r^2 = x^2 + d^2 = L_2^2 + L_3^2 + 2 L_2 L_3 \cos q_3 \implies \cos q_3 = \frac{x^2 + d^2 - L_2^2 - L_3^2}{2 L_2 L_3}$$
Reachability in the sagittal annulus requires:
$$|L_3 - L_2| \le r \le L_2 + L_3 \qquad (0.0081\ \text{m} \le r \le 0.2681\ \text{m})$$
Two elbow/knee branches satisfy $\cos q_3$: $q_3 < 0$ (trailing knee `<<`, $x_{\text{knee}} < 0$) and $q_3 > 0$ (leading knee `>>`). Dingo-X locks the **all-trailing-knee branch**:
$$q_3 = -\arccos\!\left(\operatorname{clip}\!\left(\frac{r^2 - L_2^2 - L_3^2}{2 L_2 L_3},\ -1,\ 1\right)\right) \in (-\pi,\ 0]$$

### Step 3: Exact HFE Pitch Angle ($q_2$)

Expanding $s_{23} = s_2 c_3 + c_2 s_3$ and $c_{23} = c_2 c_3 - s_2 s_3$ in the sagittal equations:
$$-x = (L_2 + L_3 c_3) s_2 + (L_3 s_3) c_2, \qquad d = (L_2 + L_3 c_3) c_2 - (L_3 s_3) s_2$$
Define:
$$\phi = \operatorname{atan2}(-x,\ d), \qquad \beta = \operatorname{atan2}\!\big(L_3 \sin q_3,\ L_2 + L_3 \cos q_3\big)$$
Since $\sqrt{(L_2 + L_3 c_3)^2 + (L_3 s_3)^2} = r$, we have $-x = r \sin(q_2 + \beta)$ and $d = r \cos(q_2 + \beta)$, giving the unique closed-form HFE angle:
$$q_2 = \operatorname{atan2}(-x,\ d) - \operatorname{atan2}\!\big(L_3 \sin q_3,\ L_2 + L_3 \cos q_3\big)$$

---

## 4. Analytical $3 \times 3$ Foot Jacobian $\mathbf{J}(\mathbf{q})$

Differentiating $\mathbf{p}_{\text{foot}}^{\text{hip}}(\mathbf{q})$ with respect to $\mathbf{q} = [q_1, q_2, q_3]^T$ yields the exact linear velocity Jacobian $\dot{\mathbf{p}}_{\text{foot}}^{\text{hip}} = \mathbf{J}(\mathbf{q})\,\dot{\mathbf{q}}$:

Let $z' = -L_2 c_2 - L_3 c_{23}$, $\frac{\partial x}{\partial q_2} = z'$, $\frac{\partial x}{\partial q_3} = -L_3 c_{23}$, $\frac{\partial z'}{\partial q_2} = L_2 s_2 + L_3 s_{23}$, and $\frac{\partial z'}{\partial q_3} = L_3 s_{23}$. Then:
$$\mathbf{J}(\mathbf{q}) = \frac{\partial \mathbf{p}_{\text{foot}}^{\text{hip}}}{\partial \mathbf{q}} = \begin{bmatrix} 0 & -L_2 c_2 - L_3 c_{23} & -L_3 c_{23} \\ -l_1 s_1 - z' c_1 & -s_1 (L_2 s_2 + L_3 s_{23}) & -s_1 L_3 s_{23} \\ l_1 c_1 - z' s_1 & c_1 (L_2 s_2 + L_3 s_{23}) & c_1 L_3 s_{23} \end{bmatrix}$$

### 4.1 Determinant & Singularity-Free Workspace Proof

Factoring out the orthogonal roll rotation $\mathbf{R}_x(q_1)$ ($\det \mathbf{R}_x(q_1) = 1$):
$$\det \mathbf{J}(\mathbf{q}) = -z'\, L_2 L_3 \sin q_3 = d\, L_2 L_3 \sin q_3$$
Two kinematic singularities exist mathematically:
1. **Knee singularity** ($\sin q_3 = 0 \iff q_3 \in \{0, -\pi\}$): full extension ($r = L_2 + L_3$) or full fold ($r = |L_3 - L_2|$).
2. **Hip-axis singularity** ($d = -z' = 0 \iff y^2 + z^2 = L_1^2$): foot lies directly on the HAA offset cylinder.

Because Dingo-X locks $q_3 \in [-2.53, -0.52]\ \text{rad}$ ($\sin q_3 \in [-1.0, -0.4969]$) and enforces $d > 0$ below the hip, **$\det \mathbf{J}(\mathbf{q}) < 0$ is strictly bounded away from zero across 100% of the locked operational ROM**.

### 4.2 Static Virtual-Work Torque Mapping

For a ground reaction force $\mathbf{F}_{\text{GRF}}$ applied **by the ground onto the foot** in `<leg>_hip_link` frame, the quasi-static serial joint torque vector required to hold equilibrium is:
$$\boldsymbol{\tau}_{\text{joint}} = -\mathbf{J}(\mathbf{q})^T \mathbf{F}_{\text{GRF}}$$

---

## 5. SE(3) Body-Pose Incremental Transformation & Zero Double-Counting Proof

### 5.1 Contract Definition & Rotation Convention

A `BodyPoseCmd` specifies a desired 6-DOF torso pose relative to the nominal standing body frame $B_0$ (at height $H_{\text{nom}} = 0.2150\ \text{m}$):
$$\mathcal{B} = \big(x_{\text{offset}},\ y_{\text{offset}},\ z_{\text{height}},\ \phi\ [\text{roll}],\ \theta\ [\text{pitch}],\ \psi\ [\text{yaw}]\big)$$
Using intrinsic $Z\text{–}Y\text{–}X$ (extrinsic $X\text{–}Y\text{–}Z$) REP-103 Euler angles:
$$\mathbf{R}(\phi, \theta, \psi) = \mathbf{R}_z(\psi)\,\mathbf{R}_y(\theta)\,\mathbf{R}_x(\phi)$$

Define the **incremental height shift** and body displacement vector:
$$\Delta z = z_{\text{height}} - H_{\text{nom}}, \qquad \Delta \mathbf{t} = \begin{bmatrix} x_{\text{offset}} \\ y_{\text{offset}} \\ \Delta z \end{bmatrix}$$

### 5.2 Foot-Target Transformation Equation

Let $\mathbf{p}_{\text{foot,nom}, i}^{\text{base}}$ be leg $i$'s nominal foot target in `base_link` frame from `/quadruped/foot_targets` (which **already** incorporates $H_{\text{nom}}$ via $z_{\text{foot,nom}} = -(H_{\text{nom}} - r_{\text{foot}}) = -0.2010\ \text{m}$). To displace the torso by $(\mathbf{R}, \Delta\mathbf{t})$ while keeping ground-contact feet stationary in the world, the foot coordinates expressed in the commanded torso frame are:
$$\mathbf{p}_{\text{foot}, i}^{\text{base,corr}} = \mathbf{R}(\phi, \theta, \psi)^T \Big(\mathbf{p}_{\text{foot,nom}, i}^{\text{base}} - \Delta\mathbf{t}\Big)$$
Subtracting each leg's static hip mount offset gives the hip-frame target fed directly to the 3-DOF analytical IK solver:
$$\mathbf{p}_{\text{foot}, i}^{\text{hip}} = \mathbf{p}_{\text{foot}, i}^{\text{base,corr}} - \mathbf{p}_{\text{hip}, i}^{\text{base}}$$

### 5.3 Proof of Zero Double-Counting & REP-103 Sign Consistency

1. **Neutral Default (`BodyPoseCmd` unsubscribed / neutral):** Setting $(x_{\text{off}}, y_{\text{off}}, z_{\text{height}}, \phi, \theta, \psi) = (0, 0, H_{\text{nom}}, 0, 0, 0)$ yields $\Delta z = H_{\text{nom}} - H_{\text{nom}} = 0$ and $\mathbf{R} = \mathbf{I}_3$, hence $\mathbf{p}_{\text{foot},i}^{\text{base,corr}} \equiv \mathbf{p}_{\text{foot,nom},i}^{\text{base}}$ identically — $H_{\text{nom}}$ is never subtracted twice.
2. **Height Crouch Verification:** Commanding $z_{\text{height}} = 0.1950\ \text{m}$ gives $\Delta z = -0.0200\ \text{m}$, so $z_{\text{foot}}^{\text{base,corr}} = -0.2010 - (-0.0200) = -0.1810\ \text{m}$. The foot moves $+20.0\ \text{mm}$ upward in `base_link`, lowering the torso by exactly $20.0\ \text{mm}$ to $0.1950\ \text{m}$.
3. **Pure Positive Pitch ($\theta > 0$, Nose Down):**
   $$\mathbf{R}_y(\theta)^T \begin{bmatrix} x \\ y \\ z \end{bmatrix} = \begin{bmatrix} c_\theta x - s_\theta z \\ y \\ s_\theta x + c_\theta z \end{bmatrix}$$
   Front feet ($x > 0$) receive $+s_\theta x > 0$ (front legs retract) and rear feet ($x < 0$) receive $s_\theta x < 0$ (rear legs extend), pitching the nose **down** as required by REP-103 `+Pitch`.
4. **Pure Positive Roll ($\phi > 0$, Right Side Dips):**
   $$\mathbf{R}_x(\phi)^T \begin{bmatrix} x \\ y \\ z \end{bmatrix} = \begin{bmatrix} x \\ c_\phi y + s_\phi z \\ -s_\phi y + c_\phi z \end{bmatrix}$$
   Right feet ($y < 0$) receive $-s_\phi y > 0$ (right legs retract) and left feet ($y > 0$) receive $-s_\phi y < 0$ (left legs extend), dipping the **right** side as required by REP-103 `+Roll`.
5. **Pure Positive Yaw ($\psi > 0$, CCW from Above):**
   $$\mathbf{R}_z(\psi)^T \begin{bmatrix} x \\ y \\ z \end{bmatrix} = \begin{bmatrix} c_\psi x + s_\psi y \\ -s_\psi x + c_\psi y \\ z \end{bmatrix}$$
   Rotates the foot pattern clockwise in `base_link`, turning the torso **counter-clockwise** relative to the ground.

---

## 6. Nonlinear Coaxial `28T:32T` Spur-Gear + Planar 4-Bar Linkage Mapping

While Gazebo Fortress simulates the open serial chain (`HAA -> HFE -> KFE`) with both HFE and KFE servo inertias lumped in `<leg>_hip_link`, the physical Dingo-X hardware mounts the KFE `STS3250` servo inside `<leg>_hip_link` and drives the shin through a `28T:32T` MOD-1.0 external spur-gear transfer stage ($\sigma_{\text{gear}} = -1.0$, $i_{\text{gear}} = \frac{32}{28} = 1.142857$) coupled to a coaxial planar 4-bar pushrod linkage ($r_c = 0.0440\ \text{m}$, $r_b = 0.0380\ \text{m}$, $L_{\text{rod}} = 0.1380\ \text{m}$, $\phi_b = +174.0^\circ = 3.036873\ \text{rad}$, open branch $b = +1$, efficiency $\eta_{\text{link}} = 0.90$).

### 6.1 Forward Loop Closure: Serial Joints $(q_1, q_2, q_3) \mapsto$ Servo Angles $(\theta_{\text{srv},1}, \theta_{\text{srv},2}, \theta_{\text{srv},3})$

Because the 4-bar crank axis $O$ is coaxial with the HFE axis, solving loop $O\text{–}K\text{–}B\text{–}A$ in the `thigh_link` frame fixes $O = (0, 0)$ and $K = (0, -L_2)$, completely decoupling the 4-bar transmission angle from HFE motion $q_2$:

1. **Bellcrank pin $B$ in thigh frame** ($\alpha_B = q_3 + \phi_b$):
   $$B_x = -r_b \sin\alpha_B, \qquad B_z = -L_2 - r_b \cos\alpha_B, \qquad D = \sqrt{B_x^2 + B_z^2}$$
2. **Circle–circle intersection for crank pin $A$** ($\|A\| = r_c$, $\|A - B\| = L_{\text{rod}}$):
   $$\cos\psi = \frac{r_c^2 + D^2 - L_{\text{rod}}^2}{2 r_c D}, \qquad \psi = \arccos(\cos\psi), \qquad a_V = \operatorname{atan2}(-B_x,\ -B_z)$$
   $$\theta_{\text{rel}}(q_3) = a_V + b\,\psi \quad (b = +1)$$
3. **Coaxial crank angle & external spur-gear servo angle:**
   $$\theta_{\text{crank}}(q_2, q_3) = q_2 + \theta_{\text{rel}}(q_3)$$
   $$\theta_{\text{srv},1} = q_1, \qquad \theta_{\text{srv},2} = q_2, \qquad \theta_{\text{srv},3}(q_2, q_3) = \sigma_{\text{gear}}\, i_{\text{gear}}\,\big(q_2 + \theta_{\text{rel}}(q_3)\big)$$
   Because $\sigma_{\text{gear}} = -1.0$ (external spur gear mesh) and $\frac{d\theta_{\text{rel}}}{dq_3} > 0$, we strictly have $\frac{\partial \theta_{\text{srv},3}}{\partial q_3} < 0$.

### 6.2 Inverse Loop Closure: Servo Angles $(\theta_{\text{srv},1}, \theta_{\text{srv},2}, \theta_{\text{srv},3}) \mapsto$ Serial Joints $(q_1, q_2, q_3)$

1. Recover $q_1 = \theta_{\text{srv},1}$, $q_2 = \theta_{\text{srv},2}$, and relative crank angle:
   $$\theta_{\text{rel}} = \frac{\theta_{\text{srv},3}}{\sigma_{\text{gear}}\, i_{\text{gear}}} - q_2$$
2. Crank pin $A$ in thigh frame and chord vector $W = A - K$:
   $$A_x = -r_c \sin\theta_{\text{rel}}, \qquad A_z = -r_c \cos\theta_{\text{rel}}, \qquad W = \begin{bmatrix} A_x \\ A_z + L_2 \end{bmatrix}, \qquad D_{KA} = \|W\|$$
3. Circle–circle intersection around $K$ (radius $r_b$) and $A$ (radius $L_{\text{rod}}$):
   $$\cos\alpha = \frac{r_b^2 + D_{KA}^2 - L_{\text{rod}}^2}{2 r_b D_{KA}}, \qquad \alpha = \arccos(\cos\alpha), \qquad a_W = \operatorname{atan2}(-W_x,\ -W_z)$$
   $$q_3 = \operatorname{wrap}_{(-\pi,\pi]}\!\big(a_W - b\,\alpha - \phi_b\big)$$

### 6.3 Transmission Angles, Instantaneous MA & Actuation Jacobian $\mathbf{J}_{\text{act}}(q_2, q_3)$

Define unit vectors in thigh frame: pushrod $\hat{\mathbf{r}} = (A - B)/L_{\text{rod}}$, bellcrank $\hat{\mathbf{u}}_B = [-\sin\alpha_B,\ -\cos\alpha_B]^T$, and crank $\hat{\mathbf{u}}_A = [-\sin\theta_{\text{rel}},\ -\cos\theta_{\text{rel}}]^T$. The bellcrank and crank transmission angles are:
$$\gamma_B(q_3) = \arccos\big(\hat{\mathbf{r}} \cdot (-\hat{\mathbf{u}}_B)\big), \qquad \gamma_A(q_3) = \arccos\big((-\hat{\mathbf{r}}) \cdot (-\hat{\mathbf{u}}_A)\big)$$
Across the full locked KFE ROM $q_3 \in [-2.53, -0.52]\ \text{rad}$, $\gamma_B(q_3) \in [36.02^\circ, 143.58^\circ] \subset [35^\circ, 145^\circ]$, with $\gamma_B(q_{\text{nom}}) = 93.23^\circ$ (near-optimal orthogonal force transmission).

By instantaneous power conservation along the rigid pushrod ($F_{\text{rod}}\, r_c \sin\gamma_A\,\dot{\theta}_{\text{rel}} = F_{\text{rod}}\, r_b \sin\gamma_B\,\dot{q}_3$):
$$m(q_3) \triangleq \frac{d\theta_{\text{rel}}}{dq_3} = \frac{r_b \sin\gamma_B(q_3)}{r_c \sin\gamma_A(q_3)} > 0, \qquad \mathrm{MA}_{\text{total}}(q_3) = i_{\text{gear}}\, m(q_3)$$

Hence the exact $3 \times 3$ **actuation Jacobian** $\mathbf{J}_{\text{act}}(\mathbf{q}) = \frac{\partial \boldsymbol{\theta}_{\text{srv}}}{\partial \mathbf{q}}$ and its sagittal $2 \times 2$ block are:
$$\mathbf{J}_{\text{act}}(\mathbf{q}) = \begin{bmatrix} 1 & 0 & 0 \\ 0 & 1 & 0 \\ 0 & \sigma_{\text{gear}} i_{\text{gear}} & \sigma_{\text{gear}} i_{\text{gear}} m(q_3) \end{bmatrix}, \qquad \mathbf{J}_{\text{act,sag}}(q_2, q_3) = \begin{bmatrix} 1 & 0 \\ \sigma_{\text{gear}} i_{\text{gear}} & \sigma_{\text{gear}} i_{\text{gear}} m(q_3) \end{bmatrix}$$

By virtual work ($\boldsymbol{\tau}_{\text{srv}}^T \delta\boldsymbol{\theta}_{\text{srv}} = \boldsymbol{\tau}_{\text{joint}}^T \delta\mathbf{q}$), the exact physical hip-servo shaft torques are:
$$\boldsymbol{\tau}_{\text{srv}} = \mathbf{J}_{\text{act}}^{-T}\boldsymbol{\tau}_{\text{joint}} = \begin{bmatrix} \tau_1 \\ \tau_2 - \dfrac{\tau_3}{m(q_3)} \\ \dfrac{\tau_3}{\sigma_{\text{gear}} i_{\text{gear}} m(q_3)} \end{bmatrix}$$
Accounting for mechanical transmission efficiency $\eta_{\text{link}} = 0.90$ on the KFE 4-bar + spur-gear path yields $\tau_{\text{srv},3,\text{eff}} = \tau_{\text{srv},3} / \eta_{\text{link}}$. Note the critical physical coupling: **the HFE servo must react the KFE pushrod torque** ($-\tau_3 / m(q_3)$), matching the Phase 2 static standing virtual-work equilibrium.

---

## 7. Unreachable-Target Projection, Singularity Avoidance & ROM Clamping

Real-time gait, balance, and terrain-reflex commands may transiently request foot targets outside the leg's physical workspace. `quadruped_kinematics` guarantees **zero NaN/Inf outputs** and **strict ROM compliance** via a deterministic 5-stage safety pipeline:

1. **Input Sanitization:** Any non-finite (`NaN` or `±Inf`) target coordinate raises `ValueError` immediately at the API boundary so corrupt upstream messages are rejected rather than silently propagated.
2. **Lateral Dead-Zone Cylinder Projection:** If $y^2 + z^2 < L_1^2 + \varepsilon_d^2$ (with safety margin $\varepsilon_d > 0$ avoiding the $d = 0$ hip singularity), the $(y, z)$ vector is radially projected onto the valid circle $y^2 + z^2 = L_1^2 + \varepsilon_d^2$ (preferring the outward lateral direction $s \cdot L_1$ and downward $-Z$ when at the origin) and `is_reachable` is set to `False`.
3. **Above-Hip Guard ($z > 0$):** Targets above the hip plane are clamped downward ($z \le 0$ / valid frontal arc) with `is_reachable = False` to prevent HAA wrap-around inversions.
4. **Sagittal Annulus Radial Clamping:** Let $r_{\min} = |L_3 - L_2| + \varepsilon_r$ and $r_{\max} = L_2 + L_3 - \varepsilon_r$ (avoiding knee singularities $q_3 \in \{0, -\pi\}$). If $r = \sqrt{x^2 + d^2} > r_{\max}$ or $r < r_{\min}$, $(x, d)$ is radially scaled onto the nearest feasible annulus boundary and `is_reachable = False`.
5. **Locked Joint ROM Saturation:** The resulting analytical joint vector $\mathbf{q} = [q_1, q_2, q_3]^T$ is checked against the locked bounds (`HAA ∈ [-0.61, +0.61]`, `HFE ∈ [-0.70, +1.57]`, `KFE ∈ [-2.53, -0.52]` rad). Any saturated axis is clamped strictly inside `[lower, upper]` and sets `is_reachable = False`.

---

## 8. Verification Summary

> **Status: PASS (Offline `15/15 pytest` + Live Headless Gazebo Fortress 5-Stage SE(3) Verified)** — Generated verbatim by `docs/validation/validate_phase6_ik.py` and logged to `docs/validation/phase6_ik_report.json`.

### 8.1 Offline Analytical & Monte Carlo Verification (`test_kinematics.py` & Part 1)

| Verification Gate | Requirement / Threshold | Measured Result | Status |
| :--- | :--- | :---: | :---: |
| Nominal standing pose ($H_{\text{nom}} = 0.215\ \text{m}$) | $q_{\text{nom}} \approx [0, +0.750243, -1.447121]$, $x_{\text{knee}} = -88.6\ \text{mm} < 0$ | $q_{\text{nom}} = [0.0,\ +0.750243,\ -1.447121]$, $x_{\text{knee}} = -88.64\ \text{mm}$ | **PASS** |
| 1,000-point Monte Carlo FK(IK(p)) (`seed=42`, all 4 legs) | $\max \|\text{FK}(\text{IK}(\mathbf{p})) - \mathbf{p}\| < 10^{-12}\ \text{m}$ | $\max = 1.13 \times 10^{-16}\ \text{m}$, $\text{median} = 2.78 \times 10^{-17}\ \text{m}$ (`100%` reachable) | **PASS** |
| 200-pose Analytical vs. FD $3 \times 3$ Jacobian | $\max \|\mathbf{J}_{\text{ana}} - \mathbf{J}_{\text{FD}}\|_\infty < 10^{-8}$ | $\max = 3.84 \times 10^{-10}$ | **PASS** |
| Unreachable target clamping (dead-zone, over-ext, collapse, $z>0$, ROM, NaN) | Zero NaNs, `is_reachable == False`, strict ROM compliance | All 15 cases $\times$ 4 legs clamped inside ROM; NaN/Inf raises `ValueError` | **PASS** |
| SE(3) Body-Pose transform (neutral, $\Delta z$, R/P/Y, 6-DOF) | Exact $\mathbf{R}^T(\mathbf{p} - \Delta\mathbf{t})$, zero $H_{\text{nom}}$ double-counting | $\Delta z_{\text{shift}} = +0.020000\ \text{m}$ at $H=0.195\ \text{m}$; 6-DOF $\max = 0.0\ \text{m}$ | **PASS** |
| 500-point Coaxial 4-Bar round-trip & $\mathbf{J}_{\text{act}}$ FD | Error $< 10^{-12}\ \text{rad}$, FD $< 10^{-8}$, $\gamma \in [35^\circ, 145^\circ]$ | RT $= 2.00 \times 10^{-15}\ \text{rad}$, FD $= 6.02 \times 10^{-10}$, $\gamma \in [36.06^\circ, 143.58^\circ]$ | **PASS** |
| Static Stand Virtual-Work Servo Torques ($m = 3.20\ \text{kg}$) | Ideal 1:1 $\|S_{\text{HFE}}\| \approx 0.696$, $\|S_{\text{KFE}}\| \approx 0.773\ \text{N}\cdot\text{m}$; exact 4-bar power balance | Ideal: `0.6956 / 0.7729 N·m`; Exact 4-bar: `0.7846 / 0.7628 N·m` ($\text{MA}_{\text{tot}} = 1.0132$) | **PASS** |

### 8.2 Live Gazebo Fortress SE(3) Body-Pose Closed-Loop Validation (Part 2)

| Stage | Commanded Pose (`BodyPoseCmd`) | Measured Height $z$ (m) | Measured Roll (deg) | Measured Pitch (deg) | Tracking Error | Status |
| :---: | :--- | :---: | :---: | :---: | :---: | :---: |
| 1 | Nominal Stand ($H=0.215\ \text{m}, r=0^\circ, p=0^\circ$) | **`0.2144`** | **`-0.00°`** | **`+0.08°`** | `Δz = -0.6 mm`, `Δp = +0.08°` | **PASS** |
| 2 | Crouch ($H=0.175\ \text{m}, \Delta z = -40\ \text{mm}$) | **`0.1750`** | **`-0.00°`** | **`+0.00°`** | `Δz = 0.0 mm`, `Δr/Δp = 0.00°` | **PASS** |
| 3 | Pitch Tilt ($H=0.205\ \text{m}, p = +8.0^\circ$) | **`0.2050`** | **`+0.00°`** | **`+8.00°`** | `Δz = 0.0 mm`, `Δp = 0.00°` | **PASS** |
| 4 | Roll Tilt ($H=0.205\ \text{m}, r = -8.0^\circ$) | **`0.2050`** | **`-8.00°`** | **`-0.00°`** | `Δz = 0.0 mm`, `Δr = 0.00°` | **PASS** |
| 5 | Return to Nominal Stand ($H=0.215\ \text{m}$) | **`0.2150`** | **`-0.00°`** | **`-0.00°`** | `Δz = 0.0 mm`, `Δr/Δp = 0.00°` | **PASS** |

![Phase 6 Analytical IK, SE(3) Body-Pose & Workspace Verification](validation/phase6_ik_workspace.png)

*Artifacts generated by Phase 6 verification:*
* Unit Test Suite: [`src/quadruped_kinematics/test/test_kinematics.py`](../src/quadruped_kinematics/test/test_kinematics.py)
* Validation & Plotting Script: [`docs/validation/validate_phase6_ik.py`](validation/validate_phase6_ik.py)
* 3-Panel Workspace & Error Figure: [`docs/validation/phase6_ik_workspace.png`](validation/phase6_ik_workspace.png)
* Machine-Readable Report: [`docs/validation/phase6_ik_report.json`](validation/phase6_ik_report.json)
