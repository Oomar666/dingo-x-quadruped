# Adaptive 12-DOF Quadruped (`Dingo-X`) — Engineering Progress Log

**Workspace:** `/home/mar/ros2_portfolio/adaptive_quadruped_ws`  
**Mechanical Foundation:** Dingo Quadruped (`Yerbert/DingoCAD` & `Yerbert/DingoQuadruped`, MIT License)  
**Target Stack:** ROS 2 Humble · Gazebo Fortress (`gz sim` 6.18 + `gz_ros2_control`) · Fusion 360 / SolidWorks CAD · Python 3 & C++17  
**Author:** Omar Mwafy — Mechatronics Engineering Portfolio

---

## Phase Status Tracker

| Phase | Milestone | Status | Key Verification Evidence |
| :---: | :--- | :---: | :--- |
| **1** | Open-Source Research & Foundation Selection | **DONE** | Audited 6+ platforms via GitHub API/LFS headers; verified `DingoCAD` (`21 .SLDASM`, `169 .SLDPRT`, `221.3 MB .STEP`) under MIT license; approved by user. |
| **2** | Mechanical Specs & Actuator Sizing | **DONE (Audited)** | Passed Orchestrator Carbon audit after patching: added parallel 4-bar HFE reaction torque (`J_act^{-T}`), locked trailing-knee `<<` (`q2>0, q3<0, x_knee=-88.6 mm`), added 20° uphill+downhill cases, split 4 discrete corner HAA masses (`Iyy=0.00883, Izz=0.01004`), used official `ST-3250-C001` (`1.57 N·m`, `4.2 A`) + dual 15 A bucks & `SYNC_WRITE`/`SYNC_READ` bus spec. |
| **3** | CAD Acquisition & Fusion 360 Adaptation | **DONE (Audited)** | Passed Orchestrator Carbon audit (`PASS` / `GO FOR PHASE 4`): 35 MIT meshes + 2 STEP components + LFS script + `mesh_audit.json`; coaxial 28T:32T + 4-bar (`γ ∈ [36.02°, 143.58°]`, `5.28 mm` SAT gap, M3+`5×3 mm` 6061-T6 tube `SF_ROM = 9.00`); `dingo_x_cad_params.yaml`, `ARCHITECTURE_CONTRACT.md`, and `PHASE3_CAD_ADAPTATION_GUIDE.md` 100% synced. |
| **4** | Parameterized Xacro & URDF Validation | **DONE (Audited)** | Passed Orchestrator Carbon audit (`PASS` / `GO FOR PHASE 5` + live headless `ign gazebo 6.18` smoke test): `quadruped_interfaces` (6 `.msg`, 2 `.srv`), `quadruped_description` (13 REP-103 pre-aligned STLs, modular Xacro, `ros2_control`), `validate_phase4_urdf.py` **34/34 PASS**. |
| **5** | Gazebo Fortress Integration & 5 Terrain Worlds | **DONE (Audited)** | Passed Orchestrator Carbon audit (`PASS` / `GO FOR PHASE 6`): disassembled `libgz_hardware_plugins.so` proving torque/velocity-limited DART motor actuation, 6 flush SDF worlds verified `Valid.`, live headless standing check **PASS** (`z = 0.21501 m`, `100%` 4-foot contact, `RTF = 0.992x`). Watch-items (`position_proportional_gain=0.5`, `push_disturbance` callback group) folded into Phase 6. |
| **6** | Custom Analytical IK + 4-Bar Linkage Mapping | **DONE (Audited)** | Passed Orchestrator Carbon audit (`PASS` / `GO FOR PHASE 7`): `15/15` `pytest` PASS (`1.13e-16 m` MC RT, `3.84e-10` Jacobian FD, `2.00e-15 rad` 4-bar RT), live Gazebo 5-stage SE(3) tracking (`0.0 mm` / `0.00°` error). Carbon's 3-line pre-`q2` KFE clamp refinement folded into Phase 7. |
| **7** | Crawl & Trot Gait Generators | **DONE (Audited)** | Passed Orchestrator Carbon audit (`PASS` / `GO FOR PHASE 8`): `33/33` `pytest` PASS, live Gazebo 5-mode locomotion PASS (Trot Fwd `+0.448 m`, Bwd `-0.436 m`, Turn `+108.4°`, Walk-in-Place `-5/-15 mm`, Crawl Fwd `+0.355 m` @ `1.88°/1.96°`). Carbon's `z_reflex_offset` single-application watch-item queued for Phase 10. |
| **8** | IMU Sensor Fusion & Attitude Estimation | **DONE (Audited)** | Passed quality-gate audit (`PASS` / `GO FOR PHASE 9`, `38/38` `pytest` PASS): Stand `0.012°/0.063°`, Tilt `0.064°/0.214°`, `3.97g` Trot `0.647°/0.331°` RMSE (`α=0.996`, dual `[0.92,1.08]g` + `0.80 rad/s` gating). Reviewer's unity-gain kinematic plant PID sizing (`Kp<0.7`, `Ki≈2.2`, `anti_windup=0.26 rad`, direct gyro D-term) applied directly to Phase 9. |
| **9** | PID Body-Leveling Stabilization | **DONE (Audited)** | Passed Orchestrator Neon audit (`PASS` / `GO FOR PHASE 10`, `10/10` `pytest` PASS): live Gazebo A/B `12°` Ramp Pitch **`12.83° → 1.66°` (`87.1%` reduction)**, `10°` Cross-Slope Roll **`10.21° → 0.65°` (`93.6%` reduction)**. Neon watch-items (`contact_reflex_enabled` wiring, IMU-staleness/E-STOP guard) applied in Phase 10; Fortress push-wrench entity-ID fix queued for Phase 11. |
| **10** | Foot-Contact Reflex & Active Terrain Adaptation (+ C++17 HAL) | **DONE (Audited)** | Passed Orchestrator Neon audit (`PASS` / `GO FOR PHASE 11`): `quadruped_contact_monitor` (`4/4` `pytest` PASS; workspace `52/52` PASS) & C++17 `quadruped_hardware_interface` (`6/6` GoogleTest PASS). Live Gazebo `validate_phase10_terrain.py` **PASS**: `obstacles` (`dx=+0.447 m`, `max|R/P|=14.69°/17.39°`, `min Z=0.208 m`, `22` early / `24` late) & `uneven` (`dx=+0.449 m`, `max|R/P|=16.92°/12.79°`, `min Z=0.210 m`, `22` early / `24` late). Neon HAL & push watch-items folded into Phase 11. |
| **11** | Benchmarking Suite & Quantitative Plots | **DONE (Audited)** | Passed Orchestrator Neon audit (`PASS` / `GO FOR PHASE 12`): Fortress `ApplyLinkWrench` entity-ID fix (`±0.01°` repeat), all 3 C++17 HAL watch-items closed (`9/9` GoogleTest PASS), `quadruped_tests` (`17/17` integration PASS -> **`78/78`** automated tests PASS). Live 7-scenario benchmark (`199.5 s`): `12°` Ramp **`96.8%`**, `10°` Cross-Slope **`97.9%`**, Push **`-34.0%` peak roll**, Cobbles **`-34.5%` peak roll / `-88%` pitch bias**, `μ=0.25` Ice **`96.9%` speed**, Active `12°` Ramp Trot climb upright. |
| **12** | Portfolio Packaging, Architecture Diagrams & Video Plan | **DONE (Audited)** | Passed final **Orchestrator (Neon)** portfolio-release audit (**`VERDICT: PASS` — `PROJECT READY FOR PORTFOLIO RELEASE`**): flagship `README.md` (`25/25` links verified, 2 Mermaid diagrams, verbatim live KPIs), MIT `LICENSE` (preserving upstream Dingo MIT copyright & ODRI Solo-12 BSD-3 reference), `docs/DEMO_VIDEO_PLAN.md` (7-scene `2:50` OBS storyboard + exact ROS 2 commands), synced `PHASE8_IMU_ESTIMATION_REPORT.md`, polished Phase 11 PNGs (`--plot-only`, zero overlaps), clean `.gitignore`, 11-package `colcon build` (`8.69 s`), and **`78/78`** automated tests PASS. |

---

## Detailed Phase Entries

### Phase 1 — Design Research & Foundation Selection (Completed)
* **Decision:** Selected **Dingo Quadruped** (MIT License) over ODRI Solo-12 (\$4k–\$5.5k CNC/SLS), OpenDoge V1.1 (no license on hardware repo), Mini Pupper (proprietary servos, broken/cloud-only CAD), SpotMicroAI (STL-only main repos), and openDog V3 (partial STEP, 15–20 kg).
* **Secondary Reference (Methodology Only):** ODRI Solo-12 (`robot_properties_solo`, BSD-3-Clause) for Xacro macro structure and CAD-derived inertial practices.
* **Environment Verified:** Ubuntu 22.04.5 LTS (WSL2), ROS 2 Humble, Gazebo Fortress (`ign gazebo 6.18.0`), `ros-humble-ros-gz`, `ros-humble-gz-ros2-control`, `ros-humble-ros2-control`, `ros-humble-xacro`.
* **Differentiating Portfolio Features Locked (Beyond Stock Dingo):**
  1. Smart serial-bus actuator architecture (**Feetech STS3250 12 V** modeled with torque/speed/thermal envelopes + `ros2_control` HAL).
  2. CoM-centered chassis layout + compliant hemispherical contact-sensing feet.
  3. Acceleration-gated Complementary/Mahony IMU attitude filter with gyro-bias tracking.
  4. Decoupled Roll/Pitch PID body-leveling mapped analytically through IK (anti-windup + derivative filtering).
  5. Closed-loop foot-contact **early-touchdown arrest** and **late-touchdown step-down reflex** + live RViz2 **Support Polygon & Stability Margin HUD**.
  6. Automated headless Gazebo benchmarking suite (Stabilization OFF vs. ON across 5 terrain worlds + push-disturbance recovery).

### Phase 2 — Mechanical Specifications & Actuator Sizing (Completed)
* **Artifacts Produced:**
  * [`docs/calculations/actuator_sizing.py`](docs/calculations/actuator_sizing.py)
  * [`docs/calculations/actuator_envelope.png`](docs/calculations/actuator_envelope.png)
  * [`docs/PHASE2_MECHANICAL_AND_ACTUATOR_SPEC.md`](docs/PHASE2_MECHANICAL_AND_ACTUATOR_SPEC.md)
* **Critical Audit Findings in Stock Dingo:**
  * Stock `dingo.urdf` uses an empty-shell `base_link` inertia (`Iyy = 0.000297 kg·m²`, ~20× too small) and places the 4S 4000 mAh LiPo rearward (forcing a `-40 mm` rear-leg compensation hack in `Config.py`).
  * Stock `DS3235SG` 35 kg·cm PWM servos yield `SF_cont = 0.66` under 3.20 kg trot thermal RMS—mathematically explaining why stock Dingo required dual 60 mm cooling fans, heatsinks, and ABS-only motor mounts to prevent PLA softening.
* **Validation Run:** `python3 docs/calculations/actuator_sizing.py` exited `0` with all inertia positive-definiteness, triangle-inequality, IK/FK round-trip (`3.10e-17 m`), and actuator safety-factor assertions passing.
