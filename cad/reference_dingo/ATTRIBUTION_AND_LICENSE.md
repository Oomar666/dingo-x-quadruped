# Attribution, License & Asset Provenance — Reference Dingo Quadruped Assets

This directory contains unmodified reference CAD, mesh, and URDF files acquired from the open-source **Dingo Quadruped** project by **Nathan Ferguson** and **Alexander Calvert**, released under the **MIT License**. These reference assets serve as the verified mechanical foundation for the **Dingo-X** 12-DOF Adaptive Quadruped portfolio project.

---

## 1. Upstream Source Repositories

| Repository | URL | Branch Audited | License | Role in `Dingo-X` |
| :--- | :--- | :---: | :---: | :--- |
| **DingoQuadruped** | https://github.com/Yerbert/DingoQuadruped | `master` | MIT | Reference `dingo.urdf`, `dingo_description.csv`, 25 `.STL` meshes, 10 `.dae` meshes, `Dingo_PCB.step`, and upstream `LICENSE` |
| **DingoCAD** | https://github.com/Yerbert/DingoCAD | `main` | MIT | `Adafruit IMU BNO055 Stemma.step` and on-demand full assembly CAD (`Dingo Quadruped.STEP`, `Dingo Quadruped.SLDASM`) via GitHub LFS |

---

## 2. MIT License Terms (Verbatim)

The upstream license file is preserved verbatim in [`DINGO_MIT_LICENSE.txt`](./DINGO_MIT_LICENSE.txt) (identical across both `Yerbert/DingoQuadruped` and `Yerbert/DingoCAD`, SHA-256 `fb559a4fb4e1361b2c3abfeb425a70df975b3f5750a7573533702daa0d2b4654`):

```text
MIT License

Copyright (c) 2023 Nathan Ferguson and Alexander Calvert

Permission is hereby granted, free of charge, to any person obtaining a copy
of this software and associated documentation files (the "Software"), to deal
in the Software without restriction, including without limitation the rights
to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
copies of the Software, and to permit persons to whom the Software is
furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in all
copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
SOFTWARE.
```

**Compliance Requirements:** All derivative CAD models, meshes, Xacro/URDF descriptions, and documentation in `Dingo-X` that incorporate or adapt upstream Dingo geometry retain this copyright notice and permission notice.

---

## 3. Verified Acquired Assets & Checksums

### 3.1 Core Reference Files & STEP Models (Committed in Repository)

| Local Path | Upstream Source Path | Size (Bytes) | SHA-256 |
| :--- | :--- | ---: | :--- |
| `DINGO_MIT_LICENSE.txt` | `Yerbert/DingoQuadruped@master:LICENSE` | 1,094 | `fb559a4fb4e1361b2c3abfeb425a70df975b3f5750a7573533702daa0d2b4654` |
| `dingo.urdf` | `Yerbert/DingoQuadruped@master:dingo_ws/src/dingo_description/urdf/dingo.urdf` | 29,548 | `73fb8d6288bef5473704f69191aad0ed2aa3caf32dc55b9f0edb23788b5413ef` |
| `dingo_description.csv` | `Yerbert/DingoQuadruped@master:dingo_ws/src/dingo_description/urdf/dingo_description.csv` | 7,809 | `f65cd7a51bc0997467a0db92cc2a7fd01da3e159130d69aaa733daf1ff702e0b` |
| `step/Dingo_PCB.step` | `Yerbert/DingoQuadruped@master:Dingo_PCB/Project Outputs for Dingo_PCB/ExportSTEP/Dingo_PCB.step` | 2,509,989 | `23daade37f63fc13c93d973ffe41587678fb038715d059e449ba1c61cf82a55e` |
| `step/Adafruit IMU BNO055 Stemma.step` | `Yerbert/DingoCAD@main:1. Off the shelf components/Adafruit IMU BNO055 Stemma.step` | 1,164,922 | `3b224549a3d24c1ec4b0966dae6603aea0293f25b8215ad3f176acaf79c074d9` |

### 3.2 Reference Meshes (`meshes/` — 35 Files Total)

All 25 `.STL` files (9,011,500 bytes total; 180,188 triangles total) and 10 `.dae` files (5,728,923 bytes total) from `Yerbert/DingoQuadruped@master:dingo_ws/src/dingo_description/meshes/` were fetched and audited via `cad/inspect_reference_meshes.py`. Per-file sizes, SHA-256 hashes, triangle counts, detected unit scales (100% **meters**, `1.0 m` scale), and exact bounding boxes are recorded in [`mesh_audit.json`](./mesh_audit.json).

### 3.3 Full Editable CAD Assemblies (On-Demand Git LFS Fetch — Gitignored)

To keep this Git repository lightweight while preserving 100% reproducibility for reviewers, the large full-assembly CAD files are excluded via `.gitignore` (`cad/reference_dingo/full_cad/`) and fetched with SHA-256 verification by running `../fetch_full_step_cad.sh`:

| Target Filename (`full_cad/`) | Upstream LFS Media URL | Size (Bytes) | Verified LFS SHA-256 |
| :--- | :--- | ---: | :--- |
| `Dingo Quadruped.STEP` | `https://media.githubusercontent.com/media/Yerbert/DingoCAD/main/Dingo%20Quadruped.STEP` | 221,340,153 | `bcffef324bcb1f340053fb622f992fb846a031399ff014acc1528e95a6694d21` |
| `Dingo Quadruped.SLDASM` | `https://media.githubusercontent.com/media/Yerbert/DingoCAD/main/Dingo%20Quadruped.SLDASM` | 64,862,814 | `66a9dd754b716655487e80b05b40c78dd6250ab7a936b0962131c65d032659ac` |

---

## 4. How `Dingo-X` Adapts the Upstream Dingo Platform

`Dingo-X` builds upon the stock Dingo kinematic proportions (`L_hip = 0.0496 m`, `L_thigh = 0.130 m`, `L_shank = 0.1381 m`, hip mounts at `x = ±0.11165 m, y = ±0.061 m`) and open-source visual geometry while introducing major mechatronic, structural, and software upgrades:

1. **Actuator & Powertrain Upgrade:** Replaces stock open-loop PWM `DS3235SG` servos (thermal safety factor `SF_cont = 0.66` under trot RMS) with closed-loop smart serial-bus **Feetech STS3250 (12 V)** actuators (`ST-3250-C001`) with `SYNC_WRITE`/`SYNC_READ` telemetry, paired with dual 15 A step-down buck converters.
2. **CoM-Centered Chassis Packaging:** Repositions the 4S LiPo battery and electronics tray to eliminate the stock Dingo rearward CoM bias (which required a `-40 mm` rear-leg stance offset hack in stock firmware) and replaces the stock empty-shell `base_link` inertia (`0.818 kg`, `Iyy = 0.000297 kg·m²`) with a physically verified `3.20 kg` component-level inertial tensor (`Iyy = 0.00883 kg·m²`, `Izz = 0.01004 kg·m²`).
3. **Compliant Contact-Sensing Feet:** Replaces the offset stock rigid `link4` end-caps with centered compliant hemispherical feet instrumented with Gazebo Fortress contact sensors for closed-loop early-touchdown arrest and late-touchdown step-down reflexes.
4. **Parameterized ROS 2 Humble / Gazebo Fortress Description:** Replaces the legacy ROS 1 / Gazebo Classic `dingo.urdf` (which contains SolidWorks-exporter rotated Z-axis joint frames, gimbal-locked `theta2` RPYs, a `90°` knee zero-offset, an `RR_link1` CSV inertia copy-paste error, and invalid `<joint_properties>` tags) with a clean, modular Xacro description targeting `gz sim` 6.18 and `gz_ros2_control`.
5. **Closed-Loop Attitude & Terrain Stabilization:** Adds an acceleration-gated Complementary/Mahony IMU attitude estimator, decoupled Roll/Pitch PID body-leveling mapped analytically through 12-DOF IK with parallel 4-bar linkage compensation, and an automated multi-terrain benchmarking suite.
