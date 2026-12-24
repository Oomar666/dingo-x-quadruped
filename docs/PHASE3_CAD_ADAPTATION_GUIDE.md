# Phase 3 — Fusion 360 & SolidWorks CAD Adaptation Guide (`Dingo-X`)

> **Primary CAD Tool:** **Autodesk Fusion 360** (licensed workflow tailored to Omar Mwafy), with **SolidWorks** equivalent commands noted at every stage.  
> **Mechanical & Interface Truth Sources:** All dimensions, joint axes, masses, and inertia targets are locked verbatim to [`PHASE2_MECHANICAL_AND_ACTUATOR_SPEC.md`](PHASE2_MECHANICAL_AND_ACTUATOR_SPEC.md), [`ARCHITECTURE_CONTRACT.md`](ARCHITECTURE_CONTRACT.md), and [`cad/specs/dingo_x_cad_params.yaml`](../cad/specs/dingo_x_cad_params.yaml).

---

## 1. Reference CAD Inventory & MIT License Attribution

`Dingo-X` builds on the open-source **Dingo Quadruped** mechanical platform while re-engineering the actuator pockets, chassis mass distribution, compliant foot-contact sensing, and linkage clearances for closed-loop adaptive locomotion.

| Upstream Repository | Authors | License | Key Reference Files | Local Workspace Path |
| :--- | :--- | :---: | :--- | :--- |
| [`Yerbert/DingoCAD`](https://github.com/Yerbert/DingoCAD) | Nathan Ferguson & Alexander Calvert | **MIT** | `Dingo Quadruped.STEP` (`221.3 MB`, via `cad/fetch_full_step_cad.sh`), `21 .SLDASM`, `169 .SLDPRT`, `Adafruit IMU BNO055 Stemma.step` | `cad/reference_dingo/` (`full_cad/`, `step/`) |
| [`Yerbert/DingoQuadruped`](https://github.com/Yerbert/DingoQuadruped) | Nathan Ferguson & Alexander Calvert | **MIT** | Reference `dingo.urdf`, `dingo_description.csv`, 35 meshes (25 STL + 10 DAE), `Dingo_PCB.step`, MIT license | `cad/reference_dingo/` (`meshes/`, `step/`) |
| **Adapted `Dingo-X` Outputs** | Omar Mwafy | **MIT** *(preserving upstream notice)* | `DingoX_Adapted.STEP`, parametric Fusion 360 archive `.f3z`, per-link `.STL`/`.DAE` | `cad/adapted/`, `src/quadruped_description/meshes/` |

> **License Compliance Rule:** Retain the upstream MIT copyright notice from `Yerbert/DingoCAD` and `Yerbert/DingoQuadruped` in the workspace `LICENSE` / `NOTICE` file and in the Fusion 360 document description.

### Initial Fusion 360 Import & REP-103 Orientation Setup
1. **Upload Reference STEP:** Open Fusion 360 Data Panel → Project `Dingo-X_Quadruped` → `Upload` → select `Dingo Quadruped.STEP` (`221.3 MB`). *(SolidWorks equivalent: `File → Open → Dingo Quadruped.STEP` with 3D Interconnect disabled so bodies can be edited natively.)*
2. **Set Units & Timeline:** Confirm `Document Settings → Units = mm`. Because imported STEP assemblies open in **Direct Modeling** mode, first purge unneeded stock electronics/fans and align the root coordinate frame, then right-click the root node → **`Capture Design History`** so every `Dingo-X` adaptation is fully parametric.
3. **Align Root Origin to REP-103 (`base_link`):**
   * Use `Modify → Move/Copy` (Components) to place the geometric centroid of all four HAA pivot axes at the Fusion 360 global origin `(0, 0, 0)`.
   * Orient the assembly so **`+X` points forward** (toward front legs `FL`, `FR`), **`+Y` points left** (toward `FL`, `RL`), and **`+Z` points up** (`Preferences → General → Default modeling orientation = Z up`).
   * Verify hip coordinates with `Inspect → Measure`: front-to-rear HAA distance = **`223.30 mm`** (`X = ±111.65 mm`), left-to-right HAA distance = **`122.00 mm`** (`Y = ±61.00 mm`).
4. **Register Global User Parameters:** Open `Modify → Change Parameters` *(SolidWorks: `Tools → Equations`)* and enter every core dimension from `cad/specs/dingo_x_cad_params.yaml` (`L_body_x = 223.3 mm`, `W_body_y = 122.0 mm`, `L1_hip = 52.0 mm`, `L2_thigh = 130.0 mm`, `L3_shin = 138.1 mm`, `r_foot = 14.0 mm`, `servo_L = 45.22 mm`, `servo_W = 24.72 mm`, `servo_H = 35.00 mm`, `fdm_clr = 0.30 mm`). Never hard-code magic literals in sketches.

---

## 2. Standardized Assembly Hierarchy & Part Naming Convention

Reorganize the imported `Dingo Quadruped` browser tree into the locked `DX_##` component hierarchy before beginning modifications. Every subassembly corresponds cleanly to a URDF link or BOM subsystem:

```text
DX_00_TopAssembly
├── DX_10_Chassis                          [URDF: base_link + imu_link]
│   ├── DX_11_MainFrame_Lower              (Modified lower chassis frame; rear lipo bay removed)
│   ├── DX_12_TopPlate_Rigid               (Rigid top deck w/ fan cutouts removed + payload M3 grid)
│   ├── DX_13_BatteryTray_Centered         (New CoM-centered 4S 2200 mAh LiPo tray at X=0, Z=-18 mm)
│   ├── DX_14_HAA_Mount_FL / FR / RL / RR  (Widened STS3250 HAA pockets + 6705-2RS bearing bores)
│   ├── DX_15_ElectronicsTray_BuckMount    (Symmetric mount for RPi4 + dual 15 A bucks + UART hub)
│   └── DX_16_IMU_Boss_Mount               (Rigid centered IMU datum boss at (0, 0, +24 mm))
├── DX_20_Leg_FL                           [Mirrored/instanced as DX_20_Leg_FR, RL, RR]
│   ├── DX_21_HipHub_STS3250               [URDF: <leg>_hip_link] (Side-by-side HFE@(0,0) & KFE@(-24,+18) mm w/ 5.28 mm rib, L1 = 52.0 mm)
│   ├── DX_22_ThighLink_130mm              [URDF: <leg>_thigh_link] (L2 = 130.0 mm HFE-to-KFE)
│   ├── DX_23_ShinLink_138mm               [URDF: <leg>_shin_link] (L3 = 138.1 mm + recessed wire channel)
│   ├── DX_24_Pushrod_Sleeved_M3_Al5x3     (M3 A2-70 SS rod + 5.0 mm OD x 3.0 mm ID x 108 mm 6061-T6 sleeve, L_rod = 138.0 mm)
│   ├── DX_25_KFE_Bellcrank_Arm            (Shin-side 4-bar bellcrank, r_bellcrank = 38.0 mm, phi_bell = +174.0 deg)
│   ├── DX_26_CoaxialCrank_32T_Gear        (Coaxial 32T MOD-1.0 C45 gear + r_crank = 44.0 mm crank on 6804-2RS bearing)
│   └── DX_27_KFE_Pinion_28T_Gear          (28T MOD-1.0 C45 steel pinion on KFE 25T hub, C = 30.000 mm, i_gear = 32/28)
├── DX_30_Electronics                      [Mass/Inertia Verification Subassembly]
│   ├── DX_31_Battery_4S_2200mAh           (105 x 35 x 32 mm, 230 g at (0, 0, -18 mm))
│   ├── DX_32_SBC_RPi4                     (Raspberry Pi 4B + standoffs)
│   ├── DX_33_Buck15A_Left / DX_34_Right   (Dual 15 A synchronous 12 V bucks + 2200 uF caps + TVS)
│   ├── DX_35_UART_BusHub_Dual             (Dual 1 Mbps TTL half-duplex bus boards)
│   ├── DX_36_IMU_Module                   (BMI088 / BNO085 breakout aligned to imu_link)
│   └── DX_37_EStop_Switch                 (Top-accessible main power E-stop)
├── DX_40_FootContact                      [URDF: <leg>_foot_link, x4]
│   ├── DX_41_FootShell_TPU85A_R14         (Dia 28.0 mm / r = 14.0 mm 85A TPU hemisphere)
│   ├── DX_42_FootCore_SwitchHolder        (Rigid ABS/PETG internal core w/ mechanical hard-stop)
│   ├── DX_43_ContactSensor_D2F_FSR400     (Omron D2F-01L micro-switch OR 12.7 mm FSR400 pocket)
│   └── DX_44_RetainingCollar_M3           (Quick-swap M3 retaining collar)
└── DX_50_COTS_Hardware                    [Reference Fasteners, Bearings & Servos]
    ├── DX_51_Servo_STS3250                (x12 Feetech ST-3250-C001, 45.22 x 24.72 x 35.00 mm, 74.5 g)
    ├── DX_52_Bearing_6705_2RS             (x4, 25 x 32 x 4 mm, HAA radial hub)
    ├── DX_53_Bearing_6804_2RS             (x4, 20 x 32 x 7 mm, coaxial KFE 32T crank bearing on HFE axis)
    ├── DX_54_Bearing_684ZZ                (x16, 4 x 9 x 4 mm, HFE/KFE radial support)
    ├── DX_55_Bearing_F4_10M               (x8, 4 x 10 x 4 mm, HFE/KFE axial thrust)
    ├── DX_56_RodEnd_M3_SI3TK              (x8, M3 SI3T/K ball-joint tie-rod ends + 5x3 mm 6061-T6 sleeves)
    └── DX_57_HeatSet_M3_4p6x4             (M3 brass heat-set inserts, OD 4.6 mm x L 4.0 mm)
```

*(SolidWorks equivalent: Organize into `DX_00_TopAssembly.SLDASM` with matching subassemblies; create `DX_20_Leg_FR` via `Insert → Mirror Components` with **Create Opposite-Hand Version** enabled for left/right handed hip hubs and cable channels.)*

---

## 3. Step-by-Step Fusion 360 Engineering Adaptations

### Adaptation 1 — STS3250 Servo Pocket Adaptation & `L1 = 52.0 mm` Update

| Dimensional Parameter | Stock `DS3235SG` | Selected `Feetech STS3250` (`ST-3250-C001`) | Printed Pocket Target (`+0.30 mm` FDM Clearance) | Delta |
| :--- | :---: | :---: | :---: | :---: |
| Body Length (`L`) | `40.00 mm` | **`45.22 mm`** | **`45.52 mm`** | `+5.22 mm` |
| Body Width (`W`) | `20.00 mm` | **`24.72 mm`** | **`25.02 mm`** | `+4.72 mm` |
| Body Height (`H`) | `38.50 mm` | **`35.00 mm`** | **`35.30 mm`** | `-3.50 mm` |
| Mass (Single Servo) | `60.0 g` | **`74.5 g`** | — | `+14.5 g` |
| Hip Lateral Offset (`L1`) | `49.6–51.6 mm` | **`52.00 mm`** (locked) | **`52.00 mm`** | `+2.40 mm` max |

**Fusion 360 Procedure (`DX_14_HAA_Mount_*` and `DX_21_HipHub_STS3250`):**
1. **Insert Reference `DX_51_Servo_STS3250` STEP/Envelope:** Position the 12 V `STS3250` reference body inside each HAA mount (`4×`) and each hip hub (`8×` for HFE + KFE) so its **25T output spline axis is strictly coaxial** with the existing stock Dingo joint axis (`Assemble → Rigid Group` / `Joint → Rigid` on spline origin).
2. **Widen & Lengthen Servo Cavities:**
   * Activate `DX_14_HAA_Mount_FL` and create a sketch on the servo flange datum plane.
   * Project the `STS3250` silhouette (`Create → Project`), offset outward by `fdm_clr = 0.30 mm` (`45.52 × 25.02 mm`), and `Extrude → Cut` to depth `35.30 mm` (plus a `4.0 × 8.0 mm` relief notch on **both** ends of the servo housing so the dual 3-pin serial bus connectors plug in without bending pins).
   * Because the `STS3250` is `3.50 mm` shallower than the `DS3235SG` (`35.00 mm` vs. `38.50 mm`), add a `3.50 mm` rear backing boss (`Extrude → Join`) or verify flange shoulder seating so the servo flange sits flush and fully supported.
   * *(SolidWorks equivalent: `Insert → Face → Move` or cut-extrude sketch derived from the `STS3250` reference part in-context.)*
3. **Update Mounting Bosses & Wall Thickness:**
   * Replace stock self-tapping servo screw holes with **`Ø4.10 mm × 5.2 mm` deep pilot bores** sized for **M3 brass heat-set inserts (`OD 4.6 mm × L 4.0 mm`)** matching the `STS3250` 4-bolt flange pattern.
   * Check minimum wall thickness around every pocket using `Inspect → Section Analysis`: maintain **`≥ 3.2 mm` wall** on all load-bearing faces (`≥ 2.4 mm` radial wall around every M3 heat-set boss).
4. **Update Lateral Hip Offset to `L1 = 52.0 mm`:**
   * In `DX_21_HipHub_STS3250`, shift the HFE output plane outward along `y_sign * +Y` so the distance from the `6705-2RS` HAA bearing axis to the sagittal thigh centerline equals **`52.00 mm`** exactly (`+2.4 mm` gain clears the `24.72 mm` wide `STS3250` aluminum mid-case and serial cable plug).
5. **Preserve Every Bearing Load Path (Zero Cantilever Loads on Servo Splines):**
   * **HAA Pivot:** Keep the `6705-2RS` (`25 × 32 × 4 mm`) bearing seat bore concentric (`±0.05 mm`) with the HAA servo spline axis. Ground reaction moments about `Y` and `Z` must transfer through the `6705-2RS` race into `DX_11_MainFrame_Lower`, never into the HAA servo spline.
   * **HFE & KFE Pivots:** Keep the stock Dingo `684ZZ` (`4 × 9 × 4 mm`) radial bearings and `F4-10M` (`4 × 10 × 4 mm`) axial thrust bearings on the opposite side of the thigh/hip clevis so radial and axial impacts bypass the servo output gear train.
   * Run `Inspect → Interference` across `DX_21_HipHub_STS3250` + `DX_51_Servo_STS3250` + `DX_52`/`DX_53`/`DX_54` bearings and confirm **zero overlaps**.

---

### Adaptation 2 — CoM-Centered 4S 2200 mAh LiPo Belly Tray & Electronics Bay

Stock Dingo places a heavy 4S 4000 mAh LiPo at the rear (`x_CoM ≈ -40 mm`, causing rear-leg overload on uphill ramps) and relies on dual 60 mm fans to cool overloaded `DS3235SG` servos. `Dingo-X` eliminates both defects:

**Fusion 360 Procedure (`DX_11`, `DX_12`, `DX_13`, `DX_15`, `DX_16`):**
1. **Remove Legacy Rear Bias & Fan Shrouds:**
   * In `DX_11_MainFrame_Lower` and `DX_12_TopPlate_Rigid`, remove the rear battery cradle walls and dual 60 mm cooling fan cutouts/shrouds (`Select faces → Delete` in Solid/Direct edit or sketch-patch `Extrude → Join` across cutouts to restore a continuous `3.0 mm` rigid top deck).
   * Add a clean M3 `20 × 20 mm` top payload mounting grid centered near `(+5.0, 0.0, +34.0) mm` for future RGB-D / 2D LiDAR sensors (`+0.25 kg` payload margin).
2. **Model Centered Belly Battery Tray (`DX_13_BatteryTray_Centered`):**
   * Create a new component `DX_13_BatteryTray_Centered` centered symmetrically at **`X = 0.0 mm, Y = 0.0 mm, Z = -18.0 mm`** in `base_link` coordinates.
   * Internal pocket dimensions: **`107.0 × 37.0 × 34.0 mm`** (fits a `105 × 35 × 32 mm`, `230 g` 4S 2200 mAh LiPo with `1.0 mm` closed-cell vibration foam clearance on all sides).
   * Cut two `18.0 × 3.5 mm` Velcro battery-strap pass-through slots along `±X` (`X = ±32 mm`), plus `5.0 mm` fore/aft hard retention lips so rapid deceleration (`20°` downhill braking) cannot shift the pack longitudinally.
   * Provide a side XT60 + balance-lead exit slot (`14 × 10 mm`) oriented toward the dual-buck input bus.
3. **Symmetric Power & Compute Tray (`DX_15_ElectronicsTray_BuckMount`):**
   * Mount the **dual 15 A synchronous 12 V buck regulators** (`DX_33_Buck15A_Left` at `Y = +26 mm`, `DX_34_Buck15A_Right` at `Y = -26 mm`) symmetrically left/right to balance lateral CoM (`y_CoM = 0.0 mm`) and shorten high-current 12 V runs to the Left-6 and Right-6 servo banks.
   * Reserve adjacent tie-down cradles for the `2200 µF` low-ESR bulk capacitors + `15 V` TVS clamping diodes and the dual 1 Mbps TTL UART bus hub (`DX_35_UART_BusHub_Dual`), with the Raspberry Pi 4 (`DX_32_SBC_RPi4`) centered above (`CoM ≈ (+2.0, 0.0, +14.0) mm`).
4. **Rigid CoM-Aligned IMU Mounting Boss (`DX_16_IMU_Boss_Mount`):**
   * Extrude a rigid boss integrated into `DX_12_TopPlate_Rigid` locating the IMU sensor die (`imu_link`) at **`(0.0, 0.0, +24.0) mm`** in `base_link`.
   * Include two `Ø2.5 mm` precision alignment dowel pins (or slotted M2.5 brass insert bosses) aligned parallel to `+X` and `+Y` to hold IMU installation orthogonality within `±0.5°` with zero cantilevered flex.
5. **Verify Static Balance:** Assign component masses (`DX_31` = `230 g`, `DX_51` ×4 HAA = `4 × 74.5 g`, etc.) and run `Inspect → Center of Mass` on `DX_10_Chassis` + `DX_30_Electronics`. Confirm **`|x_CoM| ≤ 1.5 mm`** (Phase 2 target: **`+0.4 mm` nominal / `+1.1 mm` gross**) and **`|y_CoM| ≤ 0.5 mm`**. *(SolidWorks: `Evaluate → Mass Properties → Show Center of Mass`.)*

---

### Adaptation 3 — Compliant Hemispherical Contact-Sensing Foot (`DX_40_FootContact`)

Because high-ratio `STS3250` metal-gear servos (`~1:345`) are non-backdrivable, reliable terrain adaptation in Phase 10 requires mechanical compliance paired with dedicated binary/analog foot-contact sensing.

**Fusion 360 Procedure (`DX_23_ShinLink_138mm` and `DX_40_FootContact`):**
1. **Establish Foot Datum (`<leg>_foot_link`):**
   * Place a Construction Point at **`(0.0, 0.0, -138.1 mm)`** relative to the `<leg>_kfe_joint` origin (`-L3` along shin `-Z`). This point is the **exact spherical center** of the foot.
2. **Model 85A TPU Hemispherical Shell (`DX_41_FootShell_TPU85A_R14`):**
   * Sketch a `R = 14.0 mm` (`Ø28.0 mm`) semicircular profile centered on `<leg>_foot_link` with an upper cylindrical skirt (`+8.0 mm` toward `+Z`) and `Revolve 360°`.
   * Shell the underside to a **`2.8 mm` nominal wall** (`Modify → Shell`) with an internal central striker nub that depresses the contact sensor upon `≥ 1.5 N` vertical or oblique touchdown (effective spherical contact across `±35°` terrain slope).
   * Add shallow `0.6 mm` radial traction grooves on the lower hemisphere to maintain high friction (`μ ≥ 0.85`) on ramps and cobbles.
3. **Model Rigid Switch/FSR Core & Overload Hard-Stop (`DX_42_FootCore_SwitchHolder`):**
   * Inside the upper cavity of `DX_41`, model a rigid ABS/PETG core (`DX_42`) bolted to the shin tip via `DX_44_RetainingCollar_M3` (two M3 × 8 mm screws into M3 heat-set inserts for 2-minute field swap).
   * **Dual-Sensor Pocket Geometry:** Cut a stepped internal recess accepting **either**:
     * **Primary (Binary Digital):** An **Omron `D2F-01L` / `D2F-L` subminiature micro-switch** (`12.8 × 5.8 × 6.5 mm`, actuation force `~0.74 N`, `1.2 mm` compliant pre-travel), retained by two `Ø2.0 mm` locator pins; **OR**
     * **Alternative (Analog Force):** A **`12.7 mm` Interlink `FSR400`** seated against a flat `Ø13.0 × 3.0 mm` rigid backing puck.
   * **Critical Mechanical Hard-Stop:** Ensure that after `1.5 mm` of TPU compression (past switch actuation), the upper TPU shoulder bottoms squarely onto the rigid rim of `DX_42_FootCore_SwitchHolder` so **`> 30 N` trot touchdown shocks bypass the micro-switch housing completely**.
4. **Recessed Shin Wire Channel (`DX_23_ShinLink_138mm`):**
   * Sweep a **`3.5 × 3.0 mm` recessed cable trench** along the trailing (`-X`) face of `DX_23_ShinLink_138mm` from the foot core cavity up to `12 mm` below the KFE pivot, with integrated snap-in retention tabs every `30 mm` (`28 AWG` silicone twisted pair).
   * Add a `3.0 mm` radius fillet at the KFE exit so the wire forms a stress-free service loop across the knee joint (`KFE ROM -145°..-30°`).

---

### Adaptation 4 — Coaxial 28T:32T Spur Transfer, Sleeved 4-Bar Pushrod & Coaxial Cable Routing

A naive direct pushrod from an offset KFE servo (`d_servo = 30.0 mm`) suffers `10.9°` of HFE chord swing and drops the minimum transmission angle to `γ_min ≈ 27.9° < 35°` across the full `130° × 115°` ROM. Furthermore, Euler buckling analysis (`four_bar_linkage_analysis.py`) proved a bare M3 stainless rod (`P_cr = 160.2 N`) yields only `SF_ROM = 1.51 < 3.0` under the `106.0 N` worst-case ROM load. `Dingo-X` resolves both mechanically:

**Fusion 360 Procedure (`DX_21`, `DX_24`, `DX_25`, `DX_26`, `DX_27`):**
1. **Side-by-Side STS3250 Layout (`DX_21_HipHub_STS3250`):**
   * Position the HFE `STS3250` output spline at local `O = (0.0, 0.0) mm` and the KFE `STS3250` output spline behind & above at **`S_srv = (-24.0, +18.0) mm`** (exact 3–4–5 Pythagorean center distance **`C = 30.000 mm`**, leaving an exact **`5.280 mm`** dividing wall/SAT gap between the two `45.22 × 24.72 mm` servo housings).
   * Lateral Y-stack inside `L1 = 52.0 mm`: `0–6 mm` inboard hub wall | `6–41 mm` dual `STS3250` bodies (`35.0 mm` depth) | `41–47 mm` `28T:32T` gear & pushrod plane (`b = 6.0 mm`) | `52.0 mm` sagittal leg centerline.
2. **Coaxial `28T:32T` Spur Gear Transfer & Exact 4-Bar Pivots (`cad/specs/dingo_x_cad_params.yaml`):**
   * Mount `DX_27_KFE_Pinion_28T_Gear` (`28T MOD-1.0` C45 steel, `b = 6.0 mm`) to the KFE servo 25T hub, meshing externally (`i_gear = 32/28 = 1.1429`, `rotation_sign = -1`, Lewis bending `SF_gear = 4.94`) with `DX_26_CoaxialCrank_32T_Gear` (`32T MOD-1.0`) supported on a **`6804-2RS` (`20 × 32 × 7 mm`)** bearing concentric with HFE axis `O`.
   * Apply the locked 4-bar parameters verbatim from [`cad/specs/dingo_x_cad_params.yaml`](../cad/specs/dingo_x_cad_params.yaml): **`r_crank_m = 0.0440 m` (`44.0 mm`)**, **`r_bellcrank_m = 0.0380 m` (`38.0 mm`)**, **`L_rod_m = 0.1380 m` (`138.0 mm`)**, **`phi_bell = +174.0°`**, open branch (`+1`).
   * Because the input crank is strictly coaxial with HFE, HFE rotation causes **zero** transmission-angle degradation: `γ(q2, q3)` remains strictly within **`[36.02°, 143.58°]`** across 100% of the locked ROM (`γ = 93.23°` at nominal stand, `96.59°` at impact; total servo span `261.34° < 360°`).
3. **Sleeved Compression Pushrod Assembly (`DX_24_Pushrod_Sleeved_M3_Al5x3`):**
   * Assemble an **M3 A2-70 stainless threaded rod** sleeved inside a **`5.0 mm OD × 3.0 mm ID × 108.0 mm` 6061-T6 aluminum compression tube** (`+3.66 g/leg`, clamped solidly between two `SI3T/K` M3 ball-joint rod ends and jam nuts at `L_rod = 138.0 mm` center-to-center). This raises conservative Euler buckling capacity to `P_cr = 953.5 N` (**`SF_ROM = 9.00`**, **`SF_impact = 15.20`**).
   * Sweep the motion study across extreme ROM corners and confirm `≥ 1.5 mm` radial clearance (`21.14 mm` min centerline clearance to HFE shaft `O`, `22.35 mm` to KFE shaft `K`).
4. **Coaxial Hollow-Bore Cable Routing:**
   * Route the 3-pin Feetech serial bus cable (feeding HFE → KFE servos in daisy-chain) and the 2-pin foot-contact twisted pair **coaxially through the hollow `Ø25.0 mm` inner bore of the `6705-2RS` HAA bearing**.
   * Model a smooth `Ø18.0 mm` chamfered cable grommet inside the `DX_21_HipHub_STS3250` hub neck (`R_fillet ≥ 2.5 mm`) and allocate a `180°` slack service loop (`R_bend ≥ 12 mm`) inside the chassis bay so `±35°` HAA rotation introduces only gentle axial torsion with zero chafing or pinch points.

---

### Adaptation 5 — Manufacturing, Material & DFM Table (Zero CNC Required)

Every custom structural and compliant part in `Dingo-X` is engineered for **100% desktop FDM fabrication** (fits a standard `220 × 220 × 250 mm` build plate) paired strictly with low-cost COTS bearings, fasteners, and threaded rod—**zero CNC machining required**.

| Component Group | Material | Layer Height | Perimeters (Walls) | Infill Pattern & Density | Print Orientation & Critical DFM Rules |
| :--- | :---: | :---: | :---: | :---: | :--- |
| **Motor Mounts & Chassis Frame** (`DX_11`, `DX_12`, `DX_14`, `DX_21`) | **ABS or PETG** *(No PLA)* | `0.20 mm` | **4 walls** (`1.6 mm`) | **40% Gyroid** (5 top/bottom) | Print bearing bores flat to XY plane for maximum circularity; minimum `3.2 mm` wall around `STS3250` pockets; enclosure recommended for ABS (`70°C` thermal ceiling). |
| **Leg Links & Bellcrank** (`DX_22`, `DX_23`, `DX_25`) | **ABS or PETG** *(or PA-CF)* | `0.20 mm` | **4 walls** (`1.6 mm`) | **40% Gyroid** (5 top/bottom) | Lay links flat on XY bed so continuous perimeter fibers run longitudinally along `L2`/`L3` (resists bending & pushrod buckling); zero support inside `684ZZ` bores via `45°` teardrop/chamfer relief. |
| **Battery & Electronics Trays** (`DX_13`, `DX_15`, `DX_16`, `DX_42`, `DX_44`) | **PETG or ABS** | `0.20 mm` | **4 walls** (`1.6 mm`) | **30–40% Gyroid** | Print `DX_16_IMU_Boss_Mount` flat on bed so the IMU datum plane is parallel to the build plate (`±0.2°` flatness). |
| **Compliant Foot Shells** (`DX_41_FootShell_TPU85A_R14`) | **85A–90A TPU** | `0.20 mm` | **3 walls** (`1.2 mm`) | **20–25% Gyroid** | Print dome-down or dome-up with zero cooling overhang sag; `2.8 mm` wall tuned for `~1.5 mm` deflection before hard-stop engagement. |

#### Standardized FDM Tolerance & Hardware Callout Table

| Feature Type | Nominal Size | CAD Modeled Dimension (FDM) | Hardware / Purpose |
| :--- | :---: | :---: | :--- |
| **M3 Brass Heat-Set Insert Bore** | `OD 4.6 mm × L 4.0 mm` | **`Ø4.10 mm × 5.20 mm` deep** (`0.4 mm × 45°` entry chamfer) | `DX_56_HeatSet_M3_4p6x4`; maintain **`≥ 2.4 mm` radial boss wall** (`OD ≥ 8.9 mm`). |
| **M3 Through-Bolt Clearance Hole** | `M3` (`3.0 mm`) | **`Ø3.30 mm`** (close fit: `Ø3.20 mm`) | ISO 4762 M3 socket-head cap screws (stainless 18-8 / black oxide). |
| **STS3250 Servo Pocket Cavity** | `45.22 × 24.72 × 35.00 mm` | **`45.52 × 25.02 × 35.30 mm`** (`+0.30 mm` clearance) | Easy drop-in without warping servo case; positive flange retention via 4× M3 bolts. |
| **`6705-2RS` HAA Bearing Seat** | `25 × 32 × 4 mm` | **Outer bore `Ø32.15 mm`** (`+0.15/-0.00 mm`), `0.5 mm × 45°` lead-in | Light press fit + `1.0 mm` retention lip + M3 clamping cap. |
| **`684ZZ` Radial Bearing Seat** | `4 × 9 × 4 mm` | **Outer bore `Ø9.12 mm`** (`+0.12/-0.00 mm`), `0.4 mm × 45°` lead-in | HFE/KFE clevis support opposite servo horn. |
| **`F4-10M` Axial Thrust Seat** | `4 × 10 × 4 mm` | **Pocket `Ø10.25 mm`** (`+0.25 mm` radial clearance) | Seats flush against flat washer face; absorbs axial lateral loads. |
| **`6804-2RS` Coaxial Crank Bearing** | `20 × 32 × 7 mm` | **Outer bore `Ø32.15 mm`** (`+0.15/-0.00 mm`), concentric w/ HFE | Supports `DX_26_CoaxialCrank_32T_Gear` independently of HFE shaft. |
| **Sleeved 4-Bar Pushrod Coupler** | `M3` rod + `5×3 mm` Al tube | **`L_rod_m = 138.0 mm`** c-to-c (`108 mm` 6061-T6 sleeve) | M3 A2-70 rod inside `5×3 mm` 6061-T6 tube + 2× `SI3T/K` rod ends (`SF_ROM = 9.00`). |

---

## 4. Step-by-Step Fusion 360 → ROS 2 Export Checklist

Follow this exact sequence to guarantee **zero coordinate flips, zero scale errors, and physically faithful Gazebo dynamics** in Phases 4–5.

### Step 1 — Set Joint Origin Frames to Exact REP-103 Conventions
In Fusion 360, pose the entire assembly in the **Zero Pose (`q = [0, 0, 0]`, all four legs hanging straight down along `-Z`)**, then verify a named **Joint Origin** (`Assemble → Joint Origin`) on each exported link subassembly matching [`ARCHITECTURE_CONTRACT.md`](ARCHITECTURE_CONTRACT.md) verbatim:

| Exported Subassembly | URDF Link Name | Required Local Origin Position (in Parent Frame) | Required Local Axes |
| :--- | :--- | :--- | :--- |
| `DX_10_Chassis` + `DX_30_Electronics` | `base_link` | Global origin `(0, 0, 0)` (centroid of 4 HAA pivots) | `+X` fwd, `+Y` left, `+Z` up |
| `DX_36_IMU_Module` datum | `imu_link` | `(0.0, 0.0, +24.0) mm` from `base_link` | `+X` fwd, `+Y` left, `+Z` up |
| `DX_21_HipHub_STS3250` (+ HFE/KFE servos) | `<leg>_hip_link` | `(x_sign * 111.65, y_sign * 61.00, 0.0) mm` from `base_link` | `+X` HAA axis, `+Y` left, `+Z` up |
| `DX_22_ThighLink_130mm` | `<leg>_thigh_link` | `(0.0, y_sign * 52.00, 0.0) mm` from `<leg>_hip_link` | `+X` fwd, `+Y` HFE axis, `+Z` up |
| `DX_23_ShinLink_138mm` + `DX_25` | `<leg>_shin_link` | `(0.0, 0.0, -130.00) mm` from `<leg>_thigh_link` | `+X` fwd, `+Y` KFE axis, `+Z` up |
| `DX_40_FootContact` | `<leg>_foot_link` | `(0.0, 0.0, -138.10) mm` from `<leg>_shin_link` (sphere center) | `+X` fwd, `+Y` left, `+Z` up |

*(Tip: Before exporting each link STL, either translate a temporary export copy of that link so its Joint Origin coincides with the world origin `(0,0,0)` with identity orientation, or use a Fusion 360 URDF/mesh export script that transforms each body into its local Joint Origin frame automatically. SolidWorks equivalent: `File → Save As → .STL → Options → Output coordinate system = <link_frame_CSYS>`.)*

### Step 2 — Export Visual & Collision Meshes in Meters (`.STL` / `.DAE`)
1. **Binary `.STL` Visual Meshes:** Export each unique link (`base_link`, `hip_link_left/right`, `thigh_link`, `shin_link`, `foot_link`) as **Binary `.STL`** (`Refinement = Medium`, target **`≤ 15,000` triangles/link**) into `src/quadruped_description/meshes/visual/`.
2. **Unit Conversion (`mm → m`):** Fusion 360 exports `.STL` in document units (`mm`). Either:
   * Rescale all exported `.STL`/`.DAE` meshes by `0.001` once (e.g., via `trimesh` / Blender batch script) so every mesh file is natively in **meters** (`<mesh filename="..." scale="1 1 1"/>`), **OR**
   * Explicitly document `scale="0.001 0.001 0.001"` in `dingo_x.urdf.xacro` (native meter meshes with `scale="1 1 1"` are strongly preferred for Gazebo Fortress compatibility).
3. **Optional `.DAE` Colored Visuals:** Export multi-color visual assemblies (`ABS dark grey`, `anodized STS3250 red/black`, `85A TPU orange/black`) as COLLADA `.DAE` via Blender import/export with vertex/material colors baked in meters.
4. **Simplified Collision Meshes:** Generate decimated/convex-hull binary `.STL` collision meshes (`≤ 1,500` triangles/link) in `src/quadruped_description/meshes/collision/`. For `<leg>_foot_link`, **always use an analytic `<sphere radius="0.014"/>` primitive** in URDF/SDF (never a faceted STL) so Gazebo Fortress generates smooth, jitter-free ground contact normals.

### Step 3 — Verify Mass & Moments of Inertia Against Phase 2 Parallel-Axis Theorem
In Fusion 360, assign realistic effective densities before inspecting inertia (`Modify → Physical Material` + `Properties → Mass Override` for COTS electronics/servos):
* Printed 40% gyroid ABS: effective density `~0.60 g/cm³` (PETG: `~0.74 g/cm³`).
* COTS overrides: `DX_51_Servo_STS3250 = 74.5 g` each, `DX_31_Battery_4S_2200mAh = 230.0 g`, `DX_32_SBC_RPi4 + dual bucks + hub = 245.0 g`.

For each link subassembly, right-click → **`Properties → Physical`** *(SolidWorks: `Evaluate → Mass Properties`, referencing the link's local REP-103 coordinate system)*, convert Fusion's `kg·mm²` to URDF `kg·m²` by dividing by **`10⁶`** (or `g·mm²` by **`10⁹`**), and verify against the Phase 2 targets:

| Link | Phase 2 Mass Target (kg) | Allowed CAD Tolerance | Phase 2 `(Ixx, Iyy, Izz)` Target (`kg·m²`) | Verification Gate |
| :--- | :---: | :---: | :---: | :--- |
| `base_link` *(Nominal)* | `1.390` | `±5%` (`1.32–1.46 kg`) | `(0.002080, 0.008833, 0.010039)` | `|x_CoM| ≤ 1.5 mm`, `|y_CoM| ≤ 0.5 mm`, PD + triangle check |
| `base_link` *(Gross +Payload)* | `1.640` | `±5%` (`1.56–1.72 kg`) | `(0.002801, 0.009653, 0.010287)` | Includes `+0.250 kg` payload at `(+5, 0, +52) mm` |
| `<leg>_hip_link` (×4) | `0.220` | `±8%` | `(0.000101, 0.000136, 0.000145)` | **Must include both HFE & KFE STS3250 servos (`0.149 kg`), CoM at `(0, y_sign * 0.0260, 0) m`** |
| `<leg>_thigh_link` (×4) | `0.075` | `±10%` | `(0.000109, 0.000111, 0.000009)` | CoM near `(0, 0, -0.065) m`; includes pushrod mass |
| `<leg>_shin_link` (×4) | `0.065` | `±10%` | `(0.000105, 0.000106, 0.000005)` | CoM near `(0, 0, -0.069) m` |
| `<leg>_foot_link` (×4) | `0.025` | `±15%` | `(1.96e-6, 1.96e-6, 1.96e-6)` | Sphere center at `<leg>_foot_link` origin |

> **Critical Inertia Sign Check:** Fusion 360 and SolidWorks define off-diagonal products of inertia with opposite sign conventions in some dialogs; confirm `Ixy`, `Ixz`, `Iyz` signs against the URDF `<inertia>` convention ($I_{xz} = -\int x z\,dm$, so positive mass at `+x, +z` yields negative `Ixz`, matching Phase 2's `Ixz = -0.000008` nominal / `-0.000061` gross) and validate every tensor is symmetric positive-definite with $I_1 + I_2 > I_3$.

### Step 4 — Export Master Neutral STEP Archive (`DingoX_Adapted.STEP`)
1. Pose `DX_00_TopAssembly` in **Zero Pose (`q = [0, 0, 0]`)** with all COTS servos, bearings, battery, and electronics visible.
2. Select `File → Export → Type: STEP Files (*.stp, *.step)` (AP214/AP242) and save to **`cad/adapted/DingoX_Adapted.STEP`**. *(SolidWorks: `File → Save As → STEP AP214`.)*
3. Also save a native parametric backup (`cad/adapted/DingoX_Adapted.f3z` or `.SLDASM` Pack-and-Go) and capture a nominal-stand (`q_nom = [0.0, +0.7503, -1.4470] rad`, `H_nom = 215 mm`) isometric render for portfolio documentation.

### Step 5 — Phase 4 Integration Sign-Off Checklist
- [ ] All 5 adaptations (STS3250 pockets + `L1 = 52.0 mm`, centered 4S 2200 mAh LiPo tray + IMU boss, Ø28 mm TPU contact-sensing foot, 4-bar pushrod clearance & coaxial HAA bore routing, ABS/PETG DFM + M3 heat-set inserts) completed with zero `Inspect → Interference` errors.
- [ ] All per-link `.STL`/`.DAE` meshes exported in meters relative to exact REP-103 Joint Origins.
- [ ] Fusion 360 `Properties → Physical` mass, CoM (`|x_CoM| ≤ 1.5 mm`), and inertia tensors reconciled within tolerance against Phase 2.
- [ ] `cad/adapted/DingoX_Adapted.STEP` exported cleanly and re-imported in a blank viewer tab to verify zero missing bodies or corrupted surfaces.
- [ ] Ready for Phase 4 (`xacro` expansion, `check_urdf`, RViz2 TF/collision inspection, and Gazebo Fortress `500 Hz` drop test).
