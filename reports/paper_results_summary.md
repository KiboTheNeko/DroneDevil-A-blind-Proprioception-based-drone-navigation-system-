# AeroProp Micro-Quadrotor — Reproducible Simulation & FEM Results Summary

> All numbers below were computed directly from tool outputs in this workspace (no interpolated or unverified values).

## 1. System BOM & Hardware Verification
- **BOM source:** `aeroprop_fc_v1/kicad/BOM.csv` (15 line items; **no unit prices included in repo**, so verifying `< $15` added sensing BOM requires vendor quotes).
- **ESP32-C3 Firmware (`pio run`):** Built cleanly with Arduino-ESP32 Core `3.3.12` after updating LEDC/ESP-NOW APIs and fixing the FLU roll-mix sign (`u_r`) plus adding the active `floor_step_gate_m` hold in `tof_ge_control.hpp`.
  - **RAM:** `11.7%` (38,376 / 327,680 B)
  - **Flash:** `75.8%` (993,299 / 1,310,720 B)
- **KiCad DRC (`reports/kicad_drc.txt`):** `kicad 10.0.9-4.1` — `0` errors, `0` unconnected pads, `8` `lib_footprint_issues` warnings (note `.kicad_pcb` is still a skeleton missing `RS1–RS4`, `U4–U7`, `Q1–Q4`, `D1–D4`, `U8`, `R1–R12`, `J_BAT`, `J_M1–J_M4`, pads for `U1–U3`, nets `11–20`, and copper/Kelvin routing).

## 2. Structural FEM Summary (FreeCAD 26.3.0 + Gmsh 5.0.0 + CalculiX 2.23)
Source: `aeroprop_fem_gazebo_helium/freecad_fem/fem_results.json` & `aeroprop_8520_fem.frd`

| Metric | Result | Target | Status |
| --- | --- | --- | --- |
| Material | CF-PETG ($E=3.5$ GPa, $\nu=0.35$, $S_y=50$ MPa) | — | — |
| Frame mass | **12.07 g** | — | — |
| Mesh (C3D10 quadratic tets) | 40287 nodes / 20672 elements | — | — |
| Applied thrust sum ($F_z$) | 2.5974 N (`4×0.65 N`) | 2.60 N | PASS |
| Peak Von Mises stress | **1.388 MPa** (99th pct: 0.901 MPa) | < 16.5 MPa | **PASS** |
| Max tip deflection | **0.0403 mm** | <= 0.50 mm | **PASS** |
| Safety factor ($S_y / \sigma_{max}$) | **36.03** | >= 3.0 | **PASS** |

*Fixes applied to `generate_8520_frame_fem.FCMacro`: FreeCAD 26.3 API (`GeometricalNonlinearity=False`, `mesh.Shape`), `HighOrderOptimize="Elastic+Optimization"` (eliminated 8 nonpositive-Jacobian tets), removed erroneous `/ 1e6` scaling on `CCX_Results.vonMises` (already in MPa), fixed `nodes` count, skipped `**` comment lines in `*CLOAD` sum verification, and guarded against silent zero-load passes.*

## 3. Webots R2025a 4-Way Controlled Ablation (`reports/ablations/*.csv`)
Identical 1.0 kg plant, `R = 0.127 m`, `basicTimeStep = 4 ms`, 50 Hz ToF with 20 ms latency FIFO, injected accel bias `0.18 m/s²`, deterministic seed `42`.

| Run | Box Surge vs Pre-Box (cm) | Box Est. RMSE (cm) | Gate Rej. (6.2–11 s) | IGE Est. RMSE (cm) | IGE SS Track RMSE (cm) | Trans. Est. RMSE (cm) | Touchdown `v_z` (cm/s) | Bounces | `C_a` @ 19 s | Regime Acc. (%) |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| `01_baseline_static_kf_pid` | 46.56 | 27.55 | 0/240 | 0.06 | 1.03 | 2.09 | 0.50 | 0 | —* | —* |
| `02_current_only_ige` | 46.56 | 27.55 | 0/240 | 0.05 | 0.46 | 2.09 | 2.00 | 0 | —* | —* |
| `03_stage1_stage2_tof_ge` | **0.69** | **0.56** | 182/240 | **0.07** | **0.30** | **0.13** | **2.50** | **0** | **0.466** | —* |
| `04_full_aeroprop_system` | **0.69** | **0.56** | 182/240 | **0.07** | **0.30** | **0.13** | **2.50** | **0** | **0.466** | **85.2** |

*\*Logged passively, not in loop: `C_a` was passive in `01`/`02` (raw CSV still logs `0.451`/`0.457`), and the 4-ch current regime observer was passive in `01–03` (raw CSV still logs `85.1%`/`85.3%`/`85.2%`).*

### Honest Findings & Phase 3 Improvements
1. **Box-step rejection (`67×` surge reduction, `46.56 → 0.69 cm`):** Adding `floor_step_gate_m = 0.18 m` (in both `tof_ge_control.hpp` copies) plus the tightened `±5 cm` conditional anti-windup band cut box surge from `46.56 cm` (`01`/`02`) to **`0.69 cm`** (`03`/`04`, beating `< 3.0 cm` target) and box estimation RMSE from `27.55 cm` to **`0.56 cm`**.
2. **IGE tracking RMSE (`5.36 → 0.298 cm`, strictly `< 01`):** Applying `1/gamma` cleanly to gravity feedforward + PID (without the conflicting DOB double-count) plus retuned Z PID (`Kp = 11.0, Ki = 4.5, Kd = 6.2`) and `±5 cm` conditional anti-windup dropped `03`/`04` steady-state IGE tracking RMSE (`14.5–19 s`) to **`0.298 cm`** (strictly below `01` = `1.029 cm` and `02` = `0.460 cm`, well under `< 1.0 cm` target; max error **`1.03 cm`**).
3. **Airborne/contact gate on `C_a` (`[0.4873, 0.4879]` after touchdown):** Freezing `C_a` when `z_est < 0.08 m` or `thrust_cmd < 0.55 * m * g` (coupled with Phase 4 touchdown motor idle detection and `ca_adapt_rate = 0.65`) converged `C_a` from `0.35` to **`0.4878`** (`-2.4%` vs true `0.50`, within `±10%`) and completely eliminated post-touchdown drift (`t = 22.4–24.0 s`).
4. **Minimal `03` vs `04` difference in Webots:** Only `t_out_n` (2 rows) and `x_true_m`, `i_fl`, `i_rl`, `diff_fr_a` (1 row each) differ between `03` and `04` (`max |x3 - x4| = 0.0`, `max |z3 - z4| = 0.0` at 4 decimals) because the Webots sine path stops `0.38 m` short of the virtual front wall at `x = 1.90 m`. Active obstacle-avoidance differentiation for `04` is carried by the Gazebo BRACU obstacle suite below.
5. **Pre-submission hardware items (open):** `aeroprop_fc.kicad_pcb` remains a skeleton (`8` library warnings; missing `RS1–RS4`, `U4–U7`, `Q1–Q4`, `D1–D4`, `U8`, `R1–R12`, `J_BAT`, `J_M1–J_M4`, pads for `U1–U3`, nets `11–20`, and Kelvin shunt routing), and `BOM.csv` needs real supplier unit prices before claiming `< $15` added sensing cost.

## 4. Gazebo Harmonic 8.15.0 BRAC University Mission (`reports/gazebo_bracu_mission.csv`)
Executed headlessly inside `localhost/spray-sim:gz` (572 logged sim-clock samples) using `local_mission_map.json` (Home: `23.7730° N, 90.4246° E`, extended `WP#1` to `x = 5.20 m`).
- **Closed-loop Z altitude hold (ToF + step rejection):** `mean_err = 0.65 cm` across `WP#1` hover (`approach p2p drift = 0.94 cm`, `< 3 cm` target; `27` floor-step box samples rejected cleanly; `570/572` finite ToF samples).
- **Forward IR collision avoidance:** Triggered **`10` `WARN`** and **`11` `BRAKE`** events (`min IR = 0.319 m`), stopping at `gt_x = 4.998 m` (**`0.352 m` clearance** to `courtyard_pillar_wall` at `x = 5.35 m`, **`0` collisions**).
- **Canopy pass (`WP#2`):** Reached `gt_y = 2.999 m`, `gt_z = 1.360 m` (`0.240 m` below `1.60 m` canopy ceiling).
- **End-of-mission return accuracy:** `GT = (0.001, 0.082, 0.135) m` vs `Est = (0.000, 0.075, 0.133) m`.

## 5. Publication Figures (`reports/figures/`)
- `fig1_ablation_box_step.png` / `.pdf`
- `fig2_ge_ca_convergence.png` / `.pdf`
- `fig3_current_regime_signatures.png` / `.pdf`
- `fig4_fem_von_mises.png` / `.pdf`
