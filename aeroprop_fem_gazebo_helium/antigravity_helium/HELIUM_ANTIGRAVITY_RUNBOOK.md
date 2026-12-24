# Autonomous Project Setup, Verification & Paper Data Runbook for Helium (Antigravity)

> **Role:** You are **Helium** running inside Antigravity (`agy`). Your job is to verify every hardware, FEM, firmware, and simulation artifact in this research project (*Low-Cost Aerodynamic-Aware & Proprioceptive GPS-Denied Micro-Quadrotor*), run all checks and simulations, apply user-directed corrections cleanly, and compile reproducible metrics and plots for an IEEE/MDPI research paper.

---

## Phase 0 — Workspace Inventory & Static Verification

1. **Unzip & Verify Directory Layout:**
   - Ensure the workspace contains:
     - `aeroprop_fc_v1/firmware/` (`platformio.ini`, `src/main.cpp`, `include/*.hpp`)
     - `aeroprop_fc_v1/kicad/` (`aeroprop_fc.kicad_pro`, `.kicad_pcb`, `.net`, `BOM.csv`)
     - `aeroprop_fc_pcb.step` and `aeroprop_8520_frame.step`
     - `freecad_fem/generate_8520_frame_fem.FCMacro`
     - `gazebo_bracu_sim/` (`worlds/bracu_merul_badda.sdf`, `models/aeroprop_8520/`, `scripts/qgc_mavlink_to_gps_denied_map.py`)
     - `webots_tof_ge_drone/` (Webots SIL ablation suite)

2. **Firmware Build Check (PlatformIO):**
   ```bash
   cd aeroprop_fc_v1/firmware && pio run
   ```
   - **Pass criterion:** Zero errors/warnings; verify flash/RAM usage fits ESP32-C3 SuperMini comfortably.

3. **KiCad ERC / DRC & Mechanical Clearance Check (via KiCad MCP):**
   - Load `aeroprop_fc_v1/kicad/aeroprop_fc.kicad_pcb`.
   - Verify:
     - Board outline is exactly `45.0 x 45.0 mm`.
     - 4× M3 mounting holes (`Ø3.2 mm`) sit at `(±18.5, ±18.5) mm` (`37.0 × 37.0 mm` pitch) with `≥ 6.0 mm` keepout courtyard for `6×3×8 mm` rubber dampers.
     - Zero strapping-pin pull-downs on `GPIO2 / GPIO8 / GPIO9`.
     - Unique I2C addresses (`0x68`, `0x29`, `0x40–0x43`).
     - High-side `20 mΩ` shunts (`RS1–RS4`) sit inline between `+BATT_1S` and `M1..4_POS` with Kelvin routing to `INA226 IN+/IN-`.
   - Save DRC report to `reports/kicad_drc.txt`.

---

## Phase 1 — FreeCAD FEM (CalculiX) Structural Validation

1. Run the headless CalculiX FEM macro:
   ```bash
   freecadcmd freecad_fem/generate_8520_frame_fem.FCMacro
   ```
2. Inspect `freecad_fem/fem_results.json` and log:
   - `max_von_mises_mpa` (Target: `< 16.5 MPa` for CF-PETG `Sy = 50 MPa`, i.e., **SF ≥ 3.0**)
   - `max_displacement_mm` (Target: `≤ 0.50 mm` at `2×` max thrust = `2.60 N`)
3. **Auto-Correction Trigger:** If `safety_factor < 3.0` or `max_displacement_mm > 0.50 mm`, increase arm rib height by `+1.0 mm`, re-export `aeroprop_8520_frame.step`, re-run CalculiX, and report the before/after delta to the user.

---

## Phase 2 — Automated Simulation & Ablation Data Collection

### 2A. Webots 4-Way Controlled Ablation (Identical Plant & Noise)
Run 4 back-to-back 24 s trials in `webots_tof_ge_drone/worlds/tof_ge_drone.wbt` and archive CSV logs to `reports/ablations/`:
1. `01_baseline_static_kf_pid.csv` (Static Q/R, GE comp OFF, current observer OFF)
2. `02_current_only_ige.csv` (Replicating arXiv:2310.17541 current-only IGE in 6-DOF)
3. `03_stage1_stage2_tof_ge.csv` (Self-tuning IAE-KF + Mahalanobis gate + ToF GE comp ON)
4. `04_full_aeroprop_system.csv` (Stage 1 + Stage 2 + 4-ch INA226 Aero Observer + Forward IR Guard)

### 2B. Gazebo BRAC University GPS-Denied MAVLink Mission
1. Launch Gazebo with `GZ_SIM_RESOURCE_PATH=gazebo_bracu_sim/models`:
   ```bash
   gz sim -r gazebo_bracu_sim/worlds/bracu_merul_badda.sdf
   ```
2. Connect QGroundControl (UDP `14550`, Home anchored at BRACU Merul Badda `23.7730° N, 90.4246° E`) and execute:
   ```bash
   python3 gazebo_bracu_sim/scripts/qgc_mavlink_to_gps_denied_map.py --mavlink udpout:127.0.0.1:14550
   ```
3. Verify `local_mission_map.json` is generated and the drone completes the 30 cm box overflight, canopy pass, and IGE landing without GPS.

---

## Phase 3 — User-Directed Iteration Protocol

- Whenever the user requests a hardware, CAD, or tuning adjustment (e.g., changing shunt resistance, damper pitch, PID/KF gains, or Gazebo obstacles):
  1. Modify only the targeted source file(s).
  2. Re-run **only** the affected verification stage (KiCad DRC / PlatformIO build / CalculiX FEM / Simulation).
  3. Present a concise diff table (Old Value → New Value → Metric Impact) before advancing to Phase 4.

---

## Phase 4 — Research Paper Data & Report Compilation

Compile `reports/paper_results_summary.md` and `reports/tables_ieee.tex` containing:
1. **System BOM & Cost Table:** Confirm total added sensing BOM `< $15` vs. MoCap/LiDAR baselines.
2. **FEM Structural Summary Table:** Mass (g), Peak Von Mises Stress (MPa), Max Tip Deflection (mm), Safety Factor.
3. **Ablation Benchmark Table (Beats Prior Art):**
   - IGE Altitude RMSE & Max Error (Target: `< 0.02 m` RMSE / `< 0.04 m` max vs. `0.30 m` in arXiv:2310.17541).
   - IGE↔OGE Transition RMS Error (Target: `< 3.0 cm` vs. `7.8 cm` in arXiv:2608.06707).
   - Floor-Step Box Surge Rejection (Target: `< 3 cm` vs. full 30 cm surge in Crazyflie stock Z-ToF).
   - Landing Touchdown Rate & Bounce Count (Target: `< 5 cm/s`, 0 bounces vs. `5.2 cm/s` in IJRASET 2026).
   - Aero/Wall Regime Classification Accuracy (Target: `> 85%` using 4× INA226 current residuals + `0` forward collisions with IR guard).
4. **Publication Figures (300 DPI PNG/PDF):**
   - Fig. 1: 4-way altitude tracking & 30 cm floor-step Mahalanobis gate rejection.
   - Fig. 2: Online `C_a` & `gamma(z)` convergence during low-altitude IGE hover/landing.
   - Fig. 3: 4-channel ESC current differential signatures (`Free Air` vs. `IGE/Ceiling` vs. `Front Wall`).
   - Fig. 4: FreeCAD CalculiX Von Mises stress contour plot of the 8520 micro-quad frame.
