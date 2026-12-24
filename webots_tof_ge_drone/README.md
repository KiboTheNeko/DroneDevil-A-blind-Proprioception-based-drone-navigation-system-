# Webots Simulation: IMU + ToF Self-Tuning KF & Ground-Effect Compensation

## Quick Start (Webots R2023b+)

1. Unzip `webots_tof_ge_drone.zip` anywhere on your machine.
2. Open `worlds/tof_ge_drone.wbt` in Webots.
3. Build the C++ controller inside Webots (`Tools -> Text Editor` -> open `controllers/tof_ge_controller/tof_ge_controller.cpp` -> **Build**), or from a terminal with `WEBOTS_HOME` set:
   ```bash
   cd controllers/tof_ge_controller && make
   ```
4. Press **Play** in Webots.

## What You Will See Live

- **Live 3D Viewport HUD** displays real-time `z_true`, `z_KF`, `z_ToF`, estimated IMU bias `b_a`, Mahalanobis gate status (`PASS` / `REJECT`), adapted `R_ToF`, `gamma(z)`, online `C_a`, and compensated thrust `T_out`.
- **4-Phase Automatic Demo (24 s cycle):**
  1. `0–4 s`: Takeoff from ground effect (`0.10 m -> 1.00 m`).
  2. `4–11 s`: Overflight across the orange **30 cm floor-step box** (`X = 1.2 m`) — `Stage 1` Mahalanobis gate rejects the sudden ToF drop so altitude stays flat.
  3. `11–19 s`: Low-altitude ground-effect hover (`z = 0.17 m`) — press **`G`** in the Webots 3D view to toggle **Stage 2 Ground-Effect Compensation ON/OFF** and observe the bounce vs. damped hold.
  4. `19–24 s`: Soft landing into deep ground effect.

## Plotting Logged Telemetry

After running for 24+ seconds, plot `controllers/tof_ge_controller/telemetry.csv`:

```bash
python3 scripts/plot_telemetry.py controllers/tof_ge_controller/telemetry.csv
```
