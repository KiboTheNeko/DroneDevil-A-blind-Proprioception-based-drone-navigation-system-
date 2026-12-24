# DroneDevil: blind, proprioception-based drone navigation

A small quadrotor that navigates without camera or GPS, using an IMU, a downward time-of-flight (ToF) sensor, a forward IR sensor and per-motor current sensing.

> **Status: work in progress, simulation only.** Nothing has been flown. See [Limitations](#limitations) before quoting any number.

![Webots run: the altitude filter rejects the ToF jump over a 30 cm box](demo.gif)

## Current results

### Flying over a 30 cm box (Webots, one seeded run per configuration)

Without gating, the drone treats the box as the floor rising and climbs. The gated adaptive Kalman filter rejects the jump.

![Altitude ablation over the box](reports/figures/fig1_ablation_box_step.png)

| Configuration | Altitude surge over box (cm) | Estimate RMSE over box (cm) | Low-hover tracking RMSE (cm) |
|---|---|---|---|
| Static KF + PID | 46.56 | 27.55 | 1.03 |
| Current-only ground-effect compensation | 46.56 | 27.55 | 0.46 |
| IAE-KF + ToF ground-effect compensation | **0.69** | **0.56** | **0.30** |
| Full system (adds current observer and IR guard) | 0.69 | 0.56 | 0.30 |

The full system matches the row above it because this mission never gets close enough to the wall to trigger avoidance.

### Ground-effect estimation

![Ground-effect ratio and coefficient convergence](reports/figures/fig2_ge_ca_convergence.png)

### Flight regime from motor current

Free air, ground effect or front wall, classified correctly on about 85% of samples, using **synthetic** current signals.

![Current residuals and regime classification](reports/figures/fig3_current_regime_signatures.png)

### Frame stress (FreeCAD + CalculiX)

12.07 g CF-PETG frame at 4 x 0.65 N: peak von Mises 1.39 MPa, max deflection 0.040 mm, safety factor 36 against an assumed 50 MPa yield. Static load only.

![Von Mises stress map](reports/figures/fig4_fem_von_mises.png)

## Limitations

- **Simulated plant does not match the hardware.** The Webots drone is 1.0 kg with 127 mm rotor radius. The 8520-motor frame makes about 2.6 N of thrust in total, too little to lift 1 kg.
- **Current sensing is synthetic.** The controller generates motor currents from the simulator's true ground effect and wall distance, plus noise. The regime accuracy does not show real-world performance.
- **Gazebo mission is not reproducible from this repo.** `reports/gazebo_bracu_mission.csv` is a logged run, but its closed-loop runner is not included. The script in `gazebo_bracu_sim/scripts/` only integrates commanded velocity (open loop, no sensor feedback).
- **PCB is a skeleton.** Power stage, shunts, connectors and routing are missing, so the clean DRC means little.
- **No cost estimate yet.** The BOM has no prices.
- Each configuration was run once with one seed.

## Layout

| Path | Contents |
|---|---|
| `webots_tof_ge_drone/` | Webots world, C++ controller and estimator ([guide](webots_tof_ge_drone/README.md)) |
| `aeroprop_fc_v1/` | ESP32-C3 firmware and KiCad board |
| `aeroprop_fem_gazebo_helium/` | Frame FEM, Gazebo world and model, runbook |
| `reports/` | Ablation logs, figures, LaTeX tables, [detailed summary](reports/paper_results_summary.md) |
| `*.step` | Frame and flight controller CAD |

## Reproducing

- **Webots:** open `webots_tof_ge_drone/worlds/tof_ge_drone.wbt`. Set `ABLATION_MODE` (1-4) and `OUT_CSV` to log each configuration.
- **Figures and tables:** `python3 reports/generate_paper_assets.py` (needs numpy and matplotlib). This overwrites `reports/paper_results_summary.md`.
- **Firmware:** `cd aeroprop_fc_v1/firmware && pio run`

## License

[MIT](LICENSE)
