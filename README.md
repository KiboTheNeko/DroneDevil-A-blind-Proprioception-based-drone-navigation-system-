# DroneDevil: blind, proprioception-based drone navigation

A small quadrotor that navigates without camera or GPS, using an IMU, a downward time-of-flight (ToF) sensor, a forward IR sensor and per-motor current sensing.

> **Status: work in progress, simulation only.** Nothing has been flown. See [Limitations](#limitations) before quoting any number.

![Webots run: the altitude filter rejects the ToF jump over a 30 cm box](demo.gif)

## Video

**Upcoming on YouTube:** https://youtu.be/xnhMHqkAUAI

## Multi-terrain Gazebo flight

A five-waypoint courtyard course over dark asphalt, water, a terrace, a ramp and a trench, with two pillars to fly around.

![Gazebo chase view with the downward ToF and forward IR beams](reports/multiterrain/demo/sensor-view.png)

One headless lap per altitude mode, checked by `check_course.py`:

| Mode | Waypoints | Closest pillar gap (m) | Terrace altitude error (cm) | Trench altitude error (cm) |
|---|---|---|---|---|
| Terrain following (ToF) | 5/5 | 0.26 | 1.69 | 2.68 |
| Constant height | 5/5 | 0.32 | 0.29 | 0.80 |

Errors are mean absolute values against simulator ground truth. Read them with the [limitations](#limitations): in constant-height mode ToF updates are rejected while travelling and the simulator executes velocity commands almost ideally, so its small errors say little about the estimator.

```sh
./aeroprop_qgc_multiterrain_gazebo/run.sh                    # GUI, loops the course
./aeroprop_qgc_multiterrain_gazebo/run.sh terrain headless   # one checked lap
./aeroprop_qgc_multiterrain_gazebo/run.sh inertial headless
```

This needs a local Podman image, `localhost/spray-sim:gz`, which this repo does not build. The GUI run also uses simulator position feedback. See the [launch guide](launch_guide.md) for the sensor overlay, minimap and QGroundControl options.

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
- **Legacy Gazebo log:** the original runner for `reports/gazebo_bracu_mission.csv` is missing. The multi-terrain flight above uses a separate world and controller.
- **Gazebo flight is not fully blind.** Headless laps take yaw and waypoint arrival from Gazebo ground truth, and estimate horizontal position by integrating commanded velocity. Gravity is disabled, and surface reflectance noise is added in software.
- **PCB is a skeleton.** Power stage, shunts, connectors and routing are missing, so the clean DRC means little.
- **No cost estimate yet.** The BOM has no prices.
- Each configuration was run once with one seed.

## Layout

| Path | Contents |
|---|---|
| `webots_tof_ge_drone/` | Webots world, C++ controller and estimator ([guide](webots_tof_ge_drone/README.md)) |
| `aeroprop_fc_v1/` | ESP32-C3 firmware and KiCad board |
| `aeroprop_qgc_multiterrain_gazebo/` | Multi-terrain world, flight controller, minimap and checker |
| `aeroprop_fem_gazebo_helium/` | Frame FEM, Gazebo world and model, runbook |
| `reports/` | Ablation logs, figures, LaTeX tables, [detailed summary](reports/paper_results_summary.md) |
| `*.step` | Frame and flight controller CAD |

## Reproducing

- **Webots:** open `webots_tof_ge_drone/worlds/tof_ge_drone.wbt`. Set `ABLATION_MODE` (1-4) and `OUT_CSV` to log each configuration.
- **Figures and tables:** `python3 reports/generate_paper_assets.py` (needs numpy and matplotlib). This overwrites `reports/paper_results_summary.md`.
- **Firmware:** `cd aeroprop_fc_v1/firmware && pio run`

## License

[MIT](LICENSE)
