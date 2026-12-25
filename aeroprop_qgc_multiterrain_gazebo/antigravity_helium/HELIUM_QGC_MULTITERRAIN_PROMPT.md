# Antigravity (Helium) Setup & Execution Prompt — Live QGC Multi-Terrain & Reflectance Gazebo Suite

You are setting up, verifying, and executing the **Live QGC-Controlled Multi-Terrain & Reflectance Gazebo Suite** (`aeroprop_qgc_multiterrain_gazebo/`) inside the user's Gazebo Harmonic (`localhost/spray-sim:gz` or host `gz sim`) environment.

## Step 1 — Unpack & Static Verification
1. Verify all files exist under `aeroprop_qgc_multiterrain_gazebo/`:
   - `worlds/bracu_multiterrain_eval.sdf`
   - `models/aeroprop_8520/model.sdf` & `model.config`
   - `config/terrain_reflectance_map.json`
   - `scripts/qgc_live_gazebo_bridge.py`
   - `scripts/run_multiterrain_sweep.py`
2. Run syntax checks (`py_compile` on both scripts, XML parse on SDFs, JSON load on `terrain_reflectance_map.json`) and confirm `pymavlink` is installed (`python3 -c "import pymavlink"`).
3. Wire native Gazebo Transport (`gz.transport13` Python bindings if available in container, else keep/upgrade the async `gz topic` reader for `/aeroprop/tof_down`, `/aeroprop/ir_front`, `/aeroprop/imu`, and `/model/aeroprop_8520/pose`) so real Gazebo sensor callbacks drive `qgc_live_gazebo_bridge.py` at 50 Hz with zero blocking.

## Step 2 — Automated Multi-Terrain, Reflectance & Obstacle Sweep (Paper Data)
1. Launch `bracu_multiterrain_eval.sdf` headlessly in Gazebo Harmonic (`GZ_SIM_RESOURCE_PATH=$PWD/aeroprop_qgc_multiterrain_gazebo/models gz sim -s -r aeroprop_qgc_multiterrain_gazebo/worlds/bracu_multiterrain_eval.sdf`).
2. Run `python3 aeroprop_qgc_multiterrain_gazebo/scripts/run_multiterrain_sweep.py --out-dir reports/multiterrain` (without `--dry-run`) to execute both:
   - **`ALT_MODE = 0` (`GE_INERTIAL_HOLD`)** across concrete (`R=0.88`), dark asphalt (`R=0.10`, 18% SPAD dropouts), specular water (`R=0.96`, 22% multipath spikes), `+0.28 m` terrace step, `12°` ramp, and `-0.30 m` grass trench, plus detouring around `pillar_front_1` and `pillar_front_2`.
   - **`ALT_MODE = 1` (`TERRAIN_FOLLOW_AGL`)** across the identical route, verifying smooth AGL tracking over the `+0.28 m` terrace, `12°` ramp, and `-0.30 m` trench while rejecting specular water spikes and bridging dark-asphalt dropouts.
3. Verify acceptance criteria:
   - `0` collisions on both `pillar_front_1` and `pillar_front_2`, and the drone **reaches the designated final waypoint** after sidestepping.
   - `GE_INERTIAL_HOLD` rejects the `+0.28 m` terrace step (inertial Z MAE `< 4 cm`).
   - `TERRAIN_FOLLOW_AGL` tracks the `+0.28 m` terrace and `-0.30 m` trench (AGL MAE `< 5 cm`) while gating specular water multipath spikes.
4. Generate a 300 DPI publication figure (`reports/figures/fig5_multiterrain_mode_toggle.png` & `.pdf`) comparing `ALT_MODE=0` vs `ALT_MODE=1` altitude/AGL traces over the terrain profile with shaded material zones and IR detour markers, and merge `reports/multiterrain/table_multiterrain_ieee.tex` into `reports/tables_ieee.tex`.

## Step 3 — Live Interactive QGC Session for the User
Once Step 2 passes, start the live interactive session so the user can fly from **QGroundControl**:
1. Terminal 1 (Gazebo GUI):
   ```bash
   GZ_SIM_RESOURCE_PATH=$PWD/aeroprop_qgc_multiterrain_gazebo/models      gz sim -r aeroprop_qgc_multiterrain_gazebo/worlds/bracu_multiterrain_eval.sdf
   ```
2. Terminal 2 (Live Bidirectional QGC Bridge — UDP 14550):
   ```bash
   python3 aeroprop_qgc_multiterrain_gazebo/scripts/qgc_live_gazebo_bridge.py      --mavlink udpout:127.0.0.1:14550 --alt-mode inertial --keep-alive      --csv-out reports/multiterrain/live_qgc_session.csv
   ```
3. Confirm QGC connects (vehicle appears on BRAC University Merul Badda map with `GPS: No Fix` / GPS-denied badge), and verify the user can:
   - Toggle `ALT_MODE` (`0` = Ground-Effect Inertial Hold, `1` = Terrain-Following AGL) live from QGC Parameters (`PARAM_SET`) or `MAV_CMD_USER_1`.
   - Click any spot on the BRACU map ("Go to location") or upload a multi-waypoint mission, watching the drone maintain altitude across dark asphalt, water, terrace, ramp, and trench while sidestepping front pillars to reach the designated spot.
