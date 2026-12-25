# AeroProp Gazebo launch guide

## Start the flight

Run these commands in a desktop terminal. Keep the terminal open while flying.

```bash
cd path/to/this/repo
export DEMO=aeroprop_qgc_multiterrain_gazebo
export LOGS=reports/multiterrain/demo
./"$DEMO"/run.sh terrain
```

The launcher opens Gazebo, attaches the camera to the quad, starts the sensor
overlay and Python minimap, then flies the five-waypoint course repeatedly.
It stops after one simulated hour or when you close Gazebo. Press **Esc** to
release the camera. You can move or close the minimap independently.

| What you see | Meaning |
|---|---|
| Red line | Downward ToF measurement, starting 16 mm below the body centre |
| Blue fan | Five forward IR measurements across ±25°, up to 0.85 m |
| Dashed grey map route | Original waypoint connections |
| Mint line and arrow | Actual Gazebo path and nose direction, refreshed every 100 ms. HDG is clockwise from north. |
| Orange map blocks | Pillars; watch the quad turn and fly forward around them during `SIDESTEP` and `PASS` |
| START | First and last waypoint at (0, 0). The trail resets each lap. |

The rays use raw Gazebo scans. A missing return extends to maximum range.
The bridge adds simulated reflectance noise separately. The map shows the
flown detours and the planned return bend against the direct waypoint lines.
The IR fan rotates with the nose. During `TURN` the quad stops horizontal
motion until it faces within 3° of the next travel direction. The same
rule applies to the bend from WP 2 to WP 3, the flight home and detours.
Both GUI and headless runs obtain yaw from the Gazebo pose quaternion.

![Gazebo chase view with ToF and IR beams](reports/multiterrain/demo/sensor-view.png)

## Other launch commands

Use the same working directory and `DEMO` / `LOGS` variables as above in
each new terminal. Start one GUI at a time. Each run replaces the matching
CSV, so copy it first if you need to keep it.

```bash
# Constant world height instead of terrain following
./"$DEMO"/run.sh inertial

# In another terminal: inspect or stop the terrain GUI
podman ps
podman logs --tail 30 aeroprop-gui-terrain
podman stop aeroprop-gui-terrain
```

For inertial mode the container is `aeroprop-gui-inertial`. To reattach
the chase camera while the terrain GUI is running:

```bash
podman exec aeroprop-gui-terrain bash -lc '
  source /opt/ros/jazzy/setup.bash
  gz topic -t /gui/track -m gz.msgs.CameraTrack -p "track_mode: FOLLOW follow_target: {name: \"aeroprop_8520\"} follow_offset: {x: -0.72 y: -0.08 z: 0.46} follow_pgain: 0.55 track_pgain: 0.55"
'
```

## Minimap and sensor scripts

The launcher starts both automatically. To reopen the map on the host
with Python 3 and Tk, or inspect a saved run:

```bash
python3 "$DEMO/scripts/minimap.py" "$LOGS/gui_terrain.csv"
python3 "$DEMO/scripts/minimap.py" "$LOGS/headless_inertial.csv"
```

The map follows new rows in a growing file. A completed file shows its
last lap. Older logs without `route_xy` only contain the flown track.
To restart a failed sensor overlay, run this **inside the active simulator's
container** from another terminal; avoid running two copies:

```bash
podman exec -it aeroprop-gui-terrain bash -lc '
  source /opt/ros/jazzy/setup.bash
  python3 -u /demo/scripts/sensor_view.py
'
```

## Headless evaluation and reports

These two commands each start a fresh Gazebo server, fly one lap, then
run `check_course.py`. They omit the GUI, marker service, minimap, MAVLink
and demo pose feedback. Arrival checks still use measured Gazebo position.

```bash
./"$DEMO"/run.sh inertial headless
./"$DEMO"/run.sh terrain headless

# Repeat the checks without flying
python3 "$DEMO/scripts/check_course.py" \
  "$LOGS/headless_inertial.csv" "$LOGS/headless_terrain.csv"
```

Expect `5/5`, sampled pillar gaps of at least 10 cm and altitude errors for
the terrace and trench. Clearance checks use sampled geometry, not contact
events. New logs include ENU `yaw_rad` (zero east), `forward_mps` and
`yaw_rate_cmd` (rad/s). The checker compares measured yaw to travel direction
for horizontal steps of at least 12 mm, allowing 12° for sampling and rounding.
The model uses velocity control with gravity disabled.

To summarize both logs without changing the paper results:

```bash
python3 "$DEMO/scripts/run_multiterrain_sweep.py" \
  --from-demo "$LOGS" --out-dir "$LOGS/summary"
```

**Publishing replaces files.** The next block copies the verified logs to
`reports/multiterrain/bracu_{inertial,terrain}.csv`, updates the metrics
JSON and LaTeX table, writes Figure 5 PNG/PDF to `reports/figures/`, and
updates `reports/tables_ieee.tex`. Use a Python environment with NumPy and
Matplotlib. Save existing results before running it.

```bash
python3 "$DEMO/scripts/run_multiterrain_sweep.py" \
  --from-demo "$LOGS" --out-dir reports/multiterrain &&
python3 reports/generate_fig5_multiterrain.py
```

For a fast synthetic check without Gazebo, keep the outputs separate:

```bash
python3 "$DEMO/scripts/run_multiterrain_sweep.py" --dry-run --out-dir "$LOGS/synthetic"
python3 "$DEMO/scripts/check_course.py" "$LOGS"/synthetic/bracu_*.csv
```

## Manual pipeline: one component at a time

Use this alternative to `run.sh` when debugging. The commands below assume
the **same** local `localhost/spray-sim:gz` Podman image. The host provides
X11 or XWayland; the image provides Gazebo Harmonic, Python bindings and Tk.
The first terminal owns the container. Close any previous demo first.

**Terminal 1 — Gazebo:** run from the repository root with the variables above.

```bash
mkdir -p "$LOGS"
auth=()
if [[ -f ${XAUTHORITY:-} ]]; then
  auth=(-v "$XAUTHORITY:/tmp/Xauthority:ro" -e XAUTHORITY=/tmp/Xauthority)
fi
mav=()
if [[ -d /tmp/gz_pymav/pymavlink ]]; then
  mav=(-v /tmp/gz_pymav:/opt/pymav:ro --network=host)
fi
podman run --rm -it --name aeroprop-manual \
  -e DISPLAY -v /tmp/.X11-unix:/tmp/.X11-unix:ro "${auth[@]}" "${mav[@]}" \
  -e GZ_PARTITION=aeroprop-manual -e GZ_SIM_RESOURCE_PATH=/demo/models \
  -e GZ_DISCOVERY_MSG_PORT=17841 -e GZ_DISCOVERY_SRV_PORT=17842 \
  -e LIBGL_ALWAYS_SOFTWARE=1 -e QT_X11_NO_MITSHM=1 \
  -v "$PWD/$DEMO:/demo:ro" -v "$PWD/$LOGS:/logs" \
  localhost/spray-sim:gz bash -lc '
    source /opt/ros/jazzy/setup.bash
    gz sim -r /demo/worlds/bracu_multiterrain_eval.sdf
  '
```

**Terminal 2 — camera and rays:** wait until the scene appears.

```bash
podman exec -it aeroprop-manual bash -lc '
  source /opt/ros/jazzy/setup.bash
  gz topic -t /gui/track -m gz.msgs.CameraTrack -p "track_mode: FOLLOW follow_target: {name: \"aeroprop_8520\"} follow_offset: {x: -0.72 y: -0.08 z: 0.46} follow_pgain: 0.55 track_pgain: 0.55"
  python3 -u /demo/scripts/sensor_view.py
'
```

**Terminal 3 — flight controller:** start only one bridge per world.

```bash
podman exec -it aeroprop-manual bash -lc '
  source /opt/ros/jazzy/setup.bash
  python3 -u /demo/scripts/qgc_live_gazebo_bridge.py \
    --default-mission --alt-mode terrain --pose-feedback --repeat \
    --keep-alive --max-time-s 3600 --no-mavlink --csv-out /logs/manual.csv
'
```

**Terminal 4 — minimap:**

```bash
podman exec -it aeroprop-manual python3 /demo/scripts/minimap.py /logs/manual.csv
```

Close Gazebo to stop the manual pipeline, or run `podman stop aeroprop-manual`.

### Optional QGroundControl

The standard GUI launcher enables UDP output to `127.0.0.1:14550` when
`/tmp/gz_pymav/pymavlink` exists. That directory can disappear after reboot.
For the manual pipeline, replace `--no-mavlink` with
`--mavlink udpout:127.0.0.1:14550` and add
`export PYTHONPATH="/opt/pymav:$PYTHONPATH"` after sourcing ROS in terminal 3.
Use a compatible Python 3.12 pymavlink installation in the mounted directory.
Start QGC with UDP listening on port 14550. GPS fix type 0 is intentional.
`ALT_MODE=0` selects inertial hold and `ALT_MODE=1` selects terrain following.
The automated Gazebo checks do not verify the QGC interface.

### Troubleshooting

- **Missing image:** `podman image inspect localhost/spray-sim:gz` checks the local prerequisite. This repository does not build that image.
- **No GUI:** check `echo "$DISPLAY"` and run from your desktop session. Software rendering can run slower than real time.
- **No lines:** check `podman logs aeroprop-gui-terrain` for `GUI displaying 6 rays`. The overlay needs the GUI Marker Manager and both scan topics.
- **No path:** `tail -2 "$LOGS/gui_terrain.csv"` should show increasing simulation time. Resume Gazebo if paused.
- **No camera lock:** close stale demo containers, check discovery ports 17841/17842, then restart. The launcher waits for camera lock before takeoff.
