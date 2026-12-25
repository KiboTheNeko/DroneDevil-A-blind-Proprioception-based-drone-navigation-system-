#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")"
mode=${1:-terrain}
view=${2:-gui}
[[ $mode == terrain || $mode == inertial ]] || exit 2
[[ $view == gui || $view == headless ]] || exit 2
mkdir -p ../reports/multiterrain/demo
opts=()
if [[ $view == gui ]]; then
    # Keep host-network camera discovery separate from headless worlds.
    opts+=(-e GZ_DISCOVERY_MSG_PORT=17841 -e GZ_DISCOVERY_SRV_PORT=17842)
    opts+=(-e DISPLAY -v /tmp/.X11-unix:/tmp/.X11-unix:ro)
    if [[ -f ${XAUTHORITY:-} ]]; then
        opts+=(-v "$XAUTHORITY:/tmp/Xauthority:ro" -e XAUTHORITY=/tmp/Xauthority)
    fi
    if [[ -d /tmp/gz_pymav/pymavlink ]]; then
        opts+=(-v /tmp/gz_pymav:/opt/pymav:ro --network=host)
    fi
fi
exec podman run --rm --name "aeroprop-$view-$mode" "${opts[@]}" \
    -v "$PWD:/demo:ro" -v "$PWD/../reports/multiterrain/demo:/logs" \
    -e GZ_PARTITION="aeroprop-$view-$mode-$$" -e LIBGL_ALWAYS_SOFTWARE=1 \
    -e GZ_SIM_RESOURCE_PATH=/demo/models -e QT_X11_NO_MITSHM=1 \
    localhost/spray-sim:gz bash -ec '
    source /opt/ros/jazzy/setup.bash
    args=(--no-mavlink --max-time-s 100)
    sim=()
    if [[ $2 == headless ]]; then
        sim=(-s --headless-rendering)
    else
        if [[ -d /opt/pymav ]]; then
            export PYTHONPATH="/opt/pymav:$PYTHONPATH"
            args=(--mavlink udpout:127.0.0.1:14550)
        fi
        args+=(--repeat --keep-alive --pose-feedback --max-time-s 3600)
    fi
    gz sim -r "${sim[@]}" /demo/worlds/bracu_multiterrain_eval.sdf &
    server=$!
    trap "kill -INT $server 2>/dev/null || true" EXIT
    if [[ $2 == gui ]]; then
        for attempt in {1..12}; do
            kill -0 "$server"
            timeout 3 gz topic -t /gui/track -m gz.msgs.CameraTrack -p "track_mode: FOLLOW follow_target: {name: \"aeroprop_8520\"} follow_offset: {x: -0.72 y: -0.08 z: 0.46} follow_pgain: 0.55 track_pgain: 0.55" || continue
            if timeout 3 gz topic -e -n 1 -t /gui/currently_tracked | grep aeroprop_8520; then
                tracked=yes
                break
            fi
        done
        [[ $tracked == yes ]] || { echo "Camera did not acquire drone" >&2; exit 1; }
    fi
    log="/logs/${2}_${1}.csv"
    if [[ $2 == gui ]]; then
        : > "$log"
        python3 -u /demo/scripts/sensor_view.py &
        python3 -u /demo/scripts/minimap.py "$log" &
    fi
    python3 -u /demo/scripts/qgc_live_gazebo_bridge.py --default-mission --alt-mode "$1" \
        "${args[@]}" --csv-out "$log" &
    bridge=$!
    wait -n -p finished "$server" "$bridge"
    if [[ $2 == headless ]]; then
        [[ $finished == "$bridge" ]] || exit 1
        python3 /demo/scripts/check_course.py "/logs/${2}_${1}.csv"
    fi
    ' bash "$mode" "$view"
