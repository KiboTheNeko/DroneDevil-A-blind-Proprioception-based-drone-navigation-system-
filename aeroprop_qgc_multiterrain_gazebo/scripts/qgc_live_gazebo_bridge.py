#!/usr/bin/env python3
"""
Live Bidirectional QGroundControl (MAVLink) <-> Gazebo Harmonic Bridge
for GPS-Denied Multi-Terrain, Reflectance-Aware, & Obstacle-Avoiding Micro-Quad.

Features:
- Anchored at BRAC University, Merul Badda, Dhaka (23.7730 N, 90.4246 E).
- Live toggle between:
    ALT_MODE = 0 (GE_INERTIAL_HOLD): Ground-effect-aware constant inertial altitude hold
                 with Mahalanobis floor-step rejection, multipath rejection, and airborne-gated C_a.
    ALT_MODE = 1 (TERRAIN_FOLLOW_AGL): Smooth terrain-following AGL over steps/ramps/trenches
                 while still rejecting specular water multipath and bridging dark-asphalt dropouts.
- Switchable live from QGC via:
    * Parameter `ALT_MODE` (0 or 1) via QGC Parameters tab / PARAM_SET
    * MAV_CMD_USER_1 (param1 = 0 or 1) or MAV_CMD_DO_SET_MODE (custom_mode = 0 or 1)
- Accepts live QGC Mission Upload, Click-to-Go (MAV_CMD_DO_REPOSITION / SET_POSITION_TARGET_GLOBAL_INT),
  Arm, Takeoff, Land, and RTL.
- 5-ray forward IR detour state machine: CLEAR -> WARN -> BRAKE -> SIDESTEP -> PASS -> RESUME_WP.
"""
import argparse
import csv
import json
import math
import random
import threading
import time
from dataclasses import dataclass, field
from pathlib import Path

try:
    from gz.msgs10.clock_pb2 import Clock as GzClock
    from gz.msgs10.imu_pb2 import IMU as GzIMU
    from gz.msgs10.laserscan_pb2 import LaserScan as GzLaserScan
    from gz.msgs10.pose_pb2 import Pose as GzPose
    from gz.msgs10.twist_pb2 import Twist as GzTwist
    from gz.transport13 import Node as GzNode
    HAS_GZ_PY = True
except ImportError:
    HAS_GZ_PY = False

try:
    from pymavlink import mavutil
except ImportError:
    mavutil = None

EARTH_R = 6378137.0
G_ACCEL = 9.80665
ROTOR_R = 0.0275  # 55 mm prop radius (8520 micro-quad)


def wgs84_to_enu(lat: float, lon: float, alt_rel: float, home_lat: float, home_lon: float):
    dlat = math.radians(lat - home_lat)
    dlon = math.radians(lon - home_lon)
    east = dlon * EARTH_R * math.cos(math.radians(home_lat))
    north = dlat * EARTH_R
    return east, north, alt_rel


def enu_to_wgs84(east: float, north: float, up: float, home_lat: float, home_lon: float, home_alt: float):
    lat = home_lat + math.degrees(north / EARTH_R)
    lon = home_lon + math.degrees(east / (EARTH_R * math.cos(math.radians(home_lat))))
    return lat, lon, home_alt + up


class TerrainReflectanceModel:
    """Models VL53L1X reflectance-dependent noise, SPAD dropouts, and specular multipath."""

    def __init__(self, map_path: Path, seed: int = 42):
        self.data = json.loads(map_path.read_text())
        self.rng = random.Random(seed)

    def lookup(self, x: float, y: float) -> dict:
        for z in self.data["zones"]:
            if z["x_min"] <= x <= z["x_max"] and z["y_min"] <= y <= z["y_max"]:
                out = dict(z)
                if "z_ramp_start_m" in z:
                    frac = (x - z["x_min"]) / max(1e-6, z["x_max"] - z["x_min"])
                    out["z_gnd_m"] = z["z_ramp_start_m"] + frac * (z["z_ramp_end_m"] - z["z_ramp_start_m"])
                return out
        return dict(self.data["default_zone"])

    def corrupt_tof(self, raw_tof_m: float, zone: dict):
        if not math.isfinite(raw_tof_m) or raw_tof_m <= 0.01:
            return float("inf"), "DROPOUT"
        u = self.rng.random()
        if u < zone["p_dropout"]:
            return float("inf"), "DROPOUT"
        if u < zone["p_dropout"] + zone["p_multipath"]:
            lo, hi = zone["multipath_bias_m"]
            return raw_tof_m + self.rng.uniform(lo, hi), "MULTIPATH"
        noisy = max(0.02, raw_tof_m + self.rng.gauss(0.0, zone["tof_sigma_m"]))
        return noisy, "OK"


@dataclass
class AeroPropAltController:
    """
    Dual-mode Altitude Estimator & Ground-Effect Controller:
      alt_mode = 0 -> GE_INERTIAL_HOLD (rejects floor steps, holds inertial Z with 1/gamma FF + C_a)
      alt_mode = 1 -> TERRAIN_FOLLOW_AGL (follows terrain elevation while rejecting multipath/dropouts)
    """
    alt_mode: int = 0
    z_est: float = 0.04
    vz_est: float = 0.0
    ba_est: float = 0.0
    p_z: float = 0.04
    r_adapt: float = 0.0016
    ca_est: float = 0.38
    ca_adapt_rate: float = 0.55
    floor_step_gate_m: float = 0.18
    floor_step_exit_m: float = 0.06
    in_step_reject: bool = False
    mahal_gate_sq: float = 12.25
    int_z: float = 0.0
    kp_z: float = 2.4
    ki_z: float = 0.55
    kd_z: float = 0.25
    last_agl_m: float = 0.04
    last_vz_cmd: float = 0.0

    def reset_integrator(self):
        self.int_z = 0.0

    def step(self, dt: float, imu_az_mps2: float, tof_m: float, z_ref_m: float,
             zone: dict, airborne: bool = True, translating: bool = False):
        # 1. Inertial predict (handles Gazebo VelocityControl cancelling specific force so az ~ 0 in free flight)
        if abs(imu_az_mps2) < 2.0:
            az_net = -self.ba_est
        else:
            az_net = max(-3.0, min(3.0, (imu_az_mps2 - G_ACCEL) - self.ba_est))
        self.vz_est = self.last_vz_cmd + az_net * dt
        self.z_est = max(0.02, self.z_est + self.vz_est * dt + 0.5 * az_net * dt * dt)
        self.p_z = min(0.015, self.p_z + 0.008 * dt)

        # 2. Reflectance-aware ToF update & gating
        tof_event = "OK"
        accepted = False
        if not math.isfinite(tof_m):
            tof_event = "DROPOUT"
        else:
            innov = tof_m - self.z_est
            s_var = self.p_z + self.r_adapt
            dm2 = (innov * innov) / max(1e-6, s_var)

            if self.alt_mode == 0:
                # GE_INERTIAL_HOLD: Schmitt-trigger hysteresis prevents re-locking on mid-ramp slopes
                gate_m = self.floor_step_exit_m if self.in_step_reject else self.floor_step_gate_m
                # A gradual slope passes individual innovation gates.
                if translating or abs(innov) > gate_m or dm2 > self.mahal_gate_sq:
                    self.in_step_reject = True
                    tof_event = "STEP_REJ"
                else:
                    self.in_step_reject = False
                    accepted = True
            else:
                self.in_step_reject = False
                # TERRAIN_FOLLOW_AGL: reject positive specular multipath spikes (> +0.38 m),
                # while accepting legitimate terrain shifts (<= 0.30 m step/trench, 12-deg ramp)
                if (tof_m - self.last_agl_m) > 0.38:
                    tof_event = "MULTIPATH_REJ"
                else:
                    accepted = True

            if accepted:
                # IAE adaptive R_k inflation for dark/noisy surfaces
                self.r_adapt = 0.88 * self.r_adapt + 0.12 * max(0.0012, innov * innov)
                k_z = self.p_z / max(1e-6, self.p_z + self.r_adapt)
                if self.alt_mode == 1:
                    k_z = max(k_z, 0.45)
                self.z_est = max(0.02, self.z_est + k_z * innov)
                self.p_z = max(0.0002, (1.0 - k_z) * self.p_z)
                self.last_agl_m = tof_m

        # 3. Ground-effect factor gamma(z_agl) & airborne-gated C_a adaptation
        z_agl = max(0.03, self.last_agl_m if math.isfinite(tof_m) else self.z_est)
        z_eff = z_agl / (2.0 * ROTOR_R)
        ca_surf = zone.get("ca_surface_scale", 1.0)
        gamma = 1.0 + self.ca_est * ca_surf * math.exp(-1.8 * z_eff)

        if airborne and z_agl > 0.08 and z_agl < 0.35:
            ca_target = 0.50 * ca_surf
            self.ca_est += self.ca_adapt_rate * dt * (ca_target - self.ca_est)
            self.ca_est = max(0.20, min(0.65, self.ca_est))

        # 4. Closed-loop vertical velocity command with 1/gamma compensation & anti-windup
        z_meas = self.z_est
        err_z = z_ref_m - z_meas
        if abs(err_z) < 0.08:
            self.int_z = max(-0.4, min(0.4, self.int_z + err_z * dt))
        vz_raw = self.kp_z * err_z + self.ki_z * self.int_z - self.kd_z * self.vz_est
        vz_cmd = max(-0.60, min(0.75, vz_raw / max(0.85, gamma)))
        self.last_vz_cmd = vz_cmd if airborne else 0.0
        return vz_cmd, gamma, tof_event, accepted


@dataclass
class ObstacleDetourPlanner:
    """5-ray Forward IR detour state machine: CLEAR -> WARN -> BRAKE -> SIDESTEP -> PASS -> RESUME."""
    warn_m: float = 0.78
    brake_m: float = 0.48
    sidestep_m: float = 1.25
    state: str = "CLEAR"
    detour_dir: float = 1.0
    approach: float = 0.0
    corner: tuple = (0.0, 0.0)
    goal: tuple | None = None

    def command(self, cur_x, cur_y, wp_x, wp_y, yaw, ir_rays, max_speed=0.65):
        """Return forward speed and yaw rate. Navigation angles are ENU radians."""
        valid = [r for r in ir_rays if math.isfinite(r)]
        min_front = min(valid) if valid else 0.85
        # Rays ordered right (-25 deg) to left (+25 deg)
        n = len(ir_rays)
        right_clear = min(ir_rays[: max(1, n // 2)]) if n else 0.85
        left_clear = min(ir_rays[(n + 1) // 2 :]) if n >= 2 else 0.85

        if self.goal != (wp_x, wp_y):
            self.goal = (wp_x, wp_y)
            self.state = "CLEAR"
        pos = (cur_x, cur_y)
        if self.state in ("SIDESTEP", "PASS") and math.dist(pos, self.corner) < 0.055:
            if self.state == "SIDESTEP":
                self.state = "PASS"
                self.corner = (cur_x + 1.2 * math.cos(self.approach),
                               cur_y + 1.2 * math.sin(self.approach))
            else:
                self.state = "CLEAR"
        detour = self.state in ("SIDESTEP", "PASS")
        tx, ty = self.corner if detour else self.goal
        dist = math.dist(pos, (tx, ty))
        if dist < 0.025:
            return 0, 0, min_front, "HOLD"
        bearing = math.atan2(ty - cur_y, tx - cur_x)
        error = math.remainder(bearing - yaw, math.tau)
        rate = max(-2.2, min(2.2, 7 * error))
        # While pivoting, the scan sweeps across unrelated obstacles.
        if abs(error) > math.radians(3):
            return 0, rate, min_front, "TURN"

        if min_front < self.brake_m:
            if self.state == "SIDESTEP":
                return 0, 0, min_front, "BLOCKED"
            if self.state != "PASS":
                self.approach = bearing
                self.detour_dir = 1 if left_clear >= right_clear else -1
                distance = self.sidestep_m
            else:
                distance = 0.4
            side = self.approach + self.detour_dir * math.pi / 2
            self.corner = (cur_x + distance * math.cos(side), cur_y + distance * math.sin(side))
            self.state = "SIDESTEP"
            return 0, 0, min_front, "BRAKE"
        if detour:
            return min(0.45, dist * 5), rate, min_front, self.state
        self.state = "WARN" if min_front < self.warn_m else "CLEAR"
        return min(0.28 if self.state == "WARN" else max_speed, dist * 1.1), rate, min_front, self.state


def simulated_ir(x, y, yaw):
    """Dry-run ray intersections with the two axis-aligned pillar footprints."""
    x += 0.024 * math.cos(yaw)
    y += 0.024 * math.sin(yaw)
    rays = []
    for i in range(-2, 3):
        angle = yaw + i * 0.4363 / 2
        nearest = 0.85
        for px, py, hy in ((4.2, 0, .45), (8.8, .35, .5)):
            near, far = 0.04, nearest
            for delta, half, direction in ((px-x, .175, math.cos(angle)), (py-y, hy, math.sin(angle))):
                if abs(direction) < 1e-9:
                    if abs(delta) > half:
                        far = -1
                    continue
                a, b = (delta-half)/direction, (delta+half)/direction
                near, far = max(near, min(a, b)), min(far, max(a, b))
            if near <= far:
                nearest = near
        rays.append(nearest)
    return rays


class GzTransportIO:
    """Native gz.transport13 async subscriber/publisher with synthetic --dry-run."""

    def __init__(self, dry_run: bool = False):
        self.dry_run = dry_run
        self.lock = threading.Lock()
        self.gt_x = 0.0
        self.gt_y = 0.0
        self.gt_z = 0.04
        self.yaw = 0.0
        self.sim_t = 0.0
        self.pose_t = self.ir_t = self.tof_t = -1.0
        self.imu_az = G_ACCEL
        self.raw_tof = 0.04
        self.ir_rays = [0.85] * 5
        self.use_native = (not dry_run) and HAS_GZ_PY
        self._node = None
        self._pub = None

    def start(self):
        if self.dry_run:
            return
        if self.use_native:
            self._node = GzNode()
            self._pub = self._node.advertise("/aeroprop/cmd_vel", GzTwist)
            self._node.subscribe(GzLaserScan, "/aeroprop/tof_down", self._cb_tof)
            self._node.subscribe(GzLaserScan, "/aeroprop/ir_front", self._cb_ir)
            self._node.subscribe(GzIMU, "/aeroprop/imu", self._cb_imu)
            self._node.subscribe(GzPose, "/model/aeroprop_8520/pose", self._cb_pose)
            self._node.subscribe(GzClock, "/clock", self._cb_clock)
            print("[GzIO] Native gz.transport13 bindings active (50 Hz async)", flush=True)
            time.sleep(1.5)
            return
        raise RuntimeError("Live flight requires gz.transport13 and gz.msgs10")

    def _cb_tof(self, msg):
        if msg.ranges:
            val = msg.ranges[0]
            with self.lock:
                self.raw_tof = val if math.isfinite(val) else float("inf")
                self.tof_t = self.sim_t

    def _cb_ir(self, msg):
        rays = [r if (math.isfinite(r) and r > 0.0) else 0.85 for r in msg.ranges]
        if rays:
            with self.lock:
                self.ir_rays = rays
                self.ir_t = self.sim_t

    def _cb_imu(self, msg):
        with self.lock:
            self.imu_az = msg.linear_acceleration.z

    def _cb_pose(self, msg):
        with self.lock:
            self.gt_x = msg.position.x
            self.gt_y = msg.position.y
            self.gt_z = msg.position.z
            q = msg.orientation
            self.yaw = math.atan2(2 * (q.w*q.z + q.x*q.y), 1 - 2 * (q.y*q.y + q.z*q.z))
            self.pose_t = self.sim_t

    def _cb_clock(self, msg):
        with self.lock:
            self.sim_t = msg.sim.sec + msg.sim.nsec * 1e-9

    def send_cmd_vel(self, vx: float, vy: float, vz: float, wz: float = 0.0, dt: float = 0.05,
                     terrain: TerrainReflectanceModel | None = None):
        if self.dry_run:
            with self.lock:
                mid = self.yaw + wz * dt / 2
                self.gt_x += (vx * math.cos(mid) - vy * math.sin(mid)) * dt
                self.gt_y += (vx * math.sin(mid) + vy * math.cos(mid)) * dt
                self.yaw = math.remainder(self.yaw + wz * dt, math.tau)
                self.gt_z = max(0.04, self.gt_z + vz * dt)
                zone = terrain.lookup(self.gt_x, self.gt_y) if terrain else {"z_gnd_m": 0.0}
                self.raw_tof = max(0.02, self.gt_z - zone["z_gnd_m"])
                self.ir_rays = simulated_ir(self.gt_x, self.gt_y, self.yaw)
            return
        if self.use_native and self._pub is not None:
            msg = GzTwist()
            msg.linear.x = vx
            msg.linear.y = vy
            msg.linear.z = vz
            msg.angular.z = wz
            self._pub.publish(msg)
            return
        raise RuntimeError("Gazebo command publisher is unavailable")


def build_mavlink(conn_str: str):
    if mavutil is None:
        return None
    mav = mavutil.mavlink_connection(conn_str, source_system=1, source_component=1)
    return mav


def send_statustext(mav, text: str, severity: int = 6):
    if mav is not None:
        mav.mav.statustext_send(severity, text[:50].encode("utf-8"))
    print(f"[QGC-STATUS] {text}", flush=True)


def run_bridge(args):
    tmap = TerrainReflectanceModel(Path(args.terrain_map), seed=args.seed)
    home = tmap.data["home"]
    ctrl = AeroPropAltController(alt_mode=0 if args.alt_mode == "inertial" else 1)
    planner = ObstacleDetourPlanner(sidestep_m=args.sidestep_m)
    gz = GzTransportIO(dry_run=args.dry_run)
    gz.start()

    mav = None if args.no_mavlink else build_mavlink(args.mavlink)
    params = {
        "ALT_MODE": float(ctrl.alt_mode),
        "GE_CA_INIT": float(ctrl.ca_est),
        "IR_SIDESTEP_M": float(planner.sidestep_m),
        "TOF_GATE_M": float(ctrl.floor_step_gate_m),
    }

    waypoints = []
    if args.mission_json:
        waypoints = json.loads(Path(args.mission_json).read_text())["waypoints"]
    elif args.default_mission:
        # Full BRACU multi-terrain showcase route
        waypoints = [
            {"seq": 0, "x": 0.0, "y": 0.0, "z": 0.85},
            {"seq": 1, "x": 6.2, "y": 0.0, "z": 0.85},   # crosses dark asphalt + pillar 1 + specular water
            {"seq": 2, "x": 11.2, "y": 0.0, "z": 0.85},  # crosses +0.28m terrace + pillar 2 + 12-deg ramp
            # Turn north before crossing the back of the staggered pillar.
            {"seq": 3, "x": 4.0, "y": 3.5, "z": 0.85, "via": (10.1, 1.4)},
            {"seq": 4, "x": 0.0, "y": 0.0, "z": 0.85},   # RTL
        ]

    log_path = Path(args.csv_out)
    log_path.parent.mkdir(parents=True, exist_ok=True)
    log_f = log_path.open("w", newline="", buffering=1)
    logged_route = None
    writer = csv.writer(log_f)
    writer.writerow([
        "sim_t_s", "alt_mode", "terrain_zone", "reflectance", "z_gnd_true_m",
        "gt_x_m", "gt_y_m", "gt_z_m", "est_x_m", "est_y_m", "z_est_m", "z_ref_m",
        "tof_raw_m", "tof_corrupted_m", "tof_event", "gamma_est", "ca_est",
        "ir_front_m", "ir_state", "wp_seq", "route_xy", "yaw_rad", "forward_mps", "yaw_rate_cmd",
    ])

    est_x, est_y = 0.0, 0.0
    wp_idx = 0
    armed = bool(waypoints)
    t_sim = 0.0
    dt_nom = 0.05
    with gz.lock:
        last_sim_t = gz.sim_t
    last_hb = 0.0
    last_zone_name = ""
    last_tick = time.monotonic()
    last_mode = ctrl.alt_mode
    demo_route = waypoints
    via_reached = False

    send_statustext(mav, f"AeroProp Ready | Mode={'INERTIAL_GE' if ctrl.alt_mode == 0 else 'TERRAIN_AGL'}")

    try:
        while t_sim < args.max_time_s:
            now = time.time()
            # Sim-clock sync when using native Gazebo transport (prevents wall-clock drift at RTF < 1)
            if gz.use_native:
                with gz.lock:
                    cur_sim_t = gz.sim_t
                    oldest = min(gz.pose_t, gz.ir_t, gz.tof_t)
                if oldest < 0 or cur_sim_t - oldest > 0.35:
                    gz.send_cmd_vel(0, 0, 0)
                    if time.monotonic() - last_tick > 30:
                        raise RuntimeError("Missing Gazebo pose or range stream")
                    time.sleep(0.02)
                    continue
                dt = cur_sim_t - last_sim_t
                if dt < 0.04:
                    time.sleep(0.01)
                    continue
                dt = min(dt, 0.15)
                last_tick = time.monotonic()
                last_sim_t = cur_sim_t
            else:
                dt = dt_nom

            # 1. Poll live QGC MAVLink commands
            if mav is not None:
                while True:
                    msg = mav.recv_match(blocking=False)
                    if msg is None:
                        break
                    mtype = msg.get_type()
                    if mtype == "PARAM_REQUEST_LIST":
                        for idx, (k, v) in enumerate(params.items()):
                            mav.mav.param_value_send(k.encode(), v, 9, len(params), idx)
                    elif mtype == "PARAM_SET":
                        pid = msg.param_id.strip("\x00")
                        if pid in params:
                            params[pid] = float(msg.param_value)
                            if pid == "ALT_MODE":
                                ctrl.alt_mode = 1 if int(round(params[pid])) == 1 else 0
                                ctrl.reset_integrator()
                                send_statustext(mav, f"ALT_MODE -> {'TERRAIN_AGL' if ctrl.alt_mode else 'INERTIAL_GE'}")
                            elif pid == "IR_SIDESTEP_M":
                                planner.sidestep_m = max(0.3, params[pid])
                            elif pid == "TOF_GATE_M":
                                ctrl.floor_step_gate_m = max(0.05, params[pid])
                            mav.mav.param_value_send(pid.encode(), params[pid], 9, len(params), 0)
                    elif mtype == "COMMAND_LONG":
                        cmd = msg.command
                        if cmd == mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM:
                            armed = bool(int(msg.param1))
                            send_statustext(mav, "ARMED" if armed else "DISARMED")
                        elif cmd == mavutil.mavlink.MAV_CMD_NAV_TAKEOFF:
                            armed = True
                            waypoints = [{"seq": 0, "x": est_x, "y": est_y, "z": max(0.5, msg.param7 or 0.85)}]
                            wp_idx = 0
                            send_statustext(mav, "QGC TAKEOFF")
                        elif cmd == mavutil.mavlink.MAV_CMD_DO_REPOSITION:
                            e, n, u = wgs84_to_enu(msg.param5, msg.param6, msg.param7 or 0.85, home["lat"], home["lon"])
                            waypoints = [{"seq": 0, "x": e, "y": n, "z": max(0.35, u)}]
                            wp_idx = 0
                            armed = True
                            send_statustext(mav, f"QGC GOTO ({e:.1f}, {n:.1f}, {u:.2f})m")
                        elif cmd == mavutil.mavlink.MAV_CMD_DO_SET_MODE:
                            ctrl.alt_mode = 1 if int(round(msg.param2)) == 1 else 0
                            params["ALT_MODE"] = float(ctrl.alt_mode)
                            ctrl.reset_integrator()
                            send_statustext(mav, f"MODE -> {'TERRAIN_AGL' if ctrl.alt_mode else 'INERTIAL_GE'}")
                        elif cmd == mavutil.mavlink.MAV_CMD_USER_1:
                            ctrl.alt_mode = 1 if int(round(msg.param1)) == 1 else 0
                            params["ALT_MODE"] = float(ctrl.alt_mode)
                            ctrl.reset_integrator()
                            send_statustext(mav, f"TOGGLE -> {'TERRAIN_AGL' if ctrl.alt_mode else 'INERTIAL_GE'}")
                        elif cmd == mavutil.mavlink.MAV_CMD_NAV_RETURN_TO_LAUNCH:
                            waypoints = [{"seq": 0, "x": 0.0, "y": 0.0, "z": 0.85}]
                            wp_idx = 0
                            send_statustext(mav, "QGC RTL")
                        mav.mav.command_ack_send(cmd, mavutil.mavlink.MAV_RESULT_ACCEPTED)
                    elif mtype == "MISSION_COUNT":
                        waypoints = []
                        wp_idx = 0
                        for seq in range(msg.count):
                            mav.mav.mission_request_int_send(msg.get_srcSystem(), msg.get_srcComponent(), seq)
                            item = mav.recv_match(type="MISSION_ITEM_INT", blocking=True, timeout=3.0)
                            if item is not None:
                                e, n, u = wgs84_to_enu(item.x / 1e7, item.y / 1e7, float(item.z), home["lat"], home["lon"])
                                waypoints.append({"seq": seq, "x": e, "y": n, "z": max(0.35, u)})
                        mav.mav.mission_ack_send(msg.get_srcSystem(), msg.get_srcComponent(),
                                                 mavutil.mavlink.MAV_MISSION_ACCEPTED)
                        armed = bool(waypoints)
                        send_statustext(mav, f"MISSION OK ({len(waypoints)} WPs)")
                    elif mtype == "MISSION_ITEM_INT":
                        e, n, u = wgs84_to_enu(msg.x / 1e7, msg.y / 1e7, msg.z, home["lat"], home["lon"])
                        waypoints.append({"seq": msg.seq, "x": e, "y": n, "z": max(0.35, u)})
                        armed = True

            # 2. Read Gazebo sensors & apply terrain reflectance physics
            with gz.lock:
                gt_x, gt_y, gt_z = gz.gt_x, gz.gt_y, gz.gt_z
                yaw = gz.yaw
                raw_tof = gz.raw_tof
                ir_rays = list(gz.ir_rays)
                imu_az = gz.imu_az

            zone = tmap.lookup(gt_x, gt_y)
            if zone["name"] != last_zone_name:
                last_zone_name = zone["name"]
                send_statustext(mav, f"Terrain: {last_zone_name} (R={zone['reflectance']:.2f})")

            tof_corr, corr_tag = tmap.corrupt_tof(raw_tof, zone)
            if not args.dry_run:
                tof_corr += 0.016  # lidar offset below body centre
            if ctrl.alt_mode != last_mode:
                ctrl.last_agl_m = gt_z - zone["z_gnd_m"]
                ctrl.z_est = ctrl.last_agl_m if ctrl.alt_mode else gt_z
                last_mode = ctrl.alt_mode
            if args.pose_feedback:
                est_x, est_y = gt_x, gt_y
                if not ctrl.alt_mode:
                    ctrl.z_est = gt_z
                    ctrl.last_vz_cmd = 0.0

            # 3. Compute control
            if armed and wp_idx < len(waypoints):
                wp = waypoints[wp_idx]
                target = wp["x"], wp["y"]
                if "via" in wp and not via_reached:
                    target = wp["via"]
                    via_reached = math.dist(target, (est_x, est_y)) < 0.15
                speed, wz, min_ir, ir_state = planner.command(est_x, est_y, *target, yaw, ir_rays)
                vz, gamma, tof_evt, _ = ctrl.step(dt, imu_az, tof_corr, wp["z"], zone,
                                                   translating=wp_idx > 0 or bool(speed) or args.pose_feedback)
                if corr_tag != "OK" and tof_evt == "OK":
                    tof_evt = corr_tag
                if not args.pose_feedback:
                    mid = yaw + wz * dt / 2
                    est_x += speed * math.cos(mid) * dt
                    est_y += speed * math.sin(mid) * dt
                gz.send_cmd_vel(speed, 0, vz, wz, dt=dt, terrain=tmap)
                actual_z = gt_z - zone["z_gnd_m"] if ctrl.alt_mode else gt_z
                z_tolerance = 0.02 if wp_idx == 0 else 0.10
                if math.hypot(wp["x"] - gt_x, wp["y"] - gt_y) < 0.15 and abs(wp["z"] - actual_z) < z_tolerance:
                    send_statustext(mav, f"Reached WP#{wp_idx} ({wp['x']:.1f}, {wp['y']:.1f})")
                    wp_idx += 1
                    via_reached = False
                    if wp_idx >= len(waypoints):
                        gz.send_cmd_vel(0.0, 0.0, 0.0, 0.0, dt=dt, terrain=tmap)
                        ctrl.last_vz_cmd = 0.0
                        if args.repeat and waypoints is demo_route:
                            wp_idx = 0
                            planner.state = "CLEAR"
            else:
                speed = wz = 0.0
                ctrl.last_vz_cmd = ctrl.vz_est = 0.0
                gamma, tof_evt = 1.0, "IDLE"
                if not args.dry_run:
                    gz.send_cmd_vel(0.0, 0.0, 0.0, 0.0, dt=dt, terrain=tmap)
                min_ir, ir_state = min(ir_rays), "CLEAR"

            # 4. Log & stream MAVLink telemetry (GPS_RAW_INT fix_type=0!)
            route = tuple((wp["x"], wp["y"]) for wp in waypoints)
            writer.writerow([
                f"{t_sim:.3f}", ctrl.alt_mode, zone["name"], f"{zone['reflectance']:.2f}", f"{zone['z_gnd_m']:.3f}",
                f"{gt_x:.3f}", f"{gt_y:.3f}", f"{gt_z:.3f}", f"{est_x:.3f}", f"{est_y:.3f}",
                f"{ctrl.z_est:.3f}", f"{waypoints[min(wp_idx, len(waypoints)-1)]['z'] if waypoints else 0.04:.3f}",
                f"{raw_tof:.3f}", f"{tof_corr:.3f}", tof_evt, f"{gamma:.4f}", f"{ctrl.ca_est:.4f}",
                f"{min_ir:.3f}", ir_state, wp_idx,
                json.dumps(route) if route != logged_route else "",
                f"{yaw:.6f}", f"{speed:.4f}", f"{wz:.4f}",
            ])
            logged_route = route

            if mav is not None and (now - last_hb >= 0.5):
                last_hb = now
                mav.mav.heartbeat_send(
                    mavutil.mavlink.MAV_TYPE_QUADROTOR,
                    mavutil.mavlink.MAV_AUTOPILOT_GENERIC,
                    mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED | (mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED if armed else 0),
                    ctrl.alt_mode,
                    mavutil.mavlink.MAV_STATE_ACTIVE,
                )
                lat, lon, alt_msl = enu_to_wgs84(est_x, est_y, gt_z, home["lat"], home["lon"], home["alt_m"])
                mav.mav.global_position_int_send(
                    int(t_sim * 1000), int(lat * 1e7), int(lon * 1e7), int(alt_msl * 1000),
                    int(gt_z * 1000), int(100 * speed * math.sin(yaw)),
                    int(100 * speed * math.cos(yaw)), 0, round(100 * (90 - math.degrees(yaw))) % 36000,
                )
                mav.mav.gps_raw_int_send(int(t_sim * 1e6), 0, 0, 0, 0, 9999, 9999, 0, 0, 0)

            t_sim += dt
            if waypoints and wp_idx == len(waypoints) and not args.keep_alive:
                break
    finally:
        gz.send_cmd_vel(0, 0, 0)
        log_f.close()
        print(f"[DONE] Saved telemetry to {log_path} ({t_sim:.1f}s sim, wp_reached={wp_idx}/{len(waypoints)})", flush=True)


    if waypoints and wp_idx < len(waypoints) and not args.repeat:
        raise RuntimeError("Mission timed out before physical arrival")


def main():
    p = argparse.ArgumentParser(description="Live QGC <-> Gazebo Multi-Terrain & Reflectance Bridge")
    p.add_argument("--mavlink", default="udpin:0.0.0.0:14550", help="QGC MAVLink URI (udpin or udpout)")
    p.add_argument("--terrain-map", default=str(Path(__file__).resolve().parents[1] / "config" / "terrain_reflectance_map.json"))
    p.add_argument("--alt-mode", choices=["inertial", "terrain"], default="inertial")
    p.add_argument("--sidestep-m", type=float, default=1.25)
    p.add_argument("--pose-feedback", action="store_true", help="Simulator-only pose feedback for demonstrations")
    p.add_argument("--repeat", action="store_true", help="Loop the demo route")
    p.add_argument("--mission-json", default="")
    p.add_argument("--default-mission", action="store_true")
    p.add_argument("--keep-alive", action="store_true", help="Keep waiting for QGC clicks after mission")
    p.add_argument("--no-mavlink", action="store_true")
    p.add_argument("--dry-run", action="store_true")
    p.add_argument("--seed", type=int, default=42)
    p.add_argument("--max-time-s", type=float, default=120.0)
    p.add_argument("--csv-out", default="reports/qgc_multiterrain_run.csv")
    run_bridge(p.parse_args())


if __name__ == "__main__":
    main()
