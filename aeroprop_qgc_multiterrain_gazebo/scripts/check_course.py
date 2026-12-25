"""Validate a completed default headless flight against the course geometry."""
import csv
import math
import sys
from pathlib import Path


def check(path):
    with path.open() as stream:
        rows = list(csv.DictReader(stream))
    if not rows or rows[-1]["wp_seq"] != "5":
        raise ValueError(f"{path}: incomplete mission")
    targets = [(0, 0), (6.2, 0), (11.2, 0), (4, 3.5), (0, 0)]
    reached = 0
    previous = None
    heading_errors = []
    gaps = [math.inf, math.inf]
    errors = {"step_terrace": [], "grass_trench": []}
    for row in rows:
        x, y, z = (float(row[f"gt_{axis}_m"]) for axis in "xyz")
        ground = float(row["z_gnd_true_m"])
        if not all(map(math.isfinite, (x, y, z, ground))) or z <= ground + 0.015:
            raise ValueError(f"{path}: invalid pose or ground contact at {row['sim_t_s']}")
        if abs(x - 4) <= 1.66 and abs(y - 3.5) <= 1.46 and z + 0.015 >= 1.59:
            raise ValueError(f"{path}: canopy clearance lost")
        # Compare actual motion with the nose direction, including return legs.
        # Ignore tiny displacements where millimetre CSV rounding dominates.
        yaw = float(row["yaw_rad"]) if row.get("yaw_rad") else None
        if yaw is not None:
            if not math.isfinite(yaw) or float(row["forward_mps"]) < 0:
                raise ValueError(f"{path}: invalid heading or reverse command")
            if previous:
                x0, y0, yaw0 = previous
                if math.hypot(x-x0, y-y0) >= .012:
                    mid = yaw0 + math.remainder(yaw-yaw0, math.tau) / 2
                    angle = math.atan2(y-y0, x-x0)
                    deviation = abs(math.degrees(math.remainder(angle-mid, math.tau)))
                    if deviation > 12:
                        raise ValueError(f"{path}: {deviation:.1f}° off heading at {row['sim_t_s']} s")
                    heading_errors.append(deviation)
            previous = x, y, yaw
        # Axis-aligned extent of the rotating 120 mm square.
        radius = .06 * (abs(math.cos(yaw or 0)) + abs(math.sin(yaw or 0)))
        for i, (px, py, half_width) in enumerate(((4.2, 0, .45), (8.8, .35, .5))):
            gap = math.hypot(max(0, abs(x - px) - .175 - radius), max(0, abs(y - py) - half_width - radius))
            gaps[i] = min(gaps[i], gap)
        error = abs(z - int(row["alt_mode"]) * ground - float(row["z_ref_m"]))
        if row["terrain_zone"] in errors:
            errors[row["terrain_zone"]].append(error)
        if int(row["wp_seq"]) != reached:
            if int(row["wp_seq"]) != reached + 1 or math.dist((x, y), targets[reached]) > .151 or error > .101:
                raise ValueError(f"{path}: incorrect arrival at waypoint {reached}")
            reached += 1
    if min(gaps) < .1:
        raise ValueError(f"{path}: less than 10 cm pillar clearance: {gaps}")
    print(f"{path}: {reached}/5; pillar gaps {gaps[0]:.3f}, {gaps[1]:.3f} m")
    if heading_errors:
        print(f"  Maximum measured course/heading difference: {max(heading_errors):.2f}°")
    for zone, values in errors.items():
        if not values:
            raise ValueError(f"{path}: missed {zone}")
        print(f"  {zone} mean absolute error: {100 * sum(values) / len(values):.2f} cm")


if __name__ == "__main__":
    for filename in sys.argv[1:]:
        check(Path(filename))
