#!/usr/bin/env python3
"""Render measured rays in the GUI scene only, separate from sensor physics."""
import math
import time

from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.laserscan_pb2 import LaserScan
from gz.msgs10.marker_pb2 import Marker
from gz.msgs10.marker_v_pb2 import Marker_V
from gz.transport13 import Node


def beam(batch, index, origin, direction, length, rgb):
    # Cylinders have a readable width even at small viewport sizes.
    m = batch.marker.add(ns="aeroprop_rays", id=index, type=Marker.CYLINDER,
                         parent="aeroprop_8520", visibility=Marker.GUI)
    m.scale.x = m.scale.y = 0.005
    m.scale.z = length
    p = m.pose.position
    p.x, p.y, p.z = (a + b * length / 2 for a, b in zip(origin, direction))
    q = m.pose.orientation
    if direction[2]:
        q.w = 1
    else:
        # Rotate the local cylinder axis (+Z) into the horizontal fan.
        q.w = math.sqrt(0.5)
        q.x, q.y = -direction[1] * q.w, direction[0] * q.w
    for color in (m.material.ambient, m.material.diffuse, m.material.emissive):
        color.r, color.g, color.b = rgb
        color.a = 1


def draw(down, front):
    batch = Marker_V()
    for i, scan in enumerate((down, front)):
        for j, value in enumerate(scan.ranges):
            length = min(scan.range_max, value) if math.isfinite(value) and value > 0 else scan.range_max
            if i == 0:
                beam(batch, 1, (0, 0, -0.016), (0, 0, -1), length, (1, 0.01, 0.01))
            else:
                angle = scan.angle_min + j * scan.angle_step
                beam(batch, j + 2, (0.024, 0, 0.004),
                     (math.cos(angle), math.sin(angle), 0), length, (0.01, 0.18, 1))
    return batch


def main():
    node = Node()
    scans = {}
    node.subscribe(LaserScan, "/aeroprop/tof_down", lambda msg: scans.update(down=msg))
    node.subscribe(LaserScan, "/aeroprop/ir_front", lambda msg: scans.update(front=msg))
    previous = None
    active = False
    while True:
        time.sleep(0.05)
        if len(scans) < 2 or scans["front"] is previous:
            continue
        previous = scans["front"]
        batch = draw(scans["down"], previous)
        ok, reply = node.request("/marker_array", batch, Marker_V, Boolean, 150)
        if ok and reply.data and not active:
            print(f"[Sensors] GUI displaying {len(batch.marker)} rays", flush=True)
            active = True


if __name__ == "__main__":
    main()
