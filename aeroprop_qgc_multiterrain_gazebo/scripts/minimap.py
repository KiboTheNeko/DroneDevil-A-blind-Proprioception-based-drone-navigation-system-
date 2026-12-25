#!/usr/bin/env python3
"""Follow a bridge CSV, or inspect the last lap of a recorded flight."""
import argparse
import csv
import json
import math
from pathlib import Path
import tkinter as tk

ROOT = Path(__file__).resolve().parents[1]
ZONES = json.loads((ROOT / "config/terrain_reflectance_map.json").read_text())["zones"]
COLORS = {"dark_asphalt": "#354356", "specular_water": "#164460",
          "step_terrace": "#604431", "sloped_ramp": "#504d40", "grass_trench": "#1b493c"}
INK, MUTED, TRACK, GOLD = "#e6eff9", "#afc1d3", "#48f2c4", "#ffc15a"


class Map:
    def __init__(self, root, path):
        self.path = path
        self.offset = 0
        self.fields = None
        self.row = None
        self.route = []
        self.trail = []
        self.lap = 1
        self.canvas = tk.Canvas(root, width=460, height=323, bg="#101a29", highlightthickness=0)
        self.canvas.pack()
        self.label(16, 20, "Waiting for flight telemetry…")
        self.refresh()

    def label(self, x, y, text, color=INK, anchor="w", bold=False):
        self.canvas.create_text(x, y, text=text, fill=color, anchor=anchor,
                                font=("DejaVu Sans", 9, "bold" if bold else "normal"))

    def ingest(self, row):
        if row.get("route_xy"):
            self.route = json.loads(row["route_xy"])
            self.trail.clear()
            self.lap = 1
        elif self.row and int(row["wp_seq"]) < int(self.row["wp_seq"]):
            self.trail.clear()
            self.lap += 1
        point = float(row["gt_x_m"]), float(row["gt_y_m"])
        if not self.trail or math.dist(point, self.trail[-1]) >= 0.025:
            self.trail.append(point)
        self.row = row

    def refresh(self):
        try:
            with self.path.open("rb") as stream:
                if stream.seek(0, 2) < self.offset:
                    self.offset, self.fields = 0, None
                stream.seek(self.offset)
                for line in stream:
                    if not line.endswith(b"\n"):
                        break
                    self.offset += len(line)
                    values = next(csv.reader([line.decode()]))
                    if self.fields is None:
                        self.fields = values
                    else:
                        self.ingest(dict(zip(self.fields, values)))
                if self.row:
                    self.render()
        except FileNotFoundError:
            pass
        self.canvas.after(100, self.refresh)

    def render(self):
        c, row = self.canvas, self.row
        c.delete("all")
        index = int(row["wp_seq"])
        x, y = float(row["gt_x_m"]), float(row["gt_y_m"])
        bounds = [(-1.2, -2.1), (12.4, 5.3), *self.route, (x, y)]
        xs, ys = zip(*bounds)
        scale = min(415 / (max(xs) - min(xs)), 225 / (max(ys) - min(ys)))

        def xy(e, n):
            return (230 + scale * (e - (min(xs) + max(xs)) / 2),
                    151 - scale * (n - (min(ys) + max(ys)) / 2))

        self.label(15, 18, f"FLIGHT PATH    /    LAP {self.lap}", bold=True)
        target = f"WP {index}" if index < len(self.route) else "HOLD"
        self.label(444, 18, f"{target}   •   {row['ir_state']}", GOLD, "e", True)
        for z in ZONES:
            c.create_rectangle(*xy(z["x_min"], z["y_min"]), *xy(z["x_max"], z["y_max"]),
                               fill=COLORS[z["name"]], outline="#607387")
        for px, py, half in [(4.2, 0, .45), (8.8, .35, .5)]:
            c.create_rectangle(*xy(px-.175, py-half), *xy(px+.175, py+half),
                               fill="#ea775b", outline="#ffd8ab")
        if len(self.route) > 1:
            c.create_line(*[xy(*p) for p in self.route], fill=MUTED, width=2, dash=(5, 5))
        if len(self.trail) > 1:
            c.create_line(*[xy(*p) for p in self.trail], fill=TRACK, width=3)
        for i, p in enumerate(self.route):
            if i and p == self.route[0]:
                continue
            u, v = xy(*p)
            active = index < len(self.route) and p == self.route[index]
            color = GOLD if active else INK
            c.create_oval(u-5, v-5, u+5, v+5, fill="#101a29", outline=color, width=2)
            self.label(u, v-16, f"WP {i}" if i else "START", color, "center", True)
        u, v = xy(x, y)
        if row.get("yaw_rad"):
            yaw = float(row["yaw_rad"])
            dx, dy = math.cos(yaw), -math.sin(yaw)
            c.create_polygon(u+13*dx, v+13*dy, u-7*dx-7*dy, v-7*dy+7*dx,
                             u-4*dx, v-4*dy, u-7*dx+7*dy, v-7*dy-7*dx,
                             outline="white", fill=TRACK, width=2)
            self.label(230, 18, f"HDG {round(90-math.degrees(yaw)) % 360:03d}°", TRACK, "center")
        else:
            c.create_oval(u-6, v-6, u+6, v+6, outline="white", fill=TRACK, width=2)
        c.create_line(16, 281, 46, 281, fill=MUTED, width=2, dash=(5, 4))
        self.label(54, 281, "Planned", MUTED)
        c.create_line(132, 281, 162, 281, fill=TRACK, width=3)
        self.label(170, 281, "Flown", TRACK)
        self.label(444, 281, f"Z {float(row['gt_z_m']):.2f} m   /   {float(row['sim_t_s']):.1f} s", INK, "e")
        mode = "Terrain following" if row["alt_mode"] == "1" else "Inertial hold"
        self.label(16, 305, f"{mode}   •   {row['terrain_zone'].replace('_', ' ')}", MUTED)
        self.label(444, 305, "N ↑", MUTED, "e")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("csv", type=Path)
    args = parser.parse_args()
    window = tk.Tk()
    window.title("AeroProp • Minimap")
    window.geometry("+20+60")
    window.resizable(False, False)
    window.attributes("-topmost", True)
    Map(window, args.csv)
    window.mainloop()
