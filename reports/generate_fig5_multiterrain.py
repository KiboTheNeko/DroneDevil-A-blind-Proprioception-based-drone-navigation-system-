#!/usr/bin/env python3
"""Generate Fig. 5 (300 DPI PNG/PDF), table_multiterrain_ieee.tex, and merge into tables_ieee.tex."""
import csv
import json
import re
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import matplotlib.patches as mpatches
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
MT_DIR = ROOT / "reports" / "multiterrain"
FIG_DIR = ROOT / "reports" / "figures"
FIG_DIR.mkdir(parents=True, exist_ok=True)

ZONE_COLORS = {
    "concrete_courtyard": "#e0e0e0",
    "dark_asphalt": "#616161",
    "specular_water": "#64b5f6",
    "step_terrace": "#ffb74d",
    "sloped_ramp": "#dce775",
    "grass_trench": "#81c784",
}

ZONE_LABELS = {
    "concrete_courtyard": "Concrete (R=0.88)",
    "dark_asphalt": "Dark Asphalt (R=0.10)",
    "specular_water": "Water (R=0.96)",
    "step_terrace": "Terrace (+0.28 m)",
    "sloped_ramp": "Ramp (12 deg)",
    "grass_trench": "Trench (-0.30 m)",
}


def load(path: Path):
    rows = list(csv.DictReader(path.open()))
    return {k: [r[k] for r in rows] for k in rows[0].keys()}


def shade_zones(ax, t, zones):
    start = 0
    for i in range(1, len(zones) + 1):
        if i == len(zones) or zones[i] != zones[start]:
            ax.axvspan(t[start], t[i - 1], color=ZONE_COLORS.get(zones[start], "#eeeeee"), alpha=0.28, lw=0)
            start = i


def main():
    d0 = load(MT_DIR / "bracu_inertial.csv")
    d1 = load(MT_DIR / "bracu_terrain.csv")
    metrics = json.loads((MT_DIR / "multiterrain_metrics.json").read_text())

    t0 = np.array([float(v) for v in d0["sim_t_s"]])
    z0 = np.array([float(v) for v in d0["gt_z_m"]])
    g0 = np.array([float(v) for v in d0["z_gnd_true_m"]])
    zr0 = np.array([float(v) for v in d0["z_ref_m"]])
    zones0 = d0["terrain_zone"]
    ir0 = np.array([s in ("BRAKE", "SIDESTEP") for s in d0["ir_state"]])
    mp0 = np.array([("REJ" in s or s == "MULTIPATH") for s in d0["tof_event"]])
    dr0 = np.array([s == "DROPOUT" for s in d0["tof_event"]])

    t1 = np.array([float(v) for v in d1["sim_t_s"]])
    z1 = np.array([float(v) for v in d1["gt_z_m"]])
    g1 = np.array([float(v) for v in d1["z_gnd_true_m"]])
    agl1 = z1 - g1
    agl0 = z0 - g0
    ir1 = np.array([s in ("BRAKE", "SIDESTEP") for s in d1["ir_state"]])

    plt.rcParams.update({
        "font.size": 8.5,
        "axes.labelsize": 9.5,
        "axes.titlesize": 10,
        "legend.fontsize": 7.5,
        "figure.dpi": 300,
    })

    fig, (ax1, ax2, ax3) = plt.subplots(3, 1, figsize=(8.2, 6.2), sharex=True, gridspec_kw={"height_ratios": [1.8, 1.5, 0.9]})

    # Panel 1: Inertial Altitude Z over Terrain Profile
    shade_zones(ax1, t0, zones0)
    ax1.fill_between(t0, -0.35, g0, color="#6d4c41", alpha=0.45, label="Terrain elevation $z_{gnd}$")
    ax1.plot(t0, zr0, "k--", lw=1.0, label="Target ref (0.85 m)")
    ax1.plot(t0, z0, color="#1f77b4", lw=1.7, label="ALT_MODE=0: GE_INERTIAL_HOLD ($Z$)")
    ax1.plot(t1, z1, color="#d62728", lw=1.5, ls="-.", label="ALT_MODE=1: TERRAIN_FOLLOW_AGL ($Z$)")
    ax1.scatter(t0[ir0], z0[ir0] + 0.06, s=14, marker="v", color="#4a148c", zorder=5, label="IR detour (mode 0)")
    ax1.set_ylabel("Inertial Z (m)")
    ax1.set_ylim(-0.35, 1.62)
    ax1.set_title("Fig. 5 — Gazebo Harmonic Multi-Terrain, Reflectance & Obstacle-Detour Comparison (BRACU)")
    ax1.legend(ncol=3, loc="upper left", frameon=True)
    ax1.grid(True, alpha=0.25)

    # Panel 2: True AGL (gt_z - z_gnd)
    shade_zones(ax2, t1, d1["terrain_zone"])
    ax2.axhline(0.85, color="k", ls="--", lw=1.0, label="Target AGL (0.85 m)")
    ax2.plot(t0, agl0, color="#1f77b4", lw=1.5, label=r"ALT_MODE=0 AGL ($Z_{hold} - z_{gnd}$)")
    ax2.plot(t1, agl1, color="#d62728", lw=1.6, label="ALT_MODE=1 AGL (tracks terrain)")
    ax2.scatter(t1[ir1], agl1[ir1] + 0.05, s=12, marker="^", color="#b71c1c", zorder=5, label="IR detour (mode 1)")
    ax2.set_ylabel("True AGL (m)")
    ax2.set_ylim(0.35, 1.48)
    ax2.legend(ncol=2, loc="upper left", frameon=True)
    ax2.grid(True, alpha=0.25)

    # Panel 3: Sensor Gating Events (Mode 0)
    shade_zones(ax3, t0, zones0)
    ax3.scatter(t0[dr0], np.full(np.sum(dr0), 1.0), s=10, marker="|", color="#212121", label=f"SPAD dropout ({int(np.sum(dr0))})")
    ax3.scatter(t0[mp0], np.full(np.sum(mp0), 2.0), s=10, marker="|", color="#e65100", label=f"Step/multipath rej. ({int(np.sum(mp0))})")
    ax3.scatter(t0[ir0], np.full(np.sum(ir0), 3.0), s=10, marker="|", color="#6a1b9a", label=f"IR brake/sidestep ({int(np.sum(ir0))})")
    ax3.set_yticks([1, 2, 3])
    ax3.set_yticklabels(["Dropout", "Gated", "IR Detour"])
    ax3.set_ylim(0.4, 4.15)
    ax3.set_xlabel("Gazebo Simulation Time (s)")
    ax3.legend(ncol=3, loc="upper right", frameon=True)
    ax3.grid(True, alpha=0.25)

    zone_patches = [mpatches.Patch(color=ZONE_COLORS[k], alpha=0.45, label=ZONE_LABELS[k]) for k in ZONE_COLORS]
    fig.legend(handles=zone_patches, ncol=3, loc="lower center", bbox_to_anchor=(0.5, -0.02), frameon=True, fontsize=7.5)
    fig.tight_layout(rect=[0, 0.06, 1, 1])

    for ext in ("png", "pdf"):
        fig.savefig(FIG_DIR / f"fig5_multiterrain_mode_toggle.{ext}", dpi=300, bbox_inches="tight")
    plt.close(fig)

    # Build table_multiterrain_ieee.tex
    lines = [
        r"\begin{table*}[t]",
        r"\centering",
        r"\caption{Multi-Terrain, Reflectance \& Obstacle-Detour Evaluation in Gazebo Harmonic (BRAC University: \texttt{ALT\_MODE=0} vs. \texttt{ALT\_MODE=1})}",
        r"\label{tab:multiterrain}",
        r"\begin{tabular}{lcccccc}",
        r"\hline",
        r"Terrain Zone & $R$ & Inertial Mode: $Z$ MAE (cm) & AGL Mode: AGL MAE (cm) & Dropouts (M0) & Outliers Gated (M0) & IR Detour Steps (M0/M1) \\",
        r"\hline",
    ]
    for zname in ("concrete_courtyard", "dark_asphalt", "specular_water", "step_terrace", "sloped_ramp", "grass_trench"):
        if zname not in metrics["inertial"]:
            continue
        mi = metrics["inertial"][zname]
        ma = metrics["terrain"].get(zname, {})
        lines.append(
            f"{zname.replace('_', ' ')} & {mi['reflectance']:.2f} & "
            f"{mi['inertial_mae_cm']:.2f} & {ma.get('agl_mae_cm', 0.0):.2f} & "
            f"{mi['dropouts']} & {mi['outliers_rejected']} & {mi['ir_detour_steps']}/{ma.get('ir_detour_steps', 0)} \\\\"
        )
    lines += [r"\hline", r"\end{tabular}", r"\end{table*}"]
    mt_tex = "\n".join(lines) + "\n"
    (MT_DIR / "table_multiterrain_ieee.tex").write_text(mt_tex)

    # Merge into reports/tables_ieee.tex (idempotent replace)
    master = ROOT / "reports" / "tables_ieee.tex"
    content = master.read_text()
    pattern = r"\n?\\begin\{table\*\}\[t\]\s*\\centering\s*\\caption\{Multi-Terrain[\s\S]*?\\end\{table\*\}\n?"
    if re.search(pattern, content):
        content = re.sub(pattern, lambda _: "\n\n" + mt_tex, content)
    else:
        content = content.rstrip() + "\n\n" + mt_tex
    master.write_text(content)
    print("Generated fig5_multiterrain_mode_toggle.{png,pdf}, table_multiterrain_ieee.tex, and merged into tables_ieee.tex")


if __name__ == "__main__":
    main()
