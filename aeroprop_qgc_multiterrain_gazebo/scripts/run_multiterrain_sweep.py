#!/usr/bin/env python3
"""Run multi-terrain & reflectance comparison sweep (Inertial GE Hold vs Terrain-Following AGL)
and export per-terrain JSON + IEEE LaTeX table."""
import argparse
import csv
import json
import math
import subprocess
import sys
from collections import defaultdict
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
BRIDGE = ROOT / "scripts" / "qgc_live_gazebo_bridge.py"


def summarize_csv(csv_path: Path):
    rows = list(csv.DictReader(csv_path.open()))
    by_zone = defaultdict(list)
    for r in rows:
        by_zone[r["terrain_zone"]].append(r)

    summary = {}
    for zname, zrows in by_zone.items():
        z_ref = [float(r["z_ref_m"]) for r in zrows]
        gt_z = [float(r["gt_z_m"]) for r in zrows]
        z_gnd = [float(r["z_gnd_true_m"]) for r in zrows]
        agl = [gz - g for gz, g in zip(gt_z, z_gnd)]
        inertial_err = [abs(gz - zr) * 100.0 for gz, zr in zip(gt_z, z_ref)]
        agl_err = [abs(a - zr) * 100.0 for a, zr in zip(agl, z_ref)]
        dropouts = sum(1 for r in zrows if r["tof_event"] == "DROPOUT")
        rejected = sum(1 for r in zrows if "REJ" in r["tof_event"] or r["tof_event"] == "MULTIPATH")
        detours = sum(1 for r in zrows if r["ir_state"] in ("BRAKE", "SIDESTEP"))
        summary[zname] = {
            "samples": len(zrows),
            "reflectance": float(zrows[0]["reflectance"]),
            "inertial_mae_cm": round(sum(inertial_err) / len(inertial_err), 2),
            "agl_mae_cm": round(sum(agl_err) / len(agl_err), 2),
            "dropouts": dropouts,
            "outliers_rejected": rejected,
            "ir_detour_steps": detours,
        }
    return summary


def main():
    p = argparse.ArgumentParser()
    source = p.add_mutually_exclusive_group()
    source.add_argument("--dry-run", action="store_true")
    source.add_argument("--from-demo", type=Path, metavar="DIR",
                        help="Validate and summarize two existing headless runs without flying again")
    p.add_argument("--out-dir", default="reports/multiterrain")
    args = p.parse_args()

    out_dir = Path(args.out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    results = {}

    if args.from_demo:
        from check_course import check
        for mode in ("inertial", "terrain"):
            check(args.from_demo / f"headless_{mode}.csv")

    for mode in ("inertial", "terrain"):
        csv_path = out_dir / f"bracu_{mode}.csv"
        if args.from_demo:
            csv_path.write_bytes((args.from_demo / f"headless_{mode}.csv").read_bytes())
            results[mode] = summarize_csv(csv_path)
            continue
        cmd = [
            sys.executable, str(BRIDGE),
            "--alt-mode", mode,
            "--default-mission",
            "--no-mavlink",
            "--csv-out", str(csv_path),
            "--max-time-s", "90",
        ]
        if args.dry_run:
            cmd.append("--dry-run")
        subprocess.check_call(cmd)
        results[mode] = summarize_csv(csv_path)

    (out_dir / "multiterrain_metrics.json").write_text(json.dumps(results, indent=2))

    lines = [
        r"\begin{table*}[t]",
        r"\centering",
        r"\caption{Multi-Terrain, Reflectance \& Obstacle-Detour Evaluation at BRAC University (Inertial GE Hold vs. Terrain-Following AGL)}",
        r"\label{tab:multiterrain}",
        r"\begin{tabular}{lcccccc}",
        r"\hline",
        r"Terrain Zone & $R$ & Inertial Mode: $Z$ MAE (cm) & AGL Mode: AGL MAE (cm) & Dropouts & Outliers Gated & IR Detour Steps \\",
        r"\hline",
    ]
    for zname, m_in in results["inertial"].items():
        m_ag = results["terrain"].get(zname, {})
        lines.append(
            f"{zname.replace('_', ' ')} & {m_in['reflectance']:.2f} & "
            f"{m_in['inertial_mae_cm']:.2f} & {m_ag.get('agl_mae_cm', 0.0):.2f} & "
            f"{m_in['dropouts']} & {m_in['outliers_rejected']} & {m_in['ir_detour_steps']} \\\\"
        )
    lines += [r"\hline", r"\end{tabular}", r"\end{table*}"]
    (out_dir / "table_multiterrain_ieee.tex").write_text("\n".join(lines) + "\n")
    print(json.dumps(results, indent=2))


if __name__ == "__main__":
    main()
