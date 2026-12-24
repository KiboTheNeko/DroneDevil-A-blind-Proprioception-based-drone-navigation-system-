import csv
import sys
from pathlib import Path
import matplotlib.pyplot as plt

csv_path = Path(sys.argv[1]) if len(sys.argv) > 1 else Path("controllers/tof_ge_controller/telemetry.csv")
rows = list(csv.DictReader(csv_path.open()))
if not rows:
    raise SystemExit(f"No rows in {csv_path}")

t = [float(r["t_s"]) for r in rows]
z_true = [float(r["z_true_m"]) for r in rows]
z_kf = [float(r["z_kf_m"]) for r in rows]
z_tof = [float(r["z_tof_m"]) for r in rows]
mahal = [float(r["mahal_sq"]) for r in rows]
gamma_true = [float(r["gamma_true"]) for r in rows]
gamma_est = [float(r["gamma_est"]) for r in rows]
ca_est = [float(r["c_a_est"]) for r in rows]
t_des = [float(r["t_des_n"]) for r in rows]
t_out = [float(r["t_out_n"]) for r in rows]

fig, axes = plt.subplots(3, 1, figsize=(10, 8), sharex=True)

axes[0].plot(t, z_tof, label="Raw ToF (50 Hz, 20 ms lag)", alpha=0.55, linestyle="--")
axes[0].plot(t, z_true, label="True Height AGL", linewidth=1.8)
axes[0].plot(t, z_kf, label="Stage 1 IAE-KF z_hat", linewidth=1.6)
axes[0].set_ylabel("Height (m)")
axes[0].legend(loc="upper right")
axes[0].grid(True, alpha=0.3)

axes[1].plot(t, mahal, label="Mahalanobis d_M^2", color="#d9534f")
axes[1].axhline(12.25, color="#333333", linestyle=":", label="Gate Threshold (12.25)")
axes[1].set_ylim(0, min(max(mahal) * 1.1 + 1.0, 120.0))
axes[1].set_ylabel("d_M^2")
axes[1].legend(loc="upper right")
axes[1].grid(True, alpha=0.3)

axes[2].plot(t, gamma_true, label="True IGE gamma(z)", linewidth=1.5)
axes[2].plot(t, gamma_est, label="Stage 2 Est gamma(z)", linestyle="--")
axes[2].plot(t, ca_est, label="Online C_a Estimate", linestyle=":")
axes[2].set_ylabel("IGE Ratio / C_a")
axes[2].set_xlabel("Simulation Time (s)")
axes[2].legend(loc="upper right")
axes[2].grid(True, alpha=0.3)

plt.tight_layout()
out_png = csv_path.with_suffix(".png")
plt.savefig(out_png, dpi=150)
print(f"Saved plot to {out_png}")
