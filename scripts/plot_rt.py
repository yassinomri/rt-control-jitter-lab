#!/usr/bin/env python3
"""Plot wake-up latency of the real-time runs (results/rt_lat_*.csv)."""
import csv
import glob
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

files = sorted(glob.glob("results/rt_lat_*.csv"))
fig, ax = plt.subplots(figsize=(7, 4))
for f in files:
    with open(f) as fh:
        lat = [float(r["latency_us"]) for r in csv.DictReader(fh)]
    name = os.path.basename(f)[len("rt_lat_"):-4]
    ax.plot(range(len(lat)), lat, ".", ms=3, label=f"{name} (max {max(lat):.0f} us)")
ax.set_yscale("log")
ax.set_xlabel("sample index")
ax.set_ylabel("wake-up latency [us]")
ax.set_title("Periodic thread wake-up latency, Ts = 2 ms")
ax.grid(True, which="both", alpha=0.3)
ax.legend(fontsize=8)
fig.tight_layout()
fig.savefig("results/rt_latency.png", dpi=130)
print("wrote results/rt_latency.png")
