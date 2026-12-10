#!/usr/bin/env python3
"""Run the offline sweeps and draw the figures in results/.

usage: python3 scripts/sweep.py          (from the repo root, after `make`)
"""
import csv
import io
import os
import subprocess

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

BIN = "./jitlab"
OUT = "results"
TS_LIST = [0.5e-3, 1e-3, 2e-3, 3e-3]
FRACS = [0.0, 0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7, 0.8, 0.9]
SEEDS = range(1, 11)


def run(*args):
    out = subprocess.run([BIN, "sim", "--header", *map(str, args)],
                         check=True, capture_output=True, text=True).stdout
    return next(csv.DictReader(io.StringIO(out)))


def sweep_delay():
    rows = []
    for ts in TS_LIST:
        base = float(run("--ts", ts)["iae"])
        for f in FRACS:
            r = run("--ts", ts, "--delay", f * ts)
            rows.append((ts, f, float(r["iae"]) / base, float(r["overshoot_pct"])))
    return rows


def sweep_jitter(dist):
    rows = []
    for ts in TS_LIST:
        base = float(run("--ts", ts)["iae"])
        for f in FRACS:
            for aware in (0, 1):
                vals = []
                for s in SEEDS:
                    args = ["--ts", ts, "--jitter", f * ts, "--dist", dist, "--seed", s]
                    if aware:
                        args.append("--aware")
                    vals.append(float(run(*args)["iae"]) / base)
                rows.append((ts, f, aware, sum(vals) / len(vals), max(vals)))
    return rows


def save_csv(name, header, rows):
    with open(os.path.join(OUT, name), "w", newline="") as fh:
        w = csv.writer(fh)
        w.writerow(header)
        w.writerows(rows)


def plot_delay(rows):
    fig, ax = plt.subplots(figsize=(6, 4))
    for ts in TS_LIST:
        pts = [(f, r) for t, f, r, _ in rows if t == ts]
        ax.plot([p[0] for p in pts], [p[1] for p in pts], marker="o",
                label=f"Ts = {ts*1e3:g} ms")
    ax.set_xlabel("input-output latency / Ts")
    ax.set_ylabel("IAE / IAE(no latency)")
    ax.set_yscale("log")
    ax.set_title("Constant latency vs control cost")
    ax.grid(True, which="both", alpha=0.3)
    ax.legend()
    fig.tight_layout()
    fig.savefig(os.path.join(OUT, "latency_sweep.png"), dpi=130)


def plot_jitter(rows, dist):
    fig, ax = plt.subplots(figsize=(6, 4))
    for ts in TS_LIST:
        for aware, ls in ((0, "-"), (1, "--")):
            pts = [(f, m) for t, f, a, m, _ in rows if t == ts and a == aware]
            ax.plot([p[0] for p in pts], [p[1] for p in pts], ls, marker=".",
                    label=f"Ts={ts*1e3:g} ms{' aware' if aware else ''}")
    ax.set_xlabel(f"max sampling jitter / Ts  ({dist})")
    ax.set_ylabel("mean IAE / IAE(no jitter), 10 seeds")
    ax.set_title("Sampling jitter vs control cost")
    ax.grid(True, alpha=0.3)
    ax.legend(fontsize=7, ncol=2)
    fig.tight_layout()
    fig.savefig(os.path.join(OUT, f"jitter_sweep_{dist}.png"), dpi=130)


def plot_traces():
    cases = [("latency 0.5 Ts", ["--ts", 2e-3, "--delay", 1e-3], "-"),
             ("latency 0.9 Ts", ["--ts", 2e-3, "--delay", 1.8e-3], "-"),
             ("jitter 0.9 Ts", ["--ts", 2e-3, "--jitter", 1.8e-3], "-"),
             ("ideal", ["--ts", 2e-3], "k--")]
    fig, ax = plt.subplots(figsize=(7, 4))
    for name, args, style in cases:
        path = os.path.join(OUT, "trace_tmp.csv")
        subprocess.run([BIN, "sim", *map(str, args), "--trace", path],
                       check=True, capture_output=True)
        with open(path) as fh:
            rd = list(csv.DictReader(fh))
        ax.plot([float(r["t"]) * 1e3 for r in rd], [float(r["w"]) for r in rd], style, label=name)
        os.remove(path)
    ax.axhline(100, color="k", lw=0.5)
    ax.set_xlabel("time [ms]")
    ax.set_ylabel("speed [rad/s]")
    ax.set_title("Step + load disturbance at 200 ms, Ts = 2 ms")
    ax.grid(True, alpha=0.3)
    ax.legend()
    fig.tight_layout()
    fig.savefig(os.path.join(OUT, "traces_ts2ms.png"), dpi=130)


def main():
    os.makedirs(OUT, exist_ok=True)
    d = sweep_delay()
    save_csv("latency_sweep.csv", ["ts", "latency_frac", "iae_ratio", "overshoot_pct"], d)
    plot_delay(d)
    for dist in ("uniform", "burst"):
        j = sweep_jitter(dist)
        save_csv(f"jitter_sweep_{dist}.csv",
                 ["ts", "jitter_frac", "aware", "iae_ratio_mean", "iae_ratio_max"], j)
        plot_jitter(j, dist)
    plot_traces()
    print("wrote figures and CSVs to", OUT)


if __name__ == "__main__":
    main()
