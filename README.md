# rt-control-jitter-lab

**How much does timing actually hurt a digital control loop?**

A small C lab that runs a discrete PI speed controller against a
continuous-time DC-motor model and changes only one thing: *when* the
controller samples and actuates. It measures what latency and jitter do
to control performance (IAE, overshoot, settling, disturbance rejection),
first offline and reproducibly, then with a real periodic Linux thread
under different schedulers and CPU load.

```
            sample y(s_k)        apply u_k at a_k = s_k + L
   t_k ──► s_k = t_k + J_k ──► PI ──────────────────────────► DC motor (RK4, 5 us)
           (jitter J_k)             (latency L)                       │
              ▲                                                       │
              └────────────────────────── speed w(t) ─────────────────┘
```

## Why

Control engineers design for a sampling period `Ts` and usually assume
the sample and the actuation happen exactly on time. Embedded and
real-time engineers know they don't: interrupts, scheduling, caches and
shared cores add latency and jitter. This lab puts numbers on that
interaction for one concrete loop.

## Build and run

```sh
make && make test                      # gcc, libm, pthreads; no other deps
./jitlab sim --header                  # ideal timing, Ts = 1 ms
./jitlab sim --ts 2e-3 --delay 1e-3    # constant I/O latency of Ts/2
./jitlab sim --ts 2e-3 --jitter 1.8e-3 --dist burst --seed 3
./jitlab rt  --ts 2e-3 --delay 1e-3 --load 4             # real thread, 4 CPU hogs
sudo ./jitlab rt --ts 2e-3 --delay 1e-3 --load 4 --fifo 80   # same, SCHED_FIFO
python3 scripts/sweep.py               # offline sweeps -> results/*.png
python3 scripts/plot_rt.py             # latency plot from rt runs
```

Each run prints one CSV line: `iae, iae_track, iae_reject,
overshoot_pct, t_settle, load_dip, samples, lat_mean/p99/max`.

## Setup

* **Plant:** armature-controlled brushed DC motor (CTMS parameters:
  J = 3.23e-6 kg m², R = 4 Ω, L = 2.75 mH, K = 0.0274). Electrical time
  constant ≈ 0.7 ms, mechanical ≈ 17 ms. RK4 at 5 µs, zero-order-hold
  input.
* **Scenario:** speed step 0 → 100 rad/s at t = 0, load torque step of
  5 mN·m at t = 200 ms, 400 ms total.
* **Controller:** PI, Kp = 0.2, Ki = 25, ±12 V saturation, conditional
  integration anti-windup. Optional `--aware` variant integrates with the
  measured interval instead of the nominal `Ts`.
* **Timing model (sim):** sample at `s_k = k·Ts + J_k`, actuate at
  `s_k + L`. `J_k` is uniform, half-Gaussian, or "burst" (95 % small, 5 %
  full hit). `J + L < Ts` (one sample in flight).
* **Real-time driver:** `clock_nanosleep(TIMER_ABSTIME)` periodic loop
  on `CLOCK_MONOTONIC`, optional `SCHED_FIFO` + `mlockall`, the plant
  advanced to wall-clock time at every sample and actuation, overruns
  skip ahead instead of bursting. `--load N` starts N cache-thrashing
  busy threads (forced to `SCHED_OTHER`).

## Results

### 1. Constant latency matters far more than sampling jitter

![latency sweep](results/latency_sweep.png)

| Ts | latency = 0.3 Ts | 0.5 Ts | 0.9 Ts |
|---|---|---|---|
| 0.5 ms | ×1.11 | ×1.12 | ×1.17 |
| 1 ms | ×1.09 | ×1.25 | ×1.45 |
| 2 ms | ×1.39 | ×2.39 | **×33.7 (limit cycle)** |
| 3 ms | ×3.35 | **×34.3** | **×51.7** |

(IAE relative to the zero-latency run at the same Ts.)

The same loop that tolerates a full period of latency at Ts = 0.5 ms
goes into a sustained oscillation at Ts = 2 ms with 0.9 Ts of latency:
the delay adds phase lag of ω·(Ts/2 + L), and at these gains the phase
margin runs out:

![traces](results/traces_ts2ms.png)

Sampling jitter with no added latency costs much less: averaged over 10
seeds, uniform jitter up to 0.9 Ts raises IAE by 10–16 % at
Ts ≤ 1 ms, ~33 % at 2 ms and ~54 % at 3 ms. Compare that with latency
at the same 0.9 Ts: ×34 at 2 ms. The "burst" profile (rare full-period
hits) costs under 2 % up to 2 ms
(`results/jitter_sweep_*.png`).

**Jitter-aware integration (`--aware`) made almost no difference** here
(within a few percent, sometimes worse). The integral term is slow
compared to the timing error. A plain negative result.

### 2. On a real Linux thread, the scheduler decides

`Ts = 2 ms, L = 1 ms`, one run each, 2-vCPU cloud VM, stock (non-RT)
kernel 6.18:

| run | max wake-up latency | missed samples | IAE | overshoot |
|---|---|---|---|---|
| offline reference (no OS jitter) | 0 | 0 | 0.909 | 25 % |
| default scheduler, idle | 217 µs | 0 | 1.118 | 28 % |
| default scheduler, 4 CPU hogs | **8 560 µs** | **14** | **3.124** | **82 %** |
| SCHED_FIFO 80, idle | 254 µs | 0 | 0.937 | 26 % |
| SCHED_FIFO 80, 4 CPU hogs | **75 µs** | 0 | **0.953** | 26 % |

![rt latency](results/rt_latency.png)

The loaded default-scheduler run was not ruined by steady jitter. It
was ruined by **one 8.5 ms stall at the very first sample**, exactly
during the step: the controller went blind for four periods and the
speed overshot by 82 %. With `SCHED_FIFO` the same load is invisible to
the loop (within 5 % of the offline reference). Average latency hides
this; only the worst case tells the story.

## Limitations (honest list)

* One plant and one controller tuning. The thresholds above are
  specific to this loop's bandwidth and phase margin. The method
  transfers; the numbers do not.
* The "plant" in rt mode is simulated in the same process, so this
  measures OS timing effects on a control law, not real I/O.
* Real-time results are single runs on a VM; repeat them on bare metal
  and a `PREEMPT_RT` kernel (`uname -v` shows `PREEMPT_RT`) for
  meaningful worst cases. A Raspberry Pi works.
* No analytical stability check yet (for example a jitter margin or
  Jitterbug-style analysis), so the limit cycle is observed, not predicted.

## Next steps

- [ ] Run on Raspberry Pi with stock vs `PREEMPT_RT` kernel, with `cyclictest` side by side.
- [ ] Predict the latency at which the loop loses stability (phase margin / delay margin) and compare with the sweep.
- [ ] Split the controller and plant into two processes over a socket or RPMsg, to add real communication latency.
- [ ] Compare against a fixed-latency design (actuate at the start of the next period, always).

## Layout

```
src/plant.[ch]        DC motor model, RK4
src/pi.[ch]           PI with saturation + anti-windup
src/experiment.[ch]   scenario, plant integration, metrics
src/main.c            sim and rt drivers, CLI
tests/test_lab.c      physics + controller checks (make test)
scripts/              sweeps and plots
results/              CSVs and figures from the runs above
```

MIT licensed.
