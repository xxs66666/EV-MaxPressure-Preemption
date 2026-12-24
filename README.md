# Rolling Max-Pressure Emergency-Vehicle Priority Control (MATLAB)

Companion code and data for manuscript **IJIT-D-26-01237** (*Major Revision*):
*Rolling Max-Pressure priority control for emergency vehicles in successive signalized intersections*.

This repository contains the self-developed MATLAB simulation engine, the shared stochastic arrival streams, the paired-statistics script, and the complete 20-seed results reported in the manuscript. All methods, demand levels, and random seeds use **identical arrival streams and EV entry times**, so every comparison is paired by construction.

---

## Repository structure

```text
.
├── README.md                          # This file
├── LICENSE                            # MIT License
├── CITATION.cff                       # Citation metadata
├── src/
│   ├── main_reproduce.m               # Entry point: 3 demands x 10 methods x 20 seeds
│   └── run_sim_v3.m                   # Core simulation function
├── scripts/
│   ├── generate_arrivals.py           # Bit-exact regeneration of data/arrivals/arr.mat
│   └── paired_t_tests.py              # Paired t-tests from per-seed raw values
├── data/
│   └── arrivals/
│       └── arr.mat                    # Shared Poisson arrivals + EV entry times
└── results/
    ├── main_summary_20seeds.csv       # Mean +/- 95% CI of all reported metrics
    ├── post600_window_20seeds.csv     # Post-EV 600 s and 300 s window social-vehicle impact
    ├── per_seed_20seeds.csv           # Raw per-seed values (600 rows)
    └── paired_t_tests.csv             # Paired t-tests (Proposed vs each comparator)
```

## Requirements

- **MATLAB R2018b or later** (base MATLAB only; no toolboxes required).
- **Python 3.9+** with `numpy` and `scipy` — only for optionally regenerating `arr.mat` and for the paired t-tests. Pre-generated CSVs are already included.

## Quick start

```bash
# 1. (Optional) regenerate the shared arrival streams
python scripts/generate_arrivals.py

# 2. Run the full simulation in MATLAB (from the repository root)
matlab -batch "addpath('src'); main_reproduce"

# 3. (Optional) recompute the paired t-tests from per-seed outputs
python scripts/paired_t_tests.py
```

`main_reproduce.m` resolves all paths relative to its own location, so it works from any working directory. Runtime is approximately 2–3 minutes for all 600 simulation runs on a standard laptop.

---

## Model summary

- **Corridor**: 4 successive signalized intersections at 450 m spacing (`x_q = [0, 450, 900, 1350]` m); EV travels westbound at `V_e = 50/3.6` m/s from `x = -600` m.
- **Signal control**: NEMA dual-ring, dual-barrier, 8 phases, 2 barriers; Barrier 1 = `[1, 2, 5, 6]`, Barrier 2 = `[3, 4, 7, 8]`; EV phase group = `[3, 4]`. Two phase groups `[1, 2]` / `[5, 6]` and `[3, 4]` / `[7, 8]` form the two rings. Minimum green `g_min = 7` s, normal maximum green `g_max_normal = 30` s, emergency maximum green `g_max_emerg = 60` s (enabled only when the EV phase group is already green and `Z(k) > 0`), clearance `L_clear = 3` s (2 s yellow + 1 s all-red, discharge = 0 during clearance).
- **Rolling Max-Pressure**: base pressure `P_base = max(mean(max(DP_base, 0)), P_min)` where `DP_base(m) = N(k,m)/N_cap_in(m) - N_out(k, phase_to_exit(m))/N_cap_out(phase_to_exit(m))`; barrier pressure is normalized by the number of lanes in each barrier.
- **Two-stage EV priority**: `Z(k) = 1` (pre-coordination) when `d <= S_pre` or `tau <= tau_pre`; `Z(k) = 2` (active priority) when `d <= S_act` or `tau <= tau_act`. Pressure increments `Phi = beta_pre * P_base * omega` (`Z=1`) and `Phi = beta_act * P_base * omega` (`Z=2`) are added to Barrier 2, with distance-dependent factors `omega`. `tau = d / max(V_e, v_min)`.
- **EV kinematics**: decelerates to a stop within 30 m of the next stop line if the EV phase is not green; `inter_wait` and `n_stops` record intersection waiting time and stops.
- **Arrival streams**: independent Poisson arrivals per intersection and movement, generated with `numpy.random.default_rng(seed)`; EV entry time `t_emerg ~ U(840, 960)` s generated with `default_rng(seed + 99999)`. Warm-up is at least 840 s; simulation ends at `T_total = 2000` s.

### Unified control parameters (identical across all demand levels)

| Parameter | Value | Parameter | Value |
|---|---|---|---|
| `beta_pre` | 0.25 | `beta_act` | 5.0 |
| `S_pre` | 350 m | `tau_pre` | 25 s |
| `S_act` | 100 m | `tau_act` | 10 s |
| `P_min` | 0.1 | `M_rb` (RB-EVP) | 50 |
| `E_e` | 1.0 | `v_min` | 1 m/s |
| `g_min` | 7 s | `g_max_normal` / `g_max_emerg` | 30 s / 60 s |
| `L_clear` | 3 s | `T_total` / `dt` | 2000 s / 1 s |
| `seed_list` | 1–20 | `link_time` | 32 s |

### Demand scenarios (veh/h)

| Scenario | `wbt` | `wbl` | `sbt` | `sbl` |
|---|---|---|---|---|
| Low-L | 600 | 100 | 350 | 80 |
| Medium-M | 850 | 150 | 550 | 120 |
| High-H | 1050 | 180 | 700 | 150 |

Movement arrival rates per intersection are `[sbl, sbl, wbl, wbt, sbt, sbt, wbl, wbt] / 3600`; initial queue `init_q = rate * 30` s.

### Methods (10)

`Base-MP` (Q-MP), `RB-EVP (30s)`, `RB-EVP (60s)`, `Std-Preempt`, `Proposed`, `No-Pre`, `Over-Early-Pre`, `Weak-Pre`, `Single-Level`, `No-DynGreen`.

---

## Output files

- `main_summary_20seeds.csv`: `TT` (EV travel time, s), `WT` (EV waiting time, s), `ST` (EV stops), `AD` (average vehicle delay, s/veh), `MQ` (maximum queue, veh), `dPost300` (post-EV 300 s added delay per vehicle relative to the no-EV baseline, s/veh), `RT` (queue recovery time, s); each reported as mean and 95% CI (`1.96 * std / sqrt(20)`), plus `RT_median`.
- `post600_window_20seeds.csv`: post-EV 600 s average delay with and without the EV, added delay per vehicle, incremental total delay (veh·s), and the post-EV 300 s added delay per vehicle, each with 95% CI. Window `[t_out, t_out + 599]` (300 s: `[t_out, t_out + 299]`), where `t_out` is the time the EV clears the last intersection. `dAD300` equals `dPost300` in the main summary.
- `per_seed_20seeds.csv`: raw per-seed values for all 600 runs, used by `scripts/paired_t_tests.py`.
- `paired_t_tests.csv`: two-sided paired t-tests (`Proposed` minus each comparator) across the 20 shared seeds for 7 metrics.

### Sanity-check values (`Proposed`)

| Demand | EV travel time (s) | EV waiting time (s) | Added delay in post-EV 300 s (s/veh) |
|---|---|---|---|
| Low-L | 141.093 ± 0.547 | 0.550 ± 0.522 | 0.121 ± 0.539 |
| Medium-M | 140.693 ± 0.351 | 0.150 ± 0.294 | 2.194 ± 1.077 |
| High-H | 140.543 ± 0.127 | 0.000 ± 0.000 | 3.398 ± 1.040 |

Regenerating `arr.mat` produces the exact same numerical arrays (a `.mat` file header timestamp may vary between runs).

## Data availability & license

The simulation source code, parameters, shared arrival data, 20-seed summary results, and statistical script are publicly available under the MIT License (see `LICENSE`). Please cite the associated manuscript when using this code (see `CITATION.cff`).
