#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Paired t-tests across the 20 shared random seeds (Proposed vs each comparator).

Input:  results/per_seed_20seeds.csv  (written by src/main_reproduce.m)
Output: results/paired_t_tests.csv

Requirements: numpy, scipy.
Usage: python scripts/paired_t_tests.py
"""

import csv
import os
import numpy as np
from scipy import stats

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
IN_CSV = os.path.join(ROOT, 'results', 'per_seed_20seeds.csv')
OUT_CSV = os.path.join(ROOT, 'results', 'paired_t_tests.csv')

METRICS = [
    ('TT', 'EV travel time (s)'),
    ('WT', 'EV waiting time (s)'),
    ('ST', 'EV number of stops'),
    ('AD', 'Average vehicle delay (s/veh)'),
    ('MQ', 'Maximum queue (veh)'),
    ('dPost300', 'Post-EV 300 s added delay per vehicle (s/veh)'),
    ('dAD600', 'Post-EV 600 s added delay per vehicle (s/veh)'),
]


def main():
    with open(IN_CSV, encoding='utf-8', newline='') as f:
        rows = list(csv.DictReader(f))
    data = {}
    for r in rows:
        key = (r['Demand'], r['Method'], int(r['Seed']))
        data[key] = r

    demands = sorted({k[0] for k in data})
    methods = sorted({k[1] for k in data})
    seeds = sorted({k[2] for k in data})
    comparators = [m for m in methods if m != 'Proposed']

    with open(OUT_CSV, 'w', encoding='utf-8', newline='') as f:
        w = csv.writer(f)
        w.writerow(['Demand', 'Metric', 'Comparison (A - B)', 'A_mean', 'B_mean',
                    'Mean_diff', 'CI95_halfwidth', 't', 'p_two_sided',
                    'Cohens_dz', 'Significant_0.05'])
        for demand in demands:
            for col, label in METRICS:
                for comp in comparators:
                    a = np.array([float(data[(demand, 'Proposed', s)][col]) for s in seeds])
                    b = np.array([float(data[(demand, comp, s)][col]) for s in seeds])
                    diff = a - b
                    n = len(diff)
                    sd = np.std(diff, ddof=1)
                    if sd == 0:
                        t_stat, p_val, ci_hw, dz = 0.0, 1.0, 0.0, 0.0
                    else:
                        t_stat, p_val = stats.ttest_rel(a, b)
                        se = sd / np.sqrt(n)
                        ci_hw = float(stats.t.ppf(0.975, n - 1) * se)
                        dz = float(np.mean(diff) / sd)
                    w.writerow([
                        demand, label, 'Proposed - %s' % comp,
                        '%.3f' % np.mean(a), '%.3f' % np.mean(b),
                        '%.3f' % np.mean(diff), '%.3f' % ci_hw,
                        '%.4f' % t_stat, '%.6g' % p_val, '%.4f' % dz,
                        'yes' if p_val < 0.05 else 'no',
                    ])
    print('Saved paired t-tests to', OUT_CSV)


if __name__ == '__main__':
    main()
