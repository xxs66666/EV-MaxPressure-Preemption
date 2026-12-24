#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Regenerate the shared Poisson arrival streams and EV entry times (data/arrivals/arr.mat).

Every method and random seed uses exactly the same arrival stream and EV entry
time, which makes all method comparisons paired by construction.

Requirements: numpy, scipy.
Usage: python scripts/generate_arrivals.py
"""

import os
import numpy as np
from scipy.io import savemat

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
OUT = os.path.join(ROOT, 'data', 'arrivals', 'arr.mat')

N_INTER = 4
T_TOTAL = 2000
DT = 1.0
SEEDS = range(1, 21)

# Demand scenarios: westbound through/left (wbt/wbl), southbound through/left (sbt/sbl), veh/h
SCENES = [
    {'name': 'Low-L', 'wbt': 600, 'wbl': 100, 'sbt': 350, 'sbl': 80},
    {'name': 'Medium-M', 'wbt': 850, 'wbl': 150, 'sbt': 550, 'sbl': 120},
    {'name': 'High-H', 'wbt': 1050, 'wbl': 180, 'sbt': 700, 'sbl': 150},
]


def generate_arrivals(scene, n_inter=N_INTER, T_total=T_TOTAL, dt=DT, seeds=SEEDS):
    """Return (arr_dict, t_start_dict, init_q).

    arr_dict[s] has shape (T_total, n_inter, 8): Poisson arrivals per second,
    per intersection, per NEMA movement. Movement rates are ordered as
    [sbl, sbl, wbl, wbt, sbt, sbt, wbl, wbt] / 3600.
    t_start_dict[s] is the EV entry time, uniformly drawn from [840, 960] s.
    """
    wbt = scene['wbt'] / 3600.0
    wbl = scene['wbl'] / 3600.0
    sbt = scene['sbt'] / 3600.0
    sbl = scene['sbl'] / 3600.0
    arr_rate = np.array([sbl, sbl, wbl, wbt, sbt, sbt, wbl, wbt], dtype=np.float64)
    init_q = arr_rate * 30.0

    arr_dict = {}
    t_start_dict = {}
    for s in seeds:
        rng_arr = np.random.default_rng(s)
        arr_dict[s] = rng_arr.poisson(
            arr_rate[None, None, :] * dt, size=(T_total, n_inter, 8)
        ).astype(np.float64)
        rng_t = np.random.default_rng(s + 99999)
        t_start_dict[s] = 840.0 + float(rng_t.random()) * 120.0
    return arr_dict, t_start_dict, init_q


def main():
    mat = {}
    for f, scene in enumerate(SCENES, 1):
        arr_dict, t_start_dict, _ = generate_arrivals(scene)
        arr = np.stack([arr_dict[s] for s in SEEDS], axis=0)          # (20, 2000, 4, 8)
        tstart = np.array([t_start_dict[s] for s in SEEDS])[None, :]  # (1, 20)
        mat['arr%d' % f] = arr
        mat['tstart%d' % f] = tstart
    os.makedirs(os.path.dirname(OUT), exist_ok=True)
    savemat(OUT, mat, do_compression=True)
    print('Saved shared arrivals to', OUT)


if __name__ == '__main__':
    main()
