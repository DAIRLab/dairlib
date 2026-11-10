#!/usr/bin/env python3
"""plan_dump.py <run> <t>: one C3 solve's plan (knots) near time t."""
import sys
import numpy as np
d = np.load(f'{sys.argv[1]}/run.npz')
t = d['plan_t'] - d['plan_t'][0]
i = int(np.argmin(np.abs(t - float(sys.argv[2]))))
x, lam, u = d['plan_x'][i], d['plan_lam'][i], d['plan_u'][i]
np.set_printoptions(precision=3, suppress=True, linewidth=150)
print(f't={t[i]:.2f}  knots={x.shape[1]}')
print('EE    \n', x[0:3].T)
print('cube p\n', x[7:10].T)
print('cube q\n', x[3:7].T)
print('EE v  \n', x[10:13].T)
print('u     \n', u.T)
print('lam ee rays\n', lam[0:4].T)
print('lam gnd per contact (sum of 4 rays)\n', lam[4:20].reshape(4, 4, -1).sum(1).T)
print('lam ramp per contact\n', lam[20:36].reshape(4, 4, -1).sum(1).T)
