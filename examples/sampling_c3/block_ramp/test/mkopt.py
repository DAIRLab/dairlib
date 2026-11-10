#!/usr/bin/env python3
"""mkopt.py <base.yaml> <out.yaml> key=value ...: a C3 options variant.

Only the knobs this tuning may touch (pose-tracking set; the controller is
always past cost_switching_threshold_distance = 1 m, so the *_position set is
unused):
  rho_scale, w_G, w_Q, final_augmented_cost_contact_scaling
  qpos=a,b,c    object position entries of q_vector (rule: a == b)
  qvel=a,b,c    object linear velocity entries of q_vector
  qang=a,b,c    object angular velocity entries of q_vector
  gl=ee,gnd,ramp   g_lambda_list, one value per contact type
  ge=ee,gnd,ramp   g_eta_list, one value per contact type
  w_R, acc=w   (acc: ee_acceleration_cost, C3 cost on planned EE accelerations)
Contact layout (resolve_contacts_to_lists [[0, 1, 4, 4]], 4 rays/contact):
rays 0-3 EE-cube, 4-19 cube-ground, 20-35 cube-ramp.
"""
import re
import sys

base, out, *kv = sys.argv[1:]
s = open(base).read()


def sub_scalar(key, val):
    global s
    s, n = re.subn(rf'^{key}:\s*[^#\n]*', f'{key}: {val}', s, flags=re.M)
    assert n == 1, key


def per_type(vals):
    ee, gnd, ramp = vals
    return [ee] * 4 + [gnd] * 16 + [ramp] * 16


def sub_list(key, vals):
    global s
    txt = '[[' + ', '.join(f'{v:g}' for v in vals) + ']]'
    s, n = re.subn(rf'^{key}:\s*\[\[[^\]]*\]\]', f'{key}: {txt}', s,
                   flags=re.M)
    assert n == 1, key


def q_block():
    m = re.search(r'^q_vector:\s*\[(.*?)\]', s, flags=re.M | re.S)
    nums = [float(x) for x in re.sub(r'#[^\n]*', '', m.group(1)).replace(
        '\n', ' ').split(',') if x.strip()]
    assert len(nums) == 19
    return m, nums


for item in kv:
    k, v = item.split('=')
    if k in ('rho_scale', 'w_G', 'w_Q', 'w_R',
             'final_augmented_cost_contact_scaling'):
        sub_scalar(k, v)
    elif k in ('qpos', 'qvel', 'qang'):
        m, q = q_block()
        idx = {'qpos': 7, 'qang': 13, 'qvel': 16}[k]
        q[idx:idx + 3] = [float(x) for x in v.split(',')]
        if k == 'qpos':
            assert q[7] == q[8], 'object x and y position costs must match'
        g = lambda a, b: ', '.join(f'{x:g}' for x in q[a:b])  # noqa
        new = (f'q_vector: [{g(0, 3)},    # EE position\n'
               f'           {g(3, 7)},  # object orientation\n'
               f'           {g(7, 10)},       # object position\n'
               f'           {g(10, 13)},             # EE linear velocity\n'
               f'           {g(13, 16)},    # object angular velocity\n'
               f'           {g(16, 19)}]')
        s = s[:m.start()] + new + s[m.end():]
    elif k == 'acc':  # optional ee_acceleration_cost (new field)
        if re.search(r'^ee_acceleration_cost:', s, flags=re.M):
            sub_scalar('ee_acceleration_cost', v)
        else:
            s = s.replace('planar_demo: false', 'planar_demo: false\n'
                          '# C3 cost on planned EE accelerations: weight * '
                          'sum_i |v_ee[i+1] - v_ee[i]|^2 (unset/0: off).\n'
                          f'ee_acceleration_cost: {v}', 1)
            assert 'ee_acceleration_cost' in s
    elif k == 'gl':
        sub_list('g_lambda_list', per_type([float(x) for x in v.split(',')]))
    elif k == 'ge':
        sub_list('g_eta_list', per_type([float(x) for x in v.split(',')]))
    else:
        raise SystemExit(f'unknown knob {k}')
open(out, 'w').write(s)
