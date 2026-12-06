import os

import numpy as np


def header(names):
    return ['t', 't_sim', 'part', 'phase', 'sigma', 't_L'] + [
        f'{nm}_{a}_{c}' for nm in names for a in ('ref', 'gt', 'est') for c in 'xyz']


def _first_t_sim(path):
    with open(path) as fh:
        fh.readline()
        first = fh.readline().split(',')
    return float(first[1]) if len(first) > 1 else None


def write_flight_csv(path, names, part, t_sim, phase, R, G, E, sigma=None, t_L=None, append=False):
    cols = header(names)
    t_sim = np.asarray(t_sim, float)
    t0 = t_sim[0] if len(t_sim) else 0.0
    mode = 'w'
    if append and os.path.isfile(path) and os.path.getsize(path) > 0:
        with open(path) as fh:
            same = fh.readline().strip() == ','.join(cols)
        if same:
            mode = 'a'
            first = _first_t_sim(path)
            t0 = first if first is not None else t0
        else:
            root, ext = os.path.splitext(path)
            path = f'{root}_{part}{ext}'
    with open(path, mode) as fh:
        if mode == 'w':
            fh.write(','.join(cols) + '\n')
        for r in range(len(t_sim)):
            row = [f'{t_sim[r] - t0:.3f}', f'{t_sim[r]:.3f}', part, str(phase[r]).replace(',', ';'),
                   '' if sigma is None else f'{sigma[r]:.4f}', '' if t_L is None else f'{t_L[r]:.3f}']
            for i in range(len(names)):
                row += [f'{v:.4f}' for v in (*R[r][i], *G[r][i], *E[r][i])]
            fh.write(','.join(row) + '\n')
    return path
