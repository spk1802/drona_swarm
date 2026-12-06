import os

import yaml

NODE = 'vf_cbf_formation'
OVERRIDES = {
    'vf_speed': ('V_c', 'V_t'),
    'form_tol_xy': ('form_tol_xy',),
    'form_tol_z': ('form_tol_z',),
    'carrot_reset': ('carrot_reset',),
    'arena_margin': ('arena_margin',),
    'cbf_gamma': ('cbf_gamma',),
    'cbf_gamma_box': ('cbf_gamma_box',),
}
REQUIRED = ('V_c', 'V_t', 'lift_z', 'k_s', 'k_z', 'v_tot', 'a_max_ref', 'form_tol_xy', 'form_tol_z',
            'carrot_reset', 'drone_diagonal', 'cbf_margin', 'cbf_gamma', 'cbf_gamma_box', 'v_max',
            'arena_margin')


def default_path():
    from ament_index_python.packages import get_package_share_directory
    return os.path.join(get_package_share_directory('drona_controller'), 'config', 'hardware.yaml')


def vf_cbf(path='', arg=None, extra=None):
    path = path or default_path()
    with open(path) as fh:
        c = yaml.safe_load(fh) or {}
    p = dict((c.get(f'/**/{NODE}') or {}).get('ros__parameters') or {})
    p.update(extra or {})
    missing = [k for k in REQUIRED if k not in p]
    if missing:
        raise RuntimeError(f'{path}: section /**/{NODE} (VF + CBF settings) lacks {", ".join(missing)}')
    over = {}
    if arg is not None:
        for name, keys in OVERRIDES.items():
            try:
                v = arg(name)
            except Exception:
                continue
            if v not in (None, ''):
                for k in keys:
                    over[k] = float(v)
    p.update(over)
    dd, m = float(p['drone_diagonal']), float(p['cbf_margin'])
    if not 0.1 <= dd <= 0.5 or not 0.0 <= m <= 0.5:
        raise RuntimeError(f'{path}: drone_diagonal {dd} m (0.1-0.5) / cbf_margin {m} m (0-0.5) out of range')
    p['d_s'] = dd + m
    return p, over


def vf_cbf_from_args(arg):
    try:
        path = arg('params')
    except Exception:
        path = ''
    return vf_cbf(path, arg)


def _plain(v):
    if isinstance(v, dict):
        return {str(k): _plain(x) for k, x in v.items()}
    if isinstance(v, (list, tuple)):
        return [_plain(x) for x in v]
    if hasattr(v, 'tolist'):
        return v.tolist()
    return v


def scoped(node, params):
    import tempfile
    fd, path = tempfile.mkstemp(prefix=f'{node}_', suffix='.yaml')
    with os.fdopen(fd, 'w') as fh:
        yaml.safe_dump({f'/**/{node}': {'ros__parameters': _plain(params)}}, fh)
    return path
