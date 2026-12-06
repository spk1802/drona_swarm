FT = 0.3048


def load_aruco(cfg, source='arena_pnp_markers.yaml'):
    ac = cfg.get('aruco')
    if not ac:
        raise SystemExit(f'No aruco: section in {source}.')
    arena = cfg.get('arena')
    return {
        'dictionary': ac['dictionary'],
        'markers': {int(k): (float(v[0]), float(v[1])) for k, v in ac['markers'].items()},
        'size': float(ac.get('marker_size_m', 0.15)),
        'yaw_deg': {int(k): float(v) for k, v in (ac.get('yaw_deg') or {}).items()},
        'arena': (float(arena['width_m']), float(arena['height_m'])) if arena else None,
    }


def arena_report(layout, tol_m=0.03):
    xs = [p[0] for p in layout['markers'].values()]
    ys = [p[1] for p in layout['markers'].values()]
    w = max(xs) - min(xs) + layout['size']
    h = max(ys) - min(ys) + layout['size']
    lines = [(False, f"marker centres {max(xs) - min(xs):.3f} x {max(ys) - min(ys):.3f} m apart + marker "
                     f"{layout['size'] * 100:.0f} cm -> arena {w:.3f} x {h:.3f} m ({w / FT:.2f} x {h / FT:.2f} ft)")]
    if layout['arena']:
        nw, nh = layout['arena']
        dw, dh = w - nw, h - nh
        bad = max(abs(dw), abs(dh)) > tol_m
        lines.append((bad, f'nominal arena {nw:.3f} x {nh:.3f} m ({nw / FT:.1f} x {nh / FT:.1f} ft): '
                           f'difference {dw * 100:+.1f} x {dh * 100:+.1f} cm'
                           + (' -> check the marker centre positions in arena_pnp_markers.yaml' if bad else '')))
    return lines
