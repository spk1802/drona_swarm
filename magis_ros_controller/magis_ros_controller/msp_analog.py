import math

NAN = float('nan')
FIELDS = ('vbat_v', 'current_a', 'mah_drawn', 'mah_remain', 'soc_pct', 'warn')


def _u16(p, i):
    return p[i] | (p[i + 1] << 8)


def parse_analog(payload):
    p = bytes(payload)
    if len(p) >= 10:
        return {'vbat_v': _u16(p, 0) / 1000.0, 'current_a': _u16(p, 2) / 1000.0,
                'mah_drawn': float(_u16(p, 4)), 'mah_remain': float(_u16(p, 6)),
                'soc_pct': float(p[8]), 'warn': float(p[9])}
    if len(p) == 7:
        return {'vbat_v': p[0] / 10.0, 'current_a': _u16(p, 5) / 100.0,
                'mah_drawn': NAN, 'mah_remain': float(_u16(p, 1)), 'soc_pct': NAN, 'warn': NAN}
    return None


def as_list(values):
    if values is None:
        return [NAN] * len(FIELDS)
    return [float(values[k]) for k in FIELDS]


def is_valid(values):
    return values is not None and not math.isnan(values['vbat_v']) and 2.5 <= values['vbat_v'] <= 4.6
