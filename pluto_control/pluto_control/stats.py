import math


def _regularized_gamma_p(a, x):
    if x <= 0.0:
        return 0.0
    log_scale = -x + a * math.log(x) - math.lgamma(a)

    if x < a + 1.0:
        term = total = 1.0 / a
        ap = a
        for _ in range(10000):
            ap += 1.0
            term *= x / ap
            total += term
            if abs(term) <= abs(total) * 1e-14:
                break
        return min(1.0, total * math.exp(log_scale))

    tiny = 1e-300
    b = x + 1.0 - a
    c = 1.0 / tiny
    d = 1.0 / b
    h = d
    for i in range(1, 10000):
        an = -i * (i - a)
        b += 2.0
        d = an * d + b
        if abs(d) < tiny:
            d = tiny
        c = b + an / c
        if abs(c) < tiny:
            c = tiny
        d = 1.0 / d
        delta = d * c
        h *= delta
        if abs(delta - 1.0) <= 1e-14:
            break
    q = math.exp(log_scale) * h
    return min(1.0, max(0.0, 1.0 - q))


def chi2_ppf(p, degrees_of_freedom):
    if degrees_of_freedom <= 0:
        raise ValueError('degrees_of_freedom must be positive')
    if p <= 0.0:
        return 0.0
    if p >= 1.0:
        return math.inf

    shape = 0.5 * float(degrees_of_freedom)
    low, high = 0.0, max(1.0, float(degrees_of_freedom))
    while _regularized_gamma_p(shape, high / 2.0) < p:
        high *= 2.0
    for _ in range(100):
        mid = 0.5 * (low + high)
        if _regularized_gamma_p(shape, mid / 2.0) < p:
            low = mid
        else:
            high = mid
    return 0.5 * (low + high)
