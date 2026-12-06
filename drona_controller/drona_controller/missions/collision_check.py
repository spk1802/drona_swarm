import numpy as np

VERTICAL_AXIS = {'camera': 0, 'arena': 2}


def split_distance(p_i, p_j, vertical_axis):
    d = np.asarray(p_i, dtype=float) - np.asarray(p_j, dtype=float)
    dz = abs(d[vertical_axis])
    d[vertical_axis] = 0.0
    return float(np.linalg.norm(d)), float(dz)


def pair_gaps(positions, vertical_axis=2):
    names = sorted(n for n, p in positions.items() if p is not None)
    return {(a, b): split_distance(positions[a], positions[b], vertical_axis)
            for k, a in enumerate(names) for b in names[k + 1:]}


def find_collisions(positions, r_xy=0.15, dz=0.10, vertical_axis=2):
    return [(a, b, h, v) for (a, b), (h, v) in pair_gaps(positions, vertical_axis).items()
            if h < r_xy and v < dz]


class ContactLog:

    def __init__(self, r_xy, dz):
        self.r_xy, self.dz = float(r_xy), float(dz)
        self.inside = set()
        self.count = {}
        self.closest = {}

    def update(self, gaps):
        new = []
        for pair, (h, v) in gaps.items():
            if v < self.dz and (pair not in self.closest or h < self.closest[pair][0]):
                self.closest[pair] = (h, v)
            hit = h < self.r_xy and v < self.dz
            if hit and pair not in self.inside:
                self.inside.add(pair)
                self.count[pair] = self.count.get(pair, 0) + 1
                new.append((pair, h, v))
            elif not hit:
                self.inside.discard(pair)
        return new
