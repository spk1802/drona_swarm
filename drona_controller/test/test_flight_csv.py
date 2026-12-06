import csv

import numpy as np

from drona_controller.formation.flight_csv import header, write_flight_csv

NAMES = ['pluto_1', 'pluto_2']


def _xyz(rows):
    return np.arange(rows * len(NAMES) * 3, dtype=float).reshape(rows, len(NAMES), 3)


def test_formation_then_wave_is_one_file(tmp_path):
    path = str(tmp_path / 'run.csv')
    p = _xyz(3)
    write_flight_csv(path, NAMES, 'formation', [10.0, 10.5, 11.0], ['LIFT', 'ASSEMBLE', 'HOLD'], p, p, p)
    q = _xyz(2)
    out = write_flight_csv(path, NAMES, 'wave', [12.0, 12.5], ['TASK', 'POST'], q, q, q,
                           sigma=[0.5, 1.0], t_L=[0.0, 0.5], append=True)
    assert out == path
    with open(path) as fh:
        rows = list(csv.reader(fh))
    assert rows[0] == header(NAMES)
    assert len(rows) == 1 + 5
    assert [r[0] for r in rows[1:]] == ['0.000', '0.500', '1.000', '2.000', '2.500']
    assert [r[2] for r in rows[1:]] == ['formation'] * 3 + ['wave'] * 2
    assert rows[1][4] == '' and rows[4][4] == '0.5000'


def test_formation_overwrites_a_stale_file(tmp_path):
    path = str(tmp_path / 'run.csv')
    p = _xyz(2)
    write_flight_csv(path, NAMES, 'formation', [1.0, 2.0], ['LIFT', 'HOLD'], p, p, p)
    write_flight_csv(path, NAMES, 'formation', [5.0], ['LIFT'], p[:1], p[:1], p[:1])
    with open(path) as fh:
        assert len(fh.readlines()) == 2


def test_other_drones_do_not_mix(tmp_path):
    path = str(tmp_path / 'run.csv')
    p = _xyz(1)
    write_flight_csv(path, NAMES, 'formation', [1.0], ['LIFT'], p, p, p)
    one = p[:, :1]
    out = write_flight_csv(path, NAMES[:1], 'wave', [2.0], ['TASK'], one, one, one, sigma=[1.0], t_L=[0.0],
                           append=True)
    assert out.endswith('run_wave.csv')
