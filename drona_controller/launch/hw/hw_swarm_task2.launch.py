import importlib.util
import math
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction

_spec = importlib.util.spec_from_file_location(
    'hw_swarm_task1', os.path.join(os.path.dirname(os.path.realpath(__file__)), 'hw_swarm_task1.launch.py'))
task1 = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(task1)

NAME = 'hw_swarm_task2'


def ring_slots(n, cx, cy, r):
    return [(cx + r * math.cos(2 * math.pi * k / n), cy + r * math.sin(2 * math.pi * k / n)) for k in range(n)]


def check_ring(n, cx, cy, r, period, d_s, box, max_ring_speed):
    if r <= 0.0:
        raise RuntimeError('circle_radius:= must be > 0 m')
    gap = 2.0 * r * math.sin(math.pi / n) if n > 1 else math.inf
    if gap < d_s:
        raise RuntimeError(f'neighbours on the ring are {gap:.3f} m apart (2 r sin(pi / {n})), below the collision '
                           f'distance d_s {d_s:.3f} m: raise circle_radius')
    fit = min(box[0] - abs(cx), box[1] - abs(cy))
    if r > fit:
        raise RuntimeError(f'ring r {r:.2f} m about ({cx:+.2f}, {cy:+.2f}) leaves the arena box +-{box[0]:.2f} x '
                           f'+-{box[1]:.2f} m (arena size / 2 - arena_margin): max circle_radius {fit:.2f} m')
    speed = r * 2.0 * math.pi / period if period > 0 else 0.0
    if speed > max_ring_speed:
        raise RuntimeError(f'ring speed {speed:.2f} m/s (circle_radius {r} m, circle_period {period:g} s) is over '
                           f'max_ring_speed {max_ring_speed} m/s: raise circle_period')
    return gap, speed


def circle_shape(arg, drones, safe, box):
    n = len(drones)
    cx, cy = float(arg('line_x')), float(arg('line_y'))
    r, period = float(arg('circle_radius')), float(arg('circle_period'))
    ccw, k_wave = arg('ccw').lower() == 'true', int(float(arg('k_wave')))
    gap, speed = check_ring(n, cx, cy, r, period, safe['d_s'], box, float(arg('max_ring_speed')))
    slots = ring_slots(n, cx, cy, r)
    turn = (f'turning {period:g} s per lap {"CCW" if ccw else "CW"} ({speed:.2f} m/s)' if period > 0
            else 'static ring (wave only)')
    desc = (f'ring r {r:g} m about ({cx:+.2f}, {cy:+.2f}), {n} slots '
            + (f'{gap:.2f} m apart ' if n > 1 else '') + ', '.join(f'({x:+.2f}, {y:+.2f})' for x, y in slots)
            + f', {turn}, {k_wave} wave crest(s); slots by shortest total distance from the drones at lift')
    circle = {'formation': 'circle', 'circle_radius': r}
    return {'slots': slots, 'desc': desc, 'delta': gap if n > 1 else 0.6,
            'meta': f'circle_radius={r} circle_period={period:g} ccw={ccw} k_wave={k_wave}',
            'formation': circle,
            'wave_exe': 'task2_wave_node', 'wave_name': 'task2_wave',
            'wave': {**circle, 'circle_period': period, 'k_wave': k_wave, 'ccw': ccw,
                     'k_sigma': float(arg('k_sigma'))},
            'viz': {**circle, 'delta': gap if n > 1 else 0.6, 'wave_k': float(k_wave * (1 if ccw else -1))},
            'label': 'TASK2'}


def _setup(context):
    return task1.build(context, NAME, circle_shape, ARGS)


ARGS = {}
for _k, _v in task1.ARGS.items():
    if _k in ('delta', 'slot_order', 'line_dir'):
        continue
    if _k == 'line_x':
        _v = ('0.0', 'ring centre (m, arena centre = 0)')
    elif _k == 'line_y':
        _v = ('0.0', 'ring centre (m)')
    elif _k == 'line_z':
        _v = ('0.9', 'ring height (m)')
    ARGS[_k] = _v
    if _k == 'line_z':
        ARGS.update({
            'circle_radius': ('0.50', 'ring radius (m): 2 drones 1.00 m apart, 3 drones 0.87 m, 4 drones 0.71 m; the launch refuses a ring outside the arena box '
                              '(arena_size / 2 - arena_margin) or the camera view; config/swarm.yaml mission.task2 sets it'),
            'circle_period': ('26.2', 's per lap of the ring (at full leader speed): 26.2 = 2 laps during 5 wave cycles; '
                              '0 = static ring (wave only)'),
            'ccw': ('true', 'ring turns counter-clockwise seen from above (the camera image)'),
            'k_wave': ('1', 'wave crests round the ring'),
            'k_sigma': ('2.0', 'leader clock slow-down per m of tracking error'),
            'max_ring_speed': ('0.25', 'refuse rings faster than this (m/s): motion blur lost WhyCode at 0.5 m/s'),
        })


def generate_launch_description():
    args = task1.apply_config(ARGS, 'task2')
    return LaunchDescription([DeclareLaunchArgument(k, default_value=v, description=d) for k, (v, d) in args.items()]
                             + [OpaqueFunction(function=_setup)])
