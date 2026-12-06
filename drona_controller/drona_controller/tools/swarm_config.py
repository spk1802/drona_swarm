import os
import sys

import yaml

NODE_SECTIONS = ('stabilizer', 'vf_cbf_formation', 'wave', 'swarm_guard', 'estimator', 'bridge')
PER_DRONE_SECTIONS = ('stabilizer', 'estimator', 'bridge')


def _default():
    src = os.path.normpath(os.path.join(os.path.dirname(os.path.realpath(__file__)), '..', '..', 'config',
                                        'swarm.yaml'))
    if os.path.isfile(src):
        return src
    if os.path.isfile('/ws/src/drona_swarm/drona_controller/config/swarm.yaml'):
        return '/ws/src/drona_swarm/drona_controller/config/swarm.yaml'
    from ament_index_python.packages import get_package_share_directory
    return os.path.join(get_package_share_directory('drona_controller'), 'config', 'swarm.yaml')


CONFIG = _default()


def config_path(argv=None):
    for a in (sys.argv if argv is None else argv):
        if a.startswith('config:='):
            return os.path.expanduser(a.split(':=', 1)[1].strip().strip('"\''))
    return CONFIG


def load_config(path):
    if not os.path.isfile(path):
        raise RuntimeError(f'No config file {path}')
    data = yaml.safe_load(open(path)) or {}
    unknown = sorted(set(data) - {'mission', 'per_drone', *NODE_SECTIONS})
    if unknown:
        raise RuntimeError(f'{path}: unknown section(s) {", ".join(unknown)}; '
                           f'known: mission, {", ".join(NODE_SECTIONS)}, per_drone')
    for name, sec in (data.get('per_drone') or {}).items():
        bad = sorted(set(sec or {}) - set(PER_DRONE_SECTIONS))
        if bad:
            raise RuntimeError(f'{path}: per_drone.{name}: {", ".join(bad)}; known: {", ".join(PER_DRONE_SECTIONS)}')
    return data


def node_sections(path):
    data = load_config(path)
    secs = {k: dict(data.get(k) or {}) for k in NODE_SECTIONS}
    per = {name: {k: dict((sec or {}).get(k) or {}) for k in PER_DRONE_SECTIONS}
           for name, sec in (data.get('per_drone') or {}).items()}
    return secs, per


def for_drone(secs, per, ns, section):
    return {**secs[section], **per.get(ns, {}).get(section, {})}


def layer(path, where, fixed, section, launch):
    clash = sorted(set(section) & set(launch))
    if clash:
        raise RuntimeError(f'{path}: {where}: {", ".join(clash)} set by the launch (from mission: or drones.yaml); '
                           'set them there')
    return {**fixed, **section, **launch}


def _yaml_str(v):
    if isinstance(v, bool):
        return 'true' if v else 'false'
    return '' if v is None else str(v)


def apply_config(args, parts, path=None):
    path = path or config_path()
    mission = load_config(path).get('mission') or {}
    out = dict(args)
    out['config'] = (path, 'the settings file: launch defaults (mission:) and node parameters (config/swarm.yaml)')
    for part in parts:
        for k, v in (mission.get(part) or {}).items():
            if k not in args:
                raise RuntimeError(f'{path}: mission.{part}.{k} is not an argument of this launch file '
                                   f'(ros2 launch ... --show-args)')
            out[k] = (_yaml_str(v), out[k][1])
    return out
