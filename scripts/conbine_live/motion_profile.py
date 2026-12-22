"""IGO motion settings shared by navigation, gateway and saved Qt task defaults."""
from pathlib import Path
import configparser

import yaml


def read_igo_motion(package):
    values = yaml.safe_load((Path(package) / 'config/igo.yaml').read_text())['IGOLocalPlannerROS']
    keys = ('max_vel_x', 'max_vel_x_backwards', 'max_vel_theta',
            'acc_lim_x', 'acc_lim_theta', 'max_global_plan_lookahead_dist')
    return {key: float(values[key]) for key in keys}


def coverage_filename(igo_motion):
    return 'coverage_igo.yaml' if igo_motion else 'coverage.yaml'


def prepare_qt_config(original, destination, igo_motion):
    """Keep Qt's startup parameter transaction consistent with the IGO profile."""
    original, destination = Path(original), Path(destination)
    relative = Path('Autolabor/Autolabor Operator Console.conf')
    target = destination / relative
    if target.exists():
        return destination
    settings = configparser.RawConfigParser()
    settings.optionxform = str
    if (original / relative).exists():
        settings.read(str(original / relative), encoding='utf-8')
    if not settings.has_section('coverage'):
        settings.add_section('coverage')
    for key, value in {
        'max_forward_speed_mps': igo_motion['max_vel_x'],
        'max_reverse_speed_mps': igo_motion['max_vel_x_backwards'],
        'max_angular_speed_rps': igo_motion['max_vel_theta'],
        'linear_accel_mps2': igo_motion['acc_lim_x'],
        'angular_accel_rps2': igo_motion['acc_lim_theta'],
    }.items():
        settings.set('coverage', 'planning_parameters\\' + key, str(value))
    target.parent.mkdir(parents=True, exist_ok=True)
    with target.open('w') as stream:
        settings.write(stream)
    return destination


def prepare_coverage_config(directory, igo_motion):
    """Seed IGO once from existing geometry/tasks; preserve later operator edits."""
    directory = Path(directory)
    target = directory / coverage_filename(igo_motion)
    if not igo_motion or target.exists():
        return target
    values = yaml.safe_load((directory / 'coverage.yaml').read_text())
    values.update({
        'default_max_speed_mps': igo_motion['max_vel_x'],
        'max_speed_limit_mps': max(values.get('max_speed_limit_mps', 0), igo_motion['max_vel_x']),
        'reverse_transit_speed_mps': igo_motion['max_vel_x_backwards'],
        'max_reverse_speed_limit_mps': max(values.get('max_reverse_speed_limit_mps', 0), igo_motion['max_vel_x_backwards']),
        'default_max_angular_speed_rps': igo_motion['max_vel_theta'],
        'max_angular_speed_limit_rps': max(values.get('max_angular_speed_limit_rps', 0), igo_motion['max_vel_theta']),
        'default_linear_accel_mps2': igo_motion['acc_lim_x'],
        'linear_accel_limit_mps2': max(values.get('linear_accel_limit_mps2', 0), igo_motion['acc_lim_x']),
        'default_angular_accel_rps2': igo_motion['acc_lim_theta'],
        'angular_accel_limit_rps2': max(values.get('angular_accel_limit_rps2', 0), igo_motion['acc_lim_theta']),
    })
    temporary = target.with_suffix('.tmp')
    temporary.write_text(yaml.safe_dump(values, sort_keys=False, allow_unicode=True))
    temporary.replace(target)
    return target
