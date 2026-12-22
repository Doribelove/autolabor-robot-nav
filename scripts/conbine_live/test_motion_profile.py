"""Offline settings tests; no ROS master, SSH or device access."""
import importlib.util
import json
from pathlib import Path
import shutil
import sys
import tempfile
import unittest
from unittest.mock import patch
from types import SimpleNamespace
import xml.etree.ElementTree as ET

import yaml

WS = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(WS / 'scripts'))
from conbine_live.motion_profile import read_igo_motion, prepare_coverage_config, prepare_qt_config


class MotionProfileTest(unittest.TestCase):
    def test_qt_initial_profile_matches_backend_and_preserves_operator_edits(self):
        profile = read_igo_motion(WS / 'src/navigation_arena/igo_local_planner')
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            old = root / 'original/Autolabor/Autolabor Operator Console.conf'
            old.parent.mkdir(parents=True)
            original = '[coverage]\nplanning_parameters\\max_forward_speed_mps=0.8\nplanning_parameters\\operation_width_m=0.77\n'
            old.write_text(original)
            dest = prepare_qt_config(root / 'original', root / 'igo', profile)
            text = (dest / 'Autolabor/Autolabor Operator Console.conf').read_text()
            self.assertIn('planning_parameters\\max_forward_speed_mps = 0.96', text)
            self.assertIn('planning_parameters\\operation_width_m = 0.77', text)
            self.assertEqual(old.read_text(), original)
            saved = dest / 'Autolabor/Autolabor Operator Console.conf'
            saved.write_text(text.replace('0.96', '0.72'))
            prepare_qt_config(root / 'original', root / 'igo', profile)
            self.assertEqual(saved.read_text(), text.replace('0.96', '0.72'))

    def test_seed_preserves_geometry_and_later_operator_edits(self):
        profile = read_igo_motion(WS / 'src/navigation_arena/igo_local_planner')
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            original = 'operation_width_m: 0.77\nminimum_turning_radius_m: 1.35\ndefault_max_speed_mps: 0.8\n'
            (root / 'coverage.yaml').write_text(original)
            target = prepare_coverage_config(root, profile)
            values = yaml.safe_load(target.read_text())
            self.assertEqual(values['operation_width_m'], .77)
            self.assertEqual(values['minimum_turning_radius_m'], 1.35)
            self.assertEqual(values['default_max_speed_mps'], profile['max_vel_x'])
            self.assertEqual(values['reverse_transit_speed_mps'], profile['max_vel_x_backwards'])
            self.assertEqual(values['default_max_angular_speed_rps'], profile['max_vel_theta'])
            self.assertEqual((root / 'coverage.yaml').read_text(), original)
            values['default_max_speed_mps'] = 1.2
            target.write_text(yaml.safe_dump(values))
            prepare_coverage_config(root, profile)
            self.assertEqual(yaml.safe_load(target.read_text())['default_max_speed_mps'], 1.2)
            self.assertEqual(prepare_coverage_config(root, {}), root / 'coverage.yaml')


def stage_offline(output, planner, global_planner='navfn'):
    """Exercise the actual payload builder with ALL remote calls replaced."""
    spec = importlib.util.spec_from_file_location('stage_live', WS / 'scripts/conbine_live_session.py')
    live = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(live)
    live.ROOT = output / planner
    profile = 'navigation_' + planner + ('_hybrid' if global_planner == 'hybrid_astar' else '') + '.json'
    config = json.loads((WS / 'config' / profile).read_text())
    config['local_planner'] = planner
    config['global_planner'] = global_planner
    config_path = output / (planner + '.json')
    config_path.write_text(json.dumps(config))
    calls = []

    def remote_command(args, *unused, **kwargs):
        # A mock preflight proves packaging only; it is NOT a board ABI check.
        clock_sync = ['bash', str(WS / 'scripts/sync_j6m_time.sh'),
                      '--host', 'root@192.168.10.100']
        assert args[0] == 'ssh' or args == clock_sync, args
        calls.append(args)
        return SimpleNamespace(returncode=0, stdout='MESSAGE_MD5_JSON={}\n', stderr='')

    def upload(args, *unused, **kwargs):
        assert args[0] == 'ssh' and 'tar' in args, args
        calls.append(args)
        return SimpleNamespace(returncode=0, stdout=b'', stderr=b'')

    with patch.dict('os.environ', {'CONBINE_LIVE_CONFIG': str(config_path)}), \
         patch.object(live, 'command', remote_command), \
         patch.object(live.subprocess, 'run', upload):
        session, _ = live.prepare(mapping=True)
    payload = session / 'payload'
    identity = json.loads((payload / 'session.json').read_text())
    args = {n.get('name'): n.get('value') for n in ET.parse(payload / 'navigation.launch').findall('include/arg')}
    expected = {'max_linear_speed': '0.96', 'max_linear_speed_backwards': '0.48', 'max_angular_speed': '0.84'} if planner == 'igo' else \
               {'max_linear_speed': '0.8', 'max_linear_speed_backwards': '0.3', 'max_angular_speed': '0.6'}
    assert all(args[k] == v for k, v in expected.items()), args
    assert bool(identity['igo_motion']) == (planner == 'igo')
    assert args['global_planner'] == identity['global_planner'] == global_planner
    assert float(args['planner_frequency']) == (4. if global_planner == 'hybrid_astar' else 1.)
    shutil.copy2(WS / 'src/application/autolabor_coverage/config/coverage.yaml', payload / 'persistent/coverage.yaml')
    target = prepare_coverage_config(payload / 'persistent', identity['igo_motion'])
    settings = yaml.safe_load(target.read_text())
    assert settings['default_max_angular_speed_rps'] == float(expected['max_angular_speed'])
    return dict(planner=planner, global_planner=global_planner, payload=str(payload), navigation_arguments=expected,
                persistent_settings=str(target), remote_calls_mocked=len(calls), remote_calls_executed=0)


if __name__ == '__main__':
    if len(sys.argv) == 3 and sys.argv[1] == '--stage':
        out = Path(sys.argv[2]).resolve(); out.mkdir(parents=True, exist_ok=True)
        rows = [stage_offline(out, p) for p in ('teb', 'igo')]
        (out / 'staging.json').write_text(json.dumps(rows, indent=2) + '\n')
        print(json.dumps(rows, indent=2))
    else:
        unittest.main()
