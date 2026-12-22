#!/usr/bin/env python3
"""Compare actual expanded production launches, not a duplicate parameter list."""
import json
import sys
from pathlib import Path
import yaml
import roslaunch

directory = Path(sys.argv[1]) if len(sys.argv)>1 else Path('validation/igo_20261107')
teb = yaml.safe_load((directory/'launch_teb.yaml').read_text())
igo = yaml.safe_load((directory/'launch_igo.yaml').read_text())
changed = {key for key in set(teb) | set(igo) if teb.get(key) != igo.get(key)}
allowed = {'/move_base/base_local_planner', '/move_base/local_planner_namespace'}
assert igo['/move_base/controller_frequency'] == 20.0
assert teb['/move_base/controller_frequency'] == 10.0
assert igo['/move_base/IGOLocalPlannerROS/worker_threads'] == 3
allowed.add('/move_base/controller_frequency')
# User-requested IGO high-speed stopping horizon; TEB keeps its original map.
high_speed = {
    '/move_base/local_costmap/width': 40.0,
    '/move_base/local_costmap/height': 40.0,
    '/move_base/local_costmap/obstacles_layer/scan/obstacle_range': 18.0,
    '/move_base/local_costmap/obstacles_layer/scan/raytrace_range': 20.0,
    '/livox_custom_to_pointcloud/max_range': 20.0,
    '/mid360_pointcloud_to_laserscan/range_max': 20.0,
}
for key, value in high_speed.items():
    if key in igo:
        assert igo[key] == value, (key, igo[key])
allowed.update(high_speed)
unexpected = sorted(key for key in changed if key not in allowed and not key.startswith('/move_base/IGOLocalPlannerROS/'))
assert not unexpected, unexpected
assert igo['/move_base/base_local_planner'] == 'igo_local_planner/IGOLocalPlannerROS'
assert igo['/move_base/base_global_planner'] == teb['/move_base/base_global_planner']
report = dict(global_planner=igo['/move_base/base_global_planner'],
              only_local_planner_and_requested_igo_horizon_changed=True, changed_parameters=sorted(changed),
              total_parameters=len(igo))
(directory/'launch_check.json').write_text(json.dumps(report, indent=2)+'\n')
print(json.dumps(report, indent=2))

# Parameters alone do not reveal ROS name remapping. In mapless mode the old
# TEB /Odometry remap used to override IGO's explicit /odom subscription.
velocity_sources = []
for planner in ('igo', 'teb'):
    for mapped in (False, True):
        config = roslaunch.config.ROSLaunchConfig()
        roslaunch.xmlloader.XmlLoader().load(
            'src/scripts/robot_bringup/launch/navigation_j6m.launch', config,
            argv=['local_planner:=' + planner,
                  'use_static_map:=' + str(mapped).lower(),
                  'localization_source:=fast_lio', 'map_file:=/tmp/check.yaml'],
            verbose=False)
        node = next(n for n in config.nodes if n.name == 'move_base')
        assert config.params['/move_base/controller_frequency'].value == (20.0 if planner == 'igo' else 10.0)
        if planner == 'igo':
            assert config.params['/move_base/IGOLocalPlannerROS/worker_threads'].value == 3
        env = dict(node.env_args)
        assert env.get('OMP_WAIT_POLICY') == ('PASSIVE' if planner == 'igo' else None)
        remaps = dict(node.remap_args)
        expected = '/odom' if planner == 'igo' or mapped else '/Odometry'
        assert remaps['odom'] == expected, (planner, mapped, remaps)
        velocity_sources.append(dict(planner=planner, mapped=mapped,
                                     resolved_odom=remaps['odom']))
(directory/'velocity_source_check.json').write_text(
    json.dumps(velocity_sources, indent=2) + '\n')
print(json.dumps(velocity_sources, indent=2))
