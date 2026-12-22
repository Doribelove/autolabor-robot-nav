#!/usr/bin/env python3
"""Run the real IGO ROS plugin on J6M in a network-isolated simulated vehicle.

No sensor/serial device, production ROS master, map release, or current link is
changed. Requires the existing board ROS chroot and validate_igo.sh build.
"""
import json
import io
from pathlib import Path
import shutil
import subprocess
import tarfile
import time
import argparse

WS = Path(__file__).resolve().parents[1]
SSH = ['ssh', '-o', 'BatchMode=yes', '-o', 'ConnectTimeout=5', 'root@192.168.10.100']


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, default=WS/'validation/igo_20261107/j6m_ros')
    parser.add_argument('--board-root', choices=('/map/conbine_navigation', '/userdata/conbine_navigation'),
                        default='/map/conbine_navigation')
    parser.add_argument('--controller-frequency', type=float, default=10.)
    parser.add_argument('--planner-frequency', type=float, default=1.)
    parser.add_argument('--global-planner', choices=('navfn','hybrid_astar'), default='navfn')
    parser.add_argument('--response-plant', action='store_true',help='Use independent delayed bicycle and measured wheel-angle feedback')
    parser.add_argument('--replay-fixture',type=Path,help='Offline JSON map/start/goals for the isolated simulated vehicle')
    parser.add_argument('--high-speed-long-route', action='store_true',
                        help='Isolated ideal plant, 40 m window and production goal tolerances')
    args = parser.parse_args()
    stamp = time.strftime('%Y%m%d_%H%M%S')
    work = WS/'runtime/igo_board_test'/stamp
    payload = work/'payload'
    package = payload/'overlay/share/igo_local_planner'
    package.mkdir(parents=True)
    source = WS/'src/navigation_arena/igo_local_planner'
    for name in ('package.xml', 'igo_plugin.xml'):
        shutil.copy2(source/name, package/name)
    for name in ('config', 'test', 'scripts'):
        shutil.copytree(source/name, package/name, ignore=shutil.ignore_patterns('__pycache__'))
    if args.replay_fixture:
        fixture=json.loads(args.replay_fixture.read_text())
        if not fixture.get('goals') or not fixture.get('grid') or len(fixture.get('start',[]))!=6:
            raise ValueError('fixture requires grid, six-component start and goals')
        shutil.copy2(args.replay_fixture,payload/'replay_fixture.json')
    lib = payload/'overlay/lib'; lib.mkdir(parents=True)
    shutil.copy2(WS/'runtime/igo_devel/lib/libigo_local_planner.so', lib)
    shutil.copytree(WS/'runtime/igo_devel/lib/python3/dist-packages/igo_local_planner',
                    lib/'python3/dist-packages/igo_local_planner')
    if args.global_planner=='hybrid_astar':
        coverage=WS/'src/application/autolabor_coverage'
        target=payload/'overlay/share/autolabor_coverage';target.mkdir(parents=True)
        for name in ('package.xml','coverage_global_planner_plugin.xml'):
            shutil.copy2(coverage/name,target/name)
        shutil.copytree(coverage/'config',target/'config')
        for name in ('libcoverage_global_planner.so','libcoverage_hybrid_astar.so'):
            shutil.copy2(WS/'runtime/global_hybrid_devel/lib'/name,lib/name)
        shutil.copy2(WS/'runtime/global_hybrid_devel/lib/autolabor_coverage/ordinary_hybrid_benchmark',payload)
    shutil.copy2(WS/'runtime/igo_devel/lib/igo_local_planner/igo_scenarios', payload)
    for name in ('results', 'logs', 'ros-home'):
        (payload/name).mkdir()
    (payload/'hosts').write_text('127.0.0.1 localhost hobot\n')
    (payload/'inner.sh').write_text('''#!/bin/bash
set -eo pipefail
source /opt/ros/noetic/setup.bash
source /opt/autolabor/ros/install/setup.bash
nav=/opt/autolabor/dual_host/releases/20260914_095005/install
source "$nav/setup.bash"
export CMAKE_PREFIX_PATH="/tmp/overlay:$nav:/opt/autolabor/ros/install:/opt/ros/noetic"
export ROS_PACKAGE_PATH="/tmp/overlay/share:$nav/share:/opt/autolabor/ros/install/share:/opt/ros/noetic/share"
export PYTHONPATH="/tmp/overlay/lib/python3/dist-packages:$nav/lib/python3/dist-packages:/opt/autolabor/ros/install/lib/python3/dist-packages:/opt/ros/noetic/lib/python3/dist-packages:/usr/lib/python3/dist-packages"
export LD_LIBRARY_PATH="/tmp/overlay/lib:$nav/lib:/opt/autolabor/ros/install/lib:/opt/ros/noetic/lib:/usr/local/lib"
python3 -c 'import ctypes;ctypes.CDLL("/tmp/overlay/lib/libigo_local_planner.so");from igo_local_planner.cfg import IGOConfig;print("IGO board ABI/config: OK")'
/tmp/igo_scenarios /tmp/results > /tmp/results/core_scenarios.jsonl
exec roslaunch -p 11524 /tmp/overlay/share/igo_local_planner/test/simulation.launch output:=/tmp/results
''')
    launch_args=' controller_frequency:='+str(float(args.controller_frequency))+' global_planner:='+args.global_planner
    launch_args+=' planner_frequency:='+str(float(args.planner_frequency))
    if args.response_plant:launch_args+=' response_plant:=true'
    if args.replay_fixture:launch_args+=' replay_fixture:=/tmp/replay_fixture.json response_plant:=true'
    if args.high_speed_long_route:
        launch_args+=' local_window:=40.0 xy_tolerance:=0.5 yaw_tolerance:=0.3 long_route:=true'
    inner=payload/'inner.sh'
    inner.write_text(inner.read_text().replace('output:=/tmp/results\n','output:=/tmp/results'+launch_args+'\n'))
    (payload/'namespace.sh').write_text('''#!/bin/bash
set -euo pipefail
run_dir="$1"
[[ "$run_dir" == /map/conbine_navigation/igo-sim-* || "$run_dir" == /userdata/conbine_navigation/igo-sim-* ]] || exit 2
base=/map/autolabor_runtime/rootfs
navigation=/map/robot_j6m_navigation_20260907/rootfs/opt/autolabor/dual_host
mount --make-rprivate /
ip link set lo up
mount --bind "$base" "$base"
mount -o remount,bind,ro "$base"
mount --bind "$run_dir" "$base/tmp"
mount --bind "$navigation" "$base/opt/autolabor/dual_host"
mount -o remount,bind,ro "$base/opt/autolabor/dual_host"
mount -t tmpfs -o size=16m,mode=755 tmpfs "$base/dev"
for spec in 'null 1 3' 'zero 1 5' 'random 1 8' 'urandom 1 9'; do
  read -r device major minor <<<"$spec"
  mknod -m 666 "$base/dev/$device" c "$major" "$minor"
done
mkdir -m 1777 "$base/dev/shm"
mount -t proc proc "$base/proc"
mount --bind "$run_dir/hosts" "$base/etc/hosts"
exec chroot "$base" /usr/bin/env -i PATH=/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin \\
  LANG=C.UTF-8 PYTHONDONTWRITEBYTECODE=1 ROS_HOME=/tmp/ros-home ROS_LOG_DIR=/tmp/logs \\
  ROS_MASTER_URI=http://127.0.0.1:11524 ROS_IP=127.0.0.1 IGO_ISOLATED_SIMULATION=1 \\
  /bin/bash /tmp/inner.sh
''')
    archive = work/'payload.tar.gz'
    with tarfile.open(archive, 'w:gz') as tar:
        for item in payload.iterdir():
            tar.add(item, arcname=item.name)
    remote = args.board_root+'/igo-sim-'+stamp
    subprocess.run(SSH+['mkdir', '-p', remote], check=True)
    with archive.open('rb') as stream:
        subprocess.run(SSH+['tar', '-xzf', '-', '-C', remote], stdin=stream, check=True)
    report = args.output.resolve()
    report.mkdir(parents=True, exist_ok=True)
    (report/'deployment.json').write_text(json.dumps({'remote': remote, 'isolated_network': True,
                                                     'hardware_motion': False}, indent=2)+'\n')
    with (report/'run.log').open('w') as log:
        completed = subprocess.run(SSH+['unshare', '--mount', '--net', '--pid', '--fork',
                                       '--kill-child=SIGTERM', 'bash', remote+'/namespace.sh', remote],
                                   stdout=log, stderr=subprocess.STDOUT, timeout=240)
    archive_result = subprocess.run(SSH+['tar', '-czf', '-', '-C', remote+'/results', '.'],
                                    check=True, capture_output=True).stdout
    with tarfile.open(fileobj=io.BytesIO(archive_result), mode='r:gz') as tar:
        for item in tar.getmembers():
            if item.name.startswith('/') or '..' in Path(item.name).parts or item.issym() or item.islnk():
                raise RuntimeError('Unexpected test artifact')
        tar.extractall(report)
    result = json.loads((report/'ros_simulation.json').read_text())
    expected=4 if args.global_planner=='hybrid_astar' and args.high_speed_long_route else 3
    if args.replay_fixture:expected=len(fixture['goals'])
    if result['errors'] or len(result['results']) != expected:
        raise RuntimeError(result['errors'])
    print(json.dumps({'board': remote, 'results': result['results'],
                      'roslaunch_exit': completed.returncode}, indent=2))


if __name__ == '__main__':
    main()
