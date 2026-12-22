#!/usr/bin/env python3
"""Read-only Hybrid/IGO route audit. No ROS node, replay publisher or device I/O."""
import argparse
import gzip
import hashlib
import json
from pathlib import Path

import numpy as np
import rosbag

from extract import yaw


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('recording', type=Path)
    ap.add_argument('output', type=Path)
    args = ap.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    (args.output / 'global_grids').mkdir(exist_ok=True)
    prefix = '/move_base/CoverageGlobalPlanner/'
    cost = '/move_base/global_costmap/costmap'
    topics = [prefix + 'ordinary_plan', prefix + 'ordinary_status', cost,
              cost + '_updates', '/move_base/goal', '/tf', '/tf_static',
              '/cmd_vel', '/cmd_vel_navigation', '/cmd_vel_safe',
              '/m2_driver/wheel_angle', '/odom', '/m2_driver/chassis_info']
    grid = None
    info = None
    routes, events, transforms = [], [], {}
    previous = None
    translation = np.zeros(101, dtype=np.uint8)
    translation[1:99] = np.rint(1 + (np.arange(1, 99) - 1) * 251 / 97).astype(np.uint8)
    translation[99:] = [253, 254]
    for filename in sorted(args.recording.glob('*.bag')):
        with rosbag.Bag(str(filename)) as bag:
            for topic, m, t in bag.read_messages(topics=topics):
                ts = t.to_sec()
                if topic == cost:
                    grid = np.asarray(m.data, dtype=np.int16).reshape(m.info.height, m.info.width).copy()
                    info = dict(width=m.info.width, height=m.info.height,
                                resolution=m.info.resolution, origin_x=m.info.origin.position.x,
                                origin_y=m.info.origin.position.y, stamp=m.header.stamp.to_sec())
                elif topic == cost + '_updates' and grid is not None:
                    grid[m.y:m.y + m.height, m.x:m.x + m.width] = np.asarray(m.data).reshape(m.height, m.width)
                elif topic in ('/tf', '/tf_static'):
                    for x in m.transforms:
                        p, q = x.transform.translation, x.transform.rotation
                        transforms[x.child_frame_id] = [x.header.frame_id, x.header.stamp.to_sec(),
                                                       p.x, p.y, p.z, q.x, q.y, q.z, q.w]
                elif topic == prefix + 'ordinary_plan':
                    path = [[p.pose.position.x, p.pose.position.y, yaw(p.pose.orientation)] for p in m.poses]
                    digest = hashlib.sha256(np.asarray(path, dtype=np.float64).tobytes()).hexdigest()
                    row = dict(time=ts, path=path, hash=digest, changed=digest != previous,
                               seq=m.poses[0].header.seq if m.poses else None,
                               tf=dict(transforms))
                    if grid is not None:
                        raw = np.where(grid < 0, 255, translation[np.clip(grid, 0, 100)]).astype(np.uint8)
                        file = hashlib.sha256(raw.tobytes()).hexdigest() + '.npy'
                        dest = args.output / 'global_grids' / file
                        if not dest.exists():
                            np.save(dest, raw)
                        row['grid'] = dict(info, file='global_grids/' + file)
                    routes.append(row)
                    previous = digest
                elif topic == prefix + 'ordinary_status':
                    if routes:
                        routes[-1]['status'] = json.loads(m.data)
                elif topic == '/move_base/goal':
                    p = m.goal.target_pose
                    events.append([ts, 'goal', m.goal_id.id, p.pose.position.x,
                                   p.pose.position.y, yaw(p.pose.orientation)])
                elif topic.startswith('/cmd_vel'):
                    events.append([ts, topic, m.linear.x, m.angular.z])
                elif topic == '/odom':
                    events.append([ts, topic, m.twist.twist.linear.x, m.twist.twist.angular.z])
                elif topic.endswith('wheel_angle'):
                    events.append([ts, topic, m.data])
                elif topic.endswith('chassis_info'):
                    events.append([ts, topic, str(m)])
        print(filename.name, len(routes), flush=True)
    for name, data in [('routes', routes), ('events', events)]:
        with gzip.open(args.output / (name + '.json.gz'), 'wt') as f:
            json.dump(data, f)
    print('complete', len(routes), len(events), flush=True)


if __name__ == '__main__':
    main()
