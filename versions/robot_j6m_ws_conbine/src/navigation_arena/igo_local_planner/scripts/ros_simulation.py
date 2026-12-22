#!/usr/bin/env python3
"""Closed-loop ROS integration experiment; run only via the isolated test runner."""
import json
import math
import os
from pathlib import Path
import threading
import time
import actionlib
import dynamic_reconfigure.client
import rospy
import tf2_ros
from geometry_msgs.msg import TransformStamped, Twist
from move_base_msgs.msg import MoveBaseAction, MoveBaseGoal
from nav_msgs.msg import Odometry, OccupancyGrid, Path as RosPath
from std_msgs.msg import String, Float64


def main():
    assert os.environ.get('IGO_ISOLATED_SIMULATION') == '1'
    assert '127.0.0.1' in os.environ['ROS_MASTER_URI']
    rospy.init_node('igo_simulated_vehicle')
    output = Path(rospy.get_param('~output'))
    output.mkdir(parents=True, exist_ok=True)
    pose = [0., 0., 0.]
    command = [0., 0.]
    trace = []
    diagnostics = []
    command_events = []
    benchmark_start = time.monotonic()
    long_route = rospy.get_param('~long_route', False)
    hybrid_global = rospy.get_param('~global_planner','navfn') == 'hybrid_astar'
    response_plant = rospy.get_param('~response_plant',False)
    fixture_file=rospy.get_param('~replay_fixture','')
    fixture=json.loads(Path(fixture_file).read_text()) if fixture_file else None
    plant=None
    if response_plant:
        from delayed_vehicle import DelayedBicyclePlant,PlantParams,VehicleState
        if fixture:
            state=fixture['start'];pose[:]=state[:3]
            plant=DelayedBicyclePlant(VehicleState(*state[:4],state[5]),PlantParams(**fixture.get('plant',{})))
        else:
            plant=DelayedBicyclePlant()
    global_diagnostics = []
    global_routes = []
    errors = []
    lock = threading.RLock()
    gear = [0]
    limits = {'max_vel_x': .8, 'max_vel_x_backwards': .3,
              'max_vel_theta': .6, 'min_turning_radius': 1.35}
    def on_command(msg):
        with lock:
            v, w = msg.linear.x, msg.angular.z
            if not (math.isfinite(v) and math.isfinite(w)):
                errors.append('nonfinite command')
            if (v > limits['max_vel_x']+1e-6 or v < -limits['max_vel_x_backwards']-1e-6
                    or abs(w) > limits['max_vel_theta']+1e-5
                    or abs(w) > abs(v)/limits['min_turning_radius']+1e-5):
                errors.append('speed or turning radius constraint')
            if gear[0] and v*gear[0] < -1e-5:
                errors.append('fixed gear constraint')
            command[:] = [v, w]
            command_events.append([time.monotonic()-benchmark_start,v,w])
    def on_status(msg):
        with lock:
            row=json.loads(msg.data);row['received_at_s']=time.monotonic()-benchmark_start
            diagnostics.append(row)
    rospy.Subscriber('/cmd_vel', Twist, on_command, queue_size=1)
    rospy.Subscriber('/move_base/IGOLocalPlannerROS/status', String, on_status, queue_size=100)
    def on_global_status(msg):
        with lock:
            row=json.loads(msg.data);row['received_at_s']=time.monotonic()-benchmark_start
            global_diagnostics.append(row)
    if hybrid_global:
        rospy.Subscriber('/move_base/CoverageGlobalPlanner/ordinary_status',String,on_global_status,queue_size=100)
        def on_route(msg):
            with lock:
                points=[[p.pose.position.x,p.pose.position.y,
                         2*math.atan2(p.pose.orientation.z,p.pose.orientation.w)] for p in msg.poses]
                if not global_routes or points!=global_routes[-1]['poses']:
                    global_routes.append({'received_at_s':time.monotonic()-benchmark_start,'poses':points})
        rospy.Subscriber('/move_base/CoverageGlobalPlanner/ordinary_plan',RosPath,on_route,queue_size=10)
    odom_pub = rospy.Publisher('/odom', Odometry, queue_size=1)
    wheel_pub = rospy.Publisher('/m2_driver/wheel_angle',Float64,queue_size=1) if plant else None
    map_pub = rospy.Publisher('/map', OccupancyGrid, queue_size=1, latch=True)
    broadcaster = tf2_ros.TransformBroadcaster()
    grid = OccupancyGrid()
    grid.header.frame_id = 'map'
    grid.info.resolution = .1
    side = 600 if long_route else 240
    grid.info.width = grid.info.height = side
    grid.info.origin.position.x = grid.info.origin.position.y = -side*.1/2
    grid.info.origin.orientation.w = 1.
    grid.data = [0]*(side*side)
    if fixture:
        data=fixture['grid'];grid.info.resolution=data['resolution']
        grid.info.width=data['width'];grid.info.height=data['height']
        grid.info.origin.position.x=data['origin_x'];grid.info.origin.position.y=data['origin_y']
        grid.data=data['cells']
        assert len(grid.data)==grid.info.width*grid.info.height
    map_pub.publish(grid)
    start = time.monotonic()
    last = [start]
    def integrate(_event):
        with lock:
            now = time.monotonic()
            dt = min(.1, now-last[0]); last[0] = now
            v, w = command
            if plant:
                physical=plant.step(v,w,dt)
                pose[:]=[physical.x,physical.y,physical.yaw]
                measured_v,measured_w=physical.speed,plant.wheel_odom_omega
                wheel_pub.publish(Float64(data=physical.steering))
            else:
                # Legacy ideal plant remains available as a separate stress test.
                pose[0] += v*math.cos(pose[2]+.5*w*dt)*dt
                pose[1] += v*math.sin(pose[2]+.5*w*dt)*dt
                pose[2] += w*dt
                measured_v,measured_w=command
            stamp = rospy.Time.now()
            tf = TransformStamped(); tf.header.stamp = stamp
            tf.header.frame_id = 'map'; tf.child_frame_id = 'base_link'
            tf.transform.translation.x, tf.transform.translation.y = pose[:2]
            tf.transform.rotation.z = math.sin(pose[2]/2)
            tf.transform.rotation.w = math.cos(pose[2]/2)
            broadcaster.sendTransform(tf)
            odom = Odometry(); odom.header = tf.header; odom.child_frame_id = 'base_link'
            odom.pose.pose.position.x, odom.pose.pose.position.y = pose[:2]
            odom.pose.pose.orientation = tf.transform.rotation
            odom.twist.twist.linear.x, odom.twist.twist.angular.z = measured_v,measured_w
            odom_pub.publish(odom)
            trace.append([now-start]+list(pose)+list(command))
    timer = rospy.Timer(rospy.Duration(.02), integrate)
    results = []
    try:
        client = actionlib.SimpleActionClient('/move_base', MoveBaseAction)
        if not client.wait_for_server(rospy.Duration(20)):
            raise RuntimeError('simulation move_base did not start')
        tuning = dynamic_reconfigure.client.Client('/move_base/IGOLocalPlannerROS', timeout=15)
        goals = [
                ('forward_goal', 3., 0., 0., 1),
                ('reverse_goal', 1., 0., 0., -1),
                ('automatic_gear', -1., 0., 0., 0)]
        if long_route:
            goals=[('forward_goal',12.,0.,0.,1),('reverse_goal',4.,0.,0.,-1),('automatic_gear',2.,0.,0.,0)]
            if hybrid_global:
                goals=goals[:2]+[('hybrid_turn90',9.,3.,math.pi/2,0),('hybrid_reorient',7.,3.,-math.pi/2,0)]
        if fixture:goals=fixture['goals']
        for name, x, y, yaw, direction in goals:
            actual = tuning.update_configuration({'motion_direction_mode': direction,
                                                   'allow_init_with_backwards_motion': True})
            with lock:
                gear[0] = direction
                limits.update({key: actual[key] for key in limits})
            rospy.loginfo('SIMULATION direction requested=%s parameter=%s',direction,
                          rospy.get_param('/move_base/IGOLocalPlannerROS/motion_direction_mode'))
            goal = MoveBaseGoal(); goal.target_pose.header.frame_id = 'map'
            goal.target_pose.header.stamp = rospy.Time.now()
            goal.target_pose.pose.position.x = x; goal.target_pose.pose.position.y = y
            goal.target_pose.pose.orientation.z = math.sin(yaw/2)
            goal.target_pose.pose.orientation.w = math.cos(yaw/2)
            before = time.monotonic(); client.send_goal(goal)
            done = client.wait_for_result(rospy.Duration(fixture.get('timeout',90) if fixture else (90 if name=='hybrid_reorient' else 45)))
            if not done:
                client.cancel_goal()
            with lock:
                result = {'case': name, 'action_state': client.get_state(),
                          'elapsed_s': time.monotonic()-before, 'pose': list(pose), 'limits': dict(limits),
                          'start_s': before-benchmark_start, 'end_s': time.monotonic()-benchmark_start,
                          'position_error_m': math.hypot(pose[0]-x, pose[1]-y)}
                result['heading_error_rad']=abs(math.atan2(math.sin(pose[2]-yaw),math.cos(pose[2]-yaw)))
                results.append(result)
            rospy.loginfo('IGO SIMULATION: %s', json.dumps(result))
            if not done or client.get_state() != 3:
                raise RuntimeError('simulated goal did not succeed: '+name)
        if errors:
            raise RuntimeError('; '.join(set(errors)))
    except Exception as error:
        errors.append(str(error))
    finally:
        timer.shutdown()
        with lock:
            report = {'hardware_motion': False, 'results': results,
                      'errors': errors, 'diagnostics': diagnostics, 'trace': trace,
                      'command_events': command_events}
            report['global_diagnostics']=global_diagnostics
            report['global_routes']=global_routes
            report['plant']='independent_delayed_bicycle' if plant else 'ideal_twist'
            if fixture:report['fixture']=fixture_file
        (output/'ros_simulation.json').write_text(json.dumps(report, indent=2)+'\n')
    if errors:
        raise RuntimeError(errors)


if __name__ == '__main__':
    main()
