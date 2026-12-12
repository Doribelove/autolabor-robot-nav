#!/usr/bin/env python3
"""Isolated received groups -> button service -> GPS/verification -> heartbeat.

Uses the real inbox, GroupRunner, RosGroupBackend and reporter. Navigation and
camera results are simulated; no broker, drivers, real goal or cmd_vel topic.
"""
import json
import os
from pathlib import Path
import threading
import time
from types import SimpleNamespace as Obj

import test_fod_platform_ros_integration as harness


def run_test(root):
    import rospy
    from actionlib_msgs.msg import GoalStatusArray
    from sensor_msgs.msg import NavSatFix
    from std_msgs.msg import String
    from std_srvs.srv import Trigger,TriggerResponse,SetBool,SetBoolResponse
    from autolabor_gps_keepout.srv import KeepoutCommand,KeepoutCommandResponse
    from fod_platform_link import CloudPoseReporter
    rospy.init_node('group_acceptance')
    workspace=Path(__file__).resolve().parents[1]
    config=json.loads((workspace/'config/fod_platform_link.json').read_text())
    config.update(log_directory=str(root),inbox_state_file=str(root/'inbox.json'),
                  mission_state_file=str(root/'missions.json'),remote_control=True)
    sync_point = dict(name='测试同步导航点', latitude=30.00001, longitude=104.00004)
    config['group_sync_waypoint'] = sync_point
    (root/'config.json').write_text(json.dumps(config))
    rospy.set_param('~config',str(root/'config.json'))
    rospy.set_param('~listen_for_assignments',True)
    rospy.set_param('~group_state_file',str(root/'group.json'))
    rospy.set_param('~route_state_file',str(root/'route.json'))
    lock=threading.RLock()
    mode=dict(state='GPS_ACTIVE',recovery_armed=False,sweep_cleanup_pending=False,
              sweep_started_for_recovery=False,sweep_cleanup_confirmed=True,remote_paused=False)
    route=dict(state='IDLE',active=False,route_id='old')
    mp=rospy.Publisher('/fod_navigation_mode/status',String,queue_size=30,latch=True)
    rp=rospy.Publisher('/gps/long_range/status',String,queue_size=30,latch=True)
    action_status=rospy.Publisher('/move_base/status',GoalStatusArray,queue_size=1,latch=True)
    action_status.publish(GoalStatusArray())
    gp=rospy.Publisher('/gps/fix',NavSatFix,queue_size=1)
    map_pub=rospy.Publisher('/gps/keepout/state',String,queue_size=1,latch=True)
    map_pub.publish(String(data=json.dumps(dict(enabled=False,origin=[30.,104.,0.],revision=1))))
    goals,arms,profiles,packets,acks,stored=[],[],[],[],[],[]
    behavior={'recovery':False,'held':False,'run':0}
    release_sync = threading.Event()
    release_detector = threading.Event()
    def publish(_=None):
        with lock:
            mp.publish(String(data=json.dumps(mode)));rp.publish(String(data=json.dumps(route)))
        fix=NavSatFix();fix.header.stamp=rospy.Time.now();fix.status.status=0
        fix.latitude,fix.longitude=30.,104.;gp.publish(fix)
    timer=rospy.Timer(rospy.Duration(.04),publish)
    def clear(_):
        with lock:route.update(state='CANCELED',active=False)
        publish();return TriggerResponse(True,'cleared')
    def prepare(_):
        with lock:mode.update(state='GPS_ACTIVE',recovery_armed=False,verification={})
        publish();return TriggerResponse(True,'prepared')
    def pause(r):return SetBoolResponse(True,'existing GPS pause interface')
    def remote_pause(r):
        with lock:mode['remote_paused']=r.data
        publish();return SetBoolResponse(True,'remote pause updated')
    def arm(r):
        arms.append(r.data)
        with lock:
            mode.update(recovery_armed=r.data,group_profile=r.data,verification={})
            behavior['recovery']=r.data
        publish();return SetBoolResponse(True,'armed')
    def profile(r):profiles.append(r.data);return SetBoolResponse(True,'next arm profile')
    def save(r):
        if r.command=='targets_get':
            return KeepoutCommandResponse(True,'saved points',json.dumps(stored))
        assert r.command=='targets_merge'
        stored.extend(json.loads(r.payload));return KeepoutCommandResponse(True,'saved','{}')
    services=[rospy.Service('/gps/long_range/clear_route',Trigger,clear),
              rospy.Service('/fod_navigation_mode/prepare_gps_goal',Trigger,prepare),
              rospy.Service('/gps/long_range/set_paused',SetBool,pause),
              rospy.Service('/fod_navigation_mode/set_remote_paused',SetBool,remote_pause),
              rospy.Service('/fod_navigation_mode/set_fod_enabled',SetBool,arm),
              rospy.Service('/fod_navigation_mode/set_group_profile',SetBool,profile),
              rospy.Service('/gps/keepout/command',KeepoutCommand,save)]
    attempt_counts={}
    def goal(msg):
        with lock:
            point=round(msg.longitude,7)
            goals.append(point)
            route.update(route_id='r'+str(len(goals)),state='ACTIVE_FINAL',active=True,
                         final_latitude=msg.latitude,final_longitude=msg.longitude)
            recovering=behavior['recovery']
            if recovering:mode.update(state='FOD_ACTIVE',recovery_armed=True)
        publish()
        if point == sync_point['longitude']:
            release_sync.wait(5.)
        if point == 104.000101:
            release_detector.wait(8.)
        time.sleep(.15)
        with lock:
            if recovering:
                attempt_counts[point]=attempt_counts.get(point,0)+1
                # First point fails twice in run 1; every point passes in run 2.
                remains = (point == 104.00001 and behavior['run'] == 1) or point == 104.000102
                result = 'FOD_REMAINS' if remains else 'PASSED'
                mode.update(state='FOD_VERIFY',recovery_armed=False,verification={'result':None})
            route.update(state='COMPLETE',active=False)
        publish();time.sleep(.1)
        if recovering:
            with lock:mode.update(state='FOD_COMPLETE_STOP',verification={'result':result})
            publish()
    sub=rospy.Subscriber('/gps/goal_fix',NavSatFix,goal,queue_size=10)
    reporter=CloudPoseReporter() # Never connect/run the AMQP client.
    reporter.channel=Obj(basic_publish=lambda **kw:packets.append((time.monotonic(),json.loads(kw['body']))))
    reporter.connection=Obj(process_data_events=lambda:None)
    channel=Obj(basic_ack=lambda **kw:acks.append(kw))
    def wait(check,why,timeout=12):
        deadline=time.monotonic()+timeout
        while time.monotonic()<deadline:
            if check():return
            snapshot=reporter.state.snapshot()
            if snapshot:reporter.publish_once(snapshot)
            time.sleep(.04)
        raise AssertionError(why+': '+str(reporter.group_runner.snapshot()))
    try:
        wait(lambda:reporter.group_runner.backend.idle() and reporter.state.snapshot(),'initial state')
        service=rospy.ServiceProxy('/fod_platform/group_command',KeepoutCommand)
        assert reporter.detector_queue.snapshot()['listening'] and not reporter.detector_queue.snapshot()['enabled']
        assert not service('start_first','{"report_id":1}').success
        assert service('detector_off','{}').success
        body=json.dumps(dict(datatype='FOD_TARGETS',vehicleId='FOD-102',
                             data=[[dict(lat=30,lon=x) for x in (104.00001,104.00002,104.00003)],[]])).encode()
        reporter.receive(channel,Obj(exchange='autopilot.mission.direct',routing_key='',redelivered=False,delivery_tag=1),
                         Obj(message_id='group-1'),body)
        reporter.receive(channel,Obj(exchange='autopilot.mission.direct',routing_key='',redelivered=True,delivery_tag=2),
                         Obj(message_id='group-1'),body)
        wait(lambda:len(stored)==3,'saved group')
        assert goals==[] and len(reporter.remote_inbox.groups())==1
        catalog=json.loads(service('list','{}').config_json)
        key=catalog[0]['key']
        behavior['run']=1
        with lock:mode['remote_paused']=True
        publish()
        wait(lambda:reporter.group_runner.backend.mode.get('remote_paused'),'initial remote pause')
        assert service('start',json.dumps({'key':key})).success
        assert not service('start',json.dumps({'key':key})).success
        wait(lambda:not reporter.group_runner.snapshot().get('active'),'partial group return',20)
        first=reporter.group_runner.snapshot()
        assert not mode['remote_paused']
        assert goals==[104.00001,104.00001,104.00002,104.00003,104.]
        assert first['success_count']==2 and first['failed_count']==1 and first['state']=='PARTIAL_FAILED'
        reporter.publish_once(reporter.state.snapshot())
        assert packets[-1][1]['DATA'][0]['STATUS']==7 # GPS return COMPLETE cannot override failure.
        assert profiles==[True,True,True,True,False]
        assert not rospy.get_published_topics('/cmd_vel')
        counts=len(goals);time.sleep(.15);assert len(goals)==counts
        behavior['run']=2
        assert service('start',json.dumps({'key':key})).success
        wait(lambda:not reporter.group_runner.snapshot().get('active'),'successful group return',20)
        second=reporter.group_runner.snapshot()
        assert second['state']=='COMPLETED' and second['success_count']==3 and second['status']==6
        assert goals[-4:]==[104.00001,104.00002,104.00003,104.]
        before, before_arms, before_profiles = len(goals), len(arms), len(profiles)
        assert service('start_sync',json.dumps({'key':key})).success
        wait(lambda:len(goals)>before,'first goal is the synchronization waypoint')
        assert goals[before:] == [sync_point['longitude']]
        assert arms[before_arms:] == [False] and profiles[before_profiles:] == [False]
        assert reporter.group_runner.snapshot()['state'] == 'NAVIGATING_TO_SYNC'
        assert packets[-1][1]['DATA'][0]['STATUS'] == 1
        release_sync.set()
        wait(lambda:not reporter.group_runner.snapshot().get('active'),'synchronized group return',20)
        synchronized = reporter.group_runner.snapshot()
        assert synchronized['state']=='COMPLETED' and synchronized['success_count']==3
        assert synchronized['sync_waypoint']==sync_point
        assert synchronized['sync_result']['result']=='GPS_ARRIVED'
        assert goals[before:]==[sync_point['longitude'],104.00001,104.00002,104.00003,104.]
        local = dict(name='local_one', latitude=30.001234567, longitude=104.001234567)
        stored.append(local)
        before, before_profiles = len(goals), len(profiles)
        assert not service('start_target',json.dumps(dict(local, longitude=104.00001))).success
        assert len(goals)==before and len(profiles)==before_profiles
        assert service('start_target',json.dumps(local)).success
        assert not service('start_target',json.dumps(local)).success
        wait(lambda:not reporter.group_runner.snapshot().get('active'),'Qt selected FOD recovery')
        selected = reporter.group_runner.snapshot()
        assert selected['state']=='COMPLETED' and selected['results'][0]['point']==local
        assert selected['return_to_origin'] is False and 'return_result' not in selected
        assert profiles[before_profiles:]==[True] and goals[before:]==[round(local['longitude'],7)]
        assert json.loads(service('list','{}').config_json)==catalog
        def receive(doc, tag, repeat=False, exchange='autopilot.mission.direct'):
            reporter.receive(channel, Obj(exchange=exchange, routing_key='', redelivered=repeat, delivery_tag=tag),
                             Obj(message_id=None), json.dumps(doc).encode())
        def assignment(lon, fod_id=None):
            point = dict(lat=30, lon=lon)
            if fod_id is not None:
                point['id'] = fod_id
            return dict(datatype='FOD_TARGETS', vehicleId='FOD-102', missionId='field-FIFO', data=[point])
        before = len(goals)
        assert service('detector_on','{}').success
        old=dict(assignment(104.000100), timestamp='2024.01.01 12:00:00')
        receive(old, 3)
        receive(old, 4, repeat=True)
        receive(dict(assignment(104.000110), vehicleId='FOD-105'), 5)
        platform_group=reporter.remote_inbox.groups()
        raw=dict(CMD='1007',DEVICE='100',TARGETS=[dict(LAT=30,LON=104.000101)])
        receive(raw, 13, exchange='FOD_CAR_TARGET_CLIENT')
        receive(dict(raw,vehicleId='FOD-102'), 14, exchange='FOD_CAR_TARGET_CLIENT')
        receive(dict(datatype='FOD_TARGETS',data=[dict(lat=30,lon=104.000101)]), 15)
        assert reporter.remote_inbox.groups()==platform_group
        assert reporter.detector_queue.snapshot()['pending']==0
        # Reproduce a cold-start brake arriving before its service is ready.
        services[3].shutdown()
        receive(dict(CMD='1002', DEVICE='FOD-102'), 6)
        wait(reporter.remote_inbox.brake_pending, 'accepted brake before service is ready')
        receive(assignment(104.000101, 1), 7)
        time.sleep(1.25)
        assert reporter.remote_inbox.brake_pending() and goals[before:]==[]
        services[3]=rospy.Service('/fod_navigation_mode/set_remote_paused',SetBool,remote_pause)
        wait(lambda:mode['remote_paused'] and not reporter.remote_inbox.brake_pending(),'brake applied')
        assert reporter.detector_queue.snapshot()['pending']==1
        head=reporter.detector_queue.snapshot()['next_id']
        receive(dict(CMD='1001', DEVICE='FOD-102'), 8)
        wait(lambda:not mode['remote_paused'],'brake released')
        b = assignment(104.000102, 299900)
        receive(b, 9)
        wait(lambda:reporter.detector_queue.snapshot()['pending']==2,'both assignments retained before click')
        time.sleep(.55)
        assert goals[before:]==[] and not reporter.detector_queue.snapshot()['enabled']
        assert not service('start_first',json.dumps(dict(report_id=reporter.detector_queue.snapshot()['latest']['id']))).success
        assert not service('start',json.dumps(dict(key=reporter.remote_inbox.groups()[0]['key']))).success
        receive(assignment(104.000111, 111), 17)
        original = reporter.detector_queue.snapshot()['pending_order']
        swapped = [original[1], original[0]]
        def edit_queue(baseline, order):
            return service('edit_pending', json.dumps(dict(original_ids=baseline, ordered_ids=order))).success
        assert edit_queue(original, swapped)
        assert reporter.detector_queue.snapshot()['next_point']['fod_id'] == 299900
        assert not service('start_first', json.dumps(dict(report_id=head))).success
        assert not edit_queue(original, [])
        assert edit_queue(swapped, [head, swapped[0]])
        assert not reporter.detector_queue.snapshot()['enabled'] and goals[before:] == []
        assert service('start_first',json.dumps(dict(report_id=head))).success
        assert service('start_first',json.dumps(dict(report_id=head))).success
        wait(lambda:goals[before:]==[104.000101], 'first detector point')
        c = assignment(104.000103, 3)
        receive(dict(c, data=b['data'] + c['data']), 10)
        receive(b, 11, repeat=True)
        time.sleep(.35)
        assert goals[before:]==[104.000101] and reporter.detector_queue.snapshot()['pending']==2
        assert reporter.group_runner.snapshot()['current_point']['longitude']==104.000101
        release_detector.set()
        wait(lambda:len(goals)==before+4 and not reporter.group_runner.snapshot()['active'],'detector FIFO',25)
        assert goals[before:]==[104.000101,104.000102,104.000102,104.000103]
        assert reporter.group_runner.snapshot()['state']=='COMPLETED'
        assert reporter.detector_queue.snapshot()['pending']==0
        receive(assignment(104.000104), 16)
        wait(lambda:len(goals)==before+5 and not reporter.group_runner.snapshot()['active'],'new dispatch after idle')
        assert goals[before:]==[104.000101,104.000102,104.000102,104.000103,104.000104]
        outcomes = []
        for _, packet in packets:
            row = packet['DATA'][0]
            assert 'FOD_ID' not in row and 'reason_code' not in row
            pair = (row['STATUS'], row['ERRORCODE'])
            if pair in ((6,100),(7,29990001),(6,300)) and pair not in outcomes:
                outcomes.append(pair)
        assert outcomes == [(6,100),(7,29990001),(6,300)], outcomes
        assert service('detector_off','{}').success
        final_topics=rospy.get_published_topics()
        assert not any(name=='/cmd_vel' for name,_ in final_topics)
        report=dict(first_run=first,second_run=second,synchronized_run=synchronized,selected_run=selected,
                    goals=goals,profile_requests=profiles,
                    no_broker=True,no_drivers=True,actual_components=['protocol','inbox','group service','GroupRunner','RosGroupBackend','keepout cost planner','heartbeat serializer'],
                    simulated_components=['GPS fix','GPS navigation result','visual verification result'],
                    heartbeat_statuses=sorted(set(p['DATA'][0]['STATUS'] for _,p in packets)))
        Path(os.environ.get('FOD_TEST_OUTPUT',str(root/'result.json'))).write_text(json.dumps(report,ensure_ascii=False,indent=2))
        print('PASS: first assignment waits for the operator even after brake release, first click starts FIFO, later assignments resume automatically after idle')
    finally:
        release_sync.set()
        release_detector.set()
        reporter.group_runner.close();reporter.remote_inbox.close();timer.shutdown()
        rospy.signal_shutdown('isolated grouped acceptance done')


if __name__=='__main__':
    harness.run_test=run_test
    harness.main()
