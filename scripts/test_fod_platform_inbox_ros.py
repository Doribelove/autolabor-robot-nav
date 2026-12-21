#!/usr/bin/env python3
"""Isolated receive -> actual target store / mode manager acceptance test.

Only ROS_MASTER_URI=http://127.0.0.1:11321 is accepted. No broker or drivers.
"""
import importlib.util
import json
import os
from pathlib import Path
import threading
import time
from types import SimpleNamespace as Obj

import test_fod_platform_ros_integration as harness


def load(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    result = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(result)
    return result


def run_test(root):
    import rospy
    from geometry_msgs.msg import Twist
    from sensor_msgs.msg import NavSatFix, NavSatStatus
    from std_msgs.msg import String
    from std_srvs.srv import SetBool, SetBoolResponse, Trigger, TriggerResponse
    from fod_platform_link import CloudPoseReporter, make_heartbeat
    workspace = Path(__file__).resolve().parents[1]
    rospy.init_node('fod_navigation_mode')
    config = json.loads((workspace/'config/fod_platform_link.json').read_text())
    config.update(log_directory=str(root/'messages'), inbox_state_file=str(root/'inbox.json'))
    (root/'config.json').write_text(json.dumps(config))
    (root/'targets.json').write_text(json.dumps([dict(name='local-pt1',latitude=30.,longitude=104.)]))
    params = dict(config=str(root/'config.json'), targets_file=str(root/'targets.json'),
                  storage_file=str(root/'disabled-map.json'), sweep_enabled=False,
                  require_output_driver=False, expected_gps_limiter_node='/fod_navigation_mode',
                  expected_visual_node='/fod_navigation_mode', status_rate_hz=10.,
                  output_cmd_topic='/test/cmd_vel', group_state_file=str(root/'group.json'),
                  route_state_file=str(root/'route.json'))
    for key,value in params.items():
        rospy.set_param('~'+key,value)
    keepout_module = load('inbox_keepout', workspace/'src/application/autolabor_gps_keepout/scripts/gps_keepout_node.py')
    mode_module = load('inbox_mode',workspace/'src/application/autolabor_fod_control/scripts/fod_navigation_mode_manager.py')
    store = keepout_module.KeepoutNode()
    mode = mode_module.FodNavigationModeManager()
    route = dict(state='ACTIVE_FINAL',active=True,paused=False,route_id='CURRENT-TARGET',
                 final_latitude=30.001,final_longitude=104.001)
    pause_calls, visual_calls, goals, acks, outputs, states = [], [], [], [], [], []
    guidance_events=[]
    hold, entered = threading.Event(), threading.Event()
    hold.set()
    simulate_arrival = threading.Event()
    simulate_arrival.set()
    def pause(request):
        pause_calls.append(request.data)
        guidance_events.append(('pause',request.data))
        entered.set()
        hold.wait(3)
        route.update(paused=request.data,state='PAUSED' if request.data else 'ACTIVE_FINAL')
        route_pub.publish(String(data=json.dumps(route)))
        return SetBoolResponse(True,'retained')
    def visual_pause(request):
        visual_calls.append(request.data)
        return SetBoolResponse(True,'visual progress retained')
    def clear(_):
        guidance_events.append(('clear',None))
        route.update(active=False,state='CANCELED',route_id='')
        route_pub.publish(String(data=json.dumps(route)))
        return TriggerResponse(True,'old route cleared')
    services = [rospy.Service('/gps/long_range/set_paused',SetBool,pause),
                rospy.Service('/fod_visual_servo/set_paused',SetBool,visual_pause),
                rospy.Service('/gps/long_range/clear_route',Trigger,clear)]
    def on_goal(msg):
        guidance_events.append(('goal',(msg.latitude,msg.longitude)))
        goals.append(msg)
        route.update(active=True, paused=False, state='ACTIVE_FINAL', route_id='TEST-%d' % len(goals),
                     final_latitude=msg.latitude, final_longitude=msg.longitude)
        route_pub.publish(String(data=json.dumps(route)))
        if not simulate_arrival.is_set():
            return
        time.sleep(.2)
        route.update(active=False, state='COMPLETE')
        route_pub.publish(String(data=json.dumps(route)))
    subscribers = [rospy.Subscriber('/gps/goal_fix',NavSatFix,on_goal),
                   rospy.Subscriber('/test/cmd_vel',Twist,lambda m:outputs.append((time.monotonic(),m.linear.x))),
                   rospy.Subscriber('/gps/targets/state',String,lambda m:states.append(json.loads(m.data)))]
    gps_pub = rospy.Publisher('/cmd_vel_gps',Twist,queue_size=1)
    visual_pub = rospy.Publisher('/cmd_vel_fod',Twist,queue_size=1)
    route_pub = rospy.Publisher('/gps/long_range/status',String,queue_size=1,latch=True)
    def feed(_):
        g,f = Twist(),Twist(); g.linear.x=.42; f.linear.x=.18
        gps_pub.publish(g);visual_pub.publish(f)
        route_pub.publish(String(data=json.dumps(route)))
    timer = rospy.Timer(rospy.Duration(.03),feed)
    reporter = CloudPoseReporter()  # receive() only: connect()/run() are never called.
    channel = Obj(basic_ack=lambda **kwargs:acks.append(kwargs))
    def receive(doc, identifier, exchange='autopilot.mission.direct'):
        reporter.receive(channel,Obj(exchange=exchange,routing_key='',redelivered=False,delivery_tag=len(acks)+1),
                         Obj(message_id=identifier),json.dumps(doc).encode())
    def wait_for(check, label, timeout=5.):
        end = time.monotonic()+timeout
        while time.monotonic()<end and not rospy.is_shutdown():
            if check(): return
            time.sleep(.02)
        raise AssertionError(label+'; '+str(reporter.link_status))
    def control(action, identifier):
        receive(dict(vehicleId='FOD-102',commandId=identifier,action=action),identifier)
    results=[]
    try:
        wait_for(lambda:outputs and outputs[-1][1]>.4,'initial GPS command')
        points={'CMD':'1007','DEVICE':'100','TARGETS':[{'LAT':30.1,'LON':104.1}, {'LAT':30.2,'LON':104.2}]}
        receive(points,'observation',exchange='FOD_CAR_TARGET_CLIENT')
        assert len(store.targets)==1 and not goals and not reporter.remote_inbox.groups()
        points={'datatype':'FOD_TARGETS','data':{'vehicleId':'FOD-102','missionId':'pickup-batch','TARGETS':points['TARGETS']}}
        receive(points,'batch-1')
        wait_for(lambda:len(store.targets)==3 and states and len(states[-1]['points'])==3,'targets persist + GUI state')
        assert json.loads((root/'targets.json').read_text())==store.targets
        receive(points,'batch-1-repeat');time.sleep(.15)
        assert len(store.targets)==3 and not goals
        results.append('multi-point import persisted, latched to Qt, duplicate ignored, no navigation goal')
        entered.clear();hold.clear()
        control('stop','stop-1')
        wait_for(entered.is_set,'GPS pause called')
        wait_for(lambda:outputs[-1][1]==0.,'immediate zero before slow GPS service')
        assert mode.remote_paused and reporter.link_status['state']=='PROCESSING'
        hold.set()
        wait_for(lambda:reporter.link_status.get('state')=='PAUSED','pause confirmed')
        assert route['route_id']=='CURRENT-TARGET'
        control('resume','resume-1')
        wait_for(lambda:reporter.link_status.get('state')=='RESUMED' and outputs[-1][1]>.4,'GPS resumed')
        assert route['route_id']=='CURRENT-TARGET' and not goals
        results.append('GPS stop immediate, route retained, resume same target without republishing')
        before=len(pause_calls)
        control('resume','resume-1');time.sleep(.1)
        assert len(pause_calls)==before
        receive({'CMD':'1002','DEVICE':'FOD-103'},'foreign-stop');time.sleep(.1)
        assert not mode.remote_paused
        results.append('replayed continue and other-vehicle stop have no control effects')
        receive({'datatype':'ROUTE_GUIDANCE','TEST_ONLY':True,'data':{'vehicleId':'FOD-102',
                 'missionId':'COMM-TEST-FOD-102-002', 'testOnly':True, 'type':'normal', 'waypoints':[
                     {'lat':30.332997,'lon':104.438221,'action':'stop'}]}}, None)
        wait_for(lambda:len(goals)==1 and reporter.route_runner.snapshot().get('state')=='COMPLETED',
                 'single terminal stop completes without next')
        receive({'datatype':'ROUTE_GUIDANCE','TEST_ONLY':True,'data':{'vehicleId':'FOD-102',
                 'missionId':'COMM-TEST-FOD-102-002', 'testOnly':True, 'type':'next'}}, None)
        assert '等待 next' in reporter.last_received['task_handling']
        assert len(goals)==1
        assert not mode.remote_paused and route['route_id']!='CURRENT-TARGET'
        assert (goals[0].latitude,goals[0].longitude)==(30.332997,104.438221)
        assert ('clear',None) in guidance_events and guidance_events[-1][0]=='goal'
        results.append('COMM-TEST terminal stop executes and finishes through existing GPS interfaces without next')
        with mode.lock:
            mode.mode,mode.command_source,mode.gps_paused = 'FOD_ACTIVE',mode_module.FOD_SOURCE,True
        route.update(paused=True,state='PAUSED')
        control('stop','stop-visual')
        wait_for(lambda:reporter.link_status.get('identifier')=='stop-visual' and reporter.link_status.get('state')=='PAUSED','visual pause')
        before=len(pause_calls)
        control('resume','resume-visual')
        wait_for(lambda:reporter.link_status.get('state')=='RESUMED' and abs(outputs[-1][1]-.18)<.01,'visual resume')
        assert visual_calls==[True,False] and len(pause_calls)==before and mode.mode=='FOD_ACTIVE'
        results.append('visual task remains active across pause; old GPS route stays paused')
        control('stop','stop-estop')
        wait_for(lambda:reporter.link_status.get('state')=='PAUSED','pause before physical estop')
        mode.verification_emergency=True
        control('resume','resume-estop')
        wait_for(lambda:reporter.link_status.get('state')=='FAILED','physical estop blocks resume')
        assert mode.remote_paused and outputs[-1][1]==0. and len(goals)==1
        results.append('existing chassis emergency is not cleared by remote resume')

        with mode.lock:
            mode.verification_emergency = False
            mode.mode,mode.command_source = 'GPS_ACTIVE',mode_module.GPS_SOURCE
        control('resume','prepare-brake-test')
        wait_for(lambda:reporter.link_status.get('state')=='RESUMED','ready for brake test')
        simulate_arrival.clear()
        def guidance(latitudes, mission='BRAKE-TEST', tail='stop'):
            return dict(datatype='ROUTE_GUIDANCE',data=dict(vehicleId='FOD-102',
                missionId=mission,type='normal',waypoints=[
                    dict(lat=lat,lon=104.,action=tail if index == len(latitudes)-1 else 'go')
                    for index,lat in enumerate(latitudes)]))
        def heartbeat():
            fix = NavSatFix(latitude=30., longitude=104.)
            fix.header.stamp = rospy.Time.now()
            fix.status.status = NavSatStatus.STATUS_FIX
            reporter.state.fix_callback(fix)
            return make_heartbeat(reporter.state.snapshot())['DATA'][0]
        receive(guidance([30.11,30.12]), 'route-before-brake')
        wait_for(lambda:len(goals)==2,'route has dispatched its first point')
        original_id = route['route_id']
        hold.clear()
        entered.clear()
        receive({'CMD':'1002','DEVICE':'FOD-102'},'brake-1')
        wait_for(entered.is_set,'CMD1002 called GPS pause')
        wait_for(lambda:outputs[-1][1]==0. and heartbeat()['BRAKE'],'zero output and brake heartbeat')
        assert heartbeat()['STATUS']==1
        assert reporter.heartbeat_event.is_set()
        assert reporter.link_status['state']=='PROCESSING' and route['route_id']==original_id
        hold.set()
        wait_for(lambda:reporter.link_status.get('state')=='PAUSED','brake remains a paused task')
        receive(guidance([30.13,30.14]), 'queued-during-brake')
        wait_for(lambda:reporter.route_runner.snapshot().get('pending_routes'),'same-mission route retained')
        assert mode.remote_paused and len(goals)==2 and heartbeat()['BRAKE']
        receive({'CMD':'1001','DEVICE':'FOD-102'},None)
        wait_for(lambda:reporter.link_status.get('state')=='RESUMED' and not heartbeat()['BRAKE'],
                 'CMD1001 clears the brake on the existing goal')
        assert len(goals)==2 and route['route_id']==original_id
        route.update(active=False,state='COMPLETE')
        wait_for(lambda:len(goals)==3,'original mission retains the next point')
        assert goals[-1].latitude==30.12
        results.append('CMD1002 retains current goal and queued guidance; CMD1001 resumes without republishing')

        receive({'CMD':'1002','DEVICE':'FOD-102'},'brake-2')
        wait_for(lambda:reporter.link_status.get('state')=='PAUSED','pause again at old point')
        receive(guidance([30.15,30.16], mission='NEW-MISSION', tail='go'), 'new-route')
        wait_for(lambda:len(goals)==4 and not heartbeat()['BRAKE'], 'new mission releases the brake')
        assert goals[-1].latitude==30.15
        route.update(active=False,state='COMPLETE')
        wait_for(lambda:len(goals)==5,'new mission continues in its own order')
        assert goals[-1].latitude==30.16
        results.append('heartbeats show brake while paused and clear it when a new mission takes over')
        summary=dict(passed=len(results),results=results,target_count=len(store.targets),
                     navigation_goal_count=len(goals),acknowledged=len(acks),
                     backend='actual KeepoutNode and FodNavigationModeManager; fake GPS/visual service and motion inputs',
                     no_broker=True,no_drivers=True)
        destination=Path(os.environ.get('FOD_TEST_OUTPUT',str(root/'result.json')))
        destination.write_text(json.dumps(summary,ensure_ascii=False,indent=2))
        print(json.dumps(summary,ensure_ascii=False,indent=2))
    finally:
        hold.set()
        reporter.route_runner.close()
        reporter.remote_inbox.close()
        timer.shutdown()
        for periodic in (timer, mode.command_timer, mode.status_timer, mode.graph_timer, store.timer):
            periodic.shutdown()
            periodic.join(timeout=1.)
        rospy.signal_shutdown('isolated acceptance complete')


if __name__=='__main__':
    harness.run_test=run_test
    harness.main()
