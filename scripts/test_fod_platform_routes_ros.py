#!/usr/bin/env python3
"""Isolated AMQP decode -> Qt-equivalent service -> real GPS backend sequencing."""
import json
import os
from pathlib import Path
import threading
import time
from types import SimpleNamespace as Obj
import test_fod_platform_ros_integration as harness


def run_test(root):
    import rospy
    from sensor_msgs.msg import NavSatFix
    from std_msgs.msg import String
    from std_srvs.srv import Trigger, TriggerResponse, SetBool, SetBoolResponse
    from autolabor_gps_keepout.srv import KeepoutCommand
    from fod_platform_link import CloudPoseReporter
    rospy.init_node('route_test_acceptance')
    config=json.loads((Path(__file__).resolve().parents[1]/'config/fod_platform_link.json').read_text())
    config.update(log_directory=str(root), inbox_state_file=str(root/'inbox.json'), remote_control=True)
    (root/'config.json').write_text(json.dumps(config))
    rospy.set_param('~config',str(root/'config.json'))
    rospy.set_param('~group_state_file',str(root/'group.json'))
    rospy.set_param('~route_state_file',str(root/'route.json'))
    lock=threading.RLock()
    mode=dict(state='GPS_ACTIVE',recovery_armed=False,sweep_cleanup_pending=False,
              sweep_cleanup_confirmed=True,remote_paused=False)
    nav=dict(state='IDLE',active=False,route_id='old')
    mp=rospy.Publisher('/fod_navigation_mode/status',String,queue_size=30,latch=True)
    rp=rospy.Publisher('/gps/long_range/status',String,queue_size=30,latch=True)
    gp=rospy.Publisher('/gps/fix',NavSatFix,queue_size=1)
    calls,goals,packets,acks=[],[],[],[]
    behavior={'hold':False,'reject':False}
    def publish(_=None):
        with lock:
            mp.publish(String(data=json.dumps(mode)));rp.publish(String(data=json.dumps(nav)))
        fix=NavSatFix();fix.header.stamp=rospy.Time.now();fix.status.status=0
        fix.latitude,fix.longitude=30.,104.;gp.publish(fix)
    timer=rospy.Timer(rospy.Duration(.04),publish)
    def clear(_):
        calls.append(('clear',None))
        with lock:nav.update(state='CANCELED',active=False)
        publish();return TriggerResponse(True,'cleared')
    def prepare(_):
        calls.append(('prepare',None))
        with lock:mode.update(state='GPS_ACTIVE',recovery_armed=False)
        publish();return TriggerResponse(True,'prepared')
    def paused(req):calls.append(('gps_pause',req.data));return SetBoolResponse(True,'ok')
    def remote_pause(req):
        calls.append(('remote_pause',req.data))
        with lock: mode['remote_paused']=req.data
        publish();return SetBoolResponse(True,'ok')
    def armed(req):
        calls.append(('recovery',req.data))
        if req.data:raise AssertionError('Route must never arm recovery')
        return SetBoolResponse(True,'already off')
    services=[rospy.Service('/gps/long_range/clear_route',Trigger,clear),
              rospy.Service('/fod_navigation_mode/prepare_gps_goal',Trigger,prepare),
              rospy.Service('/gps/long_range/set_paused',SetBool,paused),
              rospy.Service('/fod_navigation_mode/set_remote_paused',SetBool,remote_pause),
              rospy.Service('/fod_navigation_mode/set_fod_enabled',SetBool,armed)]
    def goal(msg):
        goals.append((msg.latitude,msg.longitude))
        with lock:
            nav.update(route_id='r'+str(len(goals)),state='ACTIVE_FINAL',active=True,
                       final_latitude=msg.latitude,final_longitude=msg.longitude)
        publish();time.sleep(.15)
        if behavior['hold']:return
        with lock:nav.update(state='ABORTED' if behavior['reject'] else 'COMPLETE',active=False)
        publish()
    sub=rospy.Subscriber('/gps/goal_fix',NavSatFix,goal,queue_size=20)
    reporter=CloudPoseReporter()  # no AMQP connect/run call
    reporter.channel=Obj(basic_publish=lambda **kw:packets.append(json.loads(kw['body'])))
    reporter.connection=Obj(process_data_events=lambda:None)
    channel=Obj(basic_ack=lambda **kw:acks.append(kw))
    def wait(check,why,timeout=8):
        deadline=time.monotonic()+timeout
        while time.monotonic()<deadline:
            if check():return
            time.sleep(.03)
        raise AssertionError(why+': '+str(reporter.route_runner.snapshot()))
    service=rospy.ServiceProxy('/fod_platform/route_command',KeepoutCommand)
    group_service=rospy.ServiceProxy('/fod_platform/group_command',KeepoutCommand)
    coords=[(30.,104.),(30.0000144,104.),(30.0000144,104.0000166),(30.,104.0000166),(30.,104.)]
    doc={'datatype':'ROUTE_GUIDANCE','data':{'missionid':'ROUTE-SQUARE-001','vehicleId':'FOD-102',
         'waypoints':[dict(lat=lat,lon=lon) for lat,lon in coords]}}
    try:
        wait(lambda:reporter.route_runner.backend.idle() and reporter.state.snapshot(),'initial data')
        for delivery in (1,2):
            reporter.receive(channel,Obj(exchange='ISOLATED',routing_key='',redelivered=delivery==2,delivery_tag=delivery),
                             Obj(message_id='route-square'),json.dumps(doc).encode())
        assert goals==[] and calls==[] and reporter.remote_inbox.groups()==[]
        routes=json.loads(service('list','{}').config_json);assert len(routes)==1
        key=routes[0]['key']
        # The same service request that the Qt button sends.
        assert service('start',json.dumps({'key':key})).success
        assert not service('start',json.dumps({'key':key})).success
        wait(lambda:not reporter.route_runner.snapshot().get('active'),'complete ordered square')
        assert goals==coords
        state=reporter.route_runner.snapshot();assert state['state']=='COMPLETED' and len(state['results'])==5
        reporter.publish_once(reporter.state.snapshot());assert packets[-1]['DATA'][0]['STATUS']==6
        assert not any(name=='recovery' and value for name,value in calls)
        assert not any('/cmd_vel'==name or 'sweep' in name or 'verification' in name for name,_ in rospy.get_published_topics())
        # Explicit start clears an existing pause automatically, after clearing
        # the old route. A new stop during that run must still block advancement.
        with lock:mode['remote_paused']=True
        publish();time.sleep(.12)
        previous=len(goals)
        before_calls=len(calls)
        behavior['hold']=True
        assert service('start',json.dumps({'key':key})).success
        wait(lambda:len(goals)==previous+1,'automatic release and first goal')
        startup=calls[before_calls:]
        assert startup.index(('clear',None)) < startup.index(('remote_pause',False))
        assert not mode['remote_paused']
        with lock:
            mode['remote_paused']=True
            nav.update(state='COMPLETE',active=False)
        publish();time.sleep(.3)
        assert len(goals)==previous+1 and mode['remote_paused']
        assert calls.count(('remote_pause',False))==1
        reporter.receive(channel,Obj(exchange='ISOLATED',routing_key='',redelivered=False,delivery_tag=3),
                         Obj(message_id='fod-group'),b'{"TARGETS":[{"lat":30,"lon":104}]}')
        group_key=reporter.remote_inbox.groups()[0]['key']
        assert not group_service('start',json.dumps({'key':group_key})).success
        assert service('cancel','{}').success
        wait(lambda:not reporter.route_runner.snapshot().get('active'),'paused cancellation')
        assert reporter.route_runner.snapshot()['state']=='CANCELED'
        with lock:mode['remote_paused']=False
        publish();time.sleep(.12)
        behavior['hold']=False
        reporter.group_runner.update(active=True,owns_status=True,state='RECOVERING',status=1)
        assert not service('start',json.dumps({'key':key})).success
        reporter.group_runner.update(active=False,owns_status=False)
        # A failed first corner does not advance to the next corner.
        behavior['reject']=True
        assert service('start',json.dumps({'key':key})).success
        wait(lambda:not reporter.route_runner.snapshot().get('active'),'rejected waypoint')
        assert len(goals)==previous+2 and reporter.route_runner.snapshot()['state']=='FAILED'
        reporter.publish_once(reporter.state.snapshot());assert packets[-1]['DATA'][0]['STATUS']==7
        # Field format: go -> stop -> go -> stop. Only the middle stop holds for next.
        behavior['reject']=False
        mixed_coords=[(30.335534,104.439327),(30.335581,104.439197),
                      (30.335605,104.439118),(30.335630,104.439105)]
        mixed={'datatype':'ROUTE_GUIDANCE','data':{'missionId':'MISSION-001',
               'vehicleId':'FOD-102','type':'normal','waypoints':[
                   dict(lat=lat,lon=lon,action='stop' if i in (1,3) else 'go')
                   for i,(lat,lon) in enumerate(mixed_coords)]}}
        before=len(goals)
        reporter.receive(channel,Obj(exchange='ISOLATED',routing_key='',redelivered=False,delivery_tag=4),
                         Obj(message_id=None),json.dumps(mixed).encode())
        wait(lambda:reporter.route_runner.snapshot().get('state')=='WAITING_NEXT','second point reached before next')
        assert goals[before:]==mixed_coords[:2] and not mode['remote_paused']
        reporter.publish_once(reporter.state.snapshot());assert packets[-1]['DATA'][0]['STATUS']==1
        release={'datatype':'ROUTE_GUIDANCE','data':{'missionId':'MISSION-001',
                 'vehicleId':'FOD-102','type':'next'}}
        for delivery in (5,6):
            reporter.receive(channel,Obj(exchange='ISOLATED',routing_key='',redelivered=delivery==6,delivery_tag=delivery),
                             Obj(message_id='release-second-point'),json.dumps(release).encode())
        wait(lambda:len(goals)==before+4 and reporter.route_runner.snapshot().get('state')=='COMPLETED',
             'next continues at point three and route completes at point four')
        assert goals[before:]==mixed_coords and not mode['remote_paused']
        assert not reporter.route_runner.snapshot()['active']
        reporter.publish_once(reporter.state.snapshot());assert packets[-1]['DATA'][0]['STATUS']==6
        # The next route can be wholly go, and sent after the preceding route
        # is already completed at its terminal stop.
        following=[(30.335650,104.439092),(30.335670,104.439081)]
        doc={'datatype':'ROUTE_GUIDANCE','data':{'missionId':'MISSION-001',
             'vehicleId':'FOD-102','type':'normal','waypoints':[
                 dict(lat=lat,lon=lon,action='go') for lat,lon in following]}}
        reporter.receive(channel,Obj(exchange='ISOLATED',routing_key='',redelivered=False,delivery_tag=7),
                         Obj(message_id=None),json.dumps(doc).encode())
        wait(lambda:len(goals)==before+6 and reporter.route_runner.snapshot().get('state')=='COMPLETED',
             'go-only route received after terminal stop starts without next')
        assert goals[before:]==mixed_coords+following
        assert not any(name=='recovery' and value for name,value in calls)
        reporter.group_runner.update(active=False,owns_status=False)
        delivery_id=10
        def receive_route(mission, points=None):
            nonlocal delivery_id
            delivery_id+=1
            data=dict(vehicleId='FOD-102',missionId=mission,type='normal' if points else 'next')
            if points:
                data['waypoints']=[dict(lat=lat,lon=lon,action='stop' if i==len(points)-1 else 'go')
                                   for i,(lat,lon) in enumerate(points)]
            reporter.receive(channel,Obj(exchange='ISOLATED',routing_key='',redelivered=False,
                             delivery_tag=delivery_id),Obj(message_id=None),
                             json.dumps(dict(datatype='ROUTE_GUIDANCE',data=data)).encode())
        def finish_held_goal():
            behavior['hold']=False
            with lock:nav.update(state='COMPLETE',active=False)
            publish()
        # Same mission: receipt must neither pause nor clear the current route.
        first=[(30.1,104.),(30.11,104.)]
        second=[(30.12,104.),(30.13,104.)]
        before=len(goals);behavior['hold']=True
        receive_route('QUEUE-A',first)
        wait(lambda:len(goals)==before+1,'queue first running')
        time.sleep(.2);before_calls=len(calls)
        receive_route('QUEUE-A',second)
        wait(lambda:len(reporter.route_runner.snapshot().get('pending_routes',[]))==1,'same mission enqueued')
        assert len(goals)==before+1 and not mode['remote_paused'] and len(calls)==before_calls
        receive_route('QUEUE-A')
        assert '已到达' in reporter.last_received['task_handling']
        finish_held_goal()
        wait(lambda:reporter.route_runner.snapshot().get('state')=='COMPLETED',
             'queued route starts after terminal stop without next')
        assert goals[before:]==first+second
        # Different mission: discard all old remaining and queued points, and
        # accept B without another next or finishing the held A waypoint.
        first=[(30.2,104.),(30.21,104.)]
        queued=[(30.22,104.),(30.23,104.)]
        replacement=[(31.,104.),(31.01,104.)]
        before=len(goals);behavior['hold']=True
        receive_route('QUEUE-A',first)
        wait(lambda:len(goals)==before+1,'replacement scenario first running')
        time.sleep(.2)
        receive_route('QUEUE-A',queued)
        wait(lambda:len(reporter.route_runner.snapshot().get('pending_routes',[]))==1,'old queued route')
        receive_route('QUEUE-B',replacement)
        wait(lambda:len(goals)==before+2,'different mission preempts before A completes')
        assert goals[before:]==[first[0],replacement[0]]
        time.sleep(.2);finish_held_goal()
        wait(lambda:reporter.route_runner.snapshot().get('state')=='COMPLETED','replacement completes')
        assert goals[before:]==[first[0]]+replacement
        assert not reporter.route_runner.snapshot()['pending_routes']
        report=dict(result='PASS',ordered_square=coords,goals=goals,calls=calls,
                    mixed_stop_next=mixed_coords,
                    same_mission_fifo=True,different_mission_preemption=True,
                    no_recovery=True,no_broker=True,no_drivers=True,actual_components=[
                    'protocol','RemoteInbox','route service','RouteRunner','RosRouteBackend','heartbeat serialization'])
        Path(os.environ['FOD_TEST_OUTPUT']).write_text(json.dumps(report,ensure_ascii=False,indent=2))
        print('PASS route message -> store -> button service -> ordered closed square -> STATUS=6; stop arrival/next, FIFO, replacement, pause/cancel/rejection; no recovery or broker/vehicle access')
    finally:
        reporter.route_runner.close();reporter.group_runner.close();reporter.remote_inbox.close()
        timer.shutdown();rospy.signal_shutdown('isolated route test complete')


if __name__=='__main__':
    harness.run_test=run_test
    harness.main()
