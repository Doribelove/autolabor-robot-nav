#!/usr/bin/env python3
"""Optional, idle-by-default physical cleaning device ROS interface."""
import json
import os
import rospy
from std_msgs.msg import String
from std_srvs.srv import Trigger,TriggerResponse
from sweep_device_runtime import ROD_ACTIONS,SweepDevice,load_config


def main():
    rospy.init_node('sweep_device')
    publisher=rospy.Publisher('/sweep_device/status',String,queue_size=1,latch=True)
    controller=None
    error=''
    try:
        if os.environ.get('SWEEPER_DEVICE_UNAVAILABLE'):
            raise ValueError(os.environ['SWEEPER_DEVICE_UNAVAILABLE'])
        controller=SweepDevice(load_config(),on_update=lambda d:publisher.publish(String(data=json.dumps(d,ensure_ascii=False))))
    except Exception as exc:
        error='清扫装置配置不可用：'+str(exc)
        rospy.logerr('%s',error)
    def snapshot():
        return controller.status() if controller else dict(state='FAILED',run_id='',active=False,message=error)
    def command(action):
        if controller:
            accepted,data=controller.submit(action)
        else:
            accepted,data=False,snapshot()
        return TriggerResponse(accepted,json.dumps(data,ensure_ascii=False))
    services=[rospy.Service('/sweep_device/start',Trigger,lambda _:command('start')),
              rospy.Service('/sweep_device/start_2s',Trigger,lambda _:command('start_2s')),
              rospy.Service('/sweep_device/stop',Trigger,lambda _:command('stop')),
              rospy.Service('/sweep_device/get_status',Trigger,lambda _:TriggerResponse(True,json.dumps(snapshot(),ensure_ascii=False)))]
    for operation in ROD_ACTIONS:
        services.append(rospy.Service('/sweep_device/'+operation,Trigger,
                                      lambda _, action=operation:command(action)))
    publisher.publish(String(data=json.dumps(snapshot(),ensure_ascii=False)))
    if controller:
        def stop():
            result=controller.shutdown()
            rospy.loginfo('sweep device shutdown: %s',json.dumps(result,ensure_ascii=False))
        rospy.on_shutdown(stop)
    rospy.spin()


if __name__=='__main__':main()
