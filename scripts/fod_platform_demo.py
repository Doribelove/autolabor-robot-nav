#!/usr/bin/env python3
"""Explicit, receive-only platform exercise; never publishes a ROS GPS fix/goal."""
import json
import math
import os
from pathlib import Path
import time

DEMO_HEARTBEAT_EXCHANGE = 'FOD_CAR_HEARTBEAT'
DEMO_ROUTE_EXCHANGE = 'FOD_CAR_RESPONSE_TEST'


def setup_demo_readback(channel, heartbeat_exchange, route_exchange, directory):
    """Read our test traffic without binding it into any production queue."""
    for exchange in (heartbeat_exchange, route_exchange):
        channel.exchange_declare(exchange=exchange, exchange_type='fanout', durable=True)
    queue = channel.queue_declare(queue='', exclusive=True, auto_delete=True).method.queue
    for exchange in (heartbeat_exchange, route_exchange):
        channel.queue_bind(queue=queue, exchange=exchange)

    def received(ch, method, properties, body):
        record = dict(system_ns=time.time_ns(), exchange=method.exchange,
                      message_id=properties.message_id, headers=properties.headers or {},
                      body=body.decode('utf-8', errors='replace'),
                      source='local test readback; not platform application receipt')
        with (Path(directory)/'simulation_readback.jsonl').open('a') as stream:
            stream.write(json.dumps(record, ensure_ascii=False)+'\n')
        ch.basic_ack(delivery_tag=method.delivery_tag)

    channel.basic_consume(queue=queue, on_message_callback=received, auto_ack=False)
    return queue


def make_simulated_route(metadata):
    tags = dict(DEVICE=metadata['vehicle_id'], vehicleId=metadata['vehicle_id'], NAME='回收车',
                SIMULATED=True, TEST_ONLY=True, POSITION_SOURCE='SIMULATED', TEST_ID=metadata['test_id'])
    xy = [(0.,0.),(60.,0.),(60.,30.),(0.,30.),(0.,0.)]
    headings = [90.,0.,270.,180.,90.]
    points = [dict(lat=p['lat'],lon=p['lon'],x=x,y=y,heading=heading)
              for p,(x,y),heading in zip(metadata['vertices'],xy,headings)]
    if metadata.get('wire_profile') == 'legacy_20261103':
        return {'lines': [{'id': 102, 'points': points}]}
    return dict(tags, lines=[dict(tags,id=102,points=points)],
                coordinateSystem='WGS84', localXYUnits='m', routeLengthM=180.)


def publish_simulated_route(channel, metadata, directory, exchange=DEMO_ROUTE_EXCHANGE):
    import pika
    import uuid
    payload = make_simulated_route(metadata)
    identifier = str(uuid.uuid4())
    headers = dict(simulation=True, test_only=True, SIMULATED=True, TEST_ONLY=True,
                   NAME='回收车', DEVICE=metadata['vehicle_id'], TEST_ID=metadata['test_id'],
                   POSITION_SOURCE='SIMULATED')
    channel.basic_publish(exchange=exchange,routing_key='',mandatory=True,
        body=json.dumps(payload,ensure_ascii=False).encode(),
        properties=pika.BasicProperties(content_type='application/json',delivery_mode=2,
            message_id=identifier,headers=headers))
    record = dict(system_ns=time.time_ns(),exchange=exchange,message_id=identifier,
                  broker_confirmed=True,payload=payload,simulated=True,simulation_headers=headers,
                  simulation_wire_profile=metadata.get('wire_profile', 'marked_json'))
    with (Path(directory)/'route_published.jsonl').open('a') as stream:
        stream.write(json.dumps(record,ensure_ascii=False)+'\n')
    return record


class SimulatedVehicleState:
    simulated = True
    display_name = '回收车'

    def __init__(self, device, test_id, clock=time.monotonic, wire_profile='marked_json'):
        self.device, self.test_id, self.clock = device, test_id, clock
        self.wire_profile = wire_profile
        self.started = clock()
        # User-selected simulation origin; never used as a measured GPS fix.
        self.origin_lat, self.origin_lon = 30.323198, 104.481064
        self.vertices = [(0.,0.),(60.,0.),(60.,30.),(0.,30.),(0.,0.)]
        self.speed = 1.0
        self.lengths = [math.hypot(b[0]-a[0],b[1]-a[1]) for a,b in zip(self.vertices,self.vertices[1:])]

    def coordinates(self, x, y):
        scale = math.pi/180*6378137.
        return self.origin_lat+y/scale, self.origin_lon+x/(scale*math.cos(math.radians(self.origin_lat)))

    def metadata(self):
        return dict(simulated=True, test_only=True, vehicle_id=self.device, name=self.display_name,
                    test_id=self.test_id, coordinate_system='WGS84', speed_mps=self.speed,
                    vertices=[dict(zip(('lat','lon'),self.coordinates(x,y))) for x,y in self.vertices],
                    route_length_m=sum(self.lengths), wire_profile=self.wire_profile,
                    source='constructed; not a measured vehicle route; nominal health and SOC also simulated')

    def snapshot(self):
        distance = max(0.,self.clock()-self.started)*self.speed % sum(self.lengths)
        for index,length in enumerate(self.lengths):
            if distance <= length: break
            distance -= length
        a,b = self.vertices[index:index+2]
        fraction=distance/length
        lat,lon=self.coordinates(a[0]+(b[0]-a[0])*fraction,a[1]+(b[1]-a[1])*fraction)
        now_ms=int(time.time()*1000)
        return dict(timestamp_ms=now_ms,local_timestamp_ms=now_ms,device=self.device,
                    longitude=lon,latitude=lat,course_angle=math.degrees(math.atan2(b[0]-a[0],b[1]-a[1]))%360,
                    roll=0.,pitch=0.,status=1,error_code=0,speed=self.speed,mode=1,soc=100.,
                    simulated=True,vehicle_name=self.display_name,test_id=self.test_id,
                    simulation_wire_profile=self.wire_profile)


def main():
    import rospy
    from fod_platform_link import CloudPoseReporter
    rospy.init_node('fod_platform_link')
    # Explicit simulation entry always receives only, regardless of live defaults.
    rospy.set_param('~remote_execution',False)
    rospy.set_param('~remote_control',False)
    class DemoReporter(CloudPoseReporter):
        def connect(self):
            super().connect()
            setup_demo_readback(self.channel,self.exchange,self.route_exchange,self.log_directory)
            publish_simulated_route(self.channel,self.state.metadata(),self.log_directory,self.route_exchange)
            self.state.started = time.monotonic()
            initial = self.state.snapshot()
            initial.update(latitude=self.state.origin_lat,longitude=self.state.origin_lon)
            self.publish_once(initial)
    reporter=DemoReporter()
    # Demo-specific names override live settings, including a stale ~exchange.
    reporter.exchange = str(rospy.get_param('~demo_heartbeat_exchange',
        os.environ.get('FOD_DEMO_HEARTBEAT_EXCHANGE', DEMO_HEARTBEAT_EXCHANGE)))
    reporter.route_exchange = str(rospy.get_param('~demo_route_exchange',
        os.environ.get('FOD_DEMO_ROUTE_EXCHANGE', DEMO_ROUTE_EXCHANGE)))
    reporter.exchange_type, reporter.routing_key, reporter.declare_exchange = 'fanout', '', True
    reporter.state=SimulatedVehicleState(reporter.device,
        str(rospy.get_param('~test_id','COMM-DEMO-FOD-102-'+time.strftime('%Y%m%d-%H%M%S'))),
        wire_profile=str(rospy.get_param('~simulation_wire_profile','legacy_20261103')))
    metadata = dict(reporter.state.metadata(), heartbeat_exchange=reporter.exchange,
                    route_exchange=reporter.route_exchange, exchange_type='fanout', routing_key='')
    (reporter.log_directory/'simulation_route.json').write_text(
        json.dumps(metadata,ensure_ascii=False,indent=2))
    rospy.logwarn('COMMUNICATION DEMO: synthetic positions; remote execution disabled; no vehicle GPS topics published')
    reporter.run()


if __name__=='__main__':main()
