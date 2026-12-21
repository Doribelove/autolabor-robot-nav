#!/usr/bin/env python3
import unittest
from fod_platform_demo import SimulatedVehicleState, make_simulated_route
from fod_platform_link import make_heartbeat


class DemoTest(unittest.TestCase):
    def test_complete_route_matches_simulated_positions_and_is_marked(self):
        metadata=SimulatedVehicleState('FOD-102','DEMO-TEST').metadata()
        route=make_simulated_route(metadata)
        self.assertTrue(route['SIMULATED'] and route['TEST_ONLY'])
        self.assertEqual(route['vehicleId'],'FOD-102')
        points=route['lines'][0]['points']
        self.assertEqual([(p['lat'],p['lon']) for p in points],
                         [(p['lat'],p['lon']) for p in metadata['vertices']])
        self.assertEqual([(p['x'],p['y']) for p in points],
                         [(0.,0.),(60.,0.),(60.,30.),(0.,30.),(0.,0.)])

    def test_rectangle_changes_position_and_closes(self):
        clock=[0.]
        state=SimulatedVehicleState('FOD-102','DEMO-TEST',lambda:clock[0])
        first=state.snapshot()
        clock[0]=30
        moved=state.snapshot()
        self.assertGreater(moved['longitude'],first['longitude'])
        self.assertEqual(moved['latitude'],first['latitude'])
        clock[0]=75
        self.assertGreater(state.snapshot()['latitude'],first['latitude'])
        clock[0]=180
        loop=state.snapshot()
        self.assertAlmostEqual(loop['latitude'],first['latitude'])
        self.assertAlmostEqual(loop['longitude'],first['longitude'])

    def test_simulated_packet_is_named_and_explicitly_marked(self):
        state=SimulatedVehicleState('FOD-102','DEMO-TEST')
        packet=make_heartbeat(state.snapshot())
        self.assertTrue(packet['SIMULATED'])
        self.assertTrue(packet['TEST_ONLY'])
        self.assertEqual(packet['NAME'],'回收车')
        self.assertEqual(packet['DATA'][0]['DEVICE'],'FOD-102')
        self.assertEqual(packet['DATA'][0]['POSITION_SOURCE'],'SIMULATED')
        self.assertEqual(packet['DATA'][0]['TEST_ID'],'DEMO-TEST')
        self.assertEqual(packet['DATA'][0]['ERRORCODE'],0)
        self.assertEqual(packet['DATA'][0]['SOC'],100.)

    def test_legacy_wire_profile_preserves_yesterdays_body_schema(self):
        state=SimulatedVehicleState('FOD-102','DEMO-TEST',wire_profile='legacy_20261103')
        data=state.snapshot()
        self.assertTrue(data['simulated'])
        packet=make_heartbeat(data)
        self.assertEqual(set(packet),{'CMD','DATA','CHECK','RESERVED'})
        self.assertEqual(set(packet['DATA'][0]),{'timestamp','localtimestamp','DEVICE','LON','LAT',
            'COURSE_ANGLE','ROLL','PITCH','STATUS','ERRORCODE','SPEED','MODE','SOC'})
        self.assertEqual(packet['DATA'][0]['ERRORCODE'],0)
        route=make_simulated_route(state.metadata())
        self.assertEqual(set(route),{'lines'})
        self.assertEqual(set(route['lines'][0]),{'id','points'})


if __name__=='__main__':unittest.main()
