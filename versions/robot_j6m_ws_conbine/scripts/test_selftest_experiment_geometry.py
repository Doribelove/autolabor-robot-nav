"""Metric anchoring, ordered corner guides and updated physical S gates."""
import math
import unittest
from selftest_experiment_geometry import build_plan

class ExperimentGeometryTest(unittest.TestCase):
    def test_measurement_stops_exact_order_and_return(self):
        p=build_plan('3.5');stops=[s for s in p['sections'] if s['stop_required']]
        self.assertEqual([s['target'] for s in stops],[[13.,0.,0.],[26.,2.,math.pi/2],[13.,4.,math.pi],[0.,2.,-math.pi/2]])
        self.assertEqual([s['checkpoint_id'] for s in stops],['P1','P2','P3','P4'])
        for a,b in zip(p['sections'],p['sections'][1:]):
            self.assertGreater(len(a['points']),1);self.assertEqual(a['end_index'],b['start_index']);self.assertEqual(a['points'][-1],b['points'][0])
        self.assertEqual(p['points'][-1][:2],[0.,0.])

    def test_all_modes_share_ordered_stair_detour(self):
        expected=['P1','ARC_IN','P2','TURN','P3','JOIN','P4']
        for mode in ('3.3','3.5','3.9'):
            p=build_plan(mode)
            self.assertEqual([s['guide_id'] for s in p['sections'][:-1]],expected)
            self.assertEqual(p['sections'][3]['target'][:2],[24.,4.])
            self.assertEqual(p['sections'][4]['target'][:2],[13.,4.])
            self.assertEqual(p['sections'][5]['target'][:2],[2.,4.])
            self.assertTrue(p['metadata']['polyline_reference_not_a_steering_command'])
            self.assertFalse(p['metadata']['restore_initial_heading'])
        self.assertEqual(build_plan('3.3')['points'],build_plan('3.9')['points'])

    def test_only_entry_exit_and_straight_s_reference(self):
        p=build_plan('3.9')
        self.assertEqual([g['id'] for g in p['gates']],['S_ENTRY','S_EXIT'])
        self.assertEqual([g['point'] for g in p['gates']],[[13.,4.,math.pi],[2.,4.,math.pi]])
        middle=next(s for s in p['sections'] if s['kind']=='physical_s_transit')
        self.assertTrue(all(abs(q[1]-4.)<1e-12 for q in middle['points']))
        self.assertTrue(all(a[0]>b[0] for a,b in zip(middle['points'],middle['points'][1:])))
        self.assertFalse(p['cones']);self.assertFalse(p['extended_channel_polygon'])
        self.assertFalse(p['metadata']['s_curve']['enabled'])
        self.assertFalse(p['metadata']['injects_costmap_obstacles'])

    def test_p2_to_p3_has_continuous_r2_tangent(self):
        plan=build_plan('3.5')
        arc=plan['sections'][3]['points']
        self.assertEqual(arc[0],[26.,2.,math.pi/2])
        self.assertEqual(arc[-1],[24.,4.,math.pi])
        for a,b in zip(arc,arc[1:]):
            self.assertAlmostEqual(math.hypot(b[0]-24.,b[1]-2.),2.)
            self.assertLessEqual(abs(b[2]-a[2])/math.dist(a[:2],b[:2]),.501)
        self.assertTrue(all(abs(q[1]-4.)<1e-10 and abs(q[2]-math.pi)<1e-10
                            for q in plan['sections'][4]['points']))

    def test_rotated_origin_preserves_all_targets(self):
        origin=(7.,-2.,.63);p=build_plan('3.9',origin);c,s=math.cos(origin[2]),math.sin(origin[2])
        for local,world in zip(build_plan('3.9')['points'],p['points']):
            x,y,yaw=local
            self.assertLess(math.dist(world[:2],(origin[0]+c*x-s*y,origin[1]+s*x+c*y)),1e-10)
        with self.assertRaises(ValueError):build_plan('3.12')
        with self.assertRaises(ValueError):build_plan('3.9',origin=(math.nan,0.,0.))

if __name__=='__main__':unittest.main()
