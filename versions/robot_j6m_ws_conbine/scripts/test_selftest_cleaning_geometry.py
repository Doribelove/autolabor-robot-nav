#!/usr/bin/env python3
"""Check physical field dimensions and feasible reference tangents offline."""
from collections import Counter
import math
import unittest

from selftest_cleaning_geometry import build_plan, MINIMUM_TURN_RADIUS_M, PADDED_FOOTPRINT
from rectangle_track_geometry import distances, transform


class FieldGeometry(unittest.TestCase):
    def test_twenty_metre_straight_and_individual_object_counts(self):
        plan = build_plan(); points = plan['points']; layout = plan['layout']
        first_turn = next(p for p in points if p[2] > 1e-9)
        straight = [p for p in points if abs(p[1]) < 1e-9 and abs(p[2]) < 1e-9]
        self.assertAlmostEqual(max(p[0] for p in straight), 24.)
        self.assertGreater(first_turn[0], 24.)
        self.assertEqual(Counter(p['group'] for p in layout),
                         {'regular': 12, 'difficult': 8, 'mixed': 5})
        for side, y in (('L', 1.5), ('R', -1.5)):
            samples = [p for p in layout if p['id'].startswith(side)]
            self.assertEqual(len(samples), 10)
            self.assertTrue(all(p['y'] == y and 2 < p['x'] < 22 for p in samples))
            self.assertTrue(all(abs(b['x']-a['x']-2.) < 1e-9
                                for a,b in zip(samples,samples[1:])))
        self.assertEqual(Counter(p['class_name'] for p in layout if p['group'] != 'mixed'),
                         {'cigarette':4, 'paper':4, 'leaf':4, 'stone':4, 'bottle':4})
        self.assertEqual(len({(p['x'], p['y']) for p in layout}), 25)

    def test_first_pair_is_inside_front_zed_field_at_start(self):
        first = [p for p in build_plan()['layout'] if p['id'] in ('L01','R01')]
        # Independent pinhole calculation from the current front calibration.
        # The older x=2, y=+/-1.5 placement put both first targets outside RGB.
        for item in first:
            forward_from_lens = item['x']-.96
            u = 640.-523.828*item['y']/forward_from_lens
            v = 366.097+523.828*.32/forward_from_lens
            self.assertTrue(0 < u < 1280)
            self.assertTrue(0 < v < 720)

    def test_shared_detour_and_ordered_sections(self):
        from selftest_experiment_geometry import build_plan as experiment_plan
        plan=build_plan();route=plan['points']
        self.assertEqual([list(p) for p in route],experiment_plan('3.3')['points'])
        self.assertEqual(route[0], (0.,0.,0.))
        self.assertEqual(route[-1][:2], route[0][:2])
        self.assertAlmostEqual(route[-1][2], -math.pi/2)
        self.assertTrue(plan['metadata']['polyline_reference_not_a_steering_command'])
        self.assertEqual([s['id'] for s in plan['patrol_sections']],
                         [s['id'] for s in experiment_plan('3.3')['sections']])
        for a,b in zip(route,route[1:]):
            self.assertGreater(math.dist(a[:2],b[:2]),0)
            self.assertLessEqual(math.dist(a[:2],b[:2]),.150001)

    def test_padded_body_remains_inside_four_metre_clear_corridor(self):
        from shapely.geometry import LineString, Polygon
        points = build_plan(step=.03)['points']
        corridor = LineString([(p[0],p[1]) for p in points]).buffer(2., resolution=64)
        for p in points:
            corners = transform([(x,y,0.) for x,y in PADDED_FOOTPRINT],p)
            body = Polygon([(x,y) for x,y,_ in corners])
            self.assertTrue(corridor.covers(body))

    def test_origin_transform_keeps_placement_and_route_consistent(self):
        local = build_plan(); world = build_plan(origin=(10.,-4.,math.pi/2))
        self.assertAlmostEqual(world['points'][0][0],10.)
        self.assertAlmostEqual(world['points'][0][1],-4.)
        for a,b in zip(local['layout'],world['layout']):
            self.assertEqual(a['id'],b['id'])
            self.assertAlmostEqual(b['x'],10.-a['y'])
            self.assertAlmostEqual(b['y'],-4.+a['x'])

    def test_invalid_or_too_short_field_rejected(self):
        for kwargs in ({'length':22.}, {'radius':1.5}, {'width':3.9},
                       {'origin':(0.,float('nan'),0.)}, {'step':0.}):
            with self.assertRaises(ValueError):build_plan(**kwargs)


if __name__ == '__main__':
    unittest.main()
