import copy
import json
from pathlib import Path
import unittest

import numpy as np

from surround.ground_filter import GroundDetectionFilter
from surround.ground_detections import localize_detections
from surround.ground_bev import GroundBev


class GroundFilterTests(unittest.TestCase):
    def setUp(self):
        self.filter = GroundDetectionFilter(Path(__file__).resolve().parents[4] / 'config/bev_ground_filter.json')
        self.meta = dict(camera_image_sizes={'front': [1280,720]},
            projection_intrinsics={'front': [[500,0,640],[0,500,360],[0,0,1]]},
            T_ground_from_upright_optical={'front': [[0,0,1,.96],[-1,0,0,0],[0,-1,0,.32],[0,0,0,1]]},
            x_range_m=[-5.52,6.22], y_range_m=[-5.4,5.4], frame_id='ground')

    def row(self, label, bbox):
        return dict(class_name=label, class_id=1, confidence=.95, bbox=bbox)

    def test_small_floor_piece_is_kept_at_unchanged_metric_position(self):
        rows={'front':[self.row('paper',[625,480,655,500])]}
        kept,rejected=self.filter.filter(self.meta,rows)
        self.assertFalse(rejected)
        before,_=localize_detections(self.meta,rows)
        after,_=localize_detections(self.meta,kept)
        self.assertEqual(before,after)
        self.assertAlmostEqual(after[0]['x'],.96+.32*500/140)

    def test_high_confidence_wall_door_and_large_object_are_rejected(self):
        rows={'front':[self.row('leaf',[430,200,470,220]),
                       self.row('leaf',[505,348,800,413]),
                       self.row('leaf',[100,450,1100,500])]}
        kept,rejected=self.filter.filter(self.meta,rows)
        self.assertFalse(kept['front'])
        self.assertEqual([r['reason'] for r in rejected],
                         ['ray_above_horizon','insufficient_ground_region','implausible_ground_width'])

    def test_standing_bottle_can_cross_horizon_with_visible_ground_contact(self):
        # A 45 cm bottle at 4 m from a level camera 32 cm above the floor.
        rows={'front':[self.row('bottle',[632.5,343.75,647.5,400])]}
        kept,rejected=self.filter.filter(self.meta,rows)
        self.assertFalse(rejected);self.assertEqual(len(kept['front']),1)
        ground,_=localize_detections(self.meta,kept)
        self.assertAlmostEqual(ground[0]['x'],4.96)

    def test_tape_patch_is_too_large_for_a_cigarette_on_the_ground(self):
        rows={'front':[self.row('cigarette',[295,527,343,575]),
                       self.row('cigarette',[620,490,660,500])]}
        kept,rejected=self.filter.filter(self.meta,rows)
        self.assertEqual(len(kept['front']),1)
        self.assertEqual(kept['front'][0],rows['front'][1])
        self.assertEqual(rejected[0]['reason'],'implausible_flat_object_size')

    def test_contact_must_be_visible_and_inside_current_observation_bounds(self):
        rows={'front':[self.row('paper',[630,680,650,720]),
                       self.row('bottle',[630,300,650,380])]}
        kept,rejected=self.filter.filter(self.meta,rows)
        self.assertFalse(kept['front'])
        self.assertEqual([r['reason'] for r in rejected],
                         ['bottom_contact_clipped','outside_ground_region'])

    def test_bound_and_calibration_changes_refresh_preview_region(self):
        a=self.filter.geometry(self.meta,'front')
        self.assertIs(a,self.filter.geometry(self.meta,'front'))
        changed=copy.deepcopy(self.meta);changed['x_range_m'][1]=3.
        b=self.filter.geometry(changed,'front')
        self.assertFalse(np.array_equal(a['valid'],b['valid']))
        changed['projection_intrinsics']['front'][1][2]=300
        c=self.filter.geometry(changed,'front')
        self.assertFalse(np.array_equal(b['valid'],c['valid']))

    def test_all_four_calibrated_cameras_reject_high_objects_and_keep_ground_contacts(self):
        root=Path(__file__).resolve().parents[4]
        bev=GroundBev(json.loads((root/'config/four_camera_bev.json').read_text()))
        meta=dict(frame_id='ground', **bev.config['observation_bounds_m'],
                  camera_image_sizes={n:c['perspective_size'] for n,c in bev.cameras.items()},
                  projection_intrinsics={n:k.tolist() for n,k in bev.intrinsics.items()},
                  T_ground_from_upright_optical={n:t.tolist() for n,t in bev.transforms.items()})
        regions=self.filter.prepare(meta)
        self.assertEqual(set(regions),{'front','left','right','rear'})
        self.assertTrue(all(r['valid_pixels']>0 for r in regions.values()))
        targets={'front':(3.,0.),'left':(0.,3.),'right':(0.,-3.),'rear':(-3.,0.)}
        rows={}
        for name,(x,y) in targets.items():
            uv,depth=bev.project(name,[x,y,0.]);u,v=map(float,uv)
            self.assertGreater(depth,0)
            rows[name]=[self.row('paper',[u-3,v-8,u+3,v]),self.row('paper',[450,10,470,25])]
        kept,rejected=self.filter.filter(meta,rows)
        self.assertEqual(len(rejected),4)
        self.assertTrue(all(r['reason']=='ray_above_horizon' for r in rejected))
        ground,errors=localize_detections(meta,kept)
        self.assertFalse(errors);self.assertEqual(len(ground),4)
        for obj in ground:
            np.testing.assert_allclose([obj['x'],obj['y']],targets[obj['source_cameras'][0]],atol=1e-9)


if __name__ == '__main__':
    unittest.main()
