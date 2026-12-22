#!/usr/bin/env python3
"""Gaussian Soft-NMS contract and saved real-BPU parity checks, without SSH."""
import copy
import importlib.util
import json
import math
from pathlib import Path
import sys
import tempfile
import unittest
from unittest import mock

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT/'distribution/j6m_bpu_navigation'))
from surround.class_postprocess import apply_class_soft_nms

EXPERIMENT = ROOT/'runtime/fcos_next_20261109/soft_nms'
RAW = ROOT/'runtime/fcos_lowcost_20261109/leaf_raw_decode/max1000_gate0p05/predictions.json'
ANNOTATIONS = ROOT/'runtime/fcos_lowcost_20261109/leaf_tensors/instances_subset.json'
CONFIG = {'leaf': {'sigma': .5, 'score_floor': .05}}


def detection(name, score, box, class_name='leaf', class_id=2):
    return dict(identifier=name, class_id=class_id, class_name=class_name,
                confidence=score, bbox=box, is_trash=class_name!='person')


def module(name, path):
    spec=importlib.util.spec_from_file_location(name,path)
    result=importlib.util.module_from_spec(spec)
    spec.loader.exec_module(result)
    return result


class SoftPostprocessContractTest(unittest.TestCase):
    def test_no_configuration_preserves_original_objects(self):
        values=[detection('a',.8,[0,0,10,10]),detection('b',.7,[0,0,10,10])]
        for config in (None,{}):
            result=apply_class_soft_nms(values,config)
            self.assertEqual(result,values)
            self.assertTrue(all(a is b for a,b in zip(result,values)))

    def test_selected_copy_ties_floor_and_other_class_identity(self):
        values=[detection('first',.8,[0,0,10,10]),
                detection('person',.9,[0,0,10,10],'person',5),
                detection('second',.8,[0,0,10,10]),
                detection('below_floor',.1,[0,0,10,10])]
        original=copy.deepcopy(values)
        result=apply_class_soft_nms(values,CONFIG)
        self.assertEqual([d['identifier'] for d in result],['first','person','second'])
        self.assertEqual(result[0]['confidence'],.8)
        self.assertNotIn('soft_nms_input_confidence',result[0])
        self.assertAlmostEqual(result[2]['confidence'],.8*math.exp(-2),places=15)
        self.assertEqual(result[2]['soft_nms_input_confidence'],.8)
        self.assertIsNot(result[0],values[0])
        self.assertIs(result[1],values[1])
        self.assertFalse(result[1]['is_trash'])
        self.assertEqual(values,original)
        # Same name with a different class ID still cannot be decayed together.
        separated=[detection('a',.8,[0,0,10,10]),
                   detection('b',.7,[0,0,10,10],class_id=3)]
        self.assertEqual(apply_class_soft_nms(separated,CONFIG),separated)

    def test_current_scores_are_reranked_between_selections(self):
        values=[detection('a',.9,[0,0,10,10]),detection('b',.85,[5,0,15,10]),
                detection('c',.8,[10,0,20,10])]
        result=apply_class_soft_nms(values,CONFIG)
        self.assertEqual([d['identifier'] for d in result],['a','b','c'])
        self.assertEqual(result[2]['confidence'],.8)
        self.assertAlmostEqual(result[1]['confidence'],.85*math.exp(-4/9),places=15)
        self.assertEqual(result[1]['soft_nms_input_confidence'],.85)

    def test_original_score_marker_is_not_overwritten(self):
        values=[detection('a',.9,[0,0,10,10]),detection('b',.8,[0,0,10,10])]
        values[1]['soft_nms_input_confidence']=.95
        result=apply_class_soft_nms(values,CONFIG)
        self.assertEqual(result[1]['soft_nms_input_confidence'],.95)

    def test_settings_reject_invalid_numbers_and_unknown_fields(self):
        configs=[[],{'leaf':None},{'leaf':{}},{'leaf':{'sigma':.5,'sigam':.5}},
                 {'leaf':{'sigma':.5,'method':'gaussian'}},{'':{'sigma':.5}}]
        configs += [{'leaf':{'sigma':value}} for value in (0,-1,float('nan'),float('inf'),True,None)]
        configs += [{'leaf':{'sigma':.5,'score_floor':value}}
                    for value in (0,-1,1.1,float('nan'),float('inf'),True,None)]
        for config in configs:
            with self.subTest(config=config),self.assertRaises(ValueError):
                apply_class_soft_nms([],config)
        self.assertEqual(apply_class_soft_nms([],{'leaf':{'sigma':.5}}),[])


class SoftAdapterCompatibilityTest(unittest.TestCase):
    @staticmethod
    def profile():
        classes=['cigarette','paper','leaf','stone','bottle','person']
        return {
            'active_model':'trained_selftest6','active_classes':dict(enumerate(classes)),
            'required_classes':classes,'trash_classes':classes[:5],'cleaning_classes':classes[:5],
            'confidence':.4,
            'class_confidence_thresholds':{'leaf':.318,'stone':.58,'person':.512},
            'class_nms_iou':{'stone':.3},'class_soft_nms':copy.deepcopy(CONFIG),
            'deployment':{'model_sha256':'fefcced06d575f0a9539b2632e47e8519c4b616a41175c9420c92e0ec67b626a'},
        }

    @staticmethod
    def fake_transport_init(instance,confidence=.25,log_path=None):
        instance.confidence=confidence
        instance.metadata={}
        instance.process=None
        instance.log=None

    def test_real_adapter_requests_low_floor_and_filters_decayed_scores(self):
        from surround import image_detector
        profile=self.profile()
        # IoU=3/7 between the leaves. The second leaf decays from .5 to
        # approximately .3463, which must survive the new .318 operating point.
        boxes=[[0,0,10,10,.8,2],[0,0,10,10,.9,5],[4,0,14,10,.5,2],
               [100,0,110,10,.7,3],[100,0,110,10,.65,3]]
        with tempfile.TemporaryDirectory(prefix='fcos-soft-adapter-') as temporary:
            path=Path(temporary)/'profile.json';path.write_text(json.dumps(profile))
            with mock.patch.object(image_detector.BpuViewsDetector,'__init__',autospec=True,
                                   side_effect=self.fake_transport_init) as transport, \
                    mock.patch.object(image_detector.subprocess,'check_output',
                                      side_effect=AssertionError('Test must not start SSH')) as ssh:
                detector=image_detector.SelftestFcosViewsDetector(profile_path=path)
                actual=detector.convert_boxes(boxes)
                self.assertEqual([d['class_name'] for d in actual],['leaf','person','leaf','stone'])
                decayed=.5*math.exp(-((3/7)**2)/.5)
                self.assertEqual(actual[2]['confidence'],decayed)
                self.assertGreaterEqual(actual[2]['confidence'],.318)
                self.assertLess(actual[2]['confidence'],.4)
                self.assertEqual(actual[2]['soft_nms_input_confidence'],.5)
                self.assertEqual(actual[1],{'class_id':5,'class_name':'person','confidence':.9,'bbox':[0,0,10,10]})
                self.assertNotIn('person',detector.cleaning_classes)
                self.assertEqual(detector.confidence,.318)
                self.assertEqual(transport.call_args.kwargs['confidence'],.318)
                self.assertEqual(detector.metadata['request_confidence'],.318)
                self.assertEqual(detector.metadata['class_soft_nms'],CONFIG)
                self.assertEqual(detector.metadata['class_nms_iou'],{'stone':.3})
                self.assertIn('Gaussian-decayed',detector.metadata['soft_nms_confidence_semantics'])
                self.assertIn('after decay',detector.metadata['soft_nms_confidence_semantics'])
                ssh.assert_not_called()

    def test_conflicting_or_unknown_class_fails_before_transport(self):
        from surround import image_detector
        conflict=self.profile();conflict['class_nms_iou']['leaf']=.4
        unknown=self.profile();unknown['class_soft_nms']={'unknown_class':{'sigma':.5,'score_floor':.05}}
        for profile,message in [(conflict,'not both'),(unknown,'Soft-NMS settings must match')]:
            with self.subTest(message=message),tempfile.TemporaryDirectory(prefix='fcos-soft-adapter-') as temporary:
                path=Path(temporary)/'profile.json';path.write_text(json.dumps(profile))
                with mock.patch.object(image_detector.BpuViewsDetector,'__init__',autospec=True,
                                       side_effect=self.fake_transport_init) as transport, \
                        mock.patch.object(image_detector.subprocess,'check_output',
                                          side_effect=AssertionError('Test must not start SSH')) as ssh:
                    with self.assertRaisesRegex(ValueError,message):
                        image_detector.SelftestFcosViewsDetector(profile_path=path)
                    transport.assert_not_called()
                    ssh.assert_not_called()


@unittest.skipUnless(RAW.is_file() and ANNOTATIONS.is_file() and
                     (EXPERIMENT/'results/gaussian_0p5/predictions.json').is_file(),
                     'Private real-BPU leaf corpus is absent')
class RealBpuSoftParityTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.prototype=module('soft_nms_frozen_prototype',EXPERIMENT/'evaluate_soft_nms.py')
        cls.score=module('soft_nms_retest_score',ROOT/'runtime/fcos_retest_20261109/score_results.py')
        cls.source=json.loads(RAW.read_text())
        cls.frozen=json.loads((EXPERIMENT/'results/gaussian_0p5/predictions.json').read_text())
        cls.expected=json.loads((EXPERIMENT/'results/gaussian_0p5/scores_at_0p4.json').read_text())
        cls.original_rows,_,_=cls.score.load_inputs(ANNOTATIONS,[RAW])

    def test_full_actual_candidate_outputs_equal_frozen_prototype(self):
        self.assertEqual(len(self.source['images']),24)
        for source,frozen in zip(self.source['images'],self.frozen['images']):
            self.assertEqual(source['image_id'],frozen['image_id'])
            original=copy.deepcopy(source['detections'])
            inputs=[dict(copy.deepcopy(d),bbox=copy.deepcopy(d['bbox_xyxy'])) for d in original]
            before=copy.deepcopy(inputs)
            actual=apply_class_soft_nms(inputs,CONFIG)
            raw_actual=[{k:v for k,v in d.items() if k!='bbox'} for d in actual]
            self.assertEqual(raw_actual,self.prototype.postprocess_leaf(original,'gaussian',.5))
            self.assertEqual(raw_actual,frozen['detections'])
            self.assertEqual(inputs,before)
            nonleaf_before=[d for d in inputs if d['class_id']!=2]
            nonleaf_after=[d for d in actual if d['class_id']!=2]
            self.assertEqual(nonleaf_before,nonleaf_after)
            self.assertTrue(all(a is b for a,b in zip(nonleaf_before,nonleaf_after)))
            self.assertTrue(all(d['is_trash'] is False for d in nonleaf_after if d['class_id']==5))

    def test_actual_full_and_worker_cap100_operating_points(self):
        for cap in (None,100):
            rows=copy.deepcopy(self.original_rows)
            by_id={r['image_id']:r for r in self.source['images']}
            for row in rows:
                raw=by_id[row['image']['id']]['detections']
                if cap is not None:
                    raw=sorted([d for d in raw if d['confidence']>=.318],key=lambda d:-d['confidence'])[:cap]
                inputs=[dict(d,bbox=d['bbox_xyxy']) for d in raw]
                actual=apply_class_soft_nms(inputs,CONFIG)
                row['predictions']=[dict(index=i,class_id=d['class_id'],confidence=d['confidence'],bbox=d['bbox'])
                                    for i,d in enumerate(actual)]
            thresholds=dict(self.source['production_class_confidence_thresholds'],leaf=.318)
            measured=self.score.score_group(rows,thresholds)['per_class']['leaf']
            with self.subTest(cap=cap):
                self.assertEqual((measured['tp'],measured['fp'],measured['fn']),(199,22,48))
                if cap is None:
                    self.assertEqual(measured['ap50'],self.expected['per_class']['leaf']['ap50'])


if __name__=='__main__':
    unittest.main(verbosity=2)
