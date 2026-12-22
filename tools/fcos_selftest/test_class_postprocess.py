#!/usr/bin/env python3
"""Verify second NMS against saved real BPU frames and their frozen metrics.

Run from any directory with:
    python3 tools/fcos_selftest/test_class_postprocess.py

The real-data cases use the existing local 20261109 retest artifacts. They are
skipped explicitly if that private corpus is absent from another checkout.
"""

import copy
import importlib.util
import json
from pathlib import Path
import sys
import tempfile
import unittest
from unittest import mock

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'distribution/j6m_bpu_navigation'))
from surround.class_postprocess import apply_class_nms

SOURCE = ROOT / 'runtime/fcos_retest_20261109'
REPORT = ROOT / 'runtime/fcos_lowcost_20261109/thresholds/rounded_candidate_report.json'


def detection(identifier, score, box, name='leaf', class_id=2):
    return {'identifier': identifier, 'class_id': class_id, 'class_name': name,
            'confidence': score, 'bbox': box, 'is_trash': name != 'person'}


class PostprocessContractTest(unittest.TestCase):
    def test_no_configuration_preserves_objects_and_order(self):
        values = [detection('low', .2, [0, 0, 10, 10]),
                  detection('high', .9, [0, 0, 10, 10])]
        for config in (None, {}):
            result = apply_class_nms(values, config)
            self.assertEqual(result, values)
            self.assertTrue(all(a is b for a, b in zip(result, values)))

    def test_score_ties_class_separation_and_input_order(self):
        values = [detection('low_leaf', .2, [0, 0, 10, 10]),
                  detection('person', .8, [0, 0, 10, 10], 'person', 5),
                  detection('first_tie', .9, [0, 0, 10, 10]),
                  detection('second_tie', .9, [0, 0, 10, 10]),
                  detection('stone', .8, [0, 0, 10, 10], 'stone', 3),
                  detection('separate', .7, [100, 0, 110, 10])]
        original = copy.deepcopy(values)
        result = apply_class_nms(values, {'leaf': .4, 'stone': .3})
        self.assertEqual([d['identifier'] for d in result],
                         ['person', 'first_tie', 'stone', 'separate'])
        self.assertEqual(values, original)
        self.assertIs(result[0], values[1])
        self.assertFalse(result[0]['is_trash'])
        # Even inconsistent names must not permit one class ID to suppress another.
        different_ids = [detection('a', .9, [0, 0, 10, 10]),
                         detection('b', .8, [0, 0, 10, 10], class_id=3)]
        self.assertEqual(apply_class_nms(different_ids, {'leaf': .4}), different_ids)

    def test_iou_equal_to_limit_is_not_suppressed(self):
        values = [detection('a', .9, [0, 0, 10, 10]),
                  detection('b', .8, [0, 0, 5, 10])]
        self.assertEqual(len(apply_class_nms(values, {'leaf': .5})), 2)
        self.assertEqual(len(apply_class_nms(values, {'leaf': .49})), 1)

    def test_invalid_iou_configuration_is_explicit(self):
        for invalid in (float('nan'), float('inf'), -.1, 0, 1.1, True, None):
            with self.subTest(invalid=invalid), self.assertRaises(ValueError):
                apply_class_nms([], {'leaf': invalid})


class AdapterCompatibilityTest(unittest.TestCase):
    @staticmethod
    def profile():
        classes=['cigarette','paper','leaf','stone','bottle','person']
        return {
            'active_model':'trained_selftest6',
            'active_classes':dict(enumerate(classes)),
            'required_classes':classes,
            'trash_classes':classes[:5],
            'cleaning_classes':classes[:5],
            'confidence':.4,
            'class_confidence_thresholds':{'leaf':.4,'stone':.58,'person':.512},
            'deployment':{'model_sha256':'fefcced06d575f0a9539b2632e47e8519c4b616a41175c9420c92e0ec67b626a'},
        }

    @staticmethod
    def fake_board_init(instance, confidence=.25, log_path=None):
        # Replace only the transport constructor. Real profile parsing, inherited
        # conversion, per-class filtering and metadata updates remain exercised.
        instance.confidence=confidence
        instance.metadata={}
        instance.process=None
        instance.log=None

    def test_old_and_new_profiles_use_real_adapter_without_ssh(self):
        from surround import image_detector
        old=self.profile()
        new=dict(copy.deepcopy(old),class_nms_iou={'leaf':.4,'stone':.3})
        boxes=[
            [0,0,10,10,.41,2],  # lower-scored overlapping leaf
            [0,0,10,10,.9,5],   # person shares pixels but not suppression
            [0,0,10,10,.8,2],
            [100,0,110,10,.7,3],
            [100,0,110,10,.65,3],
            [200,0,210,10,.57,3],  # existing class threshold still applies
            [0,0,10,10,.6,1],   # unchanged non-target class
        ]
        expected_old=[
            {'class_id':2,'class_name':'leaf','confidence':.41,'bbox':[0,0,10,10]},
            {'class_id':5,'class_name':'person','confidence':.9,'bbox':[0,0,10,10]},
            {'class_id':2,'class_name':'leaf','confidence':.8,'bbox':[0,0,10,10]},
            {'class_id':3,'class_name':'stone','confidence':.7,'bbox':[100,0,110,10]},
            {'class_id':3,'class_name':'stone','confidence':.65,'bbox':[100,0,110,10]},
            {'class_id':1,'class_name':'paper','confidence':.6,'bbox':[0,0,10,10]},
        ]
        with tempfile.TemporaryDirectory(prefix='fcos-class-nms-test-') as temporary:
            old_path=Path(temporary)/'old.json'; new_path=Path(temporary)/'new.json'
            old_path.write_text(json.dumps(old)); new_path.write_text(json.dumps(new))
            with mock.patch.object(image_detector.BpuViewsDetector,'__init__',autospec=True,
                                   side_effect=self.fake_board_init) as board_init, \
                    mock.patch.object(image_detector.subprocess,'check_output',
                                      side_effect=AssertionError('Test must not start SSH')) as ssh:
                before=image_detector.SelftestFcosViewsDetector(profile_path=old_path)
                after=image_detector.SelftestFcosViewsDetector(profile_path=new_path)
                self.assertEqual(before.convert_boxes(boxes),expected_old)
                self.assertEqual(after.convert_boxes(boxes),[expected_old[i] for i in (1,2,3,5)])
                self.assertNotIn('class_nms_iou',before.metadata)
                self.assertEqual(after.metadata['class_nms_iou'],new['class_nms_iou'])
                self.assertEqual(before.confidence,.4)
                self.assertEqual(after.confidence,.4)
                self.assertNotIn('person',after.cleaning_classes)
                self.assertEqual(board_init.call_count,2)
                ssh.assert_not_called()

    def test_unknown_nms_class_is_rejected_before_board_constructor(self):
        from surround import image_detector
        invalid=dict(self.profile(),class_nms_iou={'unknown_class':.4})
        with tempfile.TemporaryDirectory(prefix='fcos-class-nms-test-') as temporary:
            path=Path(temporary)/'invalid.json'
            path.write_text(json.dumps(invalid))
            with mock.patch.object(image_detector.BpuViewsDetector,'__init__',autospec=True,
                                   side_effect=self.fake_board_init) as board_init, \
                    mock.patch.object(image_detector.subprocess,'check_output',
                                      side_effect=AssertionError('Test must not start SSH')) as ssh:
                with self.assertRaisesRegex(ValueError,'Class NMS thresholds must match'):
                    image_detector.SelftestFcosViewsDetector(profile_path=path)
                board_init.assert_not_called()
                ssh.assert_not_called()


@unittest.skipUnless(REPORT.is_file() and (SOURCE/'retest_output/predictions.json').is_file(),
                     'Private 256-frame BPU retest artifacts are not present')
class RealBpuRegressionTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        spec = importlib.util.spec_from_file_location('fcos_retest_scoring', SOURCE/'score_results.py')
        cls.score = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(cls.score)
        cls.reference = json.loads(REPORT.read_text())
        cls.saved = json.loads((SOURCE/'retest_output/predictions.json').read_text())
        cls.rows, _, cls.model_sha = cls.score.load_inputs(SOURCE/'evaluation/instances_all.json',
                                                        [SOURCE/'retest_output/predictions.json'])
        cls.processed = copy.deepcopy(cls.rows)
        cls.by_name = {Path(r['file_name']).name:r for r in cls.saved['images']}
        cls.original_batches = []
        cls.input_batches = []
        cls.result_batches = []
        for row in cls.processed:
            raw = cls.by_name[Path(row['image']['file_name']).name]['detections']
            items = [dict(copy.deepcopy(d), bbox=copy.deepcopy(d['bbox_xyxy'])) for d in raw]
            original = copy.deepcopy(items)
            result = apply_class_nms(items, cls.reference['second_nms_iou_by_class'])
            retained_ids = {id(d) for d in result}
            retained_indices = {i for i,d in enumerate(items) if id(d) in retained_ids}
            row['predictions'] = [p for p in row['predictions'] if p['index'] in retained_indices]
            cls.original_batches.append(original)
            cls.input_batches.append(items)
            cls.result_batches.append(result)

    def test_all_256_frames_untargeted_classes_are_byte_identical(self):
        self.assertEqual(len(self.original_batches), 256)
        self.assertEqual(self.model_sha, self.reference['model_sha256'])
        self.assertEqual(self.score.sha(SOURCE/'retest_output/predictions.json'),
                         self.reference['provenance'][0]['sha256'])
        people = 0
        for original,inputs,result in zip(self.original_batches,self.input_batches,self.result_batches):
            self.assertEqual(inputs,original)
            outside = lambda batch:[d for d in batch if d['class_name'] not in ('leaf','stone')]
            self.assertEqual(json.dumps(outside(original),ensure_ascii=False),
                             json.dumps(outside(result),ensure_ascii=False))
            positions = [next(i for i,d in enumerate(inputs) if d is r) for r in result]
            self.assertEqual(positions,sorted(positions))
            for d in result:
                if d['class_name']=='person':
                    people += 1
                    self.assertFalse(d['is_trash'])
        self.assertGreater(people,0)

    def test_candidate_operating_metrics_and_ap_match_frozen_report(self):
        groups = {
            'val':[r for r in self.processed if r['image']['split']=='val'],
            'test':[r for r in self.processed if r['image']['split']=='test'],
            'main':[r for r in self.processed if r['image']['split']=='test' or
                    (r['image']['split']=='val' and r['image']['supervised_classes']==[2])],
        }
        for name,rows in groups.items():
            actual=self.score.score_group(rows,self.reference['thresholds'])
            expected=self.reference['groups'][name]['candidate']
            with self.subTest(group=name):
                self.assertEqual(actual['per_class'],expected['per_class'])
                self.assertEqual(actual['micro'],expected['micro'])
                self.assertEqual(actual['macro_over_classes_with_gt'],expected['macro_over_classes_with_gt'])
                self.assertEqual(actual['per_image'],expected['per_image'])


if __name__ == '__main__':
    unittest.main(verbosity=2)
