import ast
from copy import deepcopy
import json
from pathlib import Path
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET
import cv2 as cv
import numpy as np

ROOT=Path(__file__).resolve().parent
sys.path.insert(0,str(ROOT/'ros2_ws'/'src'/'amr_vision'))
from amr_vision.core import Pipeline,Settings
from amr_vision.cli import scene,synthetic_mapping
from amr_vision.geometry import GroundMapping,build_mapping,transform


def settings(**kwargs):
    return Settings(roi_top=.55,roi_bottom=.92,smoothing_alpha=1,**kwargs)


class PerceptionTests(unittest.TestCase):
    def process(self,image,s=None):
        return Pipeline(s or settings()).process(image,1_000_000_000,1_000_000_000)[0]

    def test_signed_offsets(self):
        for dx in (-40,0,40):
            r=self.process(scene(offset=dx))
            self.assertTrue(r['valid'])
            self.assertAlmostEqual(r['lateral_error_px'],-dx-.5,delta=1)
            self.assertFalse(r['metric_valid']);self.assertFalse(r['control_ready'])

    def test_heading_sign(self):
        self.assertGreater(self.process(scene(tilt=30))['heading_image_rad'],0)
        self.assertLess(self.process(scene(tilt=-30))['heading_image_rad'],0)

    def test_gaps_and_shadow(self):
        for kwargs in ({'gap':True},{'shadow':True}):
            self.assertTrue(self.process(scene(**kwargs))['valid'])

    def test_missing_one_and_ambiguous(self):
        for n in (0,1,3):
            r=self.process(scene(boundaries=n));self.assertFalse(r['valid']);self.assertIsNone(r['lateral_error_px'])

    def test_explicit_lane_selection(self):
        a=self.process(scene(boundaries=3),settings(target_lane='left'))
        b=self.process(scene(boundaries=3),settings(target_lane='right'))
        self.assertTrue(a['valid'] and b['valid'])
        self.assertGreater(a['lateral_error_px'],90);self.assertLess(b['lateral_error_px'],-90)

    def test_target_not_observable(self):
        r=self.process(scene(),settings(target_lane='left'))
        self.assertFalse(r['valid']);self.assertEqual(r['reason'],'target_lane_not_observable')

    def test_otsu_under_dim_illumination(self):
        image=(scene()*.45).astype(np.uint8)
        self.assertTrue(self.process(image,settings(threshold_mode='otsu'))['valid'])

    def test_timeout_and_fresh_recovery(self):
        p=Pipeline(settings());self.assertTrue(p.process(scene(),1_000_000_000,1_000_000_000)[0]['valid'])
        expired=p.timeout(1_000_000_000)
        self.assertFalse(expired['valid']);self.assertIsNone(expired['lateral_error_px'])
        self.assertTrue(p.process(scene(),2_000_000_000,2_000_000_000)[0]['valid'])

    def test_stale_future_and_out_of_order(self):
        self.assertEqual(Pipeline(settings()).process(scene(),1_000_000_000,2_000_000_000)[0]['reason'],'stale_image')
        self.assertEqual(Pipeline(settings()).process(scene(),2_000_000_000,1_000_000_000)[0]['reason'],'future_timestamp')
        p=Pipeline(settings());p.process(scene(),1_000_000_000,1_000_000_000)
        self.assertEqual(p.process(scene(),900_000_000,1_100_000_000)[0]['reason'],'out_of_order_frame')

    def test_simulation_clock_reset(self):
        p=Pipeline(settings());p.process(scene(),10_000_000_000,10_000_000_000)
        self.assertTrue(p.process(scene(),0,0)[0]['valid'])

    def test_invalid_frame_does_not_reuse_previous_error(self):
        p=Pipeline(settings());p.process(scene(offset=40),1_000_000_000,1_000_000_000)
        r=p.process(scene(boundaries=0),1_100_000_000,1_100_000_000)[0]
        self.assertFalse(r['valid']);self.assertIsNone(r['lateral_error_px']);self.assertIsNone(r['heading_error_rad'])

    def test_target_change_resets_smoothing(self):
        s=settings(target_lane='left');s.smoothing_alpha=.1;p=Pipeline(s)
        p.process(scene(boundaries=3),1_000_000_000,1_000_000_000);p.set_target('right')
        r=p.process(scene(boundaries=3),1_100_000_000,1_100_000_000)[0]
        self.assertLess(r['lateral_error_px'],-90)

    def test_json_has_no_nan(self):
        for image in (scene(),scene(boundaries=0)):
            json.dumps(self.process(image),allow_nan=False)

    def test_intrinsic_resolution_guard_and_identity_remap(self):
        with tempfile.TemporaryDirectory() as folder:
            path=Path(folder)/'intrinsics.json'
            path.write_text(json.dumps({'image_size':[640,480],'camera_matrix':[[500,0,320],[0,500,240],[0,0,1]],'distortion_coefficients':[0,0,0,0,0],'calibration_id':'synthetic_intrinsics'}))
            p=Pipeline(settings(intrinsics_file=str(path)))
            np.testing.assert_array_equal(p.preprocess(scene()),scene())
            with self.assertRaisesRegex(ValueError,'intrinsics_resolution_mismatch'):
                p.preprocess(cv.resize(scene(),(320,240)))


class GroundTests(unittest.TestCase):
    def test_mapping_recovers_known_projection(self):
        v=synthetic_mapping();g=GroundMapping(v)
        np.testing.assert_allclose(transform(g.h,[[320,360]]),[[.4,0]],atol=1e-6)

    def test_independent_holdout_error_rejected(self):
        v=deepcopy(synthetic_mapping());v['validation_ground_m'][0][1]+=.05
        with self.assertRaisesRegex(ValueError,'Mapping error'):build_mapping(v)

    def test_reused_fit_point_not_holdout(self):
        v=deepcopy(synthetic_mapping());v['validation_image_px'][0]=v['image_points_px'][0]
        v['validation_ground_m'][0]=v['ground_points_m'][0]
        with self.assertRaisesRegex(ValueError,'Holdout points must differ'):build_mapping(v)

    def test_bench_cannot_claim_base_frame(self):
        v=deepcopy(synthetic_mapping());v.update(scope='bench',frame_id='base_link')
        with self.assertRaisesRegex(ValueError,'cannot claim'):build_mapping(v)

    def test_measured_metrics_and_scope(self):
        with tempfile.TemporaryDirectory() as folder:
            path=Path(folder)/'g.json';path.write_text(json.dumps(synthetic_mapping()))
            s=settings(mount_id='synthetic_mount',ground_file=str(path))
            r=Pipeline(s).process(scene(offset=20),1_000_000_000,1_000_000_000)[0]
            self.assertTrue(r['metric_valid']);self.assertFalse(r['control_ready'])
            self.assertAlmostEqual(r['lateral_error_m'],-.04,delta=.002)
            self.assertAlmostEqual(r['lane_width_m'],.4,delta=.002)
            self.assertEqual(r['frame_id'],'synthetic_ground')

    def test_mount_resolution_and_lookahead_rejected(self):
        with tempfile.TemporaryDirectory() as folder:
            path=Path(folder)/'g.json';path.write_text(json.dumps(synthetic_mapping()))
            for kwargs,expected,image in [({'mount_id':'other'},'ground_mount_id_mismatch',scene()),({'lookahead_m':2.0},'lookahead_not_observed',scene()),({},'ground_resolution_mismatch',cv.resize(scene(),(1280,960)))]:
                s=settings(mount_id='synthetic_mount',ground_file=str(path))
                for k,v in kwargs.items():setattr(s,k,v)
                r=Pipeline(s).process(image,1_000_000_000,1_000_000_000)[0]
                self.assertTrue(r['valid']);self.assertFalse(r['metric_valid']);self.assertEqual(r['metric_reason'],expected)

    def test_template_cannot_be_used_as_calibration(self):
        spec=json.loads((ROOT/'ros2_ws/src/amr_vision/config/ground_points_TEMPLATE.json').read_text())
        with self.assertRaises(ValueError):build_mapping(spec)

    def test_mapping_rejects_pixel_space_and_intrinsic_mismatch(self):
        g=GroundMapping(synthetic_mapping());ys=np.arange(264,442)
        with self.assertRaisesRegex(ValueError,'ground_pixel_space_mismatch'):
            g.measure([0,220],[0,420],ys,settings(mount_id='synthetic_mount'),[640,480],'undistorted','other')
        value=synthetic_mapping();value.update(pixel_space='undistorted',intrinsics_id='expected')
        g=GroundMapping(value)
        with self.assertRaisesRegex(ValueError,'ground_intrinsics_mismatch'):
            g.measure([0,220],[0,420],ys,settings(mount_id='synthetic_mount'),[640,480],'undistorted','other')

    def test_invalid_settings(self):
        for kwargs in ({'roi_top':.9,'roi_bottom':.1},{'timeout_s':0},{'rows':20.5},{'target_lane':'guess'},{'threshold':float('nan')}):
            with self.assertRaises(ValueError):Settings(**kwargs).validate()


class PackagingTests(unittest.TestCase):
    def test_python_and_manifests_parse(self):
        for path in ROOT.rglob('*.py'):ast.parse(path.read_text(encoding='utf-8'),filename=str(path))
        for path in ROOT.rglob('package.xml'):ET.parse(path)

    def test_ros_published_fields_exist_in_message(self):
        # This checks the adapter/schema contract, not ROS middleware execution.
        message=(ROOT/'ros2_ws/src/amr_vision_msgs/msg/LaneEstimate.msg').read_text()
        names={line.split()[1] for line in message.splitlines() if line.strip() and not line.lstrip().startswith('#')}
        expected={'header','published_stamp','image_frame_id','valid','metric_valid','control_ready','reason','metric_reason','confidence','lateral_error_px','sample_row_px','heading_image_rad','lateral_error_m','heading_error_rad','lane_width_m','lookahead_m','processing_ms','source_age_s','boundary_count','boundary_rows','sampled_rows','target_lane','mapping_scope','mapping_id','profile','mount_id','confidence_kind'}
        self.assertEqual(names,expected)


if __name__=='__main__':unittest.main(verbosity=2)
