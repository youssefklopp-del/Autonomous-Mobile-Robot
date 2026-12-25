"""Image-to-metric lane identity checks; requires real OpenCV on the target Pi."""
import importlib.util
from pathlib import Path
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'ros2_ws/src/amr_vision'))
HAS_CV = importlib.util.find_spec('cv2') is not None


@unittest.skipUnless(HAS_CV, 'OpenCV is not installed on this Windows host; run on the Pi')
class TrackedVision(unittest.TestCase):
    def pipeline(self, hint):
        import json
        from amr_vision.core import Pipeline, Settings
        from amr_vision.cli import synthetic_mapping
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        path = Path(folder.name)/'ground.json'
        path.write_text(json.dumps(synthetic_mapping()))
        p = Pipeline(Settings(roi_top=.55, roi_bottom=.92, target_lane='tracked',
                              mount_id='synthetic_mount', ground_file=str(path)))
        p.tracking_hint = hint
        return p

    def test_three_boundaries_follow_pose_prediction(self):
        from amr_vision.cli import scene
        for hint, expected in ((.2, .2), (-.2, -.2)):
            r, _, _ = self.pipeline(hint).process(scene(boundaries=3), 1_000_000_000, 1_000_000_000)
            self.assertTrue(r['metric_valid'], r)
            self.assertAlmostEqual(r['lateral_error_m'], expected, delta=.01)
            self.assertFalse(r['control_ready'])

    def test_two_boundaries_need_matching_prediction(self):
        from amr_vision.cli import scene
        for hint, valid in ((0., True), (None, False)):
            r, _, _ = self.pipeline(hint).process(scene(), 1_000_000_000, 1_000_000_000)
            self.assertEqual(r['valid'], valid, r)
        # single_tape: a prediction one lane over is met by the shared tape (the neighbour lane centre)
        r, _, _ = self.pipeline(.4).process(scene(), 1_000_000_000, 1_000_000_000)
        self.assertEqual(r['metric_reason'], 'single_tape', r)
        self.assertAlmostEqual(r['lateral_error_m'], .4, delta=.02)

    def test_one_boundary_needs_a_prediction(self):
        from amr_vision.cli import scene
        r, _, _ = self.pipeline(None).process(scene(boundaries=1), 1_000_000_000, 1_000_000_000)
        self.assertFalse(r['valid'])
        r, _, _ = self.pipeline(0).process(scene(boundaries=1), 1_000_000_000, 1_000_000_000)
        if r['valid']:
            self.assertEqual(r['metric_reason'], 'single_tape', r)
            self.assertLessEqual(abs(r['lateral_error_m']), .16, r)
