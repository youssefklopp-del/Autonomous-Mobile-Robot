"""Functional checks with known synthetic inputs; independent of USB hardware."""
import tempfile
import unittest
import argparse
import contextlib
import io
import json
from pathlib import Path
from unittest.mock import patch
import cv2 as cv
import numpy as np
from vision import calibrate_directory, capture, detect_lane, prepare_calibration, road_image, write_json


class VisionTests(unittest.TestCase):
    def test_custom_roi_detects_upper_visible_track_without_forcing_blank_valid(self):
        image = np.full((480,640,3),220,np.uint8)
        cv.line(image,(170,160),(40,280),(15,15,15),8)
        cv.line(image,(470,160),(600,280),(15,15,15),8)
        self.assertFalse(detect_lane(image)[0]['valid'])
        adjusted,_,mask = detect_lane(image,roi_top=0.38,roi_bottom=0.53)
        self.assertTrue(adjusted['valid'])
        self.assertEqual(adjusted['boundary_rows'],16)
        self.assertFalse(np.any(mask[:182]))
        self.assertFalse(np.any(mask[255:]))
        blank = np.full_like(image,220)
        self.assertFalse(detect_lane(blank,roi_top=0.38,roi_bottom=0.53)[0]['valid'])

    def test_invalid_roi_is_rejected(self):
        image = road_image()
        for top,bottom in [(-0.1,0.9),(0.8,0.2),(0.5,1.2),(0.5,0.51),(float('nan'),0.9)]:
            with self.assertRaises(ValueError):
                detect_lane(image,roi_top=top,roi_bottom=bottom)

    def test_camera_disconnect_preserves_summary_and_error(self):
        class Camera:
            def __init__(self):
                self.reads = 0
                self.released = False
            def read(self):
                self.reads += 1
                if self.reads == 1:
                    return True, np.full((480,640,3),200,np.uint8)
                return False, None
            def release(self):
                self.released = True
        camera = Camera()
        with tempfile.TemporaryDirectory() as folder:
            args = argparse.Namespace(out=folder,source='/dev/video0',width=640,height=480,fps=15,headless=True,record=False,seconds=10,every=0)
            with patch('vision.open_source', return_value=(camera,True)), contextlib.redirect_stdout(io.StringIO()):
                with self.assertRaisesRegex(RuntimeError,'Camera read failed'):
                    capture(args)
            summary_path = next(Path(folder).glob('*/summary.json'))
            summary = json.loads(summary_path.read_text())
            self.assertEqual(summary['frames'],1)
            self.assertEqual(summary['actual_size'],[640,480])
            self.assertTrue(camera.released)

    def test_center_and_offset_signs(self):
        for offset in (0,45,-45):
            result,_,_=detect_lane(road_image(offset))
            self.assertTrue(result['valid'])
            self.assertAlmostEqual(result['lateral_error_px'],offset,delta=1.5)
            self.assertFalse(result['metric_valid'])
            self.assertIsNone(result['lateral_error_m'])
            self.assertIsNone(result['heading_error_rad'])

    def test_image_direction_sign(self):
        left,_,_=detect_lane(road_image(tilt=-35))
        right,_,_=detect_lane(road_image(tilt=35))
        self.assertTrue(left['valid'] and right['valid'])
        self.assertGreater(left['heading_image_rad'],0)
        self.assertLess(right['heading_image_rad'],0)

    def test_missing_or_ambiguous_boundaries(self):
        for n in (0,1,3):
            result,_,_=detect_lane(road_image(lines=n))
            self.assertFalse(result['valid'])
            self.assertIsNone(result['lateral_error_px'])

    def test_large_dark_region_is_invalid(self):
        image=road_image()
        image[240:]=30
        self.assertFalse(detect_lane(image)[0]['valid'])

    def test_calibration_rejects_wrong_resolution(self):
        with tempfile.TemporaryDirectory() as directory:
            path=Path(directory)/'camera.json'
            write_json(path,{'image_size':[640,480],'camera_matrix':np.eye(3).tolist(),'distortion_coefficients':[0]*5})
            with self.assertRaisesRegex(ValueError,'size differs'):
                prepare_calibration(path,(720,1280,3))

    def test_calibration_requires_enough_images(self):
        with tempfile.TemporaryDirectory() as directory:
            with self.assertRaisesRegex(ValueError,'Only 0 usable'):
                calibrate_directory(directory,9,6,20)

    def test_calibration_recovers_known_camera(self):
        matrix=np.array([[650.,0,320],[0,650.,240],[0,0,1]])
        board=np.full((700,1000),255,np.uint8)
        for y in range(7):
            for x in range(10):
                if (x+y)%2==0:
                    board[y*100:(y+1)*100,x*100:(x+1)*100]=0
        corners=np.array([[0,0,0],[.2,0,0],[.2,.14,0],[0,.14,0]],np.float32)
        pixels=np.array([[0,0],[999,0],[999,699],[0,699]],np.float32)
        with tempfile.TemporaryDirectory() as directory:
            for i in range(16):
                rotation=np.array([-.25+.1*(i%4),-.3+.2*(i//4),-.1+.06*(i%4)])
                translation=np.array([-.10+.008*(i%4),-.075+.008*(i//4),.48+.035*(i%3)])
                target,_=cv.projectPoints(corners,rotation,translation,matrix,np.zeros(5))
                transform=cv.getPerspectiveTransform(pixels,target.reshape(-1,2))
                image=cv.warpPerspective(board,transform,(640,480),borderValue=180)
                cv.imwrite(str(Path(directory)/f'board_{i:02d}.png'),image)
            result=calibrate_directory(directory,9,6,20)
            recovered=np.array(result['camera_matrix'])
            self.assertLess(abs(recovered[0,0]-650)/650,.05)
            self.assertLess(abs(recovered[1,1]-650)/650,.05)
            self.assertLess(result['rms_reprojection_px'],1.0)


if __name__=='__main__':
    unittest.main(verbosity=2)
