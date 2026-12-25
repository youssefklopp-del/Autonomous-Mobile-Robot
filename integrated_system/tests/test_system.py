"""Behavior tests: sensor-triggered tasks, corruption, outages and actuation gates."""
from dataclasses import replace
import importlib.util
import math
from pathlib import Path
import sys
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT/'ros2_ws/src/amr_system'), str(ROOT/'tools')]
from amr_system.control import Config, Controller, Sensors, Lane
from amr_system.odometry import Geometry, Estimator, wheels
from amr_system.protocol import encode, decode, feedback, Framer
from amr_system.driver import Driver
from amr_system.mock import MockTransport
from offline_demo import run


class TaskBehavior(unittest.TestCase):
    def test_task1_completes(self):
        r = run(1)
        self.assertEqual(r['state'], 'COMPLETE', r)
        self.assertEqual(r['lane_changes'], 0)

    def test_task2_two_sensor_triggered_changes(self):
        r = run(2)
        self.assertEqual(r['state'], 'COMPLETE', r)
        self.assertEqual(r['lane_changes'], 2)
        changes = [x for x in r['transitions'] if x['state']=='CHANGE']
        self.assertEqual(len(changes), 2)
        self.assertTrue(1.5 < changes[0]['x_m'] < 4.0)
        self.assertTrue(5.5 < changes[1]['x_m'] < 8.0)
        self.assertLess(abs(r['final_y_m']), 0.04)

    def test_tape_end_faults_without_blind_finish(self):
        r = run(1, injection='tape_end')
        self.assertEqual(r['state'], 'FAULT', r)

    def test_blind_finish_reaches_task_length(self):
        r = run(1, injection='tape_end', blind_finish=1.3)
        self.assertEqual(r['state'], 'COMPLETE', r)
        self.assertIn('FINISH', [t['state'] for t in r['transitions']])
        self.assertGreater(r['final_x_m'], 9.9)
        self.assertLess(abs(r['final_y_m']), 0.05)

    def test_lane_lost_before_blind_window_still_faults(self):
        r = run(1, injection='vision_loss', blind_finish=1.3)
        self.assertEqual(r['state'], 'FAULT', r)

    def test_one_bad_frame_does_not_fault(self):
        r = run(1, injection='blip')
        self.assertEqual(r['state'], 'COMPLETE', r)

    def test_finish_returns_to_camera_after_tape_gap(self):
        r = run(1, injection='tape_gap', blind_finish=1.3)
        self.assertEqual(r['state'], 'COMPLETE', r)
        self.assertEqual([t['state'] for t in r['transitions']][-2:], ['FINISH', 'COMPLETE'])  # final zone stays blind

    def test_short_tape_gap_is_bridged(self):
        self.assertEqual(run(1, injection='short_gap')['state'], 'FAULT')
        r = run(1, injection='short_gap', gap_bridge=0.25)
        self.assertEqual(r['state'], 'COMPLETE', r)
        self.assertIn('FINISH', [t['state'] for t in r['transitions']])

    def test_long_tape_gap_continues_on_odometry(self):
        # never_stop (requested): with gap bridging on, a long camera gap is driven on odometry, not a fault
        r = run(1, injection='long_gap', gap_bridge=0.25)
        self.assertEqual((r['state'], r['reason']), ('COMPLETE', 'task_complete'), r)
        self.assertIn('FINISH', [t['state'] for t in r['transitions']])

    def test_noisy_observations(self):
        for task in (1, 2):
            r = run(task, disturbance=True)
            self.assertEqual(r['state'], 'COMPLETE', r)

    def test_no_obstacle_means_no_position_triggered_lane_changes(self):
        r = run(2, obstacles=[])
        self.assertEqual(r['lane_changes'], 0)
        self.assertEqual(r['reason'], 'finish_reached_without_two_sensor_triggered_changes')

    def test_moving_obstacles_moves_trigger_positions(self):
        r = run(2, obstacles=[(3.6,0.0),(7.5,0.4)])
        self.assertEqual(r['state'], 'COMPLETE', r)
        changes = [t for t in r['transitions'] if t['state']=='CHANGE']
        self.assertLess(changes[0]['x_m'], 2.4)
        self.assertLess(changes[1]['x_m'], 6.4)

    def test_faults_stop_and_latch(self):
        for fault in ('feedback_loss','esp_reboot','estop','vision_loss'):
            with self.subTest(fault=fault):
                r = run(1, injection=fault)
                self.assertEqual(r['state'], 'FAULT', r)
                self.assertLess(r['elapsed_s'], 3.6)


class GeometryBehavior(unittest.TestCase):
    def test_positive_yaw_means_right_wheel_faster(self):
        l, r = wheels(0.1, 0.3, Geometry())
        self.assertGreater(r, l)

    def test_straight_and_turning_odometry(self):
        g = Geometry(gyro_weight=0.5)
        e = Estimator(g)
        e.update(0, 0, 0, 0)
        ticks = round(g.ticks_per_revolution*0.01/(2*math.pi*g.wheel_radius_m))
        e.update(0.1, ticks, ticks, 0)
        self.assertAlmostEqual(e.x, 0.01, delta=0.0002)
        self.assertAlmostEqual(e.yaw, 0)
        e.update(0.2, ticks-10, ticks+10, 0.14)
        self.assertGreater(e.yaw, 0)
        self.assertRaises(ValueError, e.update, 0.3, 99999999, 99999999, 0)


class ProtocolBehavior(unittest.TestCase):
    def test_crc_and_fragmentation_and_oversize_recovery(self):
        packet = encode(dict(v=1,type='cmd',session='abc',seq=1))
        self.assertEqual(decode(packet)['session'], 'abc')
        self.assertRaises(ValueError, decode, packet.replace(b'abc', b'xyz'))
        framer = Framer()
        self.assertEqual(framer.feed(packet[:5]), [])
        self.assertEqual(framer.feed(packet[5:]), [packet])
        self.assertEqual(framer.feed(b'x'*1500+b'\n'+packet), [packet])
        self.assertRaises(ValueError, encode, dict(v=1, x=float('nan')))

    def test_serial_driver_disarmed_until_explicit_enable(self):
        peer = MockTransport(Geometry())
        d = Driver(peer)
        for n in range(1, 20):
            t = n*0.02;peer.advance(t);d.set_command(0.15, 0.0, t);d.tick(t)
        self.assertTrue(d.ready(t))
        self.assertEqual(peer.x, 0)
        self.assertFalse(peer.last_command['enable'])
        self.assertTrue(d.arm(True, t))
        for n in range(20, 50):
            t = n*0.02;peer.advance(t);d.set_command(0.15, 0, t);d.tick(t)
        self.assertGreater(peer.x, 0.03)
        peer.advance(t+0.3);d.tick(t+0.3)
        self.assertFalse(peer.last_command['enable'])
        self.assertTrue(d.fault)

    def test_physical_gate(self):
        peer = MockTransport(Geometry())
        d = Driver(peer, physical=True, verified=False)
        for n in range(1, 5):
            t=n*.02;peer.advance(t);d.tick(t)
        self.assertFalse(d.arm(True, t))

    def test_replayed_feedback_does_not_keep_link_alive(self):
        peer = MockTransport(Geometry())
        d = Driver(peer)
        for n in range(1, 10):
            t=n*.02;peer.advance(t);d.tick(t)
        raw = peer.read()
        peer.read = lambda: raw
        for n in range(10, 40):
            t=n*.02;peer.advance(t);d.tick(t)
        self.assertFalse(d.ready(t))


class ControlGates(unittest.TestCase):
    def test_bench_cannot_pass_physical_lane_gate(self):
        c = Controller(Config(physical=True))
        c.enable(True, 1.0)
        l = Lane(1.1, 0, True, True, False, .95, 0, 0, .4, .4, 'bench_ground','bench','right')  # t1_tracked: Task 1 asks for the lane under the robot
        self.assertFalse(c.lane_ok(l))
        l = replace(l, control_ready=True, scope='robot',frame='base_link',mount_id='A',mapping_id='B')
        self.assertTrue(c.lane_ok(l))
        self.assertFalse(c.lane_ok(replace(l, lateral=float('nan'))))
        self.assertFalse(c.lane_ok(replace(l, source_age=1.0)))

    def test_invalid_configuration(self):
        for kw in ({'robot_width': .4}, {'obstacle_trigger': .1}, {'speed': float('nan')}, {'task': 3}, {'task': 2, 'ir_min_detection_m': .8}):
            self.assertRaises(ValueError, Config(**kw).validate)

    def test_ir_does_not_claim_a_distance(self):
        peer = MockTransport(Geometry())
        driver = Driver(peer)
        peer.advance(.02);driver.tick(.02)
        peer.advance(.04)
        f = feedback(decode(peer.read()))
        self.assertIsNone(f['front_m'])
        self.assertFalse(f['range_valid'])
        self.assertEqual(f['sensor_kind'], 'ir')
        f['front_m'] = 1.0
        self.assertRaises(ValueError, feedback, f)

    def test_software_peer_requires_esp_command_ttl(self):
        p = MockTransport(Geometry())
        p.write(encode(dict(v=1,type='cmd',session='a',seq=1,enable=True,
                            v_mps=.1,w_radps=0.,ttl_ms=200)))
        p.advance(.1)
        self.assertGreater(p.v, 0)
        for n in range(2, 40):
            p.advance(n*.1)
        self.assertLess(abs(p.v), 1e-6)


if __name__ == '__main__':
    unittest.main()
