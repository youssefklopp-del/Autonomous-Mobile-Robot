#!/usr/bin/env python3
"""Launch and inspect the REAL ROS graph with the SOFTWARE peer. Run on Jazzy."""
import argparse
import json
import os
from pathlib import Path
import signal
import subprocess
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, String
from geometry_msgs.msg import TwistStamped

ROOT = Path(__file__).resolve().parents[1]


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--task', type=int, choices=(1, 2), default=1)
    p.add_argument('--fault', choices=('feedback_loss', 'esp_reboot', 'estop', 'vision_loss'))
    p.add_argument('--timeout', type=float, default=150)
    a = p.parse_args()
    out = ROOT/'validation/ros'; out.mkdir(parents=True, exist_ok=True)
    case = f'task{a.task}_'+(a.fault or 'nominal')
    # Use a dedicated ROS_DOMAIN_ID for this test shell. No physical mode is opened.
    cfg = ROOT/f'integration/system.mock.task{a.task}.json'
    logfile = (out/f'{case}.log').open('w')
    child = subprocess.Popen(['ros2','launch','amr_system','system.launch.py', 'mode:=mock',
                              'config_file:='+str(cfg)], stdout=logfile, stderr=subprocess.STDOUT,
                             start_new_session=True)
    rclpy.init(); node = Node('amr_acceptance_monitor')
    statuses = {'driver': {}, 'control': {}}
    before_enable_motion = []
    commands = []
    state_history = []
    enabled_at = injected_at = None

    def status(which, msg):
        statuses[which] = json.loads(msg.data)
        if which == 'control':
            s = statuses['control']['state']
            if not state_history or state_history[-1] != s:
                state_history.append(s)

    def command(msg):
        pair = (msg.twist.linear.x, msg.twist.angular.z)
        commands.append(pair)
        if enabled_at is None and pair != (0.0, 0.0):
            before_enable_motion.append(pair)

    node.create_subscription(String, '/driver/status', lambda m:status('driver',m), 10)
    node.create_subscription(String, '/control/status', lambda m:status('control',m), 10)
    node.create_subscription(TwistStamped, '/control/cmd_vel', command, 10)
    enable_pub = node.create_publisher(Bool, '/system/enable', 10)
    fault_pub = node.create_publisher(String, '/mock/fault', 10)
    start = time.monotonic()
    passed = False
    try:
        while time.monotonic()-start < a.timeout:
            rclpy.spin_once(node, timeout_sec=.05)
            elapsed = time.monotonic()-start
            if child.poll() is not None:
                raise RuntimeError('Launch exited; inspect '+str(logfile.name))
            if enabled_at is None and elapsed > 2 and statuses['driver'].get('ready') and statuses['control'].get('state') == 'DISARMED':
                enable_pub.publish(Bool(data=True));enabled_at = time.monotonic()
            if a.fault and enabled_at is not None and time.monotonic()-enabled_at > 3 and injected_at is None:
                fault_pub.publish(String(data=a.fault));injected_at = time.monotonic()
            state = statuses['control'].get('state')
            if state == 'FAULT':
                if not a.fault:
                    raise RuntimeError(str(statuses['control']))
                if commands and commands[-1] == (0.0, 0.0):
                    assert time.monotonic()-injected_at < 1.0
                    passed = True;break
            if state == 'COMPLETE':
                assert not a.fault
                assert statuses['control']['lane_changes'] == (2 if a.task==2 else 0)
                assert any(v > 0 for v, w in commands)
                if commands[-1] == (0.0, 0.0):
                    passed = True;break
        assert not before_enable_motion, before_enable_motion
        assert passed, 'Acceptance timed out'
    finally:
        enable_pub.publish(Bool(data=False))
        try:
            os.killpg(child.pid, signal.SIGINT)
            child.wait(timeout=8)
        except subprocess.TimeoutExpired:
            os.killpg(child.pid, signal.SIGTERM)
            child.wait(timeout=3)
        except ProcessLookupError:
            pass
        node.destroy_node();rclpy.shutdown();logfile.close()
        result = dict(case=case, passed=passed, state_history=state_history,
                      statuses=statuses, commands_received=len(commands),
                      evidence='ROS graph + software peer; no camera or hardware')
        (out/f'{case}.json').write_text(json.dumps(result, indent=2)+'\n')
    print('PASS '+case)


if __name__ == '__main__':
    main()
