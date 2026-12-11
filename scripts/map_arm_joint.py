#!/usr/bin/env python3
"""Nudge one AX-12A joint on the bench and record what moved."""
import argparse
import csv
from datetime import datetime
from pathlib import Path
import time


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--servo', type=int, required=True, choices=(7, 16, 19))
    parser.add_argument('--step-rad', type=float, default=.12)
    parser.add_argument('--output', type=Path)
    args = parser.parse_args()
    if not .03 <= args.step_rad <= .20:
        parser.error('--step-rad must be between 0.03 and 0.20')
    joint = (7, 16, 19).index(args.servo)
    output = args.output or Path(f'arm-map-{args.servo}-{datetime.now():%Y%m%d-%H%M%S-%f}.csv')

    import rclpy
    from rclpy.signals import SignalHandlerOptions
    from uam_arm.runner_client import ArmClient

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('arm_joint_mapping')
    arm = ArmClient(node, 'ax12a')
    motion_requested = False

    def wait(predicate, seconds, description):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.05)
            if predicate():
                return
        raise TimeoutError(description)

    def fresh():
        return arm.received_at is not None and time.monotonic() - arm.received_at < .25

    try:
        wait(lambda: arm.client.service_is_ready() and arm.stop_client.service_is_ready() and fresh(),
             10., 'Arm node unavailable')
        arm.check_ready()
        # Check the active node's joint order before naming a physical servo.
        arm.verify_parameters(node, {'servo_ids': [7, 16, 19]}, wait)
        baseline = list(map(float, arm.status.positions_rad))
        if any(abs(p) > .15 for p in baseline):
            raise RuntimeError('Start with all joints near the configured center')

        with output.open('x', newline='') as stream:
            writer = csv.writer(stream)
            writer.writerow(['servo_id', 'step', 'command_7_rad', 'command_16_rad', 'command_19_rad',
                             'measured_7_rad', 'measured_16_rad', 'measured_19_rad', 'observation'])
            writer.writerow([args.servo, 'baseline', *baseline, *baseline, ''])
            stream.flush()
            for label, delta in (('positive', args.step_rad), ('baseline', 0.),
                                 ('negative', -args.step_rad), ('baseline', 0.)):
                goal = baseline.copy()
                goal[joint] += delta
                input(f'Press Enter for servo {args.servo}: {label} step, or Ctrl-C to stop. ')
                wait(fresh, 3., 'Arm feedback is stale')
                motion_requested = True
                arm.move(goal, 5., wait)
                measured = list(map(float, arm.status.positions_rad))
                print(f'Measured [7, 16, 19]: {measured}', flush=True)
                writer.writerow([args.servo, label, *goal, *measured,
                                 input('Which joint moved, and which direction? ')])
                stream.flush()
        print(f'Saved {output.resolve()}')
    except BaseException:
        if motion_requested and rclpy.ok():
            stop = arm.stop()
            if stop is not None:
                rclpy.spin_until_future_complete(node, stop, timeout_sec=1.)
        raise
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
