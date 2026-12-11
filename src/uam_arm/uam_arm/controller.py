"""Small motion supervisor, independent of ROS and the experiment runner."""

from math import isfinite


class ArmController:
    def __init__(self, driver, minimum, maximum, tolerance=0.02, settling_s=0.3):
        if len(minimum) != 3 or len(maximum) != 3:
            raise ValueError('Expected three joint limits')
        if any(not isfinite(lo) or not isfinite(hi) or lo >= hi
               for lo, hi in zip(minimum, maximum)):
            raise ValueError('Joint limits must be finite and ordered')
        if not isfinite(tolerance) or tolerance <= 0 or not isfinite(settling_s) or settling_s <= 0:
            raise ValueError('Tolerance and settling time must be positive')
        self.driver = driver
        self.minimum = list(minimum)
        self.maximum = list(maximum)
        self.tolerance = tolerance
        self.settling_s = settling_s
        self.command_id = ''
        self.seen_ids = set()
        self.state = 'idle'
        self.message = 'Waiting for a command'
        self.positions = [0.0] * 3
        self.target = [0.0] * 3
        self.feedback_valid = False
        self.last_update = None
        self.settled_since = None
        self.deadline = 0.0

    def request(self, command_id, positions, timeout_s, now):
        # reject a new request rather than interrupting a move halfway through
        if self.state in ('moving', 'fault'):
            return False, 'Arm is busy or faulted'
        if not self.feedback_valid or self.last_update is None or now - self.last_update > 0.5:
            return False, 'Fresh feedback is required before moving'
        if not command_id or command_id in self.seen_ids:
            return False, 'Use a new nonempty command id'
        if len(positions) != 3 or any(not isfinite(p) or p < lo or p > hi
                                    for p, lo, hi in zip(positions, self.minimum, self.maximum)):
            return False, 'Requested joint position is outside configured limits'
        if not isfinite(timeout_s) or timeout_s <= self.settling_s:
            return False, 'Timeout must exceed settling time'
        try:
            self.driver.set_joint_positions(positions)
        except Exception as error:
            self.state = 'fault'
            self.message = str(error)
            return False, self.message
        self.command_id = command_id
        self.seen_ids.add(command_id)
        self.target = list(positions)
        self.deadline = now + timeout_s
        self.settled_since = None
        self.state = 'moving'
        self.message = 'Command accepted, waiting for measured positions'
        return True, self.message

    def update(self, now):
        # use monotonic seconds for deadlines, ROS timestamps are only for logging
        dt = 0.0 if self.last_update is None else now - self.last_update
        self.last_update = now
        try:
            self.driver.update(dt)
            positions = self.driver.read_positions()
            if len(positions) != 3 or not all(isfinite(p) for p in positions):
                raise ValueError('Invalid joint feedback')
            self.positions = list(positions)
            self.feedback_valid = True
        except Exception as error:
            self.feedback_valid = False
            if self.state != 'fault':
                self.stop(str(error))
            return
        if self.state != 'moving':
            return
        if now >= self.deadline:
            self.stop('Motion timed out; inspect arm before restarting')
            return
        at_target = all(abs(p - goal) <= self.tolerance for p, goal in zip(self.positions, self.target))
        if not at_target:
            self.settled_since = None
        elif self.settled_since is None:
            self.settled_since = now
        elif now - self.settled_since >= self.settling_s:
            self.state = 'succeeded'
            self.message = 'Measured joint positions settled at target'

    def stop(self, reason):
        self.state = 'fault'
        self.message = reason
        self.driver.hold_present()
