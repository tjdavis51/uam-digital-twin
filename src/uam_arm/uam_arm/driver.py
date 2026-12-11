"""Drivers have no ROS dependency, so their behavior can be tested on the Mac."""

from math import isfinite, pi


class ArmDriver:
    # the node owns one driver, and only this object should own the serial port
    def read_positions(self):
        raise NotImplementedError

    def set_joint_positions(self, positions_rad):
        raise NotImplementedError

    def update(self, elapsed_s):
        # hardware feedback will come from read_positions instead of this mock clock
        pass

    def close(self):
        # closing a connection must not silently disable torque or retract the arm
        pass

    def hold_present(self):
        pass


class MockArmDriver(ArmDriver):
    # this is a software fixture, not a dynamics model of the real arm
    def __init__(self, initial_positions, speed_rad_s):
        if len(initial_positions) != 3 or not all(isfinite(x) for x in initial_positions):
            raise ValueError('Expected three finite starting positions')
        if not isfinite(speed_rad_s) or speed_rad_s <= 0:
            raise ValueError('Speed must be positive and finite')
        self.positions = list(initial_positions)
        self.target = list(initial_positions)
        self.speed = speed_rad_s

    def read_positions(self):
        return list(self.positions)

    def set_joint_positions(self, positions_rad):
        self.target = list(positions_rad)

    def hold_present(self):
        self.target = list(self.positions)

    def update(self, elapsed_s):
        step = self.speed * max(0.0, elapsed_s)
        for i in range(3):
            error = self.target[i] - self.positions[i]
            self.positions[i] += max(-step, min(step, error))


class Ax12aDriver(ArmDriver):
    # reference: ROBOTIS AX-12A control table, protocol 1.0
    PROTOCOL_VERSION = 1.0
    MODEL_NUMBER = 12
    TORQUE_ENABLE = 24
    GOAL_POSITION = 30
    MOVING_SPEED = 32
    PRESENT_POSITION = 36
    POSITION_UNIT = (300 * pi / 180) / 1023
    SPEED_UNIT = .111 * 2 * pi / 60

    def __init__(self, device, servo_ids, baud_rate, minimum, maximum, speed,
                 zero_ticks, directions):
        if not device or len(servo_ids) != 3 or len(set(servo_ids)) != 3 or any(
                type(i) is not int or not 0 <= i <= 253 for i in servo_ids):
            raise ValueError('An explicit serial device and three unique servo IDs are required')
        if (len(zero_ticks) != 3 or any(type(x) is not int or not 0 <= x <= 1023 for x in zero_ticks)
                or len(directions) != 3 or any(type(x) is not int or x not in (-1, 1) for x in directions)):
            raise ValueError('Three servo zeros and directions are required')
        if not isfinite(speed) or not self.SPEED_UNIT <= speed <= 1023 * self.SPEED_UNIT:
            raise ValueError('Speed must map to a nonzero AX-12A joint speed')

        import dynamixel_sdk as sdk

        self.ids = tuple(servo_ids)
        self.zeros = tuple(zero_ticks)
        self.directions = tuple(directions)
        self.speed_ticks = int(speed / self.SPEED_UNIT)
        self.minimum, self.maximum = tuple(minimum), tuple(maximum)
        self.port = sdk.PortHandler(device)
        self.packet = sdk.PacketHandler(self.PROTOCOL_VERSION)
        self.success = sdk.COMM_SUCCESS
        self.initialized = False
        self.angle_limits = []
        try:
            if not self.port.setBaudRate(baud_rate):
                raise RuntimeError(f'Cannot open {device} at {baud_rate} baud')
            self.port.ser.write_timeout = .05
            for servo in self.ids:
                model, result, error = self.packet.ping(self.port, servo)
                self.check(servo, result, error)
                if model != self.MODEL_NUMBER:
                    raise RuntimeError(f'Servo {servo} reported model {model}, expected AX-12A')
                low, high = self.read(servo, 6), self.read(servo, 8)
                if not 0 <= low < high <= 1023:
                    raise RuntimeError(f'Servo {servo} is not in joint mode')
                self.angle_limits.append((low, high))
            self.goal_ticks(self.minimum)
            self.goal_ticks(self.maximum)
        except BaseException:
            self.close()
            raise

    def check(self, servo, result, error):
        if result != self.success or error:
            raise RuntimeError(f'Servo {servo}: {self.packet.getTxRxResult(result)}; '
                               f'{self.packet.getRxPacketError(error) if error else "no device error"}')

    def read(self, servo, address):
        value, result, error = self.packet.read2ByteTxRx(self.port, servo, address)
        self.check(servo, result, error)
        return value

    def write(self, servo, address, value, width=2):
        write = self.packet.write2ByteTxRx if width == 2 else self.packet.write1ByteTxRx
        self.check(servo, *write(self.port, servo, address, value))

    def read_ticks(self):
        ticks = [self.read(servo, self.PRESENT_POSITION) for servo in self.ids]
        if any(not low <= tick <= high for tick, (low, high) in zip(ticks, self.angle_limits)):
            raise RuntimeError('Measured servo position is outside its stored angle limits')
        return ticks

    def read_positions(self):
        return [(tick - zero) * direction * self.POSITION_UNIT
                for tick, zero, direction in zip(self.read_ticks(), self.zeros, self.directions)]

    def goal_ticks(self, positions):
        if len(positions) != 3 or any(not isfinite(p) or not lo <= p <= hi
                                      for p, lo, hi in zip(positions, self.minimum, self.maximum)):
            raise ValueError('Requested joint position is outside configured limits')
        ticks = [round(z + d * p / self.POSITION_UNIT)
                 for p, z, d in zip(positions, self.zeros, self.directions)]
        if any(not low <= tick <= high for tick, (low, high) in zip(ticks, self.angle_limits)):
            raise ValueError('Requested goal is outside the stored AX-12A angle limits')
        return ticks

    def set_joint_positions(self, positions_rad):
        goals = self.goal_ticks(positions_rad)
        try:
            if not self.initialized:
                # preload each present position and nonzero speed before enabling torque
                present = self.read_ticks()
                for servo, tick in zip(self.ids, present):
                    self.write(servo, self.MOVING_SPEED, self.speed_ticks)
                    self.write(servo, self.GOAL_POSITION, tick)
                self.initialized = True
                for servo in self.ids:
                    self.write(servo, self.TORQUE_ENABLE, 1, width=1)
            for servo, goal in zip(self.ids, goals):
                self.write(servo, self.GOAL_POSITION, goal)
        except Exception:
            self.hold_present()
            raise

    def hold_present(self):
        # best effort, including after a partial write; never drop torque in flight
        if self.initialized and self.port.is_open:
            for servo, (low, high) in zip(self.ids, self.angle_limits):
                try:
                    tick = self.read(servo, self.PRESENT_POSITION)
                    if low <= tick <= high:
                        self.write(servo, self.GOAL_POSITION, tick)
                except Exception:
                    continue

    def close(self):
        self.hold_present()
        if self.port.is_open:
            self.port.closePort()
