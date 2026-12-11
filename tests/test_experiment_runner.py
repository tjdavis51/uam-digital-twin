"""Sequence planning tests without ROS or an aircraft."""
import copy
import importlib.util
from pathlib import Path
from types import SimpleNamespace
import unittest

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location('runner', ROOT/'scripts/run_experiment.py')
runner = importlib.util.module_from_spec(spec)
spec.loader.exec_module(runner)
from contact_probe import ContactProbe, pose_is_fresh, token_face_lab


class ExperimentTests(unittest.TestCase):
    def setUp(self):
        self.config = runner.load_and_validate_config(ROOT/'experiments/sitl/06_move_xyz.yaml')

    def test_arm_demo_holds_fixed_position_and_keeps_flight_gate(self):
        config = runner.load_and_validate_config(ROOT/'experiments/demo/02_arm_sweep.yaml')
        start = [0., .88, .61]
        plan = runner.resolve_plan(start, config)
        self.assertEqual([s['type'] for s in plan], ['hold', 'arm_move', 'arm_move', 'arm_move'])
        self.assertTrue(all(s['endpoint'] == start for s in plan))
        self.assertEqual([s['positions_rad'] for s in plan[1:]], [[1.56]*3, [1.56, 1.56, -1.5662], [0.]*3])
        config['command_adapter']['ros__parameters']['commissioning_complete'] = False
        with self.assertRaisesRegex(ValueError, 'commissioning'):
            runner.validate_execution(config, 'hardware')
        config['segments'][1]['positions_rad'][0] = 1.57
        with self.assertRaisesRegex(ValueError, 'joint limits'):
            runner.validate_config(config)

    def test_contact_probe_uses_raw_pivot_and_rotates_token_offset(self):
        settings = runner.load_and_validate_config(ROOT/'experiments/demo/01_standoff.yaml')['contact_probe']
        offset = settings['token_offset_body_frd_m']
        alignment = (0., 1., 0., 0.)
        level = token_face_lab((.8822, .0013, .1493), (1., 0., 0., 0.), alignment, offset)
        for actual, expected in zip(level, (1.3578, .0083, -.0812)):
            self.assertAlmostEqual(actual, expected)
        # a published +90 degree yaw sends aircraft forward toward streamed +Y
        half = 2**-.5
        yawed = token_face_lab((0., 0., 0.), (half, 0., 0., half), alignment, offset)
        for actual, expected in zip(yawed, (.0096, -.4756, .0681)):
            self.assertAlmostEqual(actual, expected)

    def test_contact_probe_requires_a_fresh_aligned_inbound_crossing(self):
        settings = runner.load_and_validate_config(ROOT/'experiments/demo/01_standoff.yaml')['contact_probe']
        self.assertTrue(settings['active_retreat'])
        self.assertEqual(settings['trigger_gap_m'], .09)
        settings['trigger_gap_m'] = .01
        probe = ContactProbe(settings)
        x, y, z = settings['target_center_lab_m']
        self.assertFalse(pose_is_fresh(1_000_000_000, 1_120_000_000, .1))
        self.assertFalse(pose_is_fresh(1_000_000_000, 990_000_000, .1))
        self.assertTrue(pose_is_fresh(1_000_000_000, 1_020_000_000, .1))
        self.assertIsNone(probe.observe((x-.02, y, z), 1_000_000_000))
        self.assertIsNone(probe.observe((x-.005, y+.2, z), 1_020_000_000))
        self.assertIsNone(probe.observe((x-.005, y, z), 1_040_000_000))
        self.assertIsNone(probe.observe((x-.02, y, z), 1_060_000_000))
        self.assertIsNone(probe.observe((x-.005, y, z), 1_200_000_000))
        self.assertIsNone(probe.observe((x-.02, y, z), 1_220_000_000))
        self.assertIsNone(probe.observe((x-.005, y, z), 1_220_000_000))
        crossing = probe.observe((x-.005, y, z), 1_240_000_000)
        self.assertAlmostEqual(crossing['gap_m'], .005)
        probe.observe((x-.02, y, z), 1_260_000_000)
        self.assertIsNone(probe.observe((x-.005, y, z), 1_280_000_000))

    def test_approach_retreat_plan(self):
        config = runner.load_and_validate_config(ROOT/'experiments/demo/01_standoff.yaml')
        segments = runner.resolve_plan([0., .878, .609], config)
        maneuver = segments[3]
        self.assertEqual(maneuver['type'], 'approach_retreat')
        self.assertEqual(maneuver['duration_s'], 14.)
        self.assertEqual(maneuver['start'], maneuver['endpoint'])
        self.assertAlmostEqual(maneuver['turnaround'][1] - maneuver['start'][1], .15)
        self.assertAlmostEqual(segments[-1]['endpoint'][1], .878)
        with self.assertRaisesRegex(ValueError, 'outside configured bounds'):
            runner.resolve_plan([0., 1.15, .609], config)
        config['segments'][3]['retreat_duration_s'] = .01
        with self.assertRaisesRegex(ValueError, 'speed or acceleration'):
            runner.validate_config(config)

    def test_lab_frame_conversion(self):
        raw = copy.deepcopy(self.config)
        raw['trajectory_frame'] = 'lab_frd'
        raw['/**']['ros__parameters']['minimum_position_m'] = [-1., -2., -3.]
        raw['/**']['ros__parameters']['maximum_position_m'] = [4., 5., 6.]
        raw['segments'] = [{'type': 'smooth_move', 'duration_s': 6.,
                            'displacement_m': [.2, .1, -.1]}]
        normalized = runner.normalize_experiment(raw)
        self.assertEqual(normalized['segments'][0]['displacement_m'], [.1, .2, .1])
        common = normalized['/**']['ros__parameters']
        self.assertEqual(common['minimum_position_m'], [-2., -1., -6.])
        self.assertEqual(common['maximum_position_m'], [5., 4., 3.])
        plan = runner.resolve_plan([0., 0., 0.], normalized)
        self.assertEqual(plan[0]['lab_endpoint'], [.2, .1, -.1])
        self.assertEqual(raw['segments'][0]['displacement_m'], [.2, .1, -.1])
        for frame in [None, 'ned', True]:
            raw['trajectory_frame'] = frame
            with self.assertRaises(ValueError):
                runner.normalize_experiment(raw)

    def test_hardware_lab_bounds_preserve_workspace(self):
        config = runner.load_and_validate_config(ROOT/'experiments/hardware/02_move_x.yaml')
        self.assertEqual(config['input_trajectory_frame'], 'lab_frd')
        self.assertEqual(config['/**']['ros__parameters']['minimum_position_m'],
                         [-.541891, .392204, -.1])
        self.assertEqual(config['/**']['ros__parameters']['maximum_position_m'],
                         [.458109, 1.392204, 1.])
        self.assertEqual(config['segments'][1]['displacement_m'], [0., .2, -0.])

    def test_tracking_mode_is_explicit(self):
        self.assertEqual(runner.tracking_action(self.config), 'track')
        self.config['tracking_mode'] = 'external_pd'
        runner.validate_config(self.config)
        self.assertEqual(runner.tracking_action(self.config), 'acceleration')
        for bad in [None, 'pid', True]:
            self.config['tracking_mode'] = bad
            with self.assertRaises(ValueError):
                runner.validate_config(self.config)
        self.config['tracking_mode'] = 'px4_tracking'
        self.config['controller']['ros__parameters']['tracking_mode'] = 'external_pd'
        with self.assertRaises(ValueError):
            runner.validate_config(self.config)

    def test_battery_configuration(self):
        settings = self.config['command_adapter']['ros__parameters']
        for key, bad in [('battery_id', True), ('battery_id', 0), ('battery_id', 256),
                         ('battery_timeout_s', 0), ('minimum_battery_remaining', 1.1),
                         ('minimum_battery_remaining', float('nan'))]:
            config = copy.deepcopy(self.config)
            config['command_adapter']['ros__parameters'][key] = bad
            with self.subTest(key=key, bad=bad), self.assertRaises(ValueError):
                runner.validate_config(config)
        b = SimpleNamespace(timestamp=100_000_000, connected=True, is_powering_off=False,
                            faults=0, warning=0, voltage_v=16.0, remaining=.8)
        self.assertEqual(runner.battery_problem(b, .1, 100.1, settings), '')
        self.assertTrue(runner.battery_problem(None, .1, 100.1, settings))
        self.assertTrue(runner.battery_problem(b, 3, 100.1, settings))
        self.assertTrue(runner.battery_problem(b, .1, 103, settings))
        self.assertTrue(runner.battery_problem(b, .1, 99, settings))
        for key, bad in [('warning', 1), ('warning', 3), ('remaining', -1),
                         ('remaining', .24), ('remaining', float('nan')),
                         ('voltage_v', float('nan')), ('faults', 1),
                         ('connected', False), ('is_powering_off', True)]:
            changed = copy.copy(b)
            setattr(changed, key, bad)
            with self.subTest(key=key, bad=bad):
                self.assertTrue(runner.battery_problem(changed, .1, 100.1, settings))

    def test_low_warning_advisory_policy(self):
        settings = self.config['command_adapter']['ros__parameters']
        settings.update(minimum_battery_remaining=.15, abort_on_low_battery_warning=False)
        b = SimpleNamespace(timestamp=100_000_000, connected=True, is_powering_off=False,
                            faults=0, warning=1, voltage_v=16.0, remaining=.15)
        self.assertEqual(runner.battery_problem(b, .1, 100.1, settings), '')
        b.remaining = .149
        self.assertTrue(runner.battery_problem(b, .1, 100.1, settings))
        b.remaining = .8
        for warning in [2, 3, 4, 6, 7, 255]:
            b.warning = warning
            self.assertTrue(runner.battery_problem(b, .1, 100.1, settings))
        b.warning = 1
        self.assertTrue(runner.battery_problem(b, 3, 100.1, settings))
        b.faults = 1
        self.assertTrue(runner.battery_problem(b, .1, 100.1, settings))
        b.faults = 0
        settings['abort_on_low_battery_warning'] = True
        self.assertTrue(runner.battery_problem(b, .1, 100.1, settings))
        settings['abort_on_low_battery_warning'] = 'false'
        with self.assertRaises(ValueError):
            runner.validate_config(self.config)

    def test_charge_warning_policy_keeps_threshold_and_fault_checks(self):
        settings = self.config['command_adapter']['ros__parameters']
        settings.update(minimum_battery_remaining=.15, abort_on_battery_charge_warning=False)
        b = SimpleNamespace(timestamp=100_000_000, connected=True, is_powering_off=False,
                            faults=0, warning=0, voltage_v=16.0, remaining=.20)
        for warning in (1, 2, 3):
            b.warning = warning
            b.remaining = .20
            self.assertEqual(runner.battery_problem(b, .1, 100.1, settings), '')
            b.remaining = .149
            self.assertTrue(runner.battery_problem(b, .1, 100.1, settings))
        b.remaining = .20
        for warning in (4, 6, 7, 255):
            b.warning = warning
            self.assertTrue(runner.battery_problem(b, .1, 100.1, settings))
        b.warning = 2
        self.assertTrue(runner.battery_problem(b, 3, 100.1, settings))
        b.faults = 1
        self.assertTrue(runner.battery_problem(b, .1, 100.1, settings))

    def test_profiles(self):
        for path in list((ROOT/'experiments/sitl').glob('*.yaml')) + list((ROOT/'experiments/hardware').glob('*.yaml')):
            runner.load_and_validate_config(path)

    def test_matching_scenario_series(self):
        paths = sorted((ROOT/'experiments/sitl').glob('*.yaml'))
        self.assertEqual(len(paths), 6)
        for path in paths:
            sim = runner.load_and_validate_config(path)
            hardware = runner.load_and_validate_config(ROOT/'experiments/hardware'/path.name)
            self.assertEqual(sim['segments'], hardware['segments'])

    def test_signed_xyz_and_return(self):
        plan = runner.resolve_plan([0, 0, 1], self.config)
        self.assertEqual(plan[1]['endpoint'], [.1, .2, 1.1])
        self.assertEqual(plan[-1]['endpoint'], [0, 0, 1])

    def test_intermediate_bounds_even_when_final_point_is_inside(self):
        with self.assertRaises(ValueError):
            runner.resolve_plan([0, 4.9, 1], self.config)

    def test_bad_segments(self):
        for segment in [None, {}, {'type':'circle', 'duration_s':2},
                        {'type':'hold', 'duration_s':0},
                        {'type':'hold', 'duration_s':True},
                        {'type':'hold', 'duration_s':float('nan')},
                        {'type':'hold', 'duration_s':1, 'displacement_m':[1,0,0]},
                        {'type':'smooth_move', 'duration_s':2},
                        {'type':'smooth_move', 'duration_s':2, 'displacement_m':[1,0]},
                        {'type':'smooth_move', 'duration_s':2, 'displacement_m':[float('inf'),0,0]}]:
            config = copy.deepcopy(self.config)
            config['segments'] = [segment]
            with self.subTest(segment=segment), self.assertRaises(ValueError):
                runner.validate_config(config)

    def test_vector_limits(self):
        self.config['segments'] = [{'type':'smooth_move','duration_s':1.0,'displacement_m':[1,1,0]}]
        with self.assertRaises(ValueError):
            runner.validate_config(self.config)

    def test_execution_gate(self):
        config = runner.load_and_validate_config(ROOT/'experiments/hardware/02_move_x.yaml')
        config['command_adapter']['ros__parameters']['commissioning_complete'] = False
        with self.assertRaises(ValueError):
            runner.validate_execution(config, 'sitl')
        with self.assertRaises(ValueError):
            runner.validate_execution(config, 'hardware')

    def test_sequence_and_settling(self):
        fake = FakeRunner()
        runner.run_selected_experiment(fake, self.config, [0,0,1], lambda e: None)
        self.assertEqual(len(fake.started), 5)
        self.assertEqual(fake.started[-1]['endpoint'], [0,0,1])
        fake = FakeRunner()
        def fail(*args):
            raise TimeoutError('not settled')
        fake.wait_settled = fail
        with self.assertRaises(TimeoutError):
            runner.run_selected_experiment(fake, self.config, [0,0,1], lambda e: None)
        self.assertEqual(fake.started, [])

    def test_anchor_options(self):
        self.assertFalse(runner.ground_start_enabled(self.config))
        settings = self.config['experiment_runner']['ros__parameters']
        settings['sequence_anchor'] = 'ground_start'
        settings['anchor_alignment_duration_s'] = 4.0
        runner.validate_config(self.config)
        self.assertTrue(runner.ground_start_enabled(self.config))
        for value in ['ground', None, True]:
            settings['sequence_anchor'] = value
            with self.assertRaises(ValueError):
                runner.validate_config(self.config)
        settings['sequence_anchor'] = 'ground_start'
        for value in [0, -1, True, float('nan')]:
            settings['anchor_alignment_duration_s'] = value
            with self.assertRaises(ValueError):
                runner.validate_config(self.config)

    def test_segment_ids_support_alignment_and_numbered_steps(self):
        self.assertEqual(runner.make_segment_id('run', 'ground_alignment'), 'run:ground_alignment')
        self.assertEqual(runner.make_segment_id('run', 0), 'run:1')
        self.assertEqual(runner.make_segment_id('run', 1), 'run:2')
        self.assertNotEqual(runner.make_segment_id('other', 0), runner.make_segment_id('run', 0))

    def test_ground_alignment_preserves_planned_endpoints(self):
        self.config['experiment_runner']['ros__parameters']['sequence_anchor'] = 'ground_start'
        planned_hover = [0.0, 0.0, 1.0]
        # takeoff settles 3 cm too high and drifts horizontally
        fake = FakeRunner()
        fake.reference.position = SimpleNamespace(x=.02, y=-.01, z=1.03)
        runner.align_ground_start(fake, self.config, planned_hover, lambda e: None)
        self.assertEqual(fake.id, 'test:ground_alignment')
        correction = fake.started[0]
        self.assertEqual(correction['type'], 'smooth_move')
        self.assertEqual(correction['endpoint'], planned_hover)
        self.assertEqual(correction['duration_s'], 4.0)
        runner.run_selected_experiment(fake, self.config, planned_hover, lambda e: None)
        self.assertEqual(fake.started[1]['endpoint'], planned_hover)
        self.assertEqual(fake.started[2]['endpoint'], [.1, .2, 1.1])
        self.assertEqual(fake.started[-1]['endpoint'], planned_hover)

    def test_ground_anchor_reset_rejected(self):
        runner.check_anchor_epoch(None, 10)
        runner.check_anchor_epoch(10, 10)
        with self.assertRaises(RuntimeError):
            runner.check_anchor_epoch(10, 11)

    def test_alignment_outside_bounds_is_rejected(self):
        fake = FakeRunner()
        fake.reference.position = SimpleNamespace(x=100, y=0, z=1)
        with self.assertRaises(ValueError):
            runner.align_ground_start(fake, self.config, [0, 0, 1], lambda e: None)
        self.assertEqual(fake.started, [])

    def test_legacy_conversion(self):
        del self.config['segments']
        self.config['controller']['ros__parameters'].update(axis=1, displacement_m=-.2, duration_s=6)
        self.config['experiment_runner']['ros__parameters'].update(experiment_type='smooth_axis', initial_hold_s=3, final_hold_s=3)
        runner.validate_config(self.config)
        self.assertEqual(runner.resolve_plan([0,0,1], self.config)[-1]['endpoint'], [0,-.2,1])


class FakeRunner:
    def __init__(self):
        self.started = []
        self.reference = SimpleNamespace(segment_id='old', segment_complete=True)
    def wait_settled(self, *args):
        pass
    def start_segment(self, segment, index):
        self.started.append(segment)
        self.id = runner.make_segment_id('test', index)
        return self.id
    def wait(self, predicate, *args):
        assert not predicate(), 'old completed reference must not complete a new segment'
        self.reference = SimpleNamespace(segment_id=self.id, segment_complete=False)
        assert not predicate()
        self.reference.segment_complete = True
        assert predicate()


if __name__ == '__main__':
    unittest.main()
