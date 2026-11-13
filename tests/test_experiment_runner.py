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


class ExperimentTests(unittest.TestCase):
    def setUp(self):
        self.config = runner.load_and_validate_config(ROOT/'experiments/sitl/06_move_xyz.yaml')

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
        self.assertEqual(plan[1]['endpoint'], [.2, .1, 1.1])
        self.assertEqual(plan[-1]['endpoint'], [0, 0, 1])

    def test_intermediate_bounds_even_when_final_point_is_inside(self):
        with self.assertRaises(ValueError):
            runner.resolve_plan([4.9, 0, 1], self.config)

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
        self.id = str(index)
        return self.id
    def wait(self, predicate, *args):
        assert not predicate(), 'old completed reference must not complete a new segment'
        self.reference = SimpleNamespace(segment_id=self.id, segment_complete=False)
        assert not predicate()
        self.reference.segment_complete = True
        assert predicate()


if __name__ == '__main__':
    unittest.main()
