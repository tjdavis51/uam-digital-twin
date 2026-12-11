"""Exercise the plotting CLI with both historical and current recording schemas."""
import csv
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]


class PlotRunTests(unittest.TestCase):
    def test_old_and_new_modes(self):
        for mode in [None, 'external_pd', 'px4_tracking']:
            with self.subTest(mode=mode), tempfile.TemporaryDirectory() as temp:
                path = Path(temp)
                row = {key: 0.0 for key in
                       'time x y z rx ry rz vx vy vz ax ay az lax lay laz saturated'.split()}
                row['segment_id'] = 'example:1'
                if mode is not None:
                    row['tracking_mode'] = mode
                    row.update(correction_x=0, correction_y=0, correction_z=0)
                with (path/'tracking.csv').open('w') as stream:
                    writer = csv.DictWriter(stream, fieldnames=list(row))
                    writer.writeheader()
                    writer.writerow(row)
                    row['time'], row['x'] = .02, .1
                    writer.writerow(row)
                env = dict(os.environ, MPLCONFIGDIR=str(path/'mpl'))
                result = subprocess.run([sys.executable, str(ROOT/'analysis/plot_run.py'), temp],
                                        env=env, capture_output=True, text=True, timeout=30)
                self.assertEqual(result.returncode, 0, result.stderr)
                summary = json.loads((path/'summary.json').read_text())
                self.assertEqual(summary['tracking_mode'], mode or 'external_pd')
                self.assertAlmostEqual(summary['tracking_rmse_m']['x'], .1/(2**.5))
                self.assertGreater((path/'tracking.png').stat().st_size, 1000)


if __name__ == '__main__':
    unittest.main()
