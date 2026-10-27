#!/usr/bin/env python3
"""Plot a run's convenient CSV view. The ROS bag retains authoritative samples."""
import argparse
import csv
import json
import math
from pathlib import Path


# load one experiment and generate a quick visual tracking check
def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('run_directory', type=Path)
    args = parser.parse_args()

    # convert CSV text into numbers before computing errors
    with (args.run_directory / 'tracking.csv').open() as stream:
        rows = [{key: float(value) for key, value in row.items()} for row in csv.DictReader(stream)]
    if not rows:
        raise SystemExit('No valid controller samples recorded')

    # plot elapsed time while keeping original timestamps in the CSV
    time = [r['time'] - rows[0]['time'] for r in rows]

    # rmse is the square root of the average squared reference-minus-estimate error
    # these latest-sample values are for inspection, not exact sample association
    summary = {'samples': len(rows), 'duration_s': time[-1],
               'tracking_rmse_m': {axis: math.sqrt(sum((r['r'+axis]-r[axis])**2 for r in rows)/len(rows)) for axis in 'xyz'},
               'saturation_fraction': sum(r['saturated'] for r in rows)/len(rows),
               'maximum_sample_gap_s': max((b-a for a,b in zip(time,time[1:])), default=0),
               'note': 'Latest-sample CSV view; use sequence-associated bag data for publication analysis. Not model prediction error.'}
    (args.run_directory / 'summary.json').write_text(json.dumps(summary, indent=2))

    # use a noninteractive backend so plotting also works over SSH
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    # one row per axis, with position on the left and acceleration on the right
    fig, axes = plt.subplots(3, 2, figsize=(11, 8), sharex=True)

    # overlay measured/reference position and requested/limited acceleration
    for index, axis in enumerate('xyz'):
        axes[index,0].plot(time,[r[axis] for r in rows],label='estimated')
        axes[index,0].plot(time,[r['r'+axis] for r in rows],label='reference')
        axes[index,0].set_ylabel(f'{axis} position [m]')
        axes[index,1].plot(time,[r['a'+axis] for r in rows],label='requested')
        axes[index,1].plot(time,[r['la'+axis] for r in rows],label='limited')
        axes[index,1].set_ylabel(f'{axis} acceleration [m/s²]')

    # give every panel consistent labels, legends, and grid lines
    for row in axes:
        for plot in row:
            plot.grid(True)
            plot.legend()
    for plot in axes[-1]:
        plot.set_xlabel('Elapsed time [s]')
    fig.tight_layout()

    # save plots alongside the data so they stay associated with the run
    fig.savefig(args.run_directory / 'tracking.png', dpi=160)
    print(json.dumps(summary, indent=2))


if __name__ == '__main__':
    main()
