"""Translate experiment coordinates once, before launch or planning uses them."""
import copy
import math


def lab_to_project(vector):
    # lab is forward/right/down; the existing project frame is ENU
    # this rotation is its own inverse, so it also converts project back to lab
    if not isinstance(vector, (list, tuple)) or len(vector) != 3 or any(
            isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v)
            for v in vector):
        raise ValueError('frame conversion requires three finite coordinates')
    return [vector[1], vector[0], -vector[2]]


def normalize_experiment(config):
    # never edit the caller's YAML data in place
    if not isinstance(config, dict):
        raise ValueError("Configuration must be a mapping")
    result = copy.deepcopy(config)
    frame = result.get('trajectory_frame')
    if frame not in ('project_enu', 'lab_frd'):
        raise ValueError('trajectory_frame must explicitly be project_enu or lab_frd')
    result['input_trajectory_frame'] = frame
    if frame == 'lab_frd':
        # bounds can be shared or node-specific; transform every complete pair
        for name in ['/**', 'controller', 'command_adapter', 'state_adapter', 'experiment_runner']:
            values = result.get(name, {}).get('ros__parameters', {})
            low, high = values.get('minimum_position_m'), values.get('maximum_position_m')
            if low is None and high is None:
                continue
            a, b = lab_to_project(low), lab_to_project(high)
            if any(x >= y for x, y in zip(low, high)):
                raise ValueError('minimum_position_m must be below maximum_position_m')
            # negating Z exchanges the lower and upper limits
            values['minimum_position_m'] = [a[0], a[1], b[2]]
            values['maximum_position_m'] = [b[0], b[1], a[2]]
        if 'segments' not in result:
            raise ValueError('lab_frd requires the segments format')
        if not isinstance(result['segments'], list):
            raise ValueError('segments must be a list')
        for segment in result['segments']:
            if not isinstance(segment, dict):
                raise ValueError('each segment must be a mapping')
            for name in ('displacement_m', 'turnaround_offset_m'):
                if name in segment:
                    segment[name] = lab_to_project(segment[name])
    result['trajectory_frame'] = 'project_enu'
    return result
