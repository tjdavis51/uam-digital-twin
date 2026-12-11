"""Measure token proximity from the raw Z-up mocap pose."""
import math

from mocap_bridge import convert, rotate


def token_face_lab(position, orientation, body_to_marker, token_offset):
    # use the raw published pivot and the absolute lab origin used to survey the tile
    # the bridge's aircraft-reference correction would shift this offset twice
    pivot, body_orientation = convert(position, orientation, (0., 0., 0.),
                                      body_to_marker, (0., 0., 0.))
    offset = rotate(body_orientation, token_offset)
    return tuple(p + d for p, d in zip(pivot, offset))


class ContactProbe:
    def __init__(self, settings):
        self.settings = settings
        self.reset()

    def reset(self):
        self.previous_gap = None
        self.last_stamp_ns = None
        self.closest_gap = None
        self.triggered = False
        self.samples = 0

    def observe(self, token, stamp_ns):
        # skip repeated samples; a long gap breaks the crossing history
        if self.last_stamp_ns is not None:
            interval = (stamp_ns - self.last_stamp_ns) / 1e9
            if interval <= 0.:
                return
            if interval > self.settings['max_pose_age_s']:
                self.previous_gap = None
        self.last_stamp_ns = stamp_ns
        self.samples += 1
        center = self.settings['target_center_lab_m']
        gap, lateral, vertical = (center[0] - token[0], token[1] - center[1], token[2] - center[2])
        inside = (abs(lateral) <= self.settings['width_m'] / 2 and
                  abs(vertical) <= self.settings['height_m'] / 2)
        if inside and (self.closest_gap is None or gap < self.closest_gap):
            self.closest_gap = gap
        threshold = self.settings['trigger_gap_m']
        # count one inbound crossing while aligned with the usable tile
        crossed = (not self.triggered and inside and self.previous_gap is not None and
                   self.previous_gap > threshold >= gap)
        self.previous_gap = gap
        if crossed:
            self.triggered = True
            return dict(stamp_ns=stamp_ns, gap_m=gap, lateral_m=lateral, vertical_m=vertical)


def pose_is_fresh(stamp_ns, now_ns, max_age_s):
    return stamp_ns > 0 and 0 <= (now_ns - stamp_ns) / 1e9 <= max_age_s


def validate_contact_probe(settings):
    vectors = ('token_offset_body_frd_m', 'target_center_lab_m')
    scalars = ('width_m', 'height_m', 'max_pose_age_s', 'trigger_gap_m')
    required = set(vectors + scalars)
    if not isinstance(settings, dict) or not required <= set(settings) <= required | {'active_retreat'}:
        raise ValueError('contact_probe requires token offset, target center, tile size, pose age and trigger gap')
    if type(settings.get('active_retreat', False)) is not bool:
        raise ValueError('contact_probe.active_retreat must be boolean')

    def finite(value):
        return type(value) in (int, float) and math.isfinite(value)

    for key in vectors:
        value = settings[key]
        if not isinstance(value, list) or len(value) != 3 or not all(map(finite, value)):
            raise ValueError(f'contact_probe.{key} must contain three finite numbers')
    for key in scalars:
        value = settings[key]
        if not finite(value) or value < 0 or (key != 'trigger_gap_m' and value == 0):
            raise ValueError(f'contact_probe.{key} must be finite and positive (gap may be zero)')
