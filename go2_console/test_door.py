import json
from pathlib import Path
import struct
from types import SimpleNamespace
import unittest

import numpy as np

from door import classify, classify_cabin, validate_cabin_door, validate_door, xyz_view

CONFIG = json.loads((Path(__file__).parent / 'mission.json').read_text())['door']
CABIN_CONFIG = json.loads((Path(__file__).parent / 'mission.json').read_text())['cabin_door']


def cabin_scene(kind, door_m=1.10, slope=0.0, c=CABIN_CONFIG):
    """Synthetic Livox scan inside an elevator cabin facing the front car door.

    Generates realistic horizontal geometry (door, cabin walls, tilted floor at
    z_h=-0.44 m, mirror reflections outside the doorway) and pitches into the
    actual tilted `livox_frame` (`pitch_deg`).
    """
    points = []
    # Cabin floor (horizontal z_h = -0.44 m, extends from 0.4 m to 4.5 m in open hallway).
    floor_end = 4.5 if kind == 'open' else door_m
    for x in np.linspace(0.45, floor_end, 35):
        for y in np.linspace(-0.45, 0.45, 9):
            points.append((x, y, -0.44))
    # Cabin side walls at y = +-0.75 m and rear wall/mirror at x = -0.80 m.
    for x in np.linspace(0.20, door_m, 40):
        points.append((x, -0.75, 0.15))
        points.append((x, 0.75, 0.15))
    for y in np.linspace(-0.75, 0.75, 40):
        points.append((-0.80, y, 0.15))
    # Side-wall mirror / stainless reflection far outside |y| > width_m/2.
    for dist in np.linspace(1.2, 3.8, 30):
        points.append((dist, -0.62, 0.45))
        points.append((dist, 0.65, 0.45))
    if kind != 'missing':
        for y in np.linspace(-0.55, 0.55, 220):
            base_x = door_m + slope * y
            if kind == 'closed':
                points.append((base_x, y, 0.18))
            elif kind == 'open':
                if abs(y) <= 0.45:
                    # Opposite hallway wall at 5.2 m across the full open corridor.
                    points.append((5.20, y, 0.22))
                else:
                    points.append((base_x, y, 0.18))
            elif kind == 'partial':
                if 0.0 < y <= 0.45:
                    points.append((5.20, y, 0.22))
                else:
                    points.append((base_x, y, 0.18))
            elif kind == 'person_outside':
                if abs(y) <= 0.45:
                    # Person standing only 0.25 m outside the open door (< depth_gain_m=0.45).
                    points.append((base_x + 0.25, y, 0.20))
                else:
                    points.append((base_x, y, 0.18))
            elif kind == 'blocked':
                if abs(y) <= 0.25:
                    points.append((base_x - 0.30, y, 0.18))
                else:
                    points.append((base_x, y, 0.18))
    arr = np.asarray(points, dtype=float)
    pitch = np.radians(float(c.get('pitch_deg', 12.0)))
    cp, sp = np.cos(pitch), np.sin(pitch)
    # Inverse of horizontalize (x_h = cp*x + sp*z, z_h = -sp*x + cp*z):
    x_raw = cp * arr[:, 0] - sp * arr[:, 2]
    y_raw = arr[:, 1]
    z_raw = sp * arr[:, 0] + cp * arr[:, 2]
    out = np.empty(len(arr), dtype=[('x', '<f4'), ('y', '<f4'), ('z', '<f4')])
    out['x'], out['y'], out['z'] = x_raw, y_raw, z_raw
    return out


def scene(kind, c=CONFIG):
    wall, center = c['distance_m'], c['center_left_m']
    plane = wall + c['recess_m']
    points = []
    for y in np.arange(-1.4, 1.41, .006):
        if abs(y - center) > c['width_m'] / 2:
            points.append((wall, y, .05))
    if kind != 'missing':
        for y in np.linspace(center - .29 * c['width_m'], center + .29 * c['width_m'], 180):
            ratio = 1.
            if kind == 'open' or (kind == 'partial' and y > center):
                # Ray hits a side wall or the rear of the cabin.
                ratio = min(1 + 1.6 / plane, (abs(center) + .85) / max(.01, abs(y)))
            if kind == 'blocked':
                ratio = .60
            points.append((plane * ratio, y * ratio, .10))
    return np.array(points, dtype=[('x', '<f4'), ('y', '<f4'), ('z', '<f4')])


class DoorTests(unittest.TestCase):
    def test_button_position(self):
        c = dict(CONFIG, center_left_m=.8, distance_m=.45)
        for kind in ('open', 'closed'):
            self.assertEqual(classify(scene(kind, c), c)[0], kind.upper())

    def test_head_on(self):
        self.assertEqual(CONFIG['center_left_m'], 0.)
        for distance in (.31, .33, .36, .41):
            c = dict(CONFIG, distance_m=distance)
            for kind in ('open', 'closed'):
                self.assertEqual(classify(scene(kind, c), CONFIG)[0], kind.upper())

    def test_near_panel_without_frame_and_one_sided_opening(self):
        closed = scene('closed')[-180:]
        self.assertEqual(classify(closed, CONFIG)[0], 'CLOSED')
        opened = scene('open')
        one_side = opened[(opened['y'] < 0) | (opened['x'] > .65)]
        self.assertEqual(classify(one_side, CONFIG)[0], 'UNKNOWN')

    def test_dense_scan_with_isolated_outliers(self):
        opened = np.repeat(scene('open'), 8)
        noise = scene('closed')[-180::25]
        self.assertEqual(classify(np.concatenate([opened, noise]), CONFIG)[0], 'OPEN')
        self.assertEqual(classify(np.concatenate([opened, scene('closed')[-180:]]), CONFIG)[0], 'UNKNOWN')

    def test_variable_distance_and_yaw(self):
        for kind in ('open', 'closed'):
            scan = scene(kind, dict(CONFIG, distance_m=.33))
            scan['x'] += scan['y'] * .08
            self.assertEqual(classify(scan, CONFIG)[0], kind.upper())

    def test_partial_or_no_return_or_obstruction(self):
        for kind in ('partial', 'missing', 'blocked'):
            self.assertEqual(classify(scene(kind), CONFIG)[0], 'UNKNOWN', kind)

    def test_no_wall_and_invalid_points(self):
        scan = scene('open')
        scan['x'][scan['x'] < .6] = np.nan
        self.assertEqual(classify(scan, CONFIG)[0], 'UNKNOWN')

    def test_livox_layout_padding_endianness_and_failures(self):
        for order in ('<', '>'):
            msg = SimpleNamespace(header=SimpleNamespace(frame_id='livox_frame'),
                                  fields=[SimpleNamespace(name=k, offset=i * 4, datatype=7, count=1)
                                          for i, k in enumerate('xyz')],
                                  height=2, width=1, point_step=26, row_step=30, is_bigendian=order == '>',
                                  data=struct.pack(order + 'fff18xfff18x', 1, 2, 3, 4, 5, 6))
            self.assertEqual(xyz_view(msg, 'livox_frame')['z'][1, 0], 6)
            with self.assertRaises(ValueError):
                xyz_view(msg, 'map')
            msg.data = msg.data[:-1]
            with self.assertRaises(ValueError):
                xyz_view(msg, 'livox_frame')

    def test_invalid_config(self):
        for key in ('width_m', 'timeout_seconds', 'depth_gain_m'):
            with self.assertRaises(ValueError):
                validate_door(dict(CONFIG, **{key: 0}))

    def test_cabin_closed_self_calibration_and_open_transition(self):
        validate_cabin_door(CABIN_CONFIG)
        for door_m in (0.58, 1.10, 2.05):
            for slope in (0.0, 0.14, -0.12):
                st, _, ref = classify_cabin(cabin_scene('closed', door_m=door_m, slope=slope), CABIN_CONFIG)
                self.assertEqual(st, 'CLOSED')
                self.assertIsNotNone(ref)
                self.assertAlmostEqual(ref[1], door_m, delta=0.05)
                self.assertAlmostEqual(ref[0], slope, delta=0.04)
                st_open, _, _ = classify_cabin(cabin_scene('open', door_m=door_m, slope=slope), CABIN_CONFIG,
                                               reference_plane=ref)
                self.assertEqual(st_open, 'OPEN')

    def test_cabin_door_safety_rejects_partial_blocked_and_person_outside(self):
        st, _, ref = classify_cabin(cabin_scene('closed', door_m=1.10), CABIN_CONFIG)
        self.assertEqual(st, 'CLOSED')
        for kind in ('partial', 'blocked', 'person_outside', 'missing'):
            got, _, _ = classify_cabin(cabin_scene(kind, door_m=1.10), CABIN_CONFIG, reference_plane=ref)
            self.assertEqual(got, 'UNKNOWN', kind)

    def test_cabin_uncalibrated_open_door_reports_open_without_ref_plane(self):
        st, _, ref = classify_cabin(cabin_scene('open', door_m=1.10), CABIN_CONFIG)
        self.assertEqual(st, 'OPEN')
        self.assertIsNone(ref)

    def test_cabin_invalid_config(self):
        for bad in (dict(CABIN_CONFIG, min_door_m=2.0, max_door_m=1.0),
                    dict(CABIN_CONFIG, width_m=0.1),
                    dict(CABIN_CONFIG, open_hold_s=0)):
            with self.assertRaises(ValueError):
                validate_cabin_door(bad)


if __name__ == '__main__':
    unittest.main()
