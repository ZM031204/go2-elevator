import json
from pathlib import Path
import struct
from types import SimpleNamespace
import unittest

import numpy as np

from door import classify, validate_door, xyz_view

CONFIG = json.loads((Path(__file__).parent / 'mission.json').read_text())['door']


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


if __name__ == '__main__':
    unittest.main()
