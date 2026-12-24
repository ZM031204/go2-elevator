"""Single-scan elevator doorway geometry. Coordinates in metres, x forward, y left."""
import math

import numpy as np


def validate_door(c):
    for key in ('timeout_seconds', 'yaw_deg', 'distance_m', 'center_left_m',
                'width_m', 'recess_m', 'depth_gain_m'):
        if not math.isfinite(c[key]):
            raise ValueError('Invalid door parameter: ' + key)
    if not (c['timeout_seconds'] > 0 and c['distance_m'] > .15
            and c['width_m'] > .4 and c['recess_m'] >= 0 and c['depth_gain_m'] > .15 and c['frame']):
        raise ValueError('Invalid door configuration')


def xyz_view(msg, frame):
    """Read the actual PointCloud2 layout, including unaligned Livox records and row padding."""
    if msg.header.frame_id != frame:
        raise ValueError('点云坐标系不符: ' + msg.header.frame_id)
    fields = {f.name: f for f in msg.fields}
    offsets = []
    for key in 'xyz':
        f = fields.get(key)
        if f is None or f.datatype != 7 or f.count != 1 or not 0 <= f.offset <= msg.point_step - 4:
            raise ValueError('无有效 FLOAT32 字段: ' + key)
        offsets.append(f.offset)
    if (len(set(offsets)) != 3 or min(msg.width, msg.height) < 1 or msg.row_step < msg.width * msg.point_step
            or len(msg.data) < msg.height * msg.row_step):
        raise ValueError('空帧或点云布局异常')
    dtype = np.dtype(dict(names=list('xyz'), formats=[('>f4' if msg.is_bigendian else '<f4')] * 3,
                          offsets=offsets, itemsize=msg.point_step))
    return np.ndarray((msg.height, msg.width), dtype=dtype, buffer=msg.data,
                      strides=(msg.row_step, msg.point_step))


def wall_line(x, y, c):
    # Fit x = slope*y + intercept outside the opening.
    near = ((np.abs(x - c['distance_m']) <= .24) & (np.abs(y) < 1.8)
            & (np.abs(y - c['center_left_m']) >= c['width_m'] / 2 + .04))
    x, y = x[near], y[near]
    if x.size < 24:
        return None
    # Use medians in lateral strips so dense returns on a button don't dominate.
    strips = np.floor(y / .12).astype(int)
    samples = []
    for strip in np.unique(strips):
        mask = strips == strip
        if mask.sum() >= 4:
            samples.append((np.median(y[mask]), np.median(x[mask])))
    if len(samples) < 4:
        return None
    ys, xs = np.array(samples).T
    if np.ptp(ys) < .36:
        return None
    dy = ys[:, None] - ys
    dx = xs[:, None] - xs
    pairs = dy > .25
    slope = np.median(dx[pairs] / dy[pairs])
    intercept = np.median(xs - slope * ys)
    good = np.abs(xs - slope * ys - intercept) < .05
    if (abs(slope) > .25 or abs(intercept - c['distance_m']) > .23
            or good.sum() < max(4, .65 * len(xs)) or np.ptp(ys[good]) < .36):
        return None
    both_sides = np.any(ys[good] < c['center_left_m']) and np.any(ys[good] > c['center_left_m'])
    return slope, intercept, both_sides


def classify(cloud, c):
    x, y, z = (cloud[k].ravel() for k in 'xyz')
    with np.errstate(invalid='ignore'):
        valid = (np.isfinite(x) & np.isfinite(y) & np.isfinite(z) & (z > -.18) & (z < .65)
                 & (np.abs(x) < 8) & (np.abs(y) < 8))
    x, y = x[valid], y[valid]
    a = math.radians(c['yaw_deg'])
    co, si = math.cos(a), math.sin(a)
    x, y = co * x + si * y, co * y - si * x
    forward = x > .12
    x, y = x[forward], y[forward]
    line = wall_line(x, y, c)
    head_on = abs(c['center_left_m']) <= .1
    if line is None and not head_on:
        return 'UNKNOWN', '按钮墙/门框参照不足，请核对站位、方向和墙距'
    # A close metal door can fill the scan while its jambs are invisible.
    # In that case only allow a strong near-wall result, never an open result.
    slope, wall, both_sides = line if line else (0., c['distance_m'], False)
    plane = wall + c['recess_m']
    # Intersect each measured ray with the expected closed-door plane, not
    # the back wall. This keeps returns from the cabin in their entrance bins.
    depth = x - slope * y
    front = depth > .10
    x, y, depth = x[front], y[front], depth[front]
    lateral = y * (plane / depth) - c['center_left_m']
    gain = (1 - plane / depth) * np.hypot(x, y)
    half = .30 * c['width_m']
    inside = np.abs(lateral) < half
    bins = np.floor(3 * (1 + lateral[inside] / half)).astype(int).clip(0, 5)
    delta = depth[inside] - plane
    total = np.bincount(bins, minlength=6)
    profile = '/'.join('{:.2f}'.format(np.median(delta[bins == i]) + plane) if n else '-'
                       for i, n in enumerate(total))
    near = np.bincount(bins[np.abs(delta) <= .12], minlength=6)
    far = np.bincount(bins[(delta > .16) & (gain[inside] >= c['depth_gain_m'])], minlength=6)
    blocked = np.bincount(bins[delta < -.12], minlength=6)
    solid = (near >= 5) & (near >= .80 * total)
    deep = (far >= 5) & (far >= .85 * total)
    reference = '两侧墙' if both_sides else ('单侧墙' if line else '预设墙距')
    detail = ('{} {:.2f} m，门区 {} 点，门面 {}/6 格，深处 {}/6 格，遮挡 {} 点；右至左中位深度(m) {}'
              .format(reference, wall, total.sum(), solid.sum(), deep.sum(), blocked.sum(), profile))
    if (blocked >= np.maximum(4, .08 * total)).any() or total.sum() < 30:
        return 'UNKNOWN', detail + '，有遮挡或回波不足'
    if (solid.sum() >= 5 and solid[2:4].all() and not deep.any()
            and far.sum() <= max(2, .03 * total.sum())):
        return 'CLOSED', detail
    if head_on and not both_sides:
        return 'UNKNOWN', detail + '，开口缺少双侧门框参照'
    # V5.3 (2026-12-24): 现场门关时深处通常 0/6；门开时常见 4~6/6 深处格。
    # 原规则要求中间 4 格全深且 near 回波极少，实际张开后常因门槛/门框落在
    # 近平面（near[0] 约 12~17 点）而被判 UNKNOWN。改为深处 >=4/6 且无门面
    # 实心格即视为 OPEN；门口两侧参照仍由上面的 head_on/both_sides 检查保留。
    if (deep.sum() >= 4 and deep[1:5].sum() >= 3 and not solid.any()
            and near[1:5].sum() <= max(2, .02 * total.sum())):
        return 'OPEN', detail
    return 'UNKNOWN', detail + '，开口不连续、部分开启或回波不明确'
