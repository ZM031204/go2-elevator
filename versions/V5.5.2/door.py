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


def validate_cabin_door(c):
    for key in ('timeout_seconds', 'yaw_deg', 'min_door_m', 'max_door_m',
                'width_m', 'plane_tol_m', 'depth_gain_m', 'closed_hold_s', 'open_hold_s'):
        if not math.isfinite(c[key]):
            raise ValueError('Invalid cabin_door parameter: ' + key)
    for key, default in (('pitch_deg', 12.0), ('z_min_m', -0.05), ('z_max_m', 0.70)):
        val = c.get(key, default)
        if not math.isfinite(val):
            raise ValueError('Invalid cabin_door parameter: ' + key)
    z_min = float(c.get('z_min_m', -0.05))
    z_max = float(c.get('z_max_m', 0.70))
    pitch_deg = float(c.get('pitch_deg', 12.0))
    if not (c['timeout_seconds'] > 0 and 0.15 < c['min_door_m'] < c['max_door_m']
            and c['width_m'] > .3 and c['plane_tol_m'] > .02 and c['depth_gain_m'] > .15
            and c['closed_hold_s'] >= 0 and c['open_hold_s'] > 0 and c['frame']
            and -45.0 <= pitch_deg <= 45.0 and z_min < z_max):
        raise ValueError('Invalid cabin_door configuration')


def _fit_cabin_plane(x, y, bins, c):
    """Fit a flat closed inner car-door plane x = slope*y + intercept across central bins."""
    in_band = (x >= c['min_door_m']) & (x <= c['max_door_m'])
    tol = max(float(c['plane_tol_m']), 0.14)
    xs, ys = [], []
    for idx in range(6):
        mask = in_band & (bins == idx)
        if int(mask.sum()) < 4:
            continue
        bx, by = x[mask], y[mask]
        med = float(np.median(bx))
        near = np.abs(bx - med) <= tol
        if int(near.sum()) < 4 or int(near.sum()) < 0.55 * bx.size:
            continue
        xs.append(float(np.median(bx[near])))
        ys.append(float(np.median(by[near])))
    if len(xs) < 4:
        return None
    xs_a = np.asarray(xs, dtype=float)
    ys_a = np.asarray(ys, dtype=float)
    best = None
    for i in range(len(xs_a)):
        for j in range(i + 1, len(xs_a)):
            if abs(ys_a[j] - ys_a[i]) < 0.08:
                continue
            sl = (xs_a[j] - xs_a[i]) / (ys_a[j] - ys_a[i])
            if abs(sl) > 0.45:
                continue
            ic = xs_a[i] - sl * ys_a[i]
            err = np.abs(xs_a - (sl * ys_a + ic))
            inl = err <= max(0.08, float(c['plane_tol_m']))
            score = (int(inl.sum()), -float(err[inl].mean()) if inl.any() else -9.0)
            if best is None or score > best[0]:
                best = (score, inl)
    if best is None or best[0][0] < 4:
        return None
    inl = best[1]
    slope, intercept = np.polyfit(ys_a[inl], xs_a[inl], 1)
    slope, intercept = float(slope), float(intercept)
    if not (math.isfinite(slope) and math.isfinite(intercept)):
        return None
    if abs(slope) > 0.45 or not (c['min_door_m'] <= intercept <= c['max_door_m']):
        return None
    return slope, intercept


def classify_cabin(cloud, c, reference_plane=None):
    """Inside-cabin door detection that self-calibrates on the closed inner car door.

    V5.5.1 fixes verified on real 36 s cabin rosbag:
    1) De-tilts Livox MID360 forward pitch (`pitch_deg`, default +12 deg) before Z-slicing
       (`z_min_m`..`z_max_m`, default -0.05..0.70 m) so the tilted hallway/cabin floor is
       completely removed even at 2~5 m depth.
    2) Evaluates a straight doorway corridor `|y| < width_m/2` instead of perspective-projecting
       far rays onto the close door plane, preventing side-wall/mirror points at `|y| > 0.36 m`
       from leaking into the closed-door bins.
    3) Supports both close (`0.55 m`) and deep-cabin (`~2.1 m`) door distances (`max_door_m=2.50`).

    Returns `(state, detail, measured_plane)` where `measured_plane` is `(slope, plane_m)`
    when `state == 'CLOSED'` (usable to lock the closed-door baseline) or `None`.
    """
    x, y, z = (cloud[k].ravel() for k in 'xyz')
    pitch = math.radians(float(c.get('pitch_deg', 12.0)))
    cp, sp = math.cos(pitch), math.sin(pitch)
    z_min = float(c.get('z_min_m', -0.05))
    z_max = float(c.get('z_max_m', 0.70))
    with np.errstate(invalid='ignore'):
        fin = (np.isfinite(x) & np.isfinite(y) & np.isfinite(z)
               & (np.abs(x) < 15.) & (np.abs(y) < 8.))
    x, y, z = x[fin], y[fin], z[fin]
    # Horizontalize Livox forward pitch: floor normal (-sin, 0, cos) -> (0, 0, 1).
    xh = cp * x + sp * z
    zh = -sp * x + cp * z
    valid = (zh > z_min) & (zh < z_max)
    x, y = xh[valid], y[valid]
    a = math.radians(float(c['yaw_deg']))
    co, si = math.cos(a), math.sin(a)
    x, y = co * x + si * y, co * y - si * x
    half = .5 * float(c['width_m'])
    inside = (x > .15) & (np.abs(y) < half)
    xi, yi = x[inside], y[inside]
    if xi.size < 20:
        return 'UNKNOWN', '轿厢前门区回波不足（{} 点）'.format(xi.size), None
    bins = np.floor(3 * (1 + yi / half)).astype(int).clip(0, 5)
    tol = float(c['plane_tol_m'])
    if reference_plane is None:
        fitted = _fit_cabin_plane(xi, yi, bins, c)
        if fitted is None:
            total_raw = np.bincount(bins, minlength=6)
            profile = '/'.join('{:.2f}'.format(np.median(xi[bins == i])) if n else '-'
                               for i, n in enumerate(total_raw))
            deep_raw = np.bincount(bins[xi > c['max_door_m']], minlength=6)
            near_raw = np.bincount(bins[xi <= c['max_door_m']], minlength=6)
            deep_bins = (deep_raw >= 3) & (deep_raw >= .85 * total_raw)
            detail = ('未锁存轿门基线，门区 {} 点，深处(>{:.2f}m) {}/6 格；右至左中位深度(m) {}'
                      .format(total_raw.sum(), c['max_door_m'], deep_bins.sum(), profile))
            if (deep_bins.sum() >= 5 and deep_bins[1:5].all()
                    and near_raw[1:5].sum() <= max(2, .02 * total_raw.sum())):
                return 'OPEN', detail + '（当前前方畅通，尚未见关门）', None
            return 'UNKNOWN', detail + '，未形成有效轿门平面', None
        slope, plane = fitted
        ref_label = '自测轿门'
    else:
        slope, plane = float(reference_plane[0]), float(reference_plane[1])
        ref_label = '锁存轿门'

    depth = xi - slope * yi
    delta = depth - plane
    total = np.bincount(bins, minlength=6)
    profile = '/'.join('{:.2f}'.format(np.median(depth[bins == i])) if n else '-'
                       for i, n in enumerate(total))
    near = np.bincount(bins[np.abs(delta) <= tol], minlength=6)
    far = np.bincount(bins[delta >= max(0.25, float(c['depth_gain_m']))], minlength=6)
    blocked = np.bincount(bins[delta < -max(.15, tol + .03)], minlength=6)
    solid = (near >= 4) & (near >= .80 * total)
    deep = (far >= 3) & (far >= .85 * total)
    detail = ('{} {:.2f} m(斜率 {:+.2f})，门区 {} 点，门面 {}/6 格，深处 {}/6 格，遮挡 {} 点；右至左中位深度(m) {}'
              .format(ref_label, plane, slope, total.sum(), solid.sum(), deep.sum(), blocked.sum(), profile))
    if (blocked >= np.maximum(4, .08 * total)).any() or total.sum() < 20:
        return 'UNKNOWN', detail + '，有遮挡或回波不足', None
    if (solid.sum() >= 5 and solid[2:4].all() and not deep.any()
            and far.sum() <= max(3, .05 * total.sum())):
        return 'CLOSED', detail, (slope, plane)
    if (reference_plane is not None and deep.sum() >= 5 and deep[1:5].all()
            and not solid.any() and near[1:5].sum() <= max(2, .03 * total.sum())):
        return 'OPEN', detail, None
    return 'UNKNOWN', detail + '，开口不连续、部分开启或回波不明确', None
