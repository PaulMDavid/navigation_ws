"""nav_relay's pure parts (no ROS), so they can be unit-tested: command parsing, map
downsampling + PNG encoding, plan downsampling, yaw <-> quaternion, the compact copy of
/bringup/status. The message formats are documented in README.md ("Autonav relay")."""
import json
import math

import numpy as np

# PNG grey values, as map_server writes trinary maps (and RViz shows them)
FREE, OCCUPIED, UNKNOWN = 254, 0, 205
NAV_COMMANDS = ('goal', 'cancel', 'bringup_go', 'bringup_stop', 'mark_free')


def parse_cmd(text):
    """`/teleop/phone/nav_cmd` JSON -> dict. Raises ValueError with the reason."""
    try:
        cmd = json.loads(text)
    except ValueError:
        raise ValueError(f'not JSON: {text[:80]!r}') from None
    if not isinstance(cmd, dict) or not isinstance(cmd.get('cmd'), str):
        raise ValueError('expected a JSON object with a "cmd" string')
    name = cmd['cmd'].strip().lower()
    if name not in NAV_COMMANDS:
        raise ValueError(f'unknown cmd {name!r}')
    out = {'cmd': name}
    if name == 'goal':
        for k in ('x', 'y', 'yaw'):
            v = cmd.get(k)
            if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v):
                raise ValueError(f'goal needs finite numbers x, y, yaw; {k} = {v!r}')
            out[k] = float(v)
    return out


def yaw_to_quat(yaw):
    """Rotation about +z (REP-103: CCW from +x) -> (x, y, z, w)."""
    return 0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0)


def quat_to_yaw(x, y, z, w):
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def downsample_grid(data, width, height, max_size, occupied_thresh=65, free_thresh=25):
    """OccupancyGrid data (row-major, row 0 = lowest y) -> (image, factor).

    Each cell becomes free (0..free_thresh), occupied (>= occupied_thresh) or unknown
    (-1 and everything between). Blocks of factor x factor cells, factor =
    ceil(max(width, height) / max_size), reduce to one pixel: occupied if any cell is,
    else free if any cell is, else unknown. The grid is padded with unknown on the +x / +y
    side to a multiple of factor, so the origin stays where it was.

    image: uint8, shape (ceil(height/factor), ceil(width/factor)), FREE / OCCUPIED /
    UNKNOWN, rows flipped: image row 0 is the highest y (a north-up picture when the
    map's +y is north).
    """
    grid = np.asarray(data, dtype=np.int16).reshape(height, width)
    factor = max(1, math.ceil(max(width, height) / max_size))
    h, w = math.ceil(height / factor), math.ceil(width / factor)
    occ = np.zeros((h * factor, w * factor), bool)
    free = np.zeros_like(occ)
    occ[:height, :width] = grid >= occupied_thresh
    free[:height, :width] = (grid >= 0) & (grid <= free_thresh)
    occ = occ.reshape(h, factor, w, factor).any(axis=(1, 3))
    free = free.reshape(h, factor, w, factor).any(axis=(1, 3))
    img = np.full((h, w), UNKNOWN, np.uint8)
    img[free] = FREE
    img[occ] = OCCUPIED
    return np.ascontiguousarray(img[::-1]), factor


# /trav_map/grid (app_trav_map): value, name, colour (RGB, as in the offline test's video).
# Lowest to highest priority when several cells fall on one pixel. Every value >= 50 blocks.
TRAV = [(-1, 'unknown', (38, 38, 42)), (0, 'free', (65, 130, 91)), (50, 'slope', (245, 150, 40)),
        (75, 'moving', (235, 60, 235)), (100, 'step', (225, 55, 55))]
TRAV_BLOCKED = {50: 'too steep (orange)', 75: 'a moving object (magenta)', 100: 'a step (red)'}


def crop_known(grid, margin):
    """Smallest part of `grid` (2D, -1 = unknown) with every known cell, plus `margin` cells.
    Returns (part, col0, row0), or None if nothing is known."""
    known = grid >= 0
    rows, cols = np.flatnonzero(known.any(axis=1)), np.flatnonzero(known.any(axis=0))
    if rows.size == 0:
        return None
    r0, r1 = max(0, rows[0] - margin), min(grid.shape[0], rows[-1] + 1 + margin)
    c0, c1 = max(0, cols[0] - margin), min(grid.shape[1], cols[-1] + 1 + margin)
    return grid[r0:r1, c0:c1], int(c0), int(r0)


def colour_grid(data, width, height, max_size, margin=20):
    """/trav_map/grid -> (RGB image, factor, col0, row0), or None if nothing is known yet.

    Cropped to the known cells plus `margin`, so the origin moves by (col0, row0) cells.
    Blocks of factor x factor cells become one pixel with the worst class in them. Values
    that are not in TRAV count as step. Rows are flipped as in downsample_grid."""
    part = crop_known(np.asarray(data, dtype=np.int16).reshape(height, width), margin)
    if part is None:
        return None
    g, c0, r0 = part
    rank = np.full(g.shape, len(TRAV) - 1, np.uint8)
    for i, (value, _, _) in enumerate(TRAV):
        rank[g == value] = i
    rank[g < 0] = 0
    f = max(1, math.ceil(max(g.shape) / max_size))
    h, w = math.ceil(g.shape[0] / f), math.ceil(g.shape[1] / f)
    full = np.zeros((h * f, w * f), np.uint8)
    full[:g.shape[0], :g.shape[1]] = rank
    worst = full.reshape(h, f, w, f).max(axis=(1, 3))
    lut = np.array([c for _, _, c in TRAV], np.uint8)
    return np.ascontiguousarray(lut[worst][::-1]), f, c0, r0


def cell_value(data, width, height, resolution, origin_xy, x, y):
    """OccupancyGrid value at map point (x, y) (origin yaw 0), None outside the grid."""
    u, v = math.floor((x - origin_xy[0]) / resolution), math.floor((y - origin_xy[1]) / resolution)
    return int(data[v * width + u]) if 0 <= u < width and 0 <= v < height else None


def encode_png(img):
    import cv2  # only the node needs it; the unit tests decode with it too
    if img.ndim == 3:
        img = img[:, :, ::-1]  # OpenCV wants BGR
    ok, buf = cv2.imencode('.png', img, [cv2.IMWRITE_PNG_COMPRESSION, 6])
    if not ok:
        raise RuntimeError('PNG encoding failed')
    return buf.tobytes()


def downsample_path(points, max_points):
    """Evenly spaced subset of `points`, at most max_points, first and last kept."""
    n = len(points)
    if n <= max_points:
        return list(points)
    if max_points < 2:
        return [points[-1]]
    idx = np.linspace(0, n - 1, max_points).round().astype(int)
    return [points[i] for i in idx]


def transform_2d(points, tx, ty, yaw):
    """Apply the planar transform (tx, ty, yaw) to [(x, y), ...]."""
    c, s = math.cos(yaw), math.sin(yaw)
    return [(tx + c * x - s * y, ty + s * x + c * y) for x, y in points]


def compact_bringup(status):
    """/bringup/status JSON -> what the phone needs: overall, stages and their checks.
    Drops logs, events, containers and services (large, and the app has no use for them)."""
    return {
        'overall': status.get('overall'),
        'stamp': status.get('stamp'),
        'stages': [{
            'name': s.get('name'), 'title': s.get('title'), 'state': s.get('state'),
            'required': s.get('required'), 'message': s.get('message'),
            'checks': [{'label': c.get('label'), 'ok': c.get('ok'), 'value': c.get('value'),
                        'hint': c.get('hint')} for c in s.get('checks') or []],
        } for s in status.get('stages') or []],
    }
