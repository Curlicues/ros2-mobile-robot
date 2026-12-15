"""Estimate useful panoramic viewpoints on a static occupancy grid."""
from dataclasses import dataclass
from math import atan2, cos, sin

import cv2
import numpy as np


@dataclass(frozen=True)
class View:
    x: float
    y: float
    yaw: float


def reachable_turns(distance, resolution, safe, start):
    """Connect turning areas across straight gaps wide enough for the padded chassis."""
    sx, sy = start
    _, labels = cv2.connectedComponents(safe.astype(np.uint8), connectivity=4)
    reachable = labels == labels[sy, sx]
    # The 24 cm chassis has 15 mm padding on either side. Use the inscribed
    # circle to reject disconnected regions before testing straight segments.
    half_width = 0.135
    cell_radius = resolution / np.sqrt(2)
    required = half_width + 2 * cell_radius + .25 * resolution
    transit = safe | (distance * resolution >= required)
    _, regions = cv2.connectedComponents(transit.astype(np.uint8), connectivity=4)
    possible = safe & (regions == regions[sy, sx])
    if not np.any(possible & ~reachable):
        return reachable
    # Sample along each contour, including small isolated turning areas.
    step = max(1, round(.06 / resolution))
    contours, _ = cv2.findContours(possible.astype('B'), cv2.RETR_LIST, cv2.CHAIN_APPROX_NONE)
    edges = np.concatenate([contour[::step, 0, ::-1] for contour in contours])
    edges = edges[distance[tuple(edges.T)] * resolution >= required]

    def find_crossing(starts, ends):
        for end in ends:
            lengths = np.linalg.norm(starts - end, axis=1)
            for index in np.argsort(lengths):
                length = lengths[index]
                if length * resolution > 2.0:
                    break
                # Check the swept strip between the two turning disks.
                # Sampling every half cell adds at most a quarter-cell error
                # along the segment, plus rounding to the nearest grid centre.
                samples = np.linspace(starts[index], end, int(np.ceil(2 * length)) + 1)
                rows, cols = np.rint(samples).astype(int).T
                if distance[rows, cols].min() * resolution >= required:
                    return labels[tuple(end)]
        return None

    while np.any(possible & ~reachable):
        visited = reachable[tuple(edges.T)]
        connected = find_crossing(edges[visited], edges[~visited])
        if connected is None:
            break
        reachable |= labels == connected
    return reachable


def plan_views(grid, resolution, origin, boundary, arrival, *, clearance=0.19,
               spacing=0.65, view_range=1.5, max_views=8):
    """Start at arrival and greedily add panoramas with new visible floor."""
    polygon = np.asarray(boundary, dtype=float)
    if (polygon.ndim != 2 or polygon.shape[1] != 2 or len(polygon) < 3
            or not np.isfinite(polygon).all()):
        raise ValueError('Expected at least three finite [x, y] vertices')
    ox, oy, yaw = origin
    rotation = np.array([[cos(yaw), -sin(yaw)], [sin(yaw), cos(yaw)]])
    vertices = (polygon - [ox, oy]) @ rotation / resolution
    start = (np.array(arrival[:2]) - [ox, oy]) @ rotation / resolution
    if cv2.pointPolygonTest(vertices.astype(np.float32), tuple(start), False) < 0:
        raise ValueError('arrival outside boundary')
    height, width = grid.shape
    sx, sy = np.floor(start).astype(int)
    if not (0 <= sx < width and 0 <= sy < height):
        return []

    room = np.zeros(grid.shape, np.uint8)
    cv2.fillPoly(room, [np.floor(vertices).astype(np.int32)], 1)
    free = (grid == 0) & (room != 0)
    distance = cv2.distanceTransform(np.pad(free.astype(np.uint8), 1),
                                     cv2.DIST_L2, cv2.DIST_MASK_PRECISE)[1:-1, 1:-1]
    # Account for the half diagonal of an occupied cell and the subcell start.
    safe = distance * resolution >= clearance + resolution / np.sqrt(2)
    start_offset = np.linalg.norm(start - [sx + .5, sy + .5])
    if distance[sy, sx] * resolution < clearance + resolution * (start_offset + 1/np.sqrt(2)):
        return []
    reachable = reachable_turns(distance, resolution, safe, (sx, sy))

    # Sample rays at half-cell intervals and terminate at the first occlusion.
    angles = np.arange(0, 360, 2) * np.pi / 180
    radii = np.arange(0, view_range / resolution, 0.5)
    offsets = np.stack((np.cos(angles), np.sin(angles)), axis=1)[:, None, :] * radii[None, :, None]

    def visible(cell):
        x, y = np.floor(offsets + cell).astype(int).transpose(2, 0, 1)
        valid = (x >= 0) & (x < width) & (y >= 0) & (y < height)
        x = x.clip(0, width-1)
        y = y.clip(0, height-1)
        mask = np.logical_and.accumulate(valid & free[y, x], axis=1)
        return np.unique(y[mask] * width + x[mask])

    # Pick a high-clearance representative in each half-spacing tile.
    candidates = {}
    tile = max(1, round(spacing / (2 * resolution)))
    rows, cols = np.nonzero(reachable)
    for index in np.argsort(distance[rows, cols])[::-1]:
        x, y = cols[index], rows[index]
        candidates.setdefault((x // tile, y // tile), np.array([x + .5, y + .5]))

    covered = np.zeros(grid.size, dtype=bool)
    views = []
    position = start
    cells = visible(position)
    remaining = [(p, None) for p in candidates.values()]
    while True:
        unseen = cells[~covered[cells]]
        ys, xs = np.divmod(unseen, width)
        bearings = np.arctan2(ys + .5 - position[1], xs + .5 - position[0])
        # Choose the initial heading of the panorama from eight sectors.
        sectors = np.rint(bearings / (np.pi / 4)).astype(int) % 8
        heading = np.bincount(sectors, minlength=8).argmax() * np.pi / 4 + yaw
        world = rotation @ (position * resolution) + [ox, oy]
        views.append(View(*world, atan2(sin(heading), cos(heading))))
        covered[cells] = True
        if len(views) >= max_views:
            break
        remaining = [(point, cells_seen) for point, cells_seen in remaining
                     if np.linalg.norm(point-position)*resolution >= spacing]
        best_gain = 0
        for i, (candidate, visible_cells) in enumerate(remaining):
            if visible_cells is None:
                visible_cells = visible(candidate)
                remaining[i] = candidate, visible_cells
            gain = np.count_nonzero(~covered[visible_cells])
            if gain > best_gain:
                best_gain = gain
                best_position, best_cells = candidate, visible_cells
        if best_gain * resolution**2 < 0.10:
            break
        position, cells = best_position, best_cells
    return views
