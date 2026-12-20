"""Select OSM tiles intersecting a rotated map viewport."""

import math

from . import nav_core

DEFAULT_RENDER_CAP = 16
MAX_RENDER_TILES = 16


def _clip(poly, axis, bound, keep_greater):
    if not poly:
        return []
    result = []
    previous = poly[-1]
    previous_inside = previous[axis] >= bound if keep_greater else previous[axis] <= bound
    for current in poly:
        current_inside = current[axis] >= bound if keep_greater else current[axis] <= bound
        if current_inside != previous_inside:
            fraction = (bound - previous[axis]) / (current[axis] - previous[axis])
            result.append(tuple(previous[i] + fraction * (current[i] - previous[i]) for i in (0, 1)))
        if current_inside:
            result.append(current)
        previous, previous_inside = current, current_inside
    return result


def select_osm_tiles(lat, lon, zoom, heading_deg, pan_offset_px, viewport_w, viewport_h,
                     render_cap=DEFAULT_RENDER_CAP):
    """Return center-first absolute OSM IDs; heading is zero for north-up."""
    if zoom not in nav_core.SIM_TO_OSM_ZOOM or not 1 <= render_cap <= MAX_RENDER_TILES:
        raise ValueError("Invalid zoom or render cap")
    if viewport_w <= 0 or viewport_h <= 0:
        raise ValueError("Viewport dimensions must be positive")
    idx = nav_core.zoom_level_to_idx(zoom)
    look_lat, look_lon, ppm = nav_core.compute_look_point_from_pan(
        lat, lon, pan_offset_px, idx, viewport_w, True, heading_deg,
    )
    cx, cy, _, _ = nav_core.resolve_center_tile_and_anchor(look_lat, look_lon, zoom)
    top, left, bottom, right = nav_core.osm_tile_bounds_latlon(cx, cy, zoom)
    tile_w, tile_h = nav_core.offset_meters(bottom, left, top, right)
    radius = math.ceil(math.hypot(viewport_w, viewport_h) / ppm /
                       max(1.0, min(abs(tile_w), abs(tile_h)))) + 2
    count = 1 << zoom
    angle = math.radians(heading_deg)
    cosine, sine = math.cos(angle), math.sin(angle)
    selected = []
    for x in range(max(0, cx - radius), min(count, cx + radius + 1)):
        for y in range(max(0, cy - radius), min(count, cy + radius + 1)):
            top, left, bottom, right = nav_core.osm_tile_bounds_latlon(x, y, zoom)
            dx1, dy1 = nav_core.offset_meters(look_lat, look_lon, top, left)
            dx2, dy2 = nav_core.offset_meters(look_lat, look_lon, bottom, right)
            corners = ((dx1, -dy1), (dx2, -dy1), (dx2, -dy2), (dx1, -dy2))
            polygon = [(viewport_w / 2 + ppm * (cosine * dx + sine * dy),
                        viewport_h / 2 + ppm * (-sine * dx + cosine * dy))
                       for dx, dy in corners]
            for axis, bound, greater in ((0, -2, True), (0, viewport_w + 2, False),
                                         (1, -2, True), (1, viewport_h + 2, False)):
                polygon = _clip(polygon, axis, bound, greater)
            if polygon:
                selected.append((zoom, x, y))
    center = (zoom, cx, cy)
    if center not in selected:
        raise ValueError("Center tile does not intersect viewport")
    selected.remove(center)
    selected.insert(0, center)
    if len(selected) > render_cap:
        raise ValueError(f"Viewport needs {len(selected)} tiles; render cap is {render_cap}")
    return tuple(selected)
