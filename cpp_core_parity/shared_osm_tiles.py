"""Select a bounded set of actual OSM tiles for the hybrid diagnostic."""

import math
from collections import Counter

from amoled_Pysim import nav_core


def select_osm_tiles(lat, lon, zoom, heading_deg, pan_offset_px, viewport_w, viewport_h):
    """Return center-first OSM IDs, prioritizing sampled visible pixels, capped at five.

    heading_deg is the effective map rotation: zero for north-up.
    """
    zoom_idx = nav_core.zoom_level_to_idx(zoom)
    if nav_core.SIM_TO_OSM_ZOOM[zoom_idx] != zoom:
        raise ValueError(f"Unsupported zoom: {zoom}")
    if viewport_w <= 0 or viewport_h <= 0:
        raise ValueError("Viewport dimensions must be positive")
    look_lat, look_lon, _ = nav_core.compute_look_point_from_pan(
        lat, lon, pan_offset_px, zoom_idx, viewport_w, True, heading_deg,
    )
    center_x, center_y, _, _ = nav_core.resolve_center_tile_and_anchor(
        look_lat, look_lon, zoom,
    )
    x_cont, y_cont = nav_core.latlon_to_osm_continuous_xy(look_lat, look_lon, zoom)
    lat_clamped = max(-85.05112878, min(85.05112878, look_lat))
    meters_per_pixel = (
        math.cos(math.radians(lat_clamped)) * 40075016.68557849
        / ((1 << zoom) * 256)
    )
    scale = nav_core.ZOOM_LEVELS_M[zoom_idx] / viewport_w / meters_per_pixel
    angle = math.radians(heading_deg)
    cosine, sine = math.cos(angle), math.sin(angle)
    count = 1 << zoom
    samples = Counter()
    for screen_y in range(0, viewport_h, 8):
        sy = screen_y - viewport_h / 2
        for screen_x in range(0, viewport_w, 8):
            sx = screen_x - viewport_w / 2
            x = math.floor(x_cont + (cosine * sx - sine * sy) * scale / 256)
            y = math.floor(y_cont + (sine * sx + cosine * sy) * scale / 256)
            if 0 <= x < count and 0 <= y < count:
                samples[(zoom, x, y)] += 1
    center = (zoom, center_x, center_y)
    ranked = sorted((key for key in samples if key != center),
                    key=lambda key: (-samples[key], key))
    if len(ranked) < 4:
        neighbors = (
            (zoom, center_x + dx, center_y + dy)
            for dx in (-1, 0, 1)
            for dy in (-1, 0, 1)
            if (dx or dy) and 0 <= center_x + dx < count and 0 <= center_y + dy < count
        )
        ranked.extend(key for key in neighbors if key not in samples and key != center)
    return (center, *ranked[:4])
