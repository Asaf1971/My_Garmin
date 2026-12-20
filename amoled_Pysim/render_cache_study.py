"""Reproduce the track01 render-set/cache study without changing project code."""

import csv
import json
import math
import os
import statistics
import sys
from collections import Counter, OrderedDict
from pathlib import Path

os.environ["SDL_VIDEODRIVER"] = "dummy"
ROOT = Path(r"C:\Users\yakty\OneDrive\garmin_amoled_project")
OUTPUT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT))
VARIANTS = ((5, "baseline"), (5, "viewport"), (9, "viewport"), (16, "viewport"))

import pygame

from amoled_Pysim import nav_core
from amoled_Pysim.comm_and_io import GpsSample, GpxTrackLoader, MapOrientation, NavTickInput, RenderSnapshot
from cpp_core_parity.compare_track_tiles import SCENARIOS, ZOOM
from cpp_core_parity.hybrid_tile_diagnostic import CoverageRenderer, point_ranges
from cpp_core_parity.shared_osm_tiles import select_osm_tiles


class TileCache:
    def __init__(self, capacity, policy):
        if policy not in ("LRU", "FIFO"):
            raise ValueError(f"Unknown policy: {policy}")
        self.capacity = capacity
        self.policy = policy
        self.items = OrderedDict()
        self.hits = self.misses = self.evictions = self.pinned_evictions = 0
        self.max_resident = 0
        self.victims = []

    def access_frame(self, keys, available):
        keys = tuple(keys)
        pinned = set(keys)
        if len(pinned) != len(keys) or len(pinned) > self.capacity:
            raise ValueError("Render set must contain unique tiles within cache capacity")
        for key in keys:
            if key in self.items:
                self.hits += 1
                if self.policy == "LRU":
                    self.items.move_to_end(key)
                continue
            self.misses += 1
            if key not in available:
                continue
            if len(self.items) == self.capacity:
                victim = next((candidate for candidate in self.items if candidate not in pinned), None)
                if victim is None:
                    raise RuntimeError("No unpinned cache entry available")
                if victim in pinned:
                    self.pinned_evictions += 1
                    raise RuntimeError("Attempted to evict a pinned tile")
                del self.items[victim]
                self.evictions += 1
                self.victims.append(victim)
            self.items[key] = None
            self.max_resident = max(self.max_resident, len(self.items))
        if any(key not in self.items for key in pinned & available):
            raise RuntimeError("A loaded render tile is not resident")


def verify_cache():
    keys = [(14, i, 1) for i in range(65)]
    available = set(keys)
    for policy in ("LRU", "FIFO"):
        cache = TileCache(64, policy)
        for key in keys[:64]:
            cache.access_frame((key,), available)
        cache.access_frame((keys[0],), available)
        cache.access_frame((keys[64],), available)
        expected = keys[1] if policy == "LRU" else keys[0]
        assert cache.victims == [expected], (policy, cache.victims)
        pinned_cache = TileCache(64, policy)
        for key in keys[:64]:
            pinned_cache.access_frame((key,), available)
        pinned_cache.access_frame((keys[0], keys[64]), available)
        assert pinned_cache.victims == [keys[1]]
        assert keys[0] in pinned_cache.items and pinned_cache.pinned_evictions == 0
        try:
            pinned_cache.access_frame(keys, available)
        except ValueError:
            pass
        else:
            raise AssertionError("Over-capacity pinned set was accepted")
    return "PASS: LRU/FIFO eviction order, pinned-victim skip, and over-capacity rejection"


def tiles_overlapping_viewport(snapshot, viewport):
    """Measure each candidate using the diagnostic's actual pygame rasterization."""
    zoom_idx = nav_core.zoom_level_to_idx(snapshot.zoom)
    ppm = viewport.width / nav_core.ZOOM_LEVELS_M[zoom_idx]
    head_up = snapshot.map_orientation == MapOrientation.HEAD_UP.value
    rotation = snapshot.heading_deg if head_up else 0.0
    pan = snapshot.pan_offset_px if snapshot.pan_active else (0.0, 0.0)
    lat, lon, _ = nav_core.compute_look_point_from_pan(
        snapshot.lat, snapshot.lon, pan, zoom_idx, viewport.width, head_up, rotation,
    )
    cx, cy, _, _ = nav_core.resolve_center_tile_and_anchor(lat, lon, snapshot.zoom)
    top, left, bottom, right = nav_core.osm_tile_bounds_latlon(cx, cy, snapshot.zoom)
    tile_w, tile_h = nav_core.offset_meters(bottom, left, top, right)
    tile_m = max(1.0, min(abs(tile_w), abs(tile_h)))
    size = math.ceil(math.hypot(viewport.width, viewport.height)) + 2
    radius = max(1, math.ceil(size / ppm / tile_m) + 1)
    tile_count = 1 << snapshot.zoom
    screen_rect = pygame.Rect(0, 0, 368, 448)
    scores = {}
    for x in range(max(0, cx - radius), min(tile_count, cx + radius + 1)):
        for y in range(max(0, cy - radius), min(tile_count, cy + radius + 1)):
            top, left, bottom, right = nav_core.osm_tile_bounds_latlon(x, y, snapshot.zoom)
            dx1, dy1 = nav_core.offset_meters(lat, lon, top, left)
            dx2, dy2 = nav_core.offset_meters(lat, lon, bottom, right)
            x1, y1 = round(size / 2 + dx1 * ppm), round(size / 2 - dy1 * ppm)
            x2, y2 = round(size / 2 + dx2 * ppm), round(size / 2 - dy2 * ppm)
            rect = pygame.Rect(x1, y1, max(1, x2 - x1 + 1), max(1, y2 - y1 + 1))
            if not pygame.Rect(0, 0, size, size).colliderect(rect):
                continue
            layer = pygame.Surface((size, size), pygame.SRCALPHA)
            pygame.draw.rect(layer, (255, 255, 255, 255), rect)
            if head_up:
                layer = pygame.transform.rotate(layer, rotation)
            mask_screen = pygame.Surface(screen_rect.size, pygame.SRCALPHA)
            mask_screen.blit(layer, layer.get_rect(center=viewport.center))
            count = pygame.mask.from_surface(mask_screen.subsurface(viewport)).count()
            if count:
                scores[(snapshot.zoom, x, y)] = count
    center = (snapshot.zoom, cx, cy)
    if center not in scores:
        raise RuntimeError(f"Center does not intersect viewport: {center}")
    return (center, *sorted((key for key in scores if key != center),
                            key=lambda key: (-scores[key], key)))


def selection(snapshot, viewport, cap, method, overlapping):
    if method == "baseline":
        heading = snapshot.heading_deg if snapshot.map_orientation == "HEAD_UP" else 0.0
        return select_osm_tiles(snapshot.lat, snapshot.lon, ZOOM, heading,
                                snapshot.pan_offset_px, viewport.width, viewport.height)
    return overlapping[:cap]


def jsonstr(value):
    return json.dumps(value, separators=(",", ":"))


def main():
    stress_result = verify_cache()
    pygame.init()
    pygame.display.set_mode((1, 1))
    renderer = CoverageRenderer(ROOT / "map_tiles")
    viewport = renderer._viewport(renderer.render(RenderSnapshot()))
    target = pygame.Surface((368, 448))
    points = GpxTrackLoader(ROOT / "data" / "track01.gpx").load()[:300]
    if len(points) != 300:
        raise RuntimeError("Expected 300 GPX points")
    rows = []
    stats = []
    seen_files = {}
    for name, orientation, pan in SCENARIOS:
        engine = nav_core.NavigationEngine()
        caches = {(cap, method, policy): TileCache(64, policy)
                  for cap, method in VARIANTS for policy in ("LRU", "FIFO")}
        for index, point in enumerate(points):
            sample = GpsSample("GPX", index, float(index), point["lat"], point["lon"],
                               point["ele"], point["speed_mps"], point["bearing_deg"])
            active = pan != (0.0, 0.0)
            solution = engine.step(NavTickInput(1.0, float(index), (sample,), orientation,
                                                ZOOM, pan, active, viewport.width))
            if solution.lat != point["lat"] or solution.lon != point["lon"]:
                raise RuntimeError(f"GPS point rejected at {name} point {index + 1}")
            snapshot = RenderSnapshot(
                lat=solution.lat, lon=solution.lon, heading_deg=solution.heading_deg,
                zoom=ZOOM, map_orientation=orientation.value, pan_active=active,
                pan_offset_px=pan, brightness_pct=100,
            )
            frame = renderer.render(snapshot)
            overlapping = tiles_overlapping_viewport(snapshot, viewport)
            for cap, method in VARIANTS:
                keys = selection(snapshot, viewport, cap, method, overlapping)
                if len(keys) > cap or len(set(keys)) != len(keys):
                    raise RuntimeError("Invalid render set")
                renderer.tiles = keys
                renderer._draw_osm_map(pygame, target, frame)
                available = {key for key in keys if renderer._load_selected(key)[0] is not None}
                missing = sorted(set(keys) - available)
                for key in available:
                    path = Path(renderer.loads[key])
                    seen_files[str(path)] = path.stat().st_size
                for policy in ("LRU", "FIFO"):
                    caches[(cap, method, policy)].access_frame(keys, available)
                rows.append({
                    "scenario": name, "point": index + 1, "render_cap": cap, "selector": method,
                    "lat": snapshot.lat, "lon": snapshot.lon, "heading_deg": snapshot.heading_deg,
                    "render_count": len(keys), "render_set": jsonstr(keys),
                    "overlapping_count": len(overlapping), "missing_tiles": jsonstr(missing),
                    "selection_gap_pixels": renderer.selected_uncovered,
                    "missing_file_pixels": renderer.uncovered - renderer.selected_uncovered,
                    "uncovered_pixels": renderer.uncovered, "viewport_pixels": renderer.viewport_pixels,
                    "uncovered_pct": 100 * renderer.uncovered / renderer.viewport_pixels,
                    "result": "PASS" if renderer.uncovered == 0 else "FAIL",
                })
        for (cap, method, policy), cache in caches.items():
            stats.append({
                "scenario": name, "render_cap": cap, "selector": method,
                "policy": policy, "cache_cap": 64,
                "hits": cache.hits, "misses": cache.misses, "evictions": cache.evictions,
                "pinned_evictions": cache.pinned_evictions, "max_resident": cache.max_resident,
            })
        print(f"Completed {name}: 300 points x 4 cap/selector variants", flush=True)
    pygame.quit()

    report = OUTPUT / "render_cache_frames.csv"
    with report.open("w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=rows[0].keys())
        writer.writeheader()
        writer.writerows(rows)
    cache_report = OUTPUT / "render_cache_metrics.csv"
    with cache_report.open("w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=stats[0].keys())
        writer.writeheader()
        writer.writerows(stats)

    tile_files = [p for p in (ROOT / "map_tiles" / "14").rglob("*")
                  if p.is_file() and p.suffix.lower() in (".png", ".bin")]
    sizes = [p.stat().st_size for p in tile_files]
    if not sizes or not seen_files:
        raise RuntimeError("No tile files found for memory measurement")
    lines = [
        "Render-set vs 64-entry cache study",
        "300 GPS points per scenario, zoom 14; desktop diagnostic viewport 368x371.",
        "5 baseline uses the earlier sampled center-plus-four selector.",
        "The 5 viewport, 9 viewport, and 16 viewport variants use the same",
        "viewport-intersecting tile IDs ranked by rasterized visible pixels.",
        "A cap is a maximum, not a requirement to fill the render set.",
        "Each scenario and cap starts a cold cache; hits/misses are per render-tile lookup.",
        "Prefetch disabled. Missing files are not inserted into the simulated cache.",
        "Files are local map_tiles; cache behavior and decoded PSRAM use are simulated.",
        "",
        "scenario cap selector failures max_uncovered_pct selection_gap_failures missing_file_failures points",
    ]
    for name, _, _ in SCENARIOS:
        for cap, method in VARIANTS:
            group = [r for r in rows if r["scenario"] == name
                     and r["render_cap"] == cap and r["selector"] == method]
            failures = [r["point"] for r in group if r["uncovered_pixels"]]
            selection_fail = sum(r["selection_gap_pixels"] > 0 for r in group)
            missing_fail = sum(r["missing_file_pixels"] > 0 for r in group)
            ranges = point_ranges(failures) if failures else "none"
            lines.append(f"{name} {cap} {method} {len(failures)} {max(r['uncovered_pct'] for r in group):.6f} "
                         f"{selection_fail} {missing_fail} {ranges}")
    lines.extend(["", "Cache totals across six independently cold-started scenarios:"])
    for cap, method in VARIANTS:
        for policy in ("LRU", "FIFO"):
            group = [r for r in stats if r["render_cap"] == cap
                     and r["selector"] == method and r["policy"] == policy]
            lines.append(
                f"cap={cap} selector={method} {policy}: hits={sum(r['hits'] for r in group)} "
                f"misses={sum(r['misses'] for r in group)} "
                f"evictions={sum(r['evictions'] for r in group)} "
                f"pinned_evictions={sum(r['pinned_evictions'] for r in group)} "
                f"max_resident={max(r['max_resident'] for r in group)}"
            )
    for cap in (9, 16):
        counts = Counter(r["render_count"] for r in rows if r["render_cap"] == cap)
        lines.append(f"cap={cap} actual render-set size distribution: {dict(sorted(counts.items()))}")
    lines.extend([
        "",
        f"Cache synthetic stress: {stress_result}",
        f"All zoom-14 local tile files: count={len(sizes)}, mean={statistics.mean(sizes):.2f} bytes, "
        f"max={max(sizes)} bytes, min={min(sizes)} bytes.",
        f"Unique local files used by this study: count={len(seen_files)}, "
        f"mean={statistics.mean(seen_files.values()):.2f} bytes, max={max(seen_files.values())} bytes.",
        f"64 x zoom-14 mean compressed-file size = {round(64 * statistics.mean(sizes))} bytes; "
        f"64 x max = {64 * max(sizes)} bytes.",
        "Current firmware decodes every 256x256 tile to RGB565: 131072 bytes/tile;",
        "64 tiles = 8388608 bytes (8 MiB), plus framebuffer 329728 bytes;",
        "together = 8718336 bytes (8.3145 MiB), before metadata, decoder, and other allocations.",
        "Physical PSRAM capacity/free heap and actual hardware loading were not measured.",
        "",
        f"Frame report: {report}",
        f"Cache report: {cache_report}",
    ])
    summary = "\n".join(lines) + "\n"
    (OUTPUT / "render_cache_summary.txt").write_text(summary, encoding="utf-8")
    print(summary)


if __name__ == "__main__":
    main()
