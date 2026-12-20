"""Live shared-OSM-ID parity and viewport coverage diagnostic.

Run from the repository root:
  .venv\\Scripts\\python.exe cpp_core_parity\\hybrid_tile_diagnostic.py --output-dir C:\\existing-folder

The C++ side is a desktop geometry/resolveTile probe, not a physical board or
UDP test. Tile availability is checked against the specified local tile root.
"""

import argparse
import csv
import json
import math
import subprocess
import sys
import tempfile
from collections import Counter
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

import pygame

from amoled_Pysim import nav_core
from amoled_Pysim.comm_and_io import (
    GpsSample, GpxTrackLoader, MapOrientation, NavTickInput, RenderSnapshot,
)
from amoled_Pysim.Garmin_pydisp import NavigationDisplayRenderer
from cpp_core_parity.compare_track_tiles import SCENARIOS, ZOOM, request
from cpp_core_parity.shared_osm_tiles import select_osm_tiles
from cpp_core_parity.verify_comm_and_io import build_harness


MAGENTA = (255, 0, 255)
WIDTH, HEIGHT = 368, 448


class CoverageRenderer(NavigationDisplayRenderer):
    """Use the production viewport/HUD with a diagnostic five-tile map layer."""

    def __init__(self, tile_dir):
        super().__init__(tile_dir=tile_dir)
        self.tiles = ()
        self.loads = {}
        self.requested = []
        self.selected_uncovered = 0
        self.uncovered = 0
        self.viewport_pixels = 0
        self.uncovered_bounds = None
        self.uncovered_quadrants = {}
        self.load_cache = {}

    def _load_selected(self, key):
        if key in self.load_cache:
            return self.load_cache[key]
        zoom, x, y = key
        root = self.tile_dir / str(zoom) / str(x)
        png = root / f"{y}.png"
        binary = root / f"{y}.bin"
        if png.is_file():
            try:
                tile = pygame.image.load(str(png)).convert()
                if tile.get_size() != (256, 256):
                    result = (None, f"invalid PNG dimensions: {png}")
                else:
                    result = (tile, str(png))
            except (OSError, pygame.error) as error:
                result = (None, f"PNG decode error: {png}: {error}")
        elif binary.is_file():
            data = binary.read_bytes()
            if len(data) != 256 * 256 * 2:
                result = (None, f"invalid BIN length: {binary}")
            else:
                rgb = bytearray(256 * 256 * 3)
                for i in range(256 * 256):
                    value = data[2 * i] | (data[2 * i + 1] << 8)
                    rgb[3 * i] = ((value >> 11) & 31) * 255 // 31
                    rgb[3 * i + 1] = ((value >> 5) & 63) * 255 // 63
                    rgb[3 * i + 2] = (value & 31) * 255 // 31
                result = (pygame.image.fromstring(bytes(rgb), (256, 256), "RGB").convert(),
                          str(binary))
        else:
            result = (None, f"missing: {png} or {binary}")
        self.load_cache[key] = result
        return result

    def _draw_osm_map(self, pygame_module, surface, frame):
        viewport = self._viewport(frame)
        snapshot = frame.snapshot
        zoom_idx = nav_core.zoom_level_to_idx(snapshot.zoom)
        ppm = viewport.width / nav_core.ZOOM_LEVELS_M[zoom_idx]
        heading_up = snapshot.map_orientation == MapOrientation.HEAD_UP.value
        rotation = snapshot.heading_deg if heading_up else 0.0
        pan = snapshot.pan_offset_px if snapshot.pan_active else (0.0, 0.0)
        look_lat, look_lon, _ = nav_core.compute_look_point_from_pan(
            snapshot.lat, snapshot.lon, pan, zoom_idx, viewport.width, heading_up, rotation,
        )
        layer_size = math.ceil(math.hypot(viewport.width, viewport.height)) + 2
        layer = pygame_module.Surface((layer_size, layer_size))
        layer.fill(MAGENTA)
        selected_mask = pygame_module.Surface((layer_size, layer_size), pygame.SRCALPHA)
        loaded_mask = pygame_module.Surface((layer_size, layer_size), pygame.SRCALPHA)
        self.requested = []
        self.loads = {}
        for key in self.tiles:
            self.requested.append(key)
            tile, detail = self._load_selected(key)
            self.loads[key] = detail
            z, x, y = key
            top, left, bottom, right = nav_core.osm_tile_bounds_latlon(x, y, z)
            dx_left, dy_top = nav_core.offset_meters(look_lat, look_lon, top, left)
            dx_right, dy_bottom = nav_core.offset_meters(look_lat, look_lon, bottom, right)
            x1 = round(layer_size / 2 + dx_left * ppm)
            y1 = round(layer_size / 2 - dy_top * ppm)
            x2 = round(layer_size / 2 + dx_right * ppm)
            y2 = round(layer_size / 2 - dy_bottom * ppm)
            rect = pygame.Rect(x1, y1, max(1, x2 - x1 + 1), max(1, y2 - y1 + 1))
            pygame.draw.rect(selected_mask, (255, 255, 255, 255), rect)
            if tile is not None:
                pygame.draw.rect(loaded_mask, (255, 255, 255, 255), rect)
                layer.blit(pygame.transform.smoothscale(tile, rect.size), rect.topleft)

        if heading_up:
            layer = pygame.transform.rotate(layer, rotation)
            selected_mask = pygame.transform.rotate(selected_mask, rotation)
            loaded_mask = pygame.transform.rotate(loaded_mask, rotation)
        position = layer.get_rect(center=viewport.center)
        surface.blit(layer, position)
        screen_selected = pygame.Surface(surface.get_size(), pygame.SRCALPHA)
        screen_loaded = pygame.Surface(surface.get_size(), pygame.SRCALPHA)
        screen_selected.blit(selected_mask, position)
        screen_loaded.blit(loaded_mask, position)
        self.viewport_pixels = viewport.width * viewport.height
        self.selected_uncovered = self.viewport_pixels - pygame.mask.from_surface(
            screen_selected.subsurface(viewport)
        ).count()
        coverage_mask = pygame.mask.from_surface(screen_loaded.subsurface(viewport))
        self.uncovered = self.viewport_pixels - coverage_mask.count()
        coverage_mask.invert()
        bounds = coverage_mask.get_bounding_rects()
        if bounds:
            bbox = bounds[0].copy()
            for rect in bounds[1:]:
                bbox.union_ip(rect)
            self.uncovered_bounds = (bbox.x + viewport.x, bbox.y + viewport.y, bbox.width, bbox.height)
        else:
            self.uncovered_bounds = None
        half_w, half_h = viewport.width // 2, viewport.height // 2
        self.uncovered_quadrants = {}
        for label, x, y, w, h in (
            ("top_left", 0, 0, half_w, half_h),
            ("top_right", half_w, 0, viewport.width - half_w, half_h),
            ("bottom_left", 0, half_h, half_w, viewport.height - half_h),
            ("bottom_right", half_w, half_h, viewport.width - half_w, viewport.height - half_h),
        ):
            cropped = pygame.mask.from_surface(screen_loaded.subsurface(
                (viewport.x + x, viewport.y + y, w, h)
            ))
            self.uncovered_quadrants[label] = w * h - cropped.count()


def firmware_probe(proc, snapshot, tiles):
    pan_x, pan_y = snapshot.pan_offset_px
    center = request(proc, f"P|{snapshot.lat:.17g}|{snapshot.lon:.17g}|{ZOOM}|"
                     f"{snapshot.heading_deg:.17g}|{snapshot.map_orientation}|"
                     f"{int(snapshot.pan_active)}|{pan_x:.17g}|{pan_y:.17g}")
    if len(center) != 2:
        raise RuntimeError(f"Unexpected C++ center response: {center}")
    cx, cy = center
    shared_cx, shared_cy = tiles[0][1:]
    resolved = []
    for z, x, y in tiles:
        if z != ZOOM:
            raise ValueError(f"Unexpected tile zoom: {z}")
        # Test-only bridge from OSM IDs to the firmware's local-key convention.
        dx, north = x - shared_cx, shared_cy - y
        result = request(proc, f"Y|0|0|{dx}|{north}|{cx}|{cy}")
        if len(result) != 3 or result[0] != 1:
            raise RuntimeError(f"C++ tile resolve failed: {result}")
        resolved.append((z, result[1], result[2]))
    return (ZOOM, cx, cy), tuple(resolved)


def j(value):
    return json.dumps(value, separators=(",", ":"))


def write_summary(path, rows, expected, tile_dir):
    lines = [
        "Shared OSM tile diagnostic",
        f"Cases completed: {len(rows)}/{expected}",
        f"Local tile root: {tile_dir}",
        "C++ is a desktop geometry/key-resolution probe; no physical SD or firmware was read.",
        "Coverage is measured in the desktop map viewport before rider/HUD overlays.",
        "Selection gaps exclude missing files; uncovered includes both causes.",
        "The selector samples at eight-pixel intervals and retains the center plus four tiles.",
        "Coverage gaps do not prove that every possible choice of five tiles would leave gaps.",
        "Exact parity verifies the test-only OSM-to-local-key adapter, not production UDP.",
        "",
    ]
    for name, _, _ in SCENARIOS:
        for label, group in (
            ("all", [r for r in rows if r["scenario"] == name]),
            ("points 1-104", [r for r in rows if r["scenario"] == name and r["point"] <= 104]),
        ):
            if not group:
                continue
            gaps = [r for r in group if r["uncovered_pixels"]]
            selection_gaps = [r for r in group if r["selection_gap_pixels"]]
            missing = [r for r in group if r["missing_count"]]
            maximum = max(group, key=lambda r: r["uncovered_pixels"])
            lines.append(
                f"{name} {label}: {len(group)} cases; center PASS "
                f"{sum(r['center_result'] == 'PASS' for r in group)}; exact PASS "
                f"{sum(r['exact_result'] == 'PASS' for r in group)}; "
                f"uncovered {len(gaps)} cases, selection gaps {len(selection_gaps)}, "
                f"missing/invalid files {len(missing)}; "
                f"maximum {maximum['uncovered_pct']:.3f}% at point {maximum['point']}."
            )
            if gaps:
                lines.append("  Uncovered point ranges: " + point_ranges([r["point"] for r in gaps]))
                quadrant_cases = Counter()
                for row in gaps:
                    quadrant_cases.update(
                        name for name, count in json.loads(row["uncovered_quadrants"]).items()
                        if count
                    )
                lines.append("  Cases by viewport quadrant: " + j(dict(quadrant_cases)))
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")
    return "\n".join(lines)


def point_ranges(points):
    result = []
    start = end = points[0]
    for point in points[1:]:
        if point == end + 1:
            end = point
        else:
            result.append(str(start) if start == end else f"{start}-{end}")
            start = end = point
    result.append(str(start) if start == end else f"{start}-{end}")
    return ", ".join(result)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-dir", type=Path, required=True)
    parser.add_argument("--tile-dir", type=Path, default=ROOT / "map_tiles")
    parser.add_argument("--points", type=int, default=300)
    parser.add_argument("--fps", type=int, default=20)
    args = parser.parse_args()
    if args.points <= 0 or args.fps <= 0:
        parser.error("--points and --fps must be positive")
    if not args.output_dir.is_dir() or not args.tile_dir.is_dir():
        parser.error("--output-dir and --tile-dir must be existing directories")
    points = GpxTrackLoader(ROOT / "data" / "track01.gpx").load()[:args.points]
    if len(points) != args.points:
        raise RuntimeError(f"GPX contains only {len(points)} of {args.points} requested points")

    pygame.init()
    screen = pygame.display.set_mode((760, HEIGHT))
    pygame.display.set_caption("Hybrid tile parity and coverage diagnostic")
    renderer = CoverageRenderer(args.tile_dir)
    map_surface = pygame.Surface((WIDTH, HEIGHT))
    viewport = renderer._viewport(renderer.render(RenderSnapshot()))
    font = pygame.font.Font(None, 21)
    clock = pygame.time.Clock()
    fields = (
        "point", "scenario", "lat", "lon", "zoom", "orientation", "heading_deg",
        "pan_x", "pan_y", "shared_tiles", "desktop_tiles", "firmware_tiles",
        "shared_center", "firmware_center", "center_result", "desktop_only",
        "firmware_only", "subset_result", "exact_result", "loaded_tiles",
        "missing_tiles", "missing_details", "missing_count", "viewport_pixels",
        "selection_gap_pixels", "missing_file_pixels", "uncovered_pixels", "uncovered_pct",
        "uncovered_bounds", "uncovered_quadrants",
    )
    rows = []
    expected = len(points) * len(SCENARIOS)
    report_path = args.output_dir / "hybrid_tile_coverage.csv"
    summary_path = args.output_dir / "hybrid_tile_coverage_summary.txt"
    cancelled = False
    try:
        with tempfile.TemporaryDirectory(prefix="hybrid_tile_probe_") as tmp:
            executable = build_harness(Path(tmp))
            with subprocess.Popen([str(executable)], stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                  text=True, bufsize=1) as proc:
                with report_path.open("w", newline="", encoding="utf-8") as report:
                    writer = csv.DictWriter(report, fieldnames=fields)
                    writer.writeheader()
                    for name, orientation, pan in SCENARIOS:
                        engine = nav_core.NavigationEngine()
                        for index, point in enumerate(points):
                            for event in pygame.event.get():
                                if event.type == pygame.QUIT:
                                    cancelled = True
                            if cancelled:
                                break
                            sample = GpsSample(
                                "GPX", index, float(index), point["lat"], point["lon"],
                                point["ele"], point["speed_mps"], point["bearing_deg"],
                            )
                            active = pan != (0.0, 0.0)
                            solution = engine.step(NavTickInput(
                                1.0, float(index), (sample,), orientation, ZOOM, pan, active,
                                viewport.width,
                            ))
                            snapshot = RenderSnapshot(
                                lat=solution.lat, lon=solution.lon,
                                heading_deg=solution.heading_deg, zoom=ZOOM,
                                map_orientation=orientation.value, pan_active=active,
                                pan_offset_px=pan, brightness_pct=100,
                                distance_km=solution.distance_km, speed_kmh=solution.speed_kmh,
                                elev_gain_m=solution.elev_gain_m,
                            )
                            rotation = snapshot.heading_deg if orientation == MapOrientation.HEAD_UP else 0
                            tiles = select_osm_tiles(snapshot.lat, snapshot.lon, ZOOM, rotation, pan,
                                                     viewport.width, viewport.height)
                            renderer.tiles = tiles
                            frame = renderer.render(snapshot, active_tiles=tiles)
                            renderer.draw(map_surface, frame)
                            fw_center, fw_tiles = firmware_probe(proc, snapshot, tiles)
                            desktop = tuple(renderer.requested)
                            desktop_set, fw_set = set(desktop), set(fw_tiles)
                            missing = [key for key, detail in renderer.loads.items()
                                       if detail.startswith(("missing:", "invalid ", "PNG decode error:"))]
                            loaded = [key for key in desktop if key not in missing]
                            center_ok = tiles[0] == fw_center
                            subset_ok = fw_set <= desktop_set
                            exact_ok = desktop == fw_tiles
                            uncovered = renderer.uncovered
                            pct = 100.0 * uncovered / renderer.viewport_pixels
                            row = {
                                "point": index + 1, "scenario": name,
                                "lat": snapshot.lat, "lon": snapshot.lon, "zoom": ZOOM,
                                "orientation": orientation.value, "heading_deg": snapshot.heading_deg,
                                "pan_x": pan[0], "pan_y": pan[1],
                                "shared_tiles": j(tiles), "desktop_tiles": j(desktop),
                                "firmware_tiles": j(fw_tiles), "shared_center": j(tiles[0]),
                                "firmware_center": j(fw_center),
                                "center_result": "PASS" if center_ok else "FAIL",
                                "desktop_only": j(sorted(desktop_set - fw_set)),
                                "firmware_only": j(sorted(fw_set - desktop_set)),
                                "subset_result": "PASS" if subset_ok else "FAIL",
                                "exact_result": "PASS" if exact_ok else "FAIL",
                                "loaded_tiles": j(loaded), "missing_tiles": j(missing),
                                "missing_details": j([renderer.loads[key] for key in missing]),
                                "missing_count": len(missing),
                                "viewport_pixels": renderer.viewport_pixels,
                                "selection_gap_pixels": renderer.selected_uncovered,
                                "missing_file_pixels": uncovered - renderer.selected_uncovered,
                                "uncovered_pixels": uncovered, "uncovered_pct": pct,
                                "uncovered_bounds": j(renderer.uncovered_bounds),
                                "uncovered_quadrants": j(renderer.uncovered_quadrants),
                            }
                            writer.writerow(row)
                            rows.append(row)
                            print(f"{name} point={index + 1} center={row['center_result']} "
                                  f"exact={row['exact_result']} subset={row['subset_result']} "
                                  f"desktop_only={row['desktop_only']} firmware_only={row['firmware_only']} "
                                  f"loaded={j(loaded)} missing={j(missing)} "
                                  f"uncovered={uncovered}/{renderer.viewport_pixels} ({pct:.3f}%)",
                                  flush=True)
                            screen.fill((20, 20, 20))
                            screen.blit(map_surface, (0, 0))
                            labels = (
                                f"{name}  point {index + 1}/{len(points)}",
                                f"Center: {row['center_result']}   IDs: {row['exact_result']}",
                                f"Loaded: {len(loaded)}/5   Missing: {len(missing)}",
                                f"Uncovered: {pct:.3f}%",
                                f"Selection gaps: {renderer.selected_uncovered}",
                                f"Missing file pixels: {row['missing_file_pixels']}",
                                "Magenta = uncovered / missing tile",
                                "Close window to stop early.",
                            )
                            for line, label in enumerate(labels):
                                screen.blit(font.render(label, True, (255, 255, 255)), (380, 20 + line * 26))
                            pygame.display.flip()
                            clock.tick(args.fps)
                        if cancelled:
                            break
                proc.stdin.close()
                if proc.wait() != 0:
                    raise RuntimeError("C++ geometry probe failed")
    finally:
        pygame.quit()
        if rows:
            print(write_summary(summary_path, rows, expected, args.tile_dir), flush=True)
    if cancelled:
        print(f"Stopped early: {len(rows)}/{expected} cases.", file=sys.stderr)
        return 2
    return int(any(r["center_result"] != "PASS" or r["exact_result"] != "PASS" for r in rows))


if __name__ == "__main__":
    raise SystemExit(main())
