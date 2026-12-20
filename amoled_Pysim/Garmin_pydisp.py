"""Receive IMOLED navigation snapshots and display them using Render_display."""

import argparse
from dataclasses import replace
import math
from pathlib import Path
import select
import socket
import sys
import time
from typing import Iterable

PROJECT_ROOT = Path(__file__).resolve().parents[1]
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from amoled_Pysim import nav_core
from amoled_Pysim.Render_display import DisplayFrame, DisplayRenderer, SCREEN_H, SCREEN_W
from amoled_Pysim.comm_and_io import MapOrientation, RenderSnapshot
from amoled_Pysim.nav_udp_protocol import SequenceGuard, parse_nav_datagram
from amoled_Pysim.scenario_report import ScenarioReport, desktop_directory, timestamp
from display import IMOLED_disp


class NavigationDisplayRenderer(DisplayRenderer):
    """Render shared OSM tiles when supplied, preserving legacy rendering otherwise."""

    def render(
        self,
        snapshot: RenderSnapshot,
        *,
        route_points: Iterable[dict] = (),
        active_tiles: Iterable[tuple[int, int, int]] = (),
        show_rider: bool = True,
        render_tiles: Iterable[tuple[int, int, int]] | None = None,
    ) -> DisplayFrame:
        frame = super().render(
            snapshot, route_points=route_points, active_tiles=active_tiles, show_rider=show_rider,
            render_tiles=render_tiles,
        )
        viewport = self._viewport(frame)
        dx = viewport.centerx - frame.width / 2.0
        dy = viewport.centery - frame.height / 2.0
        frame = replace(
            frame,
            rider_position=(frame.rider_position[0] + dx, frame.rider_position[1] + dy),
            route_points=tuple((x + dx, y + dy) for x, y in frame.route_points),
        )
        self._last_frame = frame
        return frame

    @staticmethod
    def _viewport(frame: DisplayFrame):
        import pygame

        x0, y0, x1, y1 = IMOLED_disp.MAP_VIEWPORT_BOUNDS
        left = round(x0 * frame.width / SCREEN_W)
        top = round(y0 * frame.height / SCREEN_H)
        right = round(x1 * frame.width / SCREEN_W)
        bottom = round(y1 * frame.height / SCREEN_H)
        return pygame.Rect(left, top, max(0, right - left), max(0, bottom - top))

    def _draw_osm_map(self, pygame_module, surface, frame):
        viewport = self._viewport(frame)
        snapshot = frame.snapshot
        zoom_idx = nav_core.zoom_level_to_idx(snapshot.zoom)
        osm_zoom = nav_core.SIM_TO_OSM_ZOOM[zoom_idx]
        pixels_per_meter = viewport.width / nav_core.ZOOM_LEVELS_M[zoom_idx]
        heading_up = snapshot.map_orientation == MapOrientation.HEAD_UP.value
        rotation = snapshot.heading_deg if heading_up else 0.0
        pan = snapshot.pan_offset_px if snapshot.pan_active else (0.0, 0.0)
        look_lat, look_lon, _ = nav_core.compute_look_point_from_pan(
            snapshot.lat, snapshot.lon, pan, zoom_idx, viewport.width, heading_up, rotation
        )

        layer_size = math.ceil(math.hypot(viewport.width, viewport.height)) + 2
        layer = pygame_module.Surface((layer_size, layer_size))
        layer.fill((19, 30, 43) if frame.render_tiles is None else (0, 0, 0))
        if frame.render_tiles is None:
            for coordinate in range(0, layer_size, 48):
                pygame_module.draw.line(layer, (30, 47, 62), (coordinate, 0), (coordinate, layer_size))
                pygame_module.draw.line(layer, (30, 47, 62), (0, coordinate), (layer_size, coordinate))
        layer_center = layer_size / 2.0
        center_x, center_y, _, _ = nav_core.resolve_center_tile_and_anchor(
            look_lat, look_lon, osm_zoom
        )
        top, left, bottom, right = nav_core.osm_tile_bounds_latlon(center_x, center_y, osm_zoom)
        tile_width_m, tile_height_m = nav_core.offset_meters(bottom, left, top, right)
        tile_size_m = max(1.0, min(abs(tile_width_m), abs(tile_height_m)))
        radius = max(1, math.ceil(layer_size / pixels_per_meter / tile_size_m) + 1)
        tile_count = 2 ** osm_zoom
        for tile_x in range(center_x - radius, center_x + radius + 1):
            for tile_y in range(max(0, center_y - radius), min(tile_count, center_y + radius + 1)):
                if frame.render_tiles is not None and (osm_zoom, tile_x, tile_y) not in frame.render_tiles:
                    continue
                lat_top, lon_left, lat_bottom, lon_right = nav_core.osm_tile_bounds_latlon(
                    tile_x, tile_y, osm_zoom
                )
                dx_left, dy_top = nav_core.offset_meters(look_lat, look_lon, lat_top, lon_left)
                dx_right, dy_bottom = nav_core.offset_meters(look_lat, look_lon, lat_bottom, lon_right)
                x1 = round(layer_center + dx_left * pixels_per_meter)
                y1 = round(layer_center - dy_top * pixels_per_meter)
                x2 = round(layer_center + dx_right * pixels_per_meter)
                y2 = round(layer_center - dy_bottom * pixels_per_meter)
                rect = pygame_module.Rect(x1, y1, max(1, x2 - x1 + 1), max(1, y2 - y1 + 1))
                if not layer.get_rect().colliderect(rect):
                    continue
                tile = self._load_osm_tile(pygame_module, osm_zoom, tile_x, tile_y)
                if tile is None:
                    continue
                try:
                    scaled = pygame_module.transform.smoothscale(tile, rect.size)
                except (ValueError, pygame_module.error):
                    scaled = pygame_module.transform.scale(tile, rect.size)
                layer.blit(scaled, rect.topleft)

        if heading_up:
            layer = pygame_module.transform.rotate(layer, rotation)
        surface.blit(layer, layer.get_rect(center=viewport.center))


def main():
    if any(arg == "--board-ip" or arg.startswith("--board-ip=") for arg in sys.argv[1:]):
        from amoled_Pysim.run_e2e_demo import main as interactive_main
        interactive_main(sys.argv[1:])
        return
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--bind", default="0.0.0.0")
    parser.add_argument("--port", "--listen-port", type=int, default=5005)
    parser.add_argument("--tile-dir", type=Path, default=PROJECT_ROOT / "map_tiles")
    args = parser.parse_args()

    import pygame

    pygame.init()
    screen = pygame.display.set_mode((SCREEN_W, SCREEN_H))
    renderer = NavigationDisplayRenderer(tile_dir=args.tile_dir, rider_color=(30, 120, 255))
    sequence = SequenceGuard()
    frame = None
    clock = pygame.time.Clock()
    report = None
    finished_scenarios = set()
    last_scenario_received = 0.0
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
            sock.bind((args.bind, args.port))
            sock.setblocking(False)
            print(f"Listening on {args.bind}:{sock.getsockname()[1]}", flush=True)
            running = True
            while running:
                for event in pygame.event.get():
                    if event.type == pygame.QUIT:
                        running = False
                for _ in range(256):
                    if not select.select([sock], [], [], 0)[0]:
                        break
                    data, address = sock.recvfrom(8193)
                    received_at = timestamp()
                    host = address[0]
                    try:
                        message = parse_nav_datagram(data)
                        if not sequence.accept(host, message):
                            print(f"Discarded stale packet from {host}", file=sys.stderr)
                            continue
                    except ValueError as exc:
                        print(f"Discarded invalid packet from {host}: {exc}", file=sys.stderr)
                        continue
                    info = message.scenario
                    key = (host, message.boot_id, info.id) if info else None
                    if info and key not in finished_scenarios:
                        if report is not None and report.key != key:
                            report.finish("interrupted by another scenario")
                            finished_scenarios.add(report.key)
                            report = None
                        if report is None:
                            report = ScenarioReport(desktop_directory(), host, message)
                            print(f"Scenario report: {report.path}", flush=True)
                        last_scenario_received = time.monotonic()
                        drawn = False
                        rendered_at = None
                        scenario_frame = None
                        try:
                            scenario_frame = renderer.render(
                                message.snapshot, active_tiles=message.active_tiles,
                                show_rider=message.has_fix,
                                render_tiles=message.render_tiles,
                            )
                            renderer.draw(screen, scenario_frame)
                            pygame.display.flip()
                            drawn = True
                            rendered_at = timestamp()
                            frame = scenario_frame
                        finally:
                            report.record(message, received_at, rendered_at, scenario_frame, drawn)
                        if info.status != "running":
                            report.finish(info.status)
                            finished_scenarios.add(key)
                            report = None
                    else:
                        frame = renderer.render(
                            message.snapshot, active_tiles=message.active_tiles,
                            show_rider=message.has_fix,
                            render_tiles=message.render_tiles,
                        )
                    power = "simulated power" if message.power_simulated else "hardware power"
                    pygame.display.set_caption(
                        f"Garmin display - {message.track_status} - {power}"
                    )
                if frame is None:
                    screen.fill((8, 13, 21))
                    pygame.display.set_caption("Garmin display - waiting for navigation")
                else:
                    renderer.draw(screen, frame)
                pygame.display.flip()
                if report is not None and time.monotonic() - last_scenario_received >= 15:
                    report.finish("scenario packets timed out")
                    finished_scenarios.add(report.key)
                    report = None
                clock.tick(30)
    finally:
        if report is not None:
            report.finish("receiver stopped")
        pygame.quit()


if __name__ == "__main__":
    main()
