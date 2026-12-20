"""Headless frame construction with optional pygame and hardware display backends."""

from dataclasses import dataclass
import math
from pathlib import Path
from typing import Callable, Iterable, Literal

try:
    from . import nav_core
    from .comm_and_io import (
        MapOrientation,
        RenderSnapshot,
        ZOOM_MAX_LEVEL,
        ZOOM_MIN_LEVEL,
    )
    from .ui_controls import (
        brightness_pct_to_slider_y,
        zoom_level_to_slider_y,
    )
except ImportError:
    import nav_core
    from comm_and_io import (
        MapOrientation,
        RenderSnapshot,
        ZOOM_MAX_LEVEL,
        ZOOM_MIN_LEVEL,
    )
    from ui_controls import brightness_pct_to_slider_y, zoom_level_to_slider_y

from display import IMOLED_disp


SCREEN_W = IMOLED_disp.SCREEN_W
SCREEN_H = IMOLED_disp.SCREEN_H


@dataclass(frozen=True)
class ControlBounds:
    x: int
    y: int
    width: int
    height: int

    def contains(self, point: tuple[int, int]) -> bool:
        px, py = point
        return self.x <= px < self.x + self.width and self.y <= py < self.y + self.height


@dataclass(frozen=True)
class HudLayout:
    top_left: str
    gps_status: str
    battery_status: str
    distance: str
    speed: str
    elevation: str
    orientation_label: str
    orientation_control: ControlBounds
    settings_control: ControlBounds


def _build_hud_layout(
    snapshot: RenderSnapshot,
    width: int,
    height: int,
) -> HudLayout:
    control_x0, control_y0, control_x1, control_y1 = (
        IMOLED_disp.ORIENTATION_CONTROL_BOUNDS
    )
    settings_x0, settings_y0, settings_x1, settings_y1 = (
        IMOLED_disp.SETTINGS_CONTROL_BOUNDS
    )
    x0 = round(control_x0 * width / SCREEN_W)
    y0 = round(control_y0 * height / SCREEN_H)
    x1 = round(control_x1 * width / SCREEN_W)
    y1 = round(control_y1 * height / SCREEN_H)
    settings_left = round(settings_x0 * width / SCREEN_W)
    settings_top = round(settings_y0 * height / SCREEN_H)
    settings_right = round(settings_x1 * width / SCREEN_W)
    settings_bottom = round(settings_y1 * height / SCREEN_H)
    orientation = (
        "HU ^"
        if snapshot.map_orientation == MapOrientation.HEAD_UP.value
        else "NU N"
        if snapshot.map_orientation == MapOrientation.NORTH_UP.value
        else "??"
    )
    return HudLayout(
        top_left=snapshot.state.replace("_", " "),
        gps_status=snapshot.gps_status.value,
        battery_status=f"{snapshot.batt_pct}%",
        distance=f"{snapshot.distance_km:.2f} km",
        speed=f"{snapshot.speed_kmh:.1f} km/h",
        elevation=f"+{snapshot.elev_gain_m:.0f} m",
        orientation_label=orientation,
        orientation_control=ControlBounds(x0, y0, x1 - x0 + 1, y1 - y0 + 1),
        settings_control=ControlBounds(
            settings_left,
            settings_top,
            settings_right - settings_left + 1,
            settings_bottom - settings_top + 1,
        ),
    )


@dataclass(frozen=True)
class DisplayFrame:
    width: int
    height: int
    snapshot: RenderSnapshot
    look_position: tuple[float, float]
    route_points: tuple[tuple[float, float], ...]
    rider_position: tuple[float, float]
    active_tiles: tuple[tuple[int, int, int], ...]
    hud: HudLayout
    show_rider: bool = True
    render_tiles: tuple[tuple[int, int, int], ...] | None = None

    @property
    def orientation_control(self) -> ControlBounds:
        return self.hud.orientation_control

    @property
    def settings_control(self) -> ControlBounds:
        return self.hud.settings_control


class DisplayRenderer:
    """Build pygame-independent frames and optionally forward them to a hardware sink."""

    def __init__(
        self,
        *,
        width: int = SCREEN_W,
        height: int = SCREEN_H,
        on_orientation_toggle: Callable[[], object] | None = None,
        on_settings_toggle: Callable[[], object] | None = None,
        tile_dir: Path | str | None = None,
        mode: Literal["pygame", "hardware"] = "pygame",
        hardware_sink: Callable[[DisplayFrame], object] | None = None,
        rider_color: tuple[int, int, int] = (65, 230, 160),
    ):
        if mode not in ("pygame", "hardware"):
            raise ValueError("mode must be 'pygame' or 'hardware'")
        if hardware_sink is not None and mode != "hardware":
            raise ValueError("hardware_sink requires mode='hardware'")
        self.width = int(width)
        self.height = int(height)
        self.on_orientation_toggle = on_orientation_toggle
        self.on_settings_toggle = on_settings_toggle
        self.mode = mode
        self.hardware_sink = hardware_sink
        self.rider_color = rider_color
        self.tile_dir = (
            Path(tile_dir)
            if tile_dir is not None
            else Path(__file__).resolve().parents[1] / "map_tiles"
        )
        self._tile_cache: dict[tuple[int, int, int], object | None] = {}
        self._last_frame: DisplayFrame | None = None

    def set_orientation_toggle_handler(
        self,
        handler: Callable[[], object] | None,
    ) -> None:
        self.on_orientation_toggle = handler

    def set_settings_toggle_handler(
        self,
        handler: Callable[[], object] | None,
    ) -> None:
        self.on_settings_toggle = handler

    def render(
        self,
        snapshot: RenderSnapshot,
        *,
        route_points: Iterable[dict] = (),
        active_tiles: Iterable[tuple[int, int, int]] = (),
        show_rider: bool = True,
        render_tiles: Iterable[tuple[int, int, int]] | None = None,
    ) -> DisplayFrame:
        center = (self.width / 2.0, self.height / 2.0)
        zoom_idx = nav_core.zoom_level_to_idx(snapshot.zoom)
        pixels_per_meter = self.width / nav_core.ZOOM_LEVELS_M[zoom_idx]
        heading_up = snapshot.map_orientation == MapOrientation.HEAD_UP.value
        rotation = snapshot.heading_deg if heading_up else 0.0
        pan_offset_px = (
            snapshot.pan_offset_px
            if snapshot.pan_active
            else (0.0, 0.0)
        )
        look_lat, look_lon, pixels_per_meter = nav_core.compute_look_point_from_pan(
            snapshot.lat,
            snapshot.lon,
            pan_offset_px,
            zoom_idx,
            self.width,
            heading_up,
            rotation,
        )
        route_screen_points: list[tuple[float, float]] = []

        for point in route_points:
            dx_m, dy_m = nav_core.offset_meters(
                look_lat,
                look_lon,
                float(point["lat"]),
                float(point["lon"]),
            )
            x = center[0] + dx_m * pixels_per_meter
            y = center[1] - dy_m * pixels_per_meter
            if heading_up:
                x, y = nav_core.rotate_screen_around_point(
                    x,
                    y,
                    center[0],
                    center[1],
                    rotation,
                )
            route_screen_points.append((x, y))

        rider_dx_m, rider_dy_m = nav_core.offset_meters(
            look_lat,
            look_lon,
            snapshot.lat,
            snapshot.lon,
        )
        rider_x = center[0] + rider_dx_m * pixels_per_meter
        rider_y = center[1] - rider_dy_m * pixels_per_meter
        if heading_up:
            rider_x, rider_y = nav_core.rotate_screen_around_point(
                rider_x,
                rider_y,
                center[0],
                center[1],
                rotation,
            )

        frame = DisplayFrame(
            width=self.width,
            height=self.height,
            snapshot=snapshot,
            look_position=(look_lat, look_lon),
            route_points=tuple(route_screen_points),
            rider_position=(rider_x, rider_y),
            active_tiles=tuple(active_tiles),
            hud=_build_hud_layout(snapshot, self.width, self.height),
            show_rider=show_rider,
            render_tiles=None if render_tiles is None else tuple(render_tiles),
        )
        self._last_frame = frame
        if self.mode == "hardware" and self.hardware_sink is not None:
            self.hardware_sink(frame)
        return frame

    def handle_click(self, position: tuple[int, int]) -> bool:
        layout = (
            self._last_frame.hud
            if self._last_frame is not None
            else _build_hud_layout(RenderSnapshot(), self.width, self.height)
        )
        if layout.settings_control.contains(position) and self.on_settings_toggle is not None:
            self.on_settings_toggle()
            return True
        control = layout.orientation_control
        if not control.contains(position) or self.on_orientation_toggle is None:
            return False
        self.on_orientation_toggle()
        return True

    def _load_osm_tile(self, pygame_module, zoom: int, tile_x: int, tile_y: int):
        tile_count = 2 ** zoom
        if tile_y < 0 or tile_y >= tile_count:
            return None
        tile_x %= tile_count
        key = (zoom, tile_x, tile_y)
        if key in self._tile_cache:
            return self._tile_cache[key]

        candidates = (
            self.tile_dir / str(zoom) / str(tile_x) / f"{tile_y}.png",
            self.tile_dir / f"z{zoom}" / str(tile_x) / f"{tile_y}.png",
        )
        for path in candidates:
            if not path.is_file():
                continue
            try:
                tile = pygame_module.image.load(str(path)).convert()
            except (OSError, pygame_module.error):
                continue
            self._tile_cache[key] = tile
            return tile

        self._tile_cache[key] = None
        return None

    def _draw_osm_map(self, pygame_module, surface, frame: DisplayFrame) -> None:
        snapshot = frame.snapshot
        zoom_idx = nav_core.zoom_level_to_idx(snapshot.zoom)
        osm_zoom = nav_core.SIM_TO_OSM_ZOOM[zoom_idx]
        center_x = frame.width / 2.0
        center_y = frame.height / 2.0
        pixels_per_meter = frame.width / nav_core.ZOOM_LEVELS_M[zoom_idx]

        map_layer = pygame_module.Surface((frame.width, frame.height))
        map_layer.fill((19, 30, 43))
        grid_color = (30, 47, 62)
        for x in range(0, frame.width, 48):
            pygame_module.draw.line(map_layer, grid_color, (x, 0), (x, frame.height), 1)
        for y in range(0, frame.height, 48):
            pygame_module.draw.line(map_layer, grid_color, (0, y), (frame.width, y), 1)

        look_lat, look_lon = frame.look_position
        center_tile_x, center_tile_y, _, _ = nav_core.resolve_center_tile_and_anchor(
            look_lat,
            look_lon,
            osm_zoom,
        )
        diag_m = math.hypot(frame.width, frame.height) / pixels_per_meter
        top_lat, left_lon, bottom_lat, right_lon = nav_core.osm_tile_bounds_latlon(
            center_tile_x,
            center_tile_y,
            osm_zoom,
        )
        tile_width_m, tile_height_m = nav_core.offset_meters(
            bottom_lat,
            left_lon,
            top_lat,
            right_lon,
        )
        tile_size_m = max(1.0, min(abs(tile_width_m), abs(tile_height_m)))
        radius_tiles = max(1, int(math.ceil(diag_m / tile_size_m)) + 1)
        tile_count = 2 ** osm_zoom

        for tile_x in range(center_tile_x - radius_tiles, center_tile_x + radius_tiles + 1):
            for tile_y in range(center_tile_y - radius_tiles, center_tile_y + radius_tiles + 1):
                if tile_y < 0 or tile_y >= tile_count:
                    continue
                lat_top, lon_left, lat_bottom, lon_right = nav_core.osm_tile_bounds_latlon(
                    tile_x % tile_count,
                    tile_y,
                    osm_zoom,
                )
                dx_left, dy_top = nav_core.offset_meters(
                    look_lat,
                    look_lon,
                    lat_top,
                    lon_left,
                )
                dx_right, dy_bottom = nav_core.offset_meters(
                    look_lat,
                    look_lon,
                    lat_bottom,
                    lon_right,
                )
                x1 = int(round(center_x + dx_left * pixels_per_meter))
                y1 = int(round(center_y - dy_top * pixels_per_meter))
                x2 = int(round(center_x + dx_right * pixels_per_meter))
                y2 = int(round(center_y - dy_bottom * pixels_per_meter))
                tile_rect = pygame_module.Rect(
                    x1,
                    y1,
                    max(1, x2 - x1 + 1),
                    max(1, y2 - y1 + 1),
                )
                tile = self._load_osm_tile(
                    pygame_module,
                    osm_zoom,
                    tile_x,
                    tile_y,
                )
                if tile is None:
                    continue
                try:
                    scaled_tile = pygame_module.transform.smoothscale(tile, tile_rect.size)
                except (ValueError, pygame_module.error):
                    scaled_tile = pygame_module.transform.scale(tile, tile_rect.size)
                map_layer.blit(scaled_tile, tile_rect.topleft)

        if snapshot.map_orientation == MapOrientation.HEAD_UP.value:
            map_layer = pygame_module.transform.rotate(map_layer, snapshot.heading_deg)
        surface.blit(
            map_layer,
            map_layer.get_rect(center=(center_x, center_y)),
        )

    def draw(self, surface, frame: DisplayFrame) -> None:
        """Draw a frame using pygame, imported only when a real surface is requested."""
        if self.mode != "pygame":
            raise RuntimeError("pygame drawing is only available in mode='pygame'")
        import pygame

        surface.fill((8, 13, 21))
        viewport_x0, viewport_y0, viewport_x1, viewport_y1 = (
            IMOLED_disp.MAP_VIEWPORT_BOUNDS
        )
        scale_x = frame.width / SCREEN_W
        scale_y = frame.height / SCREEN_H
        map_left = round(viewport_x0 * scale_x)
        map_top = round(viewport_y0 * scale_y)
        map_right = round(viewport_x1 * scale_x)
        map_bottom = round(viewport_y1 * scale_y)
        map_rect = pygame.Rect(
            map_left,
            map_top,
            max(0, map_right - map_left),
            max(0, map_bottom - map_top),
        )
        previous_clip = surface.get_clip()
        surface.set_clip(map_rect)
        try:
            self._draw_osm_map(pygame, surface, frame)

            route_points = [(int(x), int(y)) for x, y in frame.route_points]
            if len(route_points) > 1:
                pygame.draw.lines(surface, (66, 164, 220), False, route_points, 3)

            if frame.show_rider:
                cx, cy = (int(frame.rider_position[0]), int(frame.rider_position[1]))
                pygame.draw.circle(surface, (12, 18, 24), (cx, cy), 10)
                pygame.draw.circle(surface, self.rider_color, (cx, cy), 7)
                pygame.draw.circle(surface, (255, 255, 255), (cx, cy), 2)
                heading = (
                    0.0
                    if frame.snapshot.map_orientation == MapOrientation.HEAD_UP.value
                    else frame.snapshot.heading_deg
                )
                heading_rad = math.radians(heading)
                tip = (cx + math.sin(heading_rad) * 16, cy - math.cos(heading_rad) * 16)
                pygame.draw.line(surface, (255, 255, 255), (cx, cy), tip, 3)
        finally:
            surface.set_clip(previous_clip)

        self._draw_amoled_hud(pygame, surface, frame)

    @staticmethod
    def _draw_amoled_hud(pygame_module, surface, frame: DisplayFrame) -> None:
        from PIL import Image, ImageEnhance

        map_image = Image.frombytes(
            "RGB",
            surface.get_size(),
            pygame_module.image.tostring(surface, "RGB"),
        )
        snapshot = frame.snapshot
        gps_status = {
            "GPS": "GREEN_FIX",
            "IMU": "YELLOW_IMU",
            "NAV_FAIL": "RED_NO_FIX",
        }.get(snapshot.gps_status.value, "RED_NO_FIX")
        hud_image = IMOLED_disp.render_amoled_hud(
            map_image,
            gps_status=gps_status,
            batt_pct=snapshot.batt_pct,
            charging=snapshot.charger_connected,
            map_orientation=snapshot.map_orientation,
            rec_state=snapshot.rec_state,
            brightness_pct=snapshot.brightness_pct,
            brightness_slider_y=brightness_pct_to_slider_y(
                snapshot.brightness_pct
            ),
            zoom_level=snapshot.zoom,
            active_overlay=getattr(
                snapshot.active_overlay,
                "value",
                snapshot.active_overlay,
            ),
            zoom_slider_y=zoom_level_to_slider_y(snapshot.zoom),
            zoom_min_level=ZOOM_MIN_LEVEL,
            zoom_max_level=ZOOM_MAX_LEVEL,
            state=snapshot.state,
            settings_selection=getattr(
                snapshot.settings_selection,
                "value",
                snapshot.settings_selection,
            ),
            distance_km=snapshot.distance_km,
            speed_kmh=snapshot.speed_kmh,
            elev_gain_m=int(round(snapshot.elev_gain_m)),
        )
        brightness = max(0, min(100, snapshot.brightness_pct))
        if brightness < 100:
            hud_image = ImageEnhance.Brightness(hud_image).enhance(
                brightness / 100.0
            )
        if hud_image.size != surface.get_size():
            hud_image = hud_image.resize(surface.get_size(), Image.Resampling.LANCZOS)
        hud_surface = pygame_module.image.fromstring(
            hud_image.tobytes(),
            hud_image.size,
            hud_image.mode,
        )
        surface.blit(hud_surface, (0, 0))


def render_display(
    snapshot: RenderSnapshot,
    *,
    route_points: Iterable[dict] = (),
    active_tiles: Iterable[tuple[int, int, int]] = (),
    surface=None,
    renderer: DisplayRenderer | None = None,
) -> DisplayFrame:
    display_renderer = renderer or DisplayRenderer()
    frame = display_renderer.render(
        snapshot,
        route_points=route_points,
        active_tiles=active_tiles,
    )
    if surface is not None:
        display_renderer.draw(surface, frame)
    return frame
