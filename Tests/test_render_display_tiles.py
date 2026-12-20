"""OSM tile loading and map-layer orientation tests without a pygame dependency."""

import math
import tempfile
import sys
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

from display import IMOLED_disp
from amoled_Pysim import nav_core
from amoled_Pysim.Render_display import DisplayRenderer
from amoled_Pysim.comm_and_io import MapOrientation, RenderSnapshot


class FakeRect:
    def __init__(self, x, y, width, height):
        self.x = x
        self.y = y
        self.width = width
        self.height = height

    @property
    def size(self):
        return self.width, self.height

    @property
    def topleft(self):
        return self.x, self.y

    @property
    def center(self):
        return self.x + self.width / 2, self.y + self.height / 2


class FakeSurface:
    def __init__(self, size):
        self.size = size
        self.blits = []

    def fill(self, color):
        self.fill_color = color

    def blit(self, image, position):
        self.blits.append((image, position))

    def get_rect(self, *, center):
        width, height = self.size
        return FakeRect(center[0] - width / 2, center[1] - height / 2, width, height)


def fake_pygame():
    layer_factory = Mock(side_effect=lambda size: FakeSurface(size))
    loaded_surface = Mock()
    converted_surface = object()
    loaded_surface.convert.return_value = converted_surface
    pygame_module = SimpleNamespace(
        Surface=layer_factory,
        Rect=FakeRect,
        draw=SimpleNamespace(line=Mock()),
        transform=SimpleNamespace(
            smoothscale=Mock(),
            scale=Mock(),
            rotate=Mock(side_effect=lambda image, angle: image),
        ),
        image=SimpleNamespace(load=Mock(return_value=loaded_surface)),
        error=OSError,
    )
    pygame_module.loaded_surface = loaded_surface
    pygame_module.converted_surface = converted_surface
    return pygame_module


class DisplayRendererTileTests(unittest.TestCase):
    def test_draw_clips_map_and_overlays_before_drawing_hud(self):
        renderer = DisplayRenderer()
        frame = renderer.render(
            RenderSnapshot(),
            route_points=(
                {"lat": 47.0001, "lon": 8.0001},
                {"lat": 47.0002, "lon": 8.0002},
            ),
        )
        renderer._draw_osm_map = Mock()
        old_clip = object()
        surface = Mock()
        surface.get_clip.return_value = old_clip
        pygame_module = SimpleNamespace(
            Rect=FakeRect,
            draw=SimpleNamespace(
                lines=Mock(),
                circle=Mock(),
                line=Mock(),
            ),
        )

        with unittest.mock.patch.dict(sys.modules, {"pygame": pygame_module}):
            with unittest.mock.patch.object(renderer, "_draw_amoled_hud") as draw_hud:
                renderer.draw(surface, frame)

        viewport = surface.set_clip.call_args_list[0].args[0]
        self.assertEqual(
            (viewport.x, viewport.y, viewport.width, viewport.height),
            (
                IMOLED_disp.MAP_VIEWPORT_BOUNDS[0],
                IMOLED_disp.MAP_VIEWPORT_BOUNDS[1],
                IMOLED_disp.MAP_VIEWPORT_BOUNDS[2] - IMOLED_disp.MAP_VIEWPORT_BOUNDS[0],
                IMOLED_disp.MAP_VIEWPORT_BOUNDS[3] - IMOLED_disp.MAP_VIEWPORT_BOUNDS[1],
            ),
        )
        self.assertIs(surface.set_clip.call_args_list[1].args[0], old_clip)
        renderer._draw_osm_map.assert_called_once_with(pygame_module, surface, frame)
        pygame_module.draw.lines.assert_called_once()
        self.assertEqual(pygame_module.draw.circle.call_count, 2)
        draw_hud.assert_called_once_with(pygame_module, surface, frame)

    def test_loads_both_supported_tile_layouts_and_caches_surfaces(self):
        with tempfile.TemporaryDirectory() as temp_dir:
            root = Path(temp_dir)
            primary_path = root / "14" / "8192" / "8192.png"
            primary_path.parent.mkdir(parents=True)
            primary_path.touch()

            renderer = DisplayRenderer(tile_dir=root)
            pygame_module = fake_pygame()
            tile = renderer._load_osm_tile(pygame_module, 14, 8192, 8192)
            again = renderer._load_osm_tile(pygame_module, 14, 8192, 8192)

            self.assertIs(tile, again)
            self.assertIs(tile, pygame_module.converted_surface)
            pygame_module.loaded_surface.convert.assert_called_once_with()
            self.assertEqual(pygame_module.image.load.call_count, 1)

            fallback_path = root / "z14" / "8193" / "8192.png"
            fallback_path.parent.mkdir(parents=True)
            fallback_path.touch()
            fallback = renderer._load_osm_tile(pygame_module, 14, 8193, 8192)
            self.assertIsNotNone(fallback)
            self.assertEqual(pygame_module.image.load.call_count, 2)

    def test_unreadable_tile_is_cached_as_missing(self):
        with tempfile.TemporaryDirectory() as temp_dir:
            tile_path = Path(temp_dir) / "z14" / "8192" / "8192.png"
            tile_path.parent.mkdir(parents=True)
            tile_path.touch()
            renderer = DisplayRenderer(tile_dir=temp_dir)
            pygame_module = fake_pygame()
            pygame_module.image.load.side_effect = OSError("bad image")

            self.assertIsNone(renderer._load_osm_tile(pygame_module, 14, 8192, 8192))
            self.assertIsNone(renderer._load_osm_tile(pygame_module, 14, 8192, 8192))
            self.assertEqual(pygame_module.image.load.call_count, 1)

    def test_map_layer_rotates_only_in_head_up_mode(self):
        renderer = DisplayRenderer()
        pygame_module = fake_pygame()
        target = FakeSurface((368, 448))

        head_up = renderer.render(
            RenderSnapshot(
                lat=47.0,
                lon=8.0,
                heading_deg=35.0,
                map_orientation=MapOrientation.HEAD_UP.value,
            )
        )
        renderer._draw_osm_map(pygame_module, target, head_up)
        pygame_module.transform.rotate.assert_called_once_with(
            unittest.mock.ANY,
            35.0,
        )

        pygame_module.transform.rotate.reset_mock()
        north_up = renderer.render(
            RenderSnapshot(
                lat=47.0,
                lon=8.0,
                heading_deg=35.0,
                map_orientation=MapOrientation.NORTH_UP.value,
            )
        )
        renderer._draw_osm_map(pygame_module, target, north_up)
        pygame_module.transform.rotate.assert_not_called()

    def test_zoom_updates_map_tile_zoom_route_scale_and_rider_anchor(self):
        renderer = DisplayRenderer()
        route_points = (
            {"lat": 47.0, "lon": 8.0},
            {"lat": 47.0001, "lon": 8.0001},
        )
        zoom_14 = renderer.render(
            RenderSnapshot(
                lat=47.0,
                lon=8.0,
                zoom=14,
                map_orientation=MapOrientation.NORTH_UP.value,
            ),
            route_points=route_points,
            active_tiles=((nav_core.zoom_level_to_idx(14), 1, 2),),
        )
        zoom_15 = renderer.render(
            RenderSnapshot(
                lat=47.0,
                lon=8.0,
                zoom=15,
                map_orientation=MapOrientation.NORTH_UP.value,
            ),
            route_points=route_points,
            active_tiles=((nav_core.zoom_level_to_idx(15), 3, 4),),
        )

        self.assertEqual(zoom_14.rider_position, zoom_15.rider_position)
        self.assertEqual(zoom_14.rider_position, (184.0, 224.0))
        self.assertEqual(zoom_14.route_points[0], zoom_14.rider_position)
        self.assertEqual(zoom_15.route_points[0], zoom_15.rider_position)
        self.assertEqual(zoom_14.active_tiles[0][0], nav_core.zoom_level_to_idx(14))
        self.assertEqual(zoom_15.active_tiles[0][0], nav_core.zoom_level_to_idx(15))
        distance_14 = math.dist(zoom_14.rider_position, zoom_14.route_points[1])
        distance_15 = math.dist(zoom_15.rider_position, zoom_15.route_points[1])
        self.assertGreater(distance_15, distance_14)

        def draw_center_tile(frame):
            zoom_idx = nav_core.zoom_level_to_idx(frame.snapshot.zoom)
            osm_zoom = nav_core.SIM_TO_OSM_ZOOM[zoom_idx]
            tile_x, tile_y, _, _ = nav_core.resolve_center_tile_and_anchor(
                frame.snapshot.lat,
                frame.snapshot.lon,
                osm_zoom,
            )
            renderer._load_osm_tile = Mock(
                side_effect=lambda pygame_module, z, x, y: (
                    object()
                    if pygame_module is not None
                    and (z, x, y) == (osm_zoom, tile_x, tile_y)
                    else None
                )
            )
            pygame_module = fake_pygame()
            renderer._draw_osm_map(
                pygame_module,
                FakeSurface((368, 448)),
                frame,
            )
            self.assertEqual(
                {call.args[1] for call in renderer._load_osm_tile.call_args_list},
                {osm_zoom},
            )
            self.assertEqual(pygame_module.transform.smoothscale.call_count, 1)
            return pygame_module.transform.smoothscale.call_args.args[1]

        scaled_size_14 = draw_center_tile(zoom_14)
        scaled_size_15 = draw_center_tile(zoom_15)
        self.assertNotEqual(scaled_size_14, scaled_size_15)

    def test_panned_frame_anchors_tiles_and_rider_to_computed_look_point(self):
        renderer = DisplayRenderer()
        snapshot = RenderSnapshot(
            lat=47.0,
            lon=8.0,
            heading_deg=35.0,
            map_orientation=MapOrientation.HEAD_UP.value,
            pan_active=True,
            pan_offset_px=(400.0, -30.0),
        )
        frame = renderer.render(
            snapshot,
            route_points=(
                {"lat": snapshot.lat, "lon": snapshot.lon},
                {"lat": 47.0001, "lon": 8.0001},
            ),
        )

        zoom_idx = nav_core.zoom_level_to_idx(snapshot.zoom)
        expected_look = nav_core.compute_look_point_from_pan(
            snapshot.lat,
            snapshot.lon,
            snapshot.pan_offset_px,
            zoom_idx,
            frame.width,
            True,
            snapshot.heading_deg,
        )
        self.assertEqual(frame.look_position, expected_look[:2])
        self.assertNotEqual(frame.rider_position, (frame.width / 2, frame.height / 2))
        self.assertEqual(frame.route_points[0], frame.rider_position)

        osm_zoom = nav_core.SIM_TO_OSM_ZOOM[zoom_idx]
        center_tile = nav_core.resolve_center_tile_and_anchor(
            frame.look_position[0],
            frame.look_position[1],
            osm_zoom,
        )[:2]
        loaded = []
        renderer._load_osm_tile = Mock(
            side_effect=lambda *args: loaded.append(args[1:])
        )
        pygame_module = fake_pygame()
        renderer._draw_osm_map(
            pygame_module,
            FakeSurface((frame.width, frame.height)),
            frame,
        )
        self.assertIn((osm_zoom, *center_tile), loaded)

        recentered = renderer.render(
            RenderSnapshot(
                lat=snapshot.lat,
                lon=snapshot.lon,
                heading_deg=snapshot.heading_deg,
                map_orientation=snapshot.map_orientation,
                pan_active=False,
                pan_offset_px=(0.0, 0.0),
            ),
        )
        self.assertEqual(recentered.look_position, (snapshot.lat, snapshot.lon))
        self.assertEqual(
            recentered.rider_position,
            (recentered.width / 2, recentered.height / 2),
        )

    def test_smoothscale_value_error_falls_back_to_scale(self):
        with tempfile.TemporaryDirectory() as temp_dir:
            snapshot = RenderSnapshot(
                lat=47.0,
                lon=8.0,
                heading_deg=35.0,
                map_orientation=MapOrientation.NORTH_UP.value,
            )
            zoom = nav_core.SIM_TO_OSM_ZOOM[
                nav_core.zoom_level_to_idx(snapshot.zoom)
            ]
            tile_x, tile_y, _, _ = nav_core.resolve_center_tile_and_anchor(
                snapshot.lat,
                snapshot.lon,
                zoom,
            )
            tile_path = Path(temp_dir) / str(zoom) / str(tile_x) / f"{tile_y}.png"
            tile_path.parent.mkdir(parents=True)
            tile_path.touch()

            renderer = DisplayRenderer(tile_dir=temp_dir)
            pygame_module = fake_pygame()
            pygame_module.transform.smoothscale.side_effect = ValueError(
                "unsupported smooth scaling"
            )
            frame = renderer.render(snapshot)
            target = FakeSurface((frame.width, frame.height))

            renderer._draw_osm_map(pygame_module, target, frame)

            pygame_module.transform.smoothscale.assert_called_once()
            pygame_module.transform.scale.assert_called_once()

    def test_navigation_renderer_uses_only_supplied_render_tiles(self):
        import pygame
        from amoled_Pysim.Garmin_pydisp import NavigationDisplayRenderer

        pygame.init()
        try:
            pygame.display.set_mode((1, 1))
            renderer = NavigationDisplayRenderer()
            snapshot = RenderSnapshot(lat=32.750578, lon=35.243729, zoom=14,
                                      map_orientation="NORTH_UP")
            wanted = ((14, 9795, 6612),)
            frame = renderer.render(snapshot, render_tiles=wanted)
            renderer._load_osm_tile = Mock(return_value=None)
            renderer._draw_osm_map(pygame, pygame.Surface((368, 448)), frame)
            self.assertEqual([call.args[1:] for call in renderer._load_osm_tile.call_args_list],
                             list(wanted))
        finally:
            pygame.quit()


if __name__ == "__main__":
    unittest.main()
