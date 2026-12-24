import os
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

import pygame

from amoled_Pysim.comm_and_io import RenderSnapshot
from cpp_core_parity.hybrid_tile_diagnostic import CoverageRenderer, point_ranges
from cpp_core_parity.shared_osm_tiles import select_osm_tiles
from display import IMOLED_disp


class SharedTileSelectionTests(unittest.TestCase):
    def test_selects_five_unique_osm_tiles_and_tracks_pan(self):
        args = (32.750578, 35.243729, 14)
        normal = select_osm_tiles(*args, 0, (0, 0), 368, 371)
        panned = select_osm_tiles(*args, 0, (-120, 80), 368, 371)
        rotated = select_osm_tiles(*args, 90, (-120, 80), 368, 371)
        self.assertEqual(normal[0], (14, 9795, 6612))
        self.assertEqual(len(set(normal)), 5)
        self.assertEqual(len(set(panned)), 5)
        self.assertEqual(len(set(rotated)), 5)
        self.assertNotEqual(normal[0], panned[0])

    def test_formats_nonconsecutive_point_ranges(self):
        self.assertEqual(point_ranges([1, 2, 4, 7, 8]), "1-2, 4, 7-8")


class CoverageTests(unittest.TestCase):
    def test_missing_and_loaded_tiles_are_counted_separately(self):
        with patch.dict(os.environ, {"SDL_VIDEODRIVER": "dummy"}):
            pygame.display.init()
            pygame.display.set_mode((1, 1))
            try:
                with tempfile.TemporaryDirectory() as tmp:
                    root = Path(tmp)
                    snapshot = RenderSnapshot(
                        lat=32.750578, lon=35.243729, zoom=14,
                        map_orientation="NORTH_UP", brightness_pct=100,
                    )
                    x0, y0, x1, y1 = IMOLED_disp.MAP_VIEWPORT_BOUNDS
                    keys = select_osm_tiles(snapshot.lat, snapshot.lon, 14, 0, (0, 0), x1 - x0, y1 - y0)
                    renderer = CoverageRenderer(root)
                    renderer.tiles = keys
                    frame = renderer.render(snapshot, active_tiles=keys)
                    target = pygame.Surface((368, 448))
                    renderer._draw_osm_map(pygame, target, frame)
                    self.assertEqual(renderer.uncovered, renderer.viewport_pixels)
                    self.assertEqual(sum(renderer.uncovered_quadrants.values()), renderer.uncovered)
                    self.assertEqual(renderer.uncovered_bounds, (x0, y0, x1 - x0, y1 - y0))
                    self.assertLess(renderer.selected_uncovered, renderer.uncovered)
                    self.assertTrue(all(value.startswith("missing:") for value in renderer.loads.values()))

                    tile_path = root / str(keys[0][0]) / str(keys[0][1]) / f"{keys[0][2]}.png"
                    tile_path.parent.mkdir(parents=True)
                    tile = pygame.Surface((256, 256))
                    tile.fill((0, 255, 0))
                    pygame.image.save(tile, str(tile_path))
                    renderer = CoverageRenderer(root)
                    renderer.tiles = keys
                    renderer._draw_osm_map(pygame, target, frame)
                    self.assertLess(renderer.uncovered, renderer.viewport_pixels)
                    self.assertGreaterEqual(renderer.uncovered, renderer.selected_uncovered)
                    self.assertEqual(sum(renderer.uncovered_quadrants.values()), renderer.uncovered)
                    self.assertEqual(renderer.loads[keys[0]], str(tile_path))
            finally:
                pygame.display.quit()


if __name__ == "__main__":
    unittest.main()
