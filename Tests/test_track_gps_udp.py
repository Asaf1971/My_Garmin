import unittest
from datetime import datetime, timezone

from amoled_Pysim.comm_and_io import GpsSample
from amoled_Pysim.gps_udp_receiver import parse_nmea_sentence
from amoled_Pysim.track_gps_udp import format_rmc


class TrackGpsUdpTests(unittest.TestCase):
    def test_rmc_contains_only_gps_fields_and_round_trips(self):
        sample = GpsSample(
            source="GPX", seq=1, timestamp_sec=0.5,
            lat=-32.750578, lon=35.243729, alt_m=13.0,
            speed_mps=2.5, bearing_deg=91.0,
        )
        sentence = format_rmc(
            sample, datetime(2026, 12, 20, 12, 34, 56, tzinfo=timezone.utc)
        ).decode("ascii").strip()
        parsed = parse_nmea_sentence(sentence)
        self.assertEqual(sentence.split("*", 1)[0].split(",")[0], "$GPRMC")
        self.assertAlmostEqual(parsed["lat"], sample.lat, places=5)
        self.assertAlmostEqual(parsed["lon"], sample.lon, places=5)
        self.assertAlmostEqual(parsed["speed_mps"], sample.speed_mps, places=3)
        self.assertAlmostEqual(parsed["bearing_deg"], sample.bearing_deg)
        self.assertIsNone(parsed["ele"])

    def test_rmc_rejects_out_of_range_coordinates(self):
        sample = GpsSample(source="GPX", seq=1, timestamp_sec=0, lat=91, lon=0)
        with self.assertRaises(ValueError):
            format_rmc(sample)


if __name__ == "__main__":
    unittest.main()
