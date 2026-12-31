# Desktop communication parity

From the repository root, with CMake, a C++17 compiler, `gpxpy` and `geopy`
installed, run:

```powershell
.\.venv\Scripts\python.exe cpp_core_parity\verify_comm_and_io.py
```

`UdpIngress` adapts datagrams supplied by the caller; it does not open a
socket or connect to firmware. `HYBRID_SNAPSHOT` accepts version 1
`NAV_RENDER_SNAPSHOT` JSON and returns a snapshot and up to five tile keys.
The optional `page`, `recording_elapsed_sec`, `power_level`,
`main_menu_selection`, `clock_hhmm`, and `elevation_m` fields are validated and retained;
`sim_time_sec` and optional scenario metadata are retained in the ingress
result. When a packet clock is absent or null, ingress derives its clock from
simulation time. The standalone hardware renderer instead uses its RTC.
The keys' z component is the zoom index (`zoom - 11`), and the snapshot
contains the pan offsets. The wire protocol rejects zooms outside 11-16;
`NavTickInput` accepts finite fractional zooms, rounds to the nearest integer
with ties to even (14.5 becomes 14; 15.5 becomes 16), then clamps to 11-16.
The integer `clamp_zoom` overload clamps directly; the fractional overload
returns false for non-finite inputs.

Snapshot packets reject headings outside `[0, 360)`, while `NavSolution`
validation normalizes finite headings modulo 360. The C++ solution validator
also rejects duplicate tile keys and more than five keys; Python's current
`validate_nav_solution` does not enforce those two restrictions.

The C++ snapshot is still not a full implementation of Python's snapshot
factory: boot progress is not exported, battery and charger
are not wired to hardware, and factory validation/fallback rules differ.
The UI event guard/router, full settings/overlay interactions, and hardware
Python-style sprite rendering are not implemented. SETTINGS activation is an
intentional temporary no-op in the standalone touch UI. The hybrid receiver
remains map-only and its JSONL log records a subset of snapshot fields.
See [PARITY_MATRIX.md](PARITY_MATRIX.md) for the item-by-item comparison and
remaining discrepancies against the specified master baseline.

`RAW_GPS_FOR_CORE` merges RMC/GGA fixes with matching UTC times within a
datagram (not across datagrams). The caller supplies sequence and monotonic
time; RMC supplies optional UTC epoch, and GGA supplies optional altitude,
quality, satellites, HDOP and geoid separation. An RMC void or GGA quality
zero produces an explicit `valid=false`, `has_fix=false` update. GSA, GSV,
VTG are ignored after checksum validation. ZDA supplies a separate UTC epoch;
it has no fix-validity flag and must be associated with a fresh valid fix
before use. Missing altitude is marked
unavailable, not treated as a measured zero. The hybrid snapshot mode is used
by the desktop UDP sender and the hybrid AMOLED firmware.
Elevation remains unavailable until an altitude is received, then retains the
last known altitude. Speed from RMC is held for up to three seconds across
missing-speed samples or empty ticks; explicit no-fix clears it immediately
when extrapolation is disabled.

The standalone recorder uses GPS UTC or the RTC's fixed local offset, set by
`NAV_RTC_UTC_OFFSET_MINUTES` (default +120). It does not apply daylight-saving
rules. Points without a valid, strictly increasing timestamp are rejected and
reported; RTC-only fixes within the same second can therefore be rejected.
GPX output is written and synced to a temporary file before it is renamed.

## Raw GPX replay diagnostic

`amoled_Pysim\raw_gpx_replay.py` is an opt-in sender: it does not change the
normal GPX stream or the existing bundled sender. It derives speed and bearing
from consecutive GPX points, preserves missing altitude, and emits GPX times to
millisecond precision. `--mix split` sends RMC and GGA as separate datagrams for
each point; `--mix alternating`, `rmc`, and `gga` send one sentence per point.
`--pacing gpx` uses actual GPX time gaps; `fixed` uses 0.5 seconds per point.
GPX times must be present, timezone-aware, and strictly increasing.

To send to a recording device (start recording on the device first):

```powershell
python amoled_Pysim\raw_gpx_replay.py --board-ip <DEVICE_IP> --track data\track-000012.gpx --mix split --pacing gpx --start-point 393 --steps 3
```

For a reproducible host diagnostic, build the C++ harness and choose a log path:

```powershell
cmake -S cpp_core_parity -B cpp_core_parity\build
cmake --build cpp_core_parity\build --config Release --target raw_replay_harness
python amoled_Pysim\raw_gpx_replay.py --harness cpp_core_parity\build\Release\raw_replay_harness.exe --track data\track-000012.gpx --mix split --pacing gpx --log C:\path\to\telemetry.jsonl
```

The harness feeds individual datagrams directly to firmware C++ ingress, applies
the firmware timestamp check and track accumulator, and runs navigation once per
accepted datagram. Each JSONL row reports the input point and sentence, modeled
set/clear/re-set transition and reason, timestamp source and delta, speed, sample
and last buffered elevation, gain, and change flags. It uses a virtual RTC
initialized to the first point's whole UTC second plus `--rtc-offset`, then
advances it by the selected pacing. It does not model RTC synchronization,
Wi-Fi, the firmware navigation tick schedule, SD, or the diagnostic ring's
cooldown. Thus its transitions are not hardware captures and the selected RTC
model can materially change the result. Live-device telemetry must be collected
separately from device serial/diagnostics.

## Hybrid render tiles and cache

Hybrid snapshots may include `render_tiles`, a separate list of 1–16 unique
absolute OSM `[zoom, x, y]` IDs. The existing `active_tiles` remain local
navigation-grid keys; packets without `render_tiles` retain legacy rendering.
The sender's viewport selector uses `DEFAULT_RENDER_CAP` in
`amoled_Pysim/osm_render_tiles.py` (default 16). It raises an error rather
than silently dropping required tiles. Its two-pixel safety margin selected up
to nine tiles in the six full-track zoom-14 scenarios and up to eleven during
free-play, so a cap of nine is insufficient for the latter.

The hybrid firmware's `HYBRID_CACHE_CAP` defaults to 32 decoded RGB565 tiles;
LRU eviction excludes every tile in the current render set.
`HYBRID_DIRECTIONAL_PREFETCH` enables a movement-based prefetch when set to 1
at build time; it defaults to 0. Cache counters include prefetch accesses.
`pinned_eviction_attempts` counts violations caught by the final eviction
guard, not pinned entries skipped while searching.

32 decoded 256×256 RGB565 tiles require 4,194,304 bytes. The 368×448 RGB565
framebuffer adds 329,728 bytes, totaling 4,524,032 bytes (about 4.314 MiB),
before cache metadata, the PNG decoder, and other allocations. Actual free
PSRAM and SD performance must be checked on the device.

To run the full track and scripted zoom/pan/orientation stress test:

```powershell
.\.venv\Scripts\python.exe cpp_core_parity\track_tile_stress.py --output-dir C:\path\to\output
```

The output directory must already exist. Use `--points 300` for a shorter
run. The runner writes a per-frame CSV, JSON summary and JSONL fault log,
and returns a nonzero status for any gap, missing tile, selector error or
desktop load exceeding 500 ms. It checks local PNG/BIN availability and uses
the production C++ geometry and LRU metadata on the desktop, with prefetch
disabled. Selection gaps are counted independently of missing-file pixels.
This simulation does not establish physical display, SD, PSRAM, or deadline
behavior on the ESP32.

## Live hybrid tile diagnostic

With the project's Python environment, CMake, and local `map_tiles` files,
run the following with an existing writable output directory:

```powershell
.\.venv\Scripts\python.exe cpp_core_parity\hybrid_tile_diagnostic.py --output-dir C:\path\to\output
```

The window runs the first 300 track points for each of six NU/HU and pan
scenarios at zoom 14. Magenta indicates an uncovered viewport pixel. The CSV
and summary separate selection gaps from missing or invalid local tile files.
The selector samples the viewport every eight pixels and picks the center and
up to four additional OSM IDs; it does not prove that this is the optimal
choice of five tiles. Use `--fps` to adjust replay speed, `--points` to change
the number of track points, or `--tile-dir` to select a local tile root.

The diagnostic passes shared OSM IDs to a desktop C++ geometry/key-resolution
probe via a test-only adapter. It does not test the production UDP protocol,
physical firmware, or files on an SD card. Production rendering defaults and
the navigation contract are unchanged.
