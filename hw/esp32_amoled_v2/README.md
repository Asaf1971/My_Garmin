# ESP32-S3 AMOLED V2 bring-up

The default PlatformIO environment is the isolated UDP test. The
`imoled_navigation` environment also builds the C++ navigation core from
`cpp_core_parity`. The display and I2C programs have not been validated on
hardware.

The generic ESP32-S3 board configuration assumes 16 MB QIO flash and 8 MB
octal PSRAM. Waveshare documents 16 MB flash and 8 MB PSRAM, but verify the
actual board revision, flash, memory mode, power management, and pin mapping
before any upload. The configured partition table is not claimed to match the
factory table; uploading it could overwrite existing data. The current
PlatformIO platform uses Arduino-ESP32 2.0.17;
Waveshare's Arduino examples specify at least 3.0.6. This skeleton does not
include those examples or their V2 drivers. Choose and validate a compatible
toolchain and V2-specific drivers before implementing peripherals.

## Five-tile PSRAM motion test

The separate `osm_five_tile_test` environment is hardware-unverified and does
not change the default firmware. It preloads a fixed cross of five 256x256 OSM
tiles at zoom 15 into PSRAM, plus a 368x448 RGB565 framebuffer (985,088 bytes
total, excluding decoder and other allocations). It uses the existing 1-bit
SD_MMC pins and CO5300/GFX setup. The map is head-up, with pixels enlarged 2x
using nearest-neighbor sampling. Heading increases smoothly from 0 to 375
degrees across the planned legs, crossing 360 degrees to exercise wrap-around.
The fixed cross has no diagonal tiles or dynamic recentering, so rotation can
expose uncovered pixels; these are displayed in black, not treated as errors.
This is a fixed test cross, not a general-purpose scrolling or eviction cache.

Copy five tiles to the SD card, for example:

```text
/map_tiles/15/19569/13219.png  center
/map_tiles/15/19569/13218.png  top
/map_tiles/15/19569/13220.png  bottom
/map_tiles/15/19570/13219.png  right
/map_tiles/15/19568/13219.png  left
```

The equivalent `/tiles/15/x/y` paths are also searched. Each tile must be a
256x256 PNG or a 131,072-byte, row-major, little-endian RGB565 `.bin`. PNG is
preferred over BIN within each root; `/map_tiles` is searched first. The
full-screen raw format accepted by the single-tile test is not a map tile and
is not accepted here. Change `kCenterX` and `kCenterY` in
`src/Tests/osm_five_tile_test.cpp` and rebuild to use another interior tile and
its four neighbors. Missing, invalid, or unreadable tiles stop the test rather
than displaying a partial map.

Build without uploading:

```powershell
$Pio = Join-Path $env:USERPROFILE ".platformio\penv\Scripts\platformio.exe"
& $Pio run -d hw\esp32_amoled_v2 -e osm_five_tile_test -j 1
```

After following the backup and recovery precautions below and deliberately
uploading the test firmware, monitor USB serial at 115200 baud. It starts at
the center and runs once: up 30 s, down 60 s, back 30 s, right 30 s, left
60 s, and back 30 s. Offsets and targets are **display pixels**, so 512 pixels
equal one OSM tile; positive Y is south. `LEG_START`, `PROGRESS` (about once a
second), `LEG_END`, and `COMPLETE` report elapsed times, offsets, heading,
normalized heading, and the active tile mask. Each `FRAME` reports uncovered
pixels and synchronous flush time. Each `DISPLAY` leg summary reports total and
maximum uncovered pixels, frames with gaps, and average and maximum flush time.
`CACHE` lists all allocated tiles, and `ACTIVE` lists the tiles intersecting the
current viewport. PNG `decode_wall_us` includes SD reads;
`sd_read_seek_us` measures callback reads and seeks and is not additional time.
The raw timing includes open and read. Slow flushes or serial logging may
increase actual leg durations; the time-based positions skip frames rather
than slowing the planned motion. Reset the board to repeat.

## Navigation playback and desktop display

### Standalone hardware navigation + local rendering

The `navigation_render` PlatformIO environment bundles the C++ navigation
core (`comm_and_io`, `nav_core`, and `state_machine`) with the on-device OSM
renderer, 32-tile pinned LRU PSRAM cache, Wi-Fi GPS ingress, CST820 touch-pan
input, and SD task logger. It compiles those shared core sources directly from
`cpp_core_parity` through `navigation_render_build.py`; the source filter
selects one firmware `main.cpp` and does not link the hybrid snapshot app or
the GPX-reader demo, avoiding duplicate entry points.

The required app sources are:

- `src/navigation_render/main.cpp`
- `src/navigation_render/rtc_clock.h`, `ui_layout.h`, `stats_screen.h`, `button_controls.h`,
  `recording_track.h`, `fault_log.h`, and `wifi_network.h`
- `src/hybrid_amoled/geometry.h` and `src/hybrid_amoled/tile_cache.h`
- `src/osm_single_tile.cpp` and `src/osm_single_tile.h` (SD_MMC setup)
- `cpp_core_parity/comm_and_io.cpp` and `.h`
- `cpp_core_parity/nav_core.cpp` and `.h`
- `cpp_core_parity/state_machine.cpp` and `.h`
- `src/navigation/imoled_config.h` (private local Wi-Fi/UDP settings)
- `navigation_render_build.py` and the `navigation_render` PlatformIO target

To receive GPS over UDP, create `imoled_config.h` from
`src/navigation/imoled_config.example.h` if needed, then set the board's Wi-Fi
credentials and UDP port. For hotspot use, set `kWifiApPassword` locally to a
private WPA2 passphrase of 8–63 characters. The empty example password disables
the AP and logs an error; it never creates an open network. Keep the configured
header and resulting firmware private. Build and flash from the repository root:

```powershell
$Pio = Join-Path $env:USERPROFILE ".platformio\penv\Scripts\platformio.exe"
& $Pio run -d hw\esp32_amoled_v2 -e navigation_render
& $Pio run -d hw\esp32_amoled_v2 -e navigation_render -t upload
& $Pio device monitor -d hw\esp32_amoled_v2 -b 115200
```

#### Direct phone connection (SoftAP)

1. In `imoled_config.h`, set the AP passphrase and optionally change
   `kWifiApSsid`, `kWifiApChannel` (1–13), `kWifiApIp`, or
   `kWifiStaTimeoutMs`. The default IP is `192.168.4.1` with a `/24` subnet
   and gateway equal to the AP IP. `kDesktopPort` (default `5005`) is shared
   by STA and AP.
2. Select `nav_wifi::Mode::AP_ONLY` for rides, or leave
   `STA_WITH_AP_FALLBACK` to try STA first and start the AP after 15 seconds
   without a connection. `STA_ONLY` disables the AP. Rebuild and upload.
3. Join the configured AP on the phone. If the phone warns that the network
   has no internet, choose to stay connected. In the phone's GPS/NMEA sender,
   configure **UDP**, destination `192.168.4.1`, and port `5005` (or the
   configured AP IP and `kDesktopPort`).
4. Check serial output: `[WIFI] AP started` gives the IP, and `[STATUS]`
   reports `net=AP`, AP clients, and UDP readiness. Send GPS and check for
   navigation updates. The UDP protocol is unauthenticated; only connect
   trusted devices to this WPA2-protected AP.

The fallback AP remains enabled if STA reconnects. In concurrent STA+AP mode,
the radio shares a channel with the upstream access point, so reconnecting STA
may briefly interrupt phone Wi-Fi. UDP is rebound on interface transitions.

For a laptop connected to the board's AP, the existing sender is
`track_gps_udp.py` (there is no `track_gps_udp_2.py` in this branch):

```powershell
.\.venv\Scripts\python.exe amoled_Pysim\track_gps_udp.py --board-ip 192.168.4.1 --port 5005
```

The board receives GPS fixes only. Send `track01.gpx` from another terminal,
over home Wi-Fi, substituting the board's STA IP and using the same port configured in
`imoled_config.h`:

```powershell
.\.venv\Scripts\python.exe amoled_Pysim\track_gps_udp.py --board-ip 192.168.1.198 --port 5005
```

The Python sender runs at 2 Hz and sends one UDP datagram per fix containing
checksummed `$GPRMC` and `$GPGGA` sentences with a shared UTC timestamp. RMC
provides position, speed and bearing; GGA provides fix quality and GPX altitude.
The hardware parser merges both lines with matching times into one GPS sample,
preserving RMC speed, bearing and UTC alongside GGA altitude and fix metadata.
Void RMC or zero-quality GGA reports loss of fix; GSA, GSV and VTG
sentences are ignored. ZDA can supply UTC for RTC synchronization when its
time matches a valid fix received within three seconds. Use `--sentences rmc` or `--sentences gga`
to select one sentence, `--loop` to repeat the track, and `--steps` to cap the
number of transmitted fixes. GGA defaults to 8 satellites, 0.9 HDOP and 0.0 m
geoid separation; `--satellites`, `--hdop` and `--geoid-separation` override
those values. There are no navigation snapshots or tile IDs on this UDP path.
Firmware derives its frame render set from the current view, capped at 16
tiles, and holds decoded tiles in its 32-tile PSRAM LRU. SD tiles may be
256x256 PNG or 131,072-byte little-endian RGB565 BIN files under
`/map_tiles/z/x/y` or `/tiles/z/x/y`.

After boot the firmware stays in the main menu. Tap NAVIGATION to enter the
map; the brightness card's `-` and `+` change the display level. SETTINGS
touches are an intentional temporary no-op and do not open a settings screen.
Drag a finger on the map to pan, swipe down to view stats and up to return to
the map, or tap the page indicators. Tap the recording control to cycle
record/pause and hold it for one second to stop recording. The center control
recenters a panned map; otherwise it toggles head-up/north-up.
Zooming while panned keeps the same geographic point at the map center.
Without new GPS fixes, the standalone renderer holds the last GPS position
and distance rather than extrapolating. It holds the last RMC speed for up to
three seconds across missing-speed fixes or empty ticks, then displays zero;
an explicit no-fix report clears speed immediately. The stats screen displays
the last known elevation, or `-- m` before an altitude has been received.
The existing GPS-loss indicator may still show `IMU`, but no IMU is connected.
Recording faults are buffered in PSRAM and written to SD after GPX finalization;
see [DIAGNOSTICS.md](DIAGNOSTICS.md) for the format, limits and failure handling.

While recording, accepted GPS fixes form a green trail buffered in PSRAM; no
track file is written to the SD card during the session. On stop, the complete
track is exported as a Strava-compatible GPX 1.1 file at
`/recordings/track-NNNNNN.gpx`. Paused fixes are omitted; the trail connects
the last pre-pause point to the first resumed point. The stats distance and
elevation gain use the buffered track points; speed remains the live GPS
speed. Stopping or starting a recording clears the trail, distance, elevation
gain, and recording timer, but does not delete the GPX file. Points include UTC
timestamps and altitude when available. GPS UTC takes precedence; otherwise the RTC is
interpreted using `NAV_RTC_UTC_OFFSET_MINUTES`, which defaults to +120 minutes
and does not automatically adjust for daylight saving time. Fixes with missing
or non-increasing timestamps are rejected and reported as `GPX ERROR`; an
RTC-only stream can therefore record at most one point per second. The error
clears when a later valid point is buffered, a recording is successfully
stopped, or a new recording starts. The serial log identifies the timestamp
failure or storage error. The GPX is written to a temporary file, synced and
closed before being renamed.
Storage or PSRAM errors stop the recording. Incomplete files are removed after
write failures when possible.

The BOOT button is the top control and PWR is the bottom control. On the map,
a short BOOT press starts, pauses, or resumes recording; hold it for one
second to stop. A short PWR press cycles menu selections, a 1.5-second hold
switches between navigation and menu, and a 4-second hold enters software-off.
Release PWR when the shutdown notice appears. The firmware configures and
reads back the AXP2101 for an 8-second physical power-off hold and a 2-second
power-on hold. It reports configuration errors over serial and refuses
software-off if the key configuration is unavailable. The firmware uses GPIO0
and AXP2101 power-key edge events; verify both buttons on the actual board.

Software-off displays `POWERING OFF...`, stops and exports any recording,
then shows blinking eyes at reduced brightness. The ESP32 and panel remain
powered. Release PWR, then hold it again for 8 seconds for the PMIC to request
hardware-off. Software does not wake on that hold. To power on, hold PWR for
approximately 2 seconds and release when the board starts; the AXP2101 does
not support a 4-second power-on threshold. The PMIC must retain battery or USB
power to detect the button; its timing settings may reset after complete loss
of PMIC power. USB insertion or another supply may
cause an immediate restart or leave some circuits powered. A hardware reset can
also remove the eyes without cutting power. The eyes disappearing alone do not
prove that voltage was cut: verify the rails or supply current on the board.
Hardware-off, restart and timings have not been physically verified. The
settings screen remains incomplete.

Touch is polled at a nominal 10 ms interval, including during map rendering
and between display-transfer strips. The periodic serial status includes
`touch_gap_max_ms`, the largest observed interval between touch polls in that
status period; blocking hardware operations can make it longer than 10 ms.

The PCF85063 RTC at I2C address `0x51` supplies the top-bar clock on the boot,
menu, stats and map screens. An unavailable, stopped or invalid RTC shows
`--:--` and reports its status over serial. Valid GPS RMC time, or ZDA time
associated with a fresh valid fix, can set the RTC using the same fixed local
offset as the recorder. GPS time must be in 2020-2099, not regress relative to
previously accepted GPS time, and not move a valid RTC backwards. The RTC is
read before setting and verified afterwards. Successful synchronization is
limited to once per five minutes; failed attempts retry after 30 seconds.
If the normal clock read detects a fault, a new attempt may occur after the
30-second retry interval instead of waiting five minutes.
The RTC stores local time, not UTC, and the fixed offset does not adjust for
daylight saving. Serial reports sync failures and successful verification.
Power-loss retention depends on the board's RTC power supply; after loss of
clock integrity, a fresh valid GPS time is needed to resynchronize. The write
and full battery-drain behavior require verification on the physical board.
USB serial commands are line-based:
`c` recenters, `z(0)` through `z(5)` select zoom 11 through 16, `H` selects
head-up, `N` selects north-up, and `m` returns to the main menu. `PWROFF`
requests software-off; `WAKE` is disabled so a serial command cannot remove
the eyes without a hardware restart or power cycle. Commands are case-sensitive.
These commands and touch pan are routed
through `NavigationStateMachine`; zoom bounds use `ZOOM_MIN_LEVEL` and
`ZOOM_MAX_LEVEL`. `q` writes the current run log immediately. Otherwise the
firmware closes a run after 1.5 seconds without GPS packets. It appends
per-task count/total/average/maximum execution times and PSRAM usage as a
percentage of 8 MiB to `/navigation_task_log.csv` on the SD card.

The firmware fails startup if display/SD initialization or the minimum PSRAM
allocation fails. Validate touch coordinate calibration, actual SD tile
coverage and logging on the physical board; desktop builds cannot prove those
hardware behaviors.

The on-device controls use the Python baseline's principal bounds, but the
display uses simplified GFX icons and fonts rather than its antialiased PIL
sprites. The standalone renderer reads the AXP2101 at `0x34` every five seconds
without changing its configuration: ID `0x03`, input/battery status `0x00` and
`0x01`, and fuel-gauge percentage `0xa4`. Battery status is shown on the main
menu and map only; `--%` means the chip, battery or gauge cannot be read.
An I2C failure falls back to 0% and no
charger in the snapshot while retaining the previous power level.
Charger-connected means VBUS is good and present; `CHG` indicates active
charging and `USB` indicates a connected supply. Low battery is shown below
20%; `LOW_POWER` enters below 20% without a charger and clears at 35% with
the charger connected, matching simulator thresholds without automatically
changing brightness. The firmware does not configure the fuel gauge or infer
SAFE_MODE from voltage. The larger map battery indicator beneath the clock uses
the main-menu icon color, with a red low-battery warning below 20%.
Gauge calibration and readings require physical board
verification. Elevation has no
hardware source, and the full Python overlay and settings interaction
is not implemented. The hybrid snapshot receiver remains map-only and does
not use the standalone application's RTC/screen renderer. Physical layout,
RTC wiring and gesture timing still require board verification.

### Hybrid desktop-to-AMOLED test

The `hybrid_amoled` target is hardware-unverified. It includes `comm_and_io`,
but not `nav_core`; Python runs the core at 0.25-second GPX steps and sends
one snapshot every two steps (0.5 seconds). The board listens on `kDesktopPort` from the private
`src/navigation/imoled_config.h` and prints its assigned IP on USB serial.
`kDesktopIp` remains the desktop address; use `--board-ip` for the board.
Keep the configured header and firmware binary private.

Copy OSM 256x256 PNG or little-endian RGB565 BIN tiles to the SD card under
`/map_tiles/z/x/y.png` (or `.bin`; `/tiles` is also supported). The board
resolves an OSM center from the snapshot's panned position and zoom. It maps
each `active_tiles` local-grid offset relative to the first key onto the OSM
center without reversing either axis. Positive local y therefore selects the
next higher OSM y (south on an OSM map).
The selected tiles, including diagonals, are loaded into PSRAM and reused when
possible. The local and OSM grids have different sizes and boundaries, so this
relative mapping is approximate and uncovered areas may still be black. Both
sets of keys are logged separately. A green circle marks the snapshot's
latitude/longitude; it moves with the map when panning.

From the repository root, after following the backup precautions and choosing
to upload:

```powershell
$Pio = Join-Path $env:USERPROFILE ".platformio\penv\Scripts\platformio.exe"
& $Pio run -d hw\esp32_amoled_v2 -e hybrid_amoled -t upload
& $Pio device monitor -d hw\esp32_amoled_v2 -b 115200
```

In another terminal, replace the example address with the board IP printed by
the monitor:

```powershell
.\.venv\Scripts\python.exe amoled_Pysim\Garmin_pydisp.py --board-ip 192.0.2.1
```

This opens the interactive scheduler window: drag to pan, use the on-screen
zoom control, `M` for orientation, and `S` or the gear for settings. It reads
`data/track01.gpx` and stops at the last point; `--track` selects another GPX
and `--steps` limits a run. It fails clearly if the track or private config is
missing. `--board-port` (alias `--tx-port`) must match the board's configured
`kDesktopPort`. For a separate, passive desktop viewer, start it first with
`Garmin_pydisp.py --listen-port 5006`, then add `--listen-port 5006` to the
sender command; the viewer receives a copy at `kDesktopIp:5006`.

The sender appends full payloads to `logs/hybrid_tx.jsonl`; override with
`--tx-log` to isolate a run. The board appends raw received payloads, validation
status, applied values, OSM tile load status, uncovered pixels, render and flush times
to `/hybrid_rx.jsonl` on the SD card, flushing each record. It stops accepting
packets on a log write/sync failure. Serial `[RX]` lines also show `sync_us`,
`total_us`, and `over_budget=1` when processing reaches 500 ms. These timings
must be checked on the actual board, especially when tiles are loaded.
Power down safely, copy the SD log to the
desktop, then compare:

```powershell
.\.venv\Scripts\python.exe amoled_Pysim\compare_hybrid_logs.py logs\hybrid_tx.jsonl C:\path\to\hybrid_rx.jsonl
```

The comparison reports missing, duplicate, invalid, unapplied and mismatched
packets. UDP delivery is not guaranteed; slow SD loads or display flushes may
drop packets before the application receives them. A matching log confirms
recorded execution parameters, not pixel correctness or physical display
operation. The unauthenticated UDP test should run only on a trusted network.
Logs contain location data; keep them private. Use fresh log paths or matching
log sets for each run.

The `imoled_navigation` environment is a **hardware-unverified integration**.
It brings up the existing CO5300 display and SD pins, then remains in
`MAIN_MENU` after boot. Send `n` over serial to enter `NAV_RECORDING` with
`IDLE_NAV` recording state.
The fixed tick is 0.25 seconds; it consumes at most one available GPX point per
tick, independent of GPX time intervals. GPX timestamps are used for speed calculations. Speed uses
the core's spherical haversine distance rather than Python's WGS84 geodesic.
The bounded streaming XML reader reads `/data/track01.gpx` on the SD card and
loops at the end. On a loop, speed for the first point is zero; the core's
distance still includes the displacement from the previous last point.

If SD mounting or GPX parsing fails, the error is logged and included in
`track_status`; the scheduler continues without fixes. If no fix was ever
received, the transmitted status is `NAV_FAIL`. After a prior fix, the core
continues its GPS-loss/IMU behavior. Reboot or restart the test scenario to retry
a track error; an SD mount failure requires a reboot.
Display initialization failure enters `ERROR`. Serial input provides a
bounded queue of `+`/`-` zoom, `o` orientation, `w`/`a`/`s`/`d` pan and `r`
recenter commands; physical touch and recording controls are not implemented.

The board screen currently shows status text, not a rendered map. The core
cache tracks tile keys and load/evict metadata only; no BSP SD-to-PSRAM tile
loader is wired into this application. The selected keys are local grid keys,
not OSM tile coordinates. The desktop renderer independently uses OSM tiles.
Battery and charger values are configured constants and every packet marks
them with `power_simulated: true`; they are not sensor readings. The existing
peripheral drivers and board revision/pin assumptions must be validated before
treating this as a complete hardware application.

1. Copy the desired GPX file to `/data/track01.gpx` on the SD card. Ensure the
   desktop's `map_tiles` directory contains the desired OSM PNG tiles; absent
   tiles are shown as the renderer's background grid.
2. Create the local, ignored configuration only if it does not already exist:

   ```powershell
   $Config = "hw\esp32_amoled_v2\src\navigation\imoled_config.h"
   if (-not (Test-Path $Config)) {
       Copy-Item "hw\esp32_amoled_v2\src\navigation\imoled_config.example.h" $Config
   }
   notepad $Config
   ```

   Set the Wi-Fi credentials, desktop IP, UDP port, and simulated power values
   there. The example target is `192.168.1.89:5005`; the placeholder Wi-Fi
   credentials deliberately do not connect. Never commit or share the local
   header or the compiled firmware, which contains those credentials.
3. Build, without uploading:

   ```powershell
   $Pio = Join-Path $env:USERPROFILE ".platformio\penv\Scripts\platformio.exe"
   & $Pio run -d hw\esp32_amoled_v2 -e imoled_navigation -j 1
   ```

   The build requires the repository's `cpp_core_parity` sources. See the
   backup and recovery precautions below before deciding whether to upload.
4. On the desktop, using an environment containing `pygame`, `Pillow`,
   `gpxpy` and `geopy`, run:

   ```powershell
   .\.venv\Scripts\python.exe amoled_Pysim\Garmin_pydisp.py --port 5005
   ```

   `--bind` and `--tile-dir` can override the listen address and OSM tile
   directory. Start the listener before powering the board. The window title
   identifies simulated power and track status. Confirm a blue rider dot and
   changing snapshots; inspect the serial log for boot, SD, GPX and UDP errors.
   The devices must be on mutually reachable networks and the desktop firewall
   must allow the selected UDP port.

### Serial-triggered desktop scenario

Start `Garmin_pydisp.py` first, then open the board's serial monitor at 115200
baud and send `t` after navigation has started. The board restarts the GPX track
from the beginning. On the first valid fix and every 30 seconds afterward, it
chooses the orientation randomly, selects a different zoom (11–16) and
brightness (20, 40, 60, 80 or 100 percent), and toggles pan with a random offset.
Other serial controls are ignored during the run. At the end of the track the
scenario stops; normal track looping continues. The firmware repeats the ending
status for five seconds to improve its chance of delivery. The last selected
orientation, zoom, pan and brightness remain in effect after the run.

The desktop writes an incremental `imoled_scenario_*.jsonl` report to the
Windows Desktop, including the OneDrive-redirected Desktop if configured. Each
snapshot records the scenario change number, sender uptime for the change and
send attempt, PC UTC receive and draw timestamps, values, rider position,
frame checks and missing sequence numbers. The final summary marks missing
packets, unobserved changes, draw failures, timeout, interruption or a track
error as incomplete. A short track may end before a second change.

This is best-effort UDP: if no scenario packet arrives, no report can be
created; a lost ending message results in a timeout. Sender uptime and PC time
are different clocks, so the report does not measure one-way latency. A
successful draw and frame checks do not prove that the visual pixels or
physical display were correct. The device serial log remains useful for
investigating changes that were never received.

### UDP snapshot contract

Packets are UTF-8 JSON objects, version `1`, with `msg_type` equal to
`NAV_RENDER_SNAPSHOT`. They contain `boot_id` (uint32 boot identifier), `seq`
(uint64, incremented even on skipped transmissions), `sim_time_sec`,
`active_tiles` (at most five `[zoom_idx, tx, ty]` arrays), `lat`, `lon`,
`speed_kmh`, `heading_deg`, `distance_km`, `elev_gain_m`, `gps_status`,
`gps_lost_sec`, `pos_uncertainty_m`, `state`, `zoom`, `map_orientation`,
`pan_active`, `pan_offset_px`, `rec_state`, `brightness_pct`, `active_overlay`,
`settings_selection`, `batt_pct`, `charger_connected`, `has_fix`, `power_simulated`,
and `track_status` (`PLAYING`, `SD_ERROR`, or `TRACK_ERROR`). The version-1
sender does not emit separate `GPS_SAMPLE` or `UI_EVENT` messages.
Until `has_fix` is true, the desktop hides the rider dot rather than presenting
the core's fallback coordinates as an actual fix.

The listener rejects malformed, out-of-range, duplicate and out-of-order
packets, and remembers retired boot IDs per source IP. UDP provides no
delivery guarantee, authentication or encryption: use a trusted network and
restrict the listening port. Boot IDs are for ordering, not security.

Run the focused desktop tests from the repository root with:

```powershell
.\.venv\Scripts\python.exe -m unittest Tests.test_nav_udp_pipeline Tests.test_render_display_tiles
```

## Isolated one-way UDP test

This separate firmware sends one JSON datagram per second to
`192.168.1.89:5005`; it does not run the display or navigation code.
`timestamp_ms` is milliseconds since boot (not wall-clock time) and wraps
after approximately 49.7 days. `sent` means the local network stack accepted
the packet, not that the desktop received it. Wi-Fi disconnects and socket
errors are logged and do not stop the loop; sequence numbers also advance on
skipped sends.

On the desktop at `192.168.1.89`, from the repository root, start the listener:

```powershell
py -3 amoled_Pysim\amoled_udp_listener.py
```

In another PowerShell terminal, configure and build the sender (replace the
two placeholders in the opened file with your Wi-Fi credentials):

```powershell
Copy-Item hw\esp32_amoled_v2\src\Tests\udp_test_wifi.example.h hw\esp32_amoled_v2\src\Tests\udp_test_wifi.h
notepad hw\esp32_amoled_v2\src\Tests\udp_test_wifi.h
$Pio = Join-Path $env:USERPROFILE ".platformio\penv\Scripts\platformio.exe"
& $Pio run -d hw\esp32_amoled_v2 -e amoled_udp_test -j 1
```

The example header is a template, not the configuration itself. Copy it to
`udp_test_wifi.h` before building the UDP environment. In VS Code, select the
`amoled_udp_test` environment when building or uploading the sender; the
`esp32_amoled_v2` environment builds the separate display firmware.

The local credential file is git-ignored; do not commit or share it. The
compiled firmware also contains the credentials; keep build artifacts private. The
sender's target address, port and interval are constants in
`src/Tests/amoled_udp_test.cpp`. The listener defaults to port 5005; use
`--port 5006` to change it and update the sender to match. Both devices must
be on a mutually reachable Wi-Fi network; allow inbound UDP on that port in
the desktop firewall if necessary.

Uploading replaces board firmware and may overwrite flash data. First follow
the identification, backup and recovery precautions below; upload only when
you have verified recovery and intend to replace the current firmware. With
the board's identified port substituted for `COMx`, run:

```powershell
$Port = "COMx"
& $Pio run -d hw\esp32_amoled_v2 -e amoled_udp_test -t upload --upload-port $Port
& $Pio device monitor -d hw\esp32_amoled_v2 --port $Port --baud 115200
```

Check the serial monitor for `seq` and `status`, and the desktop terminal for
the matching message and sender address. Stop the listener with Ctrl+C.

## Build the display firmware only

From the repository root, using the existing PlatformIO Core installation:

```powershell
$Pio = Join-Path $env:USERPROFILE ".platformio\penv\Scripts\platformio.exe"
& $Pio run -d hw\esp32_amoled_v2 -e esp32_amoled_v2 -j 1
```

This command builds `src/main.cpp` and `src/osm_single_tile.cpp` and produces
`.pio/build/esp32_amoled_v2/firmware.bin`. It does not upload, erase, or
write to the board.

## Identify and back up the board first

The following Windows PowerShell commands are read-only with respect to flash,
but connecting esptool may reset the board and run a temporary RAM stub. Close
serial monitors first. Use a known data-capable USB cable and check the label on
the back of the device for V2. List ports before and after connecting it:

```powershell
$Pio = Join-Path $env:USERPROFILE ".platformio\penv\Scripts\platformio.exe"
& $Pio device list
Get-CimInstance Win32_PnPEntity | Where-Object { $_.Name -match '\(COM\d+\)' } |
    Select-Object Name, PNPDeviceID
```

Select the newly appearing **board** COM port, not a Bluetooth port. If no port
appears, check the cable, power, USB driver and board's bootloader instructions.
Do not guess a port. The following creates a separate Python 3.12 environment
for esptool v5; choose a different unused directory if this one already exists.
Replace `COMx` with the identified port:

```powershell
$Tools = Join-Path $env:USERPROFILE "esp32_bringup_tools"
if (Test-Path -LiteralPath $Tools) { throw "Choose an unused tool directory: $Tools" }
py -3.12 -m venv $Tools
if ($LASTEXITCODE -ne 0) { throw "Tool environment creation failed." }
$EspPython = Join-Path $Tools "Scripts\python.exe"
& $EspPython -m pip install "esptool>=5,<6"
if ($LASTEXITCODE -ne 0) { throw "esptool installation failed." }
$Port = "COMx"
& $EspPython -m esptool --chip esp32s3 --port $Port read-mac
if ($LASTEXITCODE -ne 0) { throw "Chip identification failed." }
& $EspPython -m esptool --chip esp32s3 --port $Port flash-id
if ($LASTEXITCODE -ne 0) { throw "Flash identification failed." }
```

Confirm the output identifies an ESP32-S3 and note the detected flash size.
If identification fails, stop and resolve it before proceeding. The command
below reads the **entire detected flash** (`ALL`), not just an application
partition. It saves outside this repository and refuses to replace an existing
file. Keep the backup private: it may contain device settings or credentials.

```powershell
$BackupDir = Join-Path $env:USERPROFILE "esp32_factory_backups"
New-Item -ItemType Directory -Force -Path $BackupDir | Out-Null
$Backup = Join-Path $BackupDir ("factory-" + (Get-Date -Format "yyyyMMdd-HHmmss") + ".bin")
$ExpectedBytes = 16777216  # Only if flash-id reported 16 MB; otherwise adjust.
if (Test-Path -LiteralPath $Backup) { throw "Backup already exists: $Backup" }
& $EspPython -m esptool --chip esp32s3 --port $Port --baud 460800 read-flash 0 ALL $Backup
if ($LASTEXITCODE -ne 0) { throw "Flash backup failed; do not flash the board." }
Get-Item -LiteralPath $Backup | Select-Object FullName, Length
if ((Get-Item -LiteralPath $Backup).Length -ne $ExpectedBytes) {
    throw "Backup size differs from the identified flash; do not flash the board."
}
Get-FileHash -LiteralPath $Backup -Algorithm SHA256
```

Check that the byte length matches the size reported by `flash-id` (16 MB is
16,777,216 bytes). Preserve the file and its hash outside version control.
The hash records the saved file's integrity; it does not prove that the dump
can be restored.
If flash reading is blocked, the dump is incomplete, flash encryption or secure
boot is enabled, or restore requirements are unknown, stop: a dump alone may
not be restorable on another device or without device-specific keys/eFuses.
Do not erase, force, or upload anything until backup and recovery are verified
and explicitly approved.

References: [Waveshare board documentation](https://docs.waveshare.com/ESP32-S3-Touch-AMOLED-1.8),
[Waveshare Arduino setup](https://docs.waveshare.com/ESP32-S3-Touch-AMOLED-1.8/Arduino),
and [Espressif esptool commands](https://docs.espressif.com/projects/esptool/en/latest/esp32s3/esptool/basic-commands.html).
