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

## Navigation playback and desktop display

The `imoled_navigation` environment is a **hardware-unverified integration**.
It brings up the existing CO5300 display and SD pins, then runs
`POWER_ON -> MAIN_MENU -> NAV_RECORDING` with `IDLE_NAV` recording state.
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
