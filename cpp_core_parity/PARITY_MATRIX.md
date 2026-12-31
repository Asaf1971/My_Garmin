# Hardware parity matrix

Baseline: Python files at `master` commit `6e55b015916a0a0aee03a3f263d0fb5b6f7268a9`.
Target: the `esp32_amoled_HW_branch` working tree. This is a source-level
comparison; build and desktop-test success do not establish physical display,
touch, RTC, SD or Wi-Fi behavior. The user-provided RTC snapshot is preserved
in the existing stash and is not the tracked baseline.
This matrix covers the contracts listed below; it does not establish an
exhaustive file-by-file audit of every hardware support and diagnostic source.

`MATCH` applies only to the specifically described contract. `MISMATCH`
includes partial implementations. `MISSING_IN_CPP` denotes a missing
equivalent in the specified target. `EXTRA_IN_CPP` denotes hardware-only or
additional behavior. `INTENTIONAL_NO_OP` is the approved temporary settings
policy.

## Enums and UI events

Python reference: `master:amoled_Pysim/comm_and_io.py`. Hardware core:
`cpp_core_parity/comm_and_io.h`, `cpp_core_parity/state_machine.cpp`;
standalone touch: `hw/esp32_amoled_v2/src/navigation_render/ui_layout.h`
and `main.cpp`.

| Item | Status | Detail |
|---|---|---|
| `MainMenuCard.NAVIGATION` | MISMATCH | Standalone UI uses a string; no shared Python-equivalent event enum. |
| `MainMenuCard.BATTERY` | MISMATCH | Standalone UI uses a string. |
| `MainMenuCard.BRIGHTNESS` | MISMATCH | Standalone UI uses a string. |
| `MainMenuCard.SETTINGS` | MISMATCH | Standalone UI has a settings touch action; it is a no-op. |
| `OverlayType.NONE` | MATCH | C++ enum member exists. |
| `OverlayType.BRIGHTNESS` | MATCH | C++ enum member exists; full overlay UI is absent. |
| `OverlayType.ZOOM` | MATCH | C++ enum member exists; full overlay UI is absent. |
| `SettingKey.BRIGHTNESS` | MATCH | C++ enum member exists. |
| `SettingKey.ZOOM` | MATCH | C++ enum member exists. |
| `SettingKey.MAP_ORIENTATION` | MATCH | C++ enum member exists. |
| `NavGpsStatus.GPS` | MATCH | Name conversion matches. |
| `NavGpsStatus.IMU` | MATCH | Name conversion matches. |
| `NavGpsStatus.NAV_FAIL` | MATCH | Name conversion matches. |
| `MapOrientation.HEAD_UP` | MATCH | Name conversion matches. |
| `MapOrientation.NORTH_UP` | MATCH | Name conversion matches. |
| `UiEventType.BTN_TOP_SHORT` | MISSING_IN_CPP | No equivalent UI-event enum/guard/router. |
| `UiEventType.BTN_TOP_LONG` | MISMATCH | Standalone record-control hold stops recording; button event contract absent. |
| `UiEventType.BTN_BOTTOM_SHORT` | MISSING_IN_CPP | No equivalent button event. |
| `UiEventType.BTN_BOTTOM_LONG` | MISSING_IN_CPP | No equivalent button event. |
| `UiEventType.OPEN_OVERLAY` | MISSING_IN_CPP | No equivalent overlay event. |
| `UiEventType.CLOSE_OVERLAY` | MISSING_IN_CPP | No equivalent overlay event. |
| `UiEventType.OVERLAY_STEP_UP` | MISSING_IN_CPP | No equivalent overlay event. |
| `UiEventType.OVERLAY_STEP_DOWN` | MISSING_IN_CPP | No equivalent overlay event. |
| `UiEventType.SET_BRIGHTNESS_PCT` | MISMATCH | Legacy state-machine command exists; UI guard/router does not. |
| `UiEventType.SET_ZOOM_LEVEL` | MISMATCH | Legacy command and touch zoom exist; UI guard/router differs. |
| `UiEventType.MAP_PAN_DELTA` | MISMATCH | Touch uses legacy `PAN`; UI guard/router differs. |
| `UiEventType.MAP_RECENTER` | MISMATCH | Touch uses legacy `RECENTER`; UI guard/router differs. |
| `UiEventType.OPEN_SETTINGS` | MISSING_IN_CPP | No equivalent general UI-event contract. Standalone settings clicks are an intentional no-op. |
| `UiEventType.CLOSE_SETTINGS` | MISSING_IN_CPP | No settings event implementation. |
| `UiEventType.SELECT_SETTING` | MISSING_IN_CPP | No settings event implementation. |
| `UiEventType.ADJUST_SETTING` | MISSING_IN_CPP | No settings event implementation. |
| `UiEventType.SET_MAP_PAN` | MISSING_IN_CPP | No matching UI event. |
| `UiEventType.TOGGLE_MAP_ORIENTATION` | MISMATCH | Serial orientation command exists; UI event does not. |
| `UiEventType.SELECT_MAIN_MENU_CARD` | MISMATCH | Standalone touch/swipe selection is not the Python event contract. |
| `UiEventType.ACTIVATE_MAIN_MENU_CARD` | MISMATCH | Standalone navigation activation exists; settings is a no-op. |
| `UiEventType.ADJUST_MAIN_MENU_BRIGHTNESS` | MISMATCH | Standalone +/- uses the legacy brightness command. |
| `UI_TO_CORE_COMMAND_MAP` | MISSING_IN_CPP | No equivalent complete mapping; Python menu events use name fallback. |
| `guard_ui_event`, `route_ui_event` | MISSING_IN_CPP | No equivalent guard/result contract or complete state restrictions. |
| Settings menu/map click | INTENTIONAL_NO_OP | Consumed without opening settings; logged in standalone UI. |
| Main-menu swipe/card selection | MISMATCH | Touch selection exists; physical-button routing is absent. |
| Brightness levels | MISMATCH | `5,20,40,60,80,100` are used; full Python guards/power policy are absent. |
| Zoom `11..16` | MISMATCH | Hardware control is bounded; Python event rounds/clamps before routing. |
| Pan/recenter restrictions | MISMATCH | Legacy commands do not implement Python's complete event-state guard. |
| Page-dot tap | EXTRA_IN_CPP | Standalone UI permits direct page selection at page-dot bounds. |

## State and snapshot

Python references: `master:amoled_Pysim/state_machine.py`,
`master:amoled_Pysim/step_schedular.py` and
`master:amoled_Pysim/comm_and_io.py`. Hardware: `cpp_core_parity/state_machine.*`,
`step_schedular.cpp`, `comm_and_io.*` and
`hw/esp32_amoled_v2/src/navigation_render/main.cpp`.

| Item | Status | Detail |
|---|---|---|
| `POWER_ON` to `MAIN_MENU` | MATCH | Standalone, GPX demo and core scheduler no longer auto-enter navigation. |
| `MAIN_MENU` to `NAV_RECORDING` | MATCH | Standalone tap explicitly activates navigation; GPX demo uses serial `n`. |
| `POWER_ON` / `POWER_OFF` destinations | MATCH | Direct transition destinations match the audited baseline. |
| `MAIN_MENU`, `SETTINGS`, `ERROR` power-off | MISMATCH | Python permits direct power-off; C++ transition table does not. |
| Firmware-update progress | MISSING_IN_CPP | No equivalent progress update/export. |
| Recording menu round trip | MATCH | Recording/paused substate is retained and restored. |
| `state`: `str`, `"IDLE_NAV"` | MATCH | Producer supplies state name. |
| `batt_pct`: `int`, `100` | MISMATCH | Standalone supplies default, not a sensor value. |
| `charger_connected`: `bool`, `false` | MISMATCH | Standalone supplies default, not a sensor value. |
| `gps_status`: `NavGpsStatus`, `GPS` | MATCH | Producer supplies solution value. |
| `gps_lost_sec`: `float`, `0` | MATCH | Producer supplies solution value. |
| `pos_uncertainty_m`: `float`, `0` | MATCH | Producer supplies solution value. |
| `lat`: `float`, `0` | MATCH | Producer supplies solution value. |
| `lon`: `float`, `0` | MATCH | Producer supplies solution value. |
| `heading_deg`: `float`, `0` | MATCH | Producer supplies solution value. |
| `map_orientation`: `str`, `"HEAD_UP"` | MATCH | Producer supplies orientation name. |
| `rec_state`: `str`, `"IDLE"` | MATCH | Producer supplies recording substate. |
| `distance_km`: `float`, `0` | MATCH | Producer supplies solution value. |
| `speed_kmh`: `float`, `0` | MATCH | Producer supplies solution value. |
| `elev_gain_m`: `float`, `0` | MATCH | Producer supplies solution value. |
| `brightness_pct`: `int`, `80` | MISMATCH | Struct default matches; hardware state starts at 100. |
| `zoom`: `int`, `14` | MATCH | Producer supplies bounded zoom. |
| `active_overlay`: `NONE` | MISMATCH | Standalone producer uses default, not a dynamic overlay. |
| `pan_active`: `bool`, `false` | MATCH | Producer supplies state value. |
| `pan_offset_px`: pair, `(0,0)` | MISMATCH | C++ uses `array<double,2>` and lacks Python snapshot-factory checks. |
| `settings_selection`: `BRIGHTNESS` | MISMATCH | Standalone producer uses default. |
| `page`: `str`, `"MAP"` | MATCH | Standalone supplies MAP/STATS; ingress validates both. |
| `elevation_m`: optional, `None` | MATCH | C++ propagates the last available altitude; stats show `--` until available. |
| `boot_progress`: `float`, `0` | MISMATCH | Standalone draws computed progress but snapshot does not contain it. |
| `recording_elapsed_sec`: `float`, `0` | MATCH | Tracked in core, reset on stop/start; ingress validates `0..1e15`. |
| `power_level`: `str`, `"NORMAL"` | MATCH | Standalone exports core power state; ingress validates enum. |
| `main_menu_selection`: `NAVIGATION` | MATCH | Standalone exports selection; ingress validates four cards. |
| `clock_hhmm`: optional string | MISMATCH | Standalone uses RTC/`--:--`; packet parser uses packet value or simulation-time fallback. |
| `build_render_snapshot` validation/fallback | MISSING_IN_CPP | C++ aggregate is not an equivalent snapshot factory. |

## Bounds and rendering

Python reference: `master:display/IMOLED_disp.py`; standalone target:
`hw/esp32_amoled_v2/src/navigation_render/ui_layout.h` and `main.cpp`.
Tuples are inclusive `(x0,y0,x1,y1)`. Bounds matches do not imply pixel
or gesture parity.

| Item | Python value | Status |
|---|---|---|
| Screen / viewport | `368x448`, `(0,0,368,448)` | MATCH |
| `CLOCK_BOUNDS` | `(273,9,333,35)` | MATCH |
| `PAGE_DOT_BOUNDS` | `(345,15,355,25)`, `(345,28,355,38)` | MATCH |
| Menu NAVIGATION | `(16,98,177,253)` | MATCH |
| Menu BATTERY | `(191,98,352,253)` | MATCH |
| Menu BRIGHTNESS | `(16,268,177,423)` | MATCH |
| Menu SETTINGS | `(191,268,352,423)` | MATCH |
| Menu brightness `-` | `(28,381,75,414)` | MATCH |
| Menu brightness `+` | `(118,381,165,414)` | MATCH |
| `SETTINGS_CONTROL_BOUNDS` | `(56,6,88,34)` | INTENTIONAL_NO_OP |
| `SETTINGS_PANEL_BOUNDS` | `(40,66,328,350)` | MISSING_IN_CPP |
| Settings brightness row | `(52,110,316,160)` | MISSING_IN_CPP |
| Settings zoom row | `(52,168,316,218)` | MISSING_IN_CPP |
| Settings orientation row | `(52,226,316,276)` | MISSING_IN_CPP |
| Brightness settings +/- | `(244,118,270,152)`, `(278,118,304,152)` | MISSING_IN_CPP |
| Zoom settings +/- | `(244,176,270,210)`, `(278,176,304,210)` | MISSING_IN_CPP |
| Orientation settings +/- | `(244,234,270,268)`, `(278,234,304,268)` | MISSING_IN_CPP |
| `ZOOM_IN_CONTROL_BOUNDS` | `(322,163,358,199)` | MATCH |
| `ZOOM_OUT_CONTROL_BOUNDS` | `(322,209,358,245)` | MATCH |
| `REC_STATUS_BOUNDS` | `(310,387,352,429)` | MATCH |
| `RECENTER_CONTROL_BOUNDS` | `(10,386,54,430)` | MATCH |
| Brightness overlay open | `(0,0,48,48)` | MISSING_IN_CPP |
| Brightness slider/track | `(8,70,56,340)`, `(42,106,42,314)` | MISSING_IN_CPP |
| Zoom overlay open | `(320,0,368,48)` | MISSING_IN_CPP |
| Zoom slider/track | `(261,70,309,340)`, `(275,106,275,314)` | MISSING_IN_CPP |
| Center double-tap recenter | `(134,174,234,274)` | MISSING_IN_CPP |
| BOOT | Progress and clock | MISMATCH: simplified GFX rendering. |
| MAIN_MENU | 2x2 cards, selection, +/- and REC/PAUSE/IDLE | MISMATCH: simplified GFX icons/fonts and no physical button workflow. |
| STATS | Elapsed, metrics and clock | MISMATCH: simplified rendering; device layout and timing require hardware verification. |
| MAP | Clock, dots, recenter, recording and zoom HUD | MISMATCH: simplified sprites and incomplete Python gestures/overlays. |
| RTC `0x51`, `HH:MM`, `--:--` | Hardware-primary clock on standalone screens | MATCH for implementation; board/I2C behavior unverified. |
| Simulation timestamp clock | `clock_hhmm_from_timestamp` | MISMATCH: packet fallback implemented; standalone deliberately uses RTC. |
| Hybrid receiver | Hybrid snapshots | MISMATCH: receiver remains map-only and does not render these screens or RTC. |

## Packet, logs and tests

Python reference: `master:amoled_Pysim/nav_udp_protocol.py`. C++ reference:
`cpp_core_parity/comm_and_io.cpp`, `cpp_core_parity/verify_comm_and_io.py`,
and `hw/esp32_amoled_v2/src/hybrid_amoled/main.cpp`.

| Item | Status | Detail |
|---|---|---|
| Version/type, boot ID and sequence | MATCH | Version 1, typed/ranged IDs. |
| `sim_time_sec` | MATCH | Validated `0..1e15` and returned. |
| `zoom` | MATCH | Integer `11..16`. |
| `active_tiles` | MATCH | Packet accepts at most five unique matching zoom-index triples. |
| `render_tiles` | MATCH | Optional 1..16 unique bounded OSM triples. |
| Coordinates, speed, heading, distance, gain, GPS uncertainty | MATCH | Required numeric ranges checked by ingress. |
| State, recording, GPS, orientation, overlay and setting enums | MATCH | Required packet values checked by ingress. |
| Brightness, battery, pan and boolean fields | MATCH | Required packet types/ranges checked by ingress. |
| `page` | MATCH | Optional `MAP`/`STATS`, default `MAP`. |
| `recording_elapsed_sec` | MATCH | Optional finite `0..1e15`, default `0`. |
| `clock_hhmm` | MATCH | Optional string/null; null/absence derives from simulation time. |
| `power_level` | MATCH | Optional `NORMAL`/`LOW_POWER`/`SAFE_MODE`, default `NORMAL`. |
| `main_menu_selection` | MATCH | Four valid cards, default `NAVIGATION`. |
| `scenario` | MATCH | All seven fields validated and retained. |
| Duplicate JSON keys | MISMATCH | C++ rejects them; Python's JSON parser uses the last occurrence. |
| Solution active-tile validator | MISMATCH | C++ rejects duplicates/>5 where Python solution validation differs. |
| TX/RX JSONL | MISMATCH | Hybrid log and comparison cover a subset, not every snapshot/scenario field. |
| Desktop verifier | MISMATCH | Focused cases are not a full hardware or UI-event parity suite; branch Python is older than master. |
| Master verifier | MISSING_IN_CPP | Master checkout lacks its referenced hardware/core C++ sources; not runnable there as-is. |
| Physical board | MISMATCH | RTC, display appearance, touch calibration/timing and firmware operation remain unverified. |

Hardware-specific bring-up, SD/PNG, GPX, UDP, tile-cache, diagnostic sketches,
and their configuration are additional implementations; they are not Python UI
event equivalents. PlatformIO dependencies and generated build output are not
first-party parity sources.
