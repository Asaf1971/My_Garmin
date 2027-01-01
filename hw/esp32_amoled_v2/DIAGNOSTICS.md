# Hardware fault logging

The `navigation_render` firmware uses RAM-first fault logging while recording
(including pauses). It does not persist continuous periodic telemetry. The
legacy BL-54 capture writer described below is gated off in this mode.
Recording failure and normal stop both finalize the GPX path before the
fault log is written to SD.

The logger records individual fault occurrences in up to 4,096 compact
16-byte PSRAM records (64 KiB). It evaluates pending thresholds every 500 ms.
The 21st occurrence of one fault type in a sliding 60-second window causes
one `C` context record; after that record is created, further events of that
type are suppressed until a new recording starts. Five context slots are
reserved independently of the event capacity. Multiple occurrences received
between evaluations count individually. The window uses monotonic uptime and
continues across counter wrap.

On stop, `/logs/fault-<session_id>.csv` contains the following fixed fields:

The 16-digit hexadecimal session ID is generated when recording starts.
It also appears as `session_id=<session_id>` in the GPX metadata description,
linking the files without changing CSV rows. A failed GPX save or an empty
recording may have no GPX file; a recording without faults has no fault CSV.
Existing numbered fault logs do not have this identifier.

```text
kind,ms,type,gps,rec,reason,detail,speed_kmh,heading_deg,alt_m,dist_km
```

`E` lines contain a fault and leave context fields empty. `C` lines contain
the current speed, heading, optional altitude and recorded distance. `D`
records report the number of dropped events when the RAM cap was exceeded.
GPS and recording states are firmware enum values. Fault types are `UDP`,
`NMEA`, `GPS`, `GPX` and `FREEZE`; reason codes describe the specific event.
An absent altitude is empty, not zero. Location can be inferred from some
recorded telemetry; handle files accordingly.

`FREEZE` observes a navigation tick gap of at least 1,000 ms or a render
duration of at least 250 ms, only during active recording. A stationary
position is not a freeze. A fully blocked main loop cannot log until it
resumes. NMEA rejection observation includes individual sentences in a
partially accepted datagram and distinguishes negative RMC speed. UDP gaps
do not establish how many packets were lost before reception.

Overflow and allocation failures are reported on serial. CSV creation,
write, sync, size verification, close and rename failures are reported; the
records are retained in RAM for retry on a subsequent recording stop. While
an older failed log is retained, a new recording proceeds without fault
logging and a serial error reports the gap. Sudden power loss can lose all
unflushed records, and successful host tests do not establish device I/O
timing or persistence. The separate end-of-GPS-run task summary remains in
`/navigation_task_log.csv`.

Run the host checks with:

```powershell
cmake -S cpp_core_parity -B cpp_core_parity\build
cmake --build cpp_core_parity\build --config Release --target fault_log_test
cpp_core_parity\build\Release\fault_log_test.exe
```

## Legacy BL-54 mode (not active with RAM-first fault logging)

The `navigation_render` firmware samples every 250 ms when the main loop can
run. It retains up to 18 samples, then captures the event and 10 subsequent
samples. Up to three incidents can overlap; each trigger has a 30-second
cooldown and at most 12 complete captures are published per boot. A failed
write does not consume this cap. A full queue, discarded pending capture, or
exhausted cap is reported on serial. Sampling is not real-time during blocking
work.

| Trigger | Measured Signal | Threshold (code-aligned) | Window / Cooldown | Pre/Post Samples | Notes / False-Positive Guard |
|---|---|---|---|---|---|
| GPX_ERROR | recordingError transition; GPX SD create/write/sync/close/rename failure | Any change or failure | Immediate / 30 s | 18 / 10 | Captures error transitions independently of clearing; capture persistence requires working SD. |
| GPS_STALL | Time since valid GPS fix, or initial invalid-fix reports | >= 3000 ms | After first fix or no-fix report / 30 s | 18 / 10 | One event per gap; a deliberately stopped stream also qualifies. |
| UDP_STALL | Packet gap, rejected/incomplete/oversize datagram, pendingGps | >= 1500 ms, any rejection, or backlog >= 4 | After first packet for gaps / 30 s | 18 / 10 | Stream is nominally 2 Hz; intentional stop can trigger. NMEA has no transport sequence, so unseen network drops cannot be counted. |
| UI_FREEZE | Frame render/flush time; maximum touch poll gap | >= 250 ms render or >= 100 ms touch gap | Per frame/poll / 30 s | 18 / 10 | 250 ms is the navigation tick; 100 ms is 10 touch polls. Diagnostic SD write's following poll gap is excluded. |
| TOUCH_GESTURE_LATENCY | Down-to-action time, rejected control, touch/button I/O | Tap > 600 ms, pan > 250 ms, 1 s hold > 1250 ms; control held >= 2000 ms; 3 touch read failures or rejected/missed button event | Per gesture / 30 s | 18 / 10 | Measures recognition, not physical display response. Intentional holds can trigger; settings no-op is excluded. |
| HEADING_JUMP | Wrapped raw bearing or displayed heading delta | Raw >= 90 deg or displayed >= 60 deg, speed >= 3 km/h | Consecutive eligible bearings <= 1500 ms / 30 s | 18 / 10 | Raw comparisons use moving RMC course updates; GGA is ignored and a slow RMC resets the comparison. Heading is held below 3 km/h or without a valid course. Heading-up dead zone is 1 deg. |
| BATT_LOW | PMIC percent, battery status, power level | Drop >= 5 percentage points in one poll, power-level transition, or unexpected status loss | 5000 ms PMIC poll / 30 s | 18 / 10 | Battery must be valid for percent drops; normal charger-only changes do not trigger. Low-power entry is below 20% without charger. |

Each `/logs/diag-NNNNNN.jsonl` starts with trigger metadata followed by
`pre`, `trigger`, and `post` records. The NMEA field is the first sentence
identifier, not the entire datagram; fix coordinates and parsed bearing are
included. Files therefore contain location data and should be handled
accordingly. Ages of `4294967295` and battery/charger values of `-1` mean
unknown. `sd_write_error` refers to the GPX write path; failures writing the
diagnostic itself are reported on serial. `sd_write_status` is -1 before a GPX
write, 0 after a write-path failure, and 1 after successful sync and rename.
Enum numbers correspond to the
firmware's `NavGpsStatus`, `NavSubState`, `battery_status::Status`, and
`PowerLevel` declarations; `map_orientation` follows `MapOrientation`. The
wrapped `raw_heading_delta_deg` is a diagnostic comparison, not a reconstruction
of each internal dead-zone decision when a tick processes multiple fixes.

Each accepted trigger can create a separate file, including repeated UI_FREEZE
triggers after their 30-second cooldown. The logger serializes the header and
payload to a temporary `.jsonl.tmp`, syncs it, and checks its nonzero size
against the bytes written before renaming it to `.jsonl` and counting it.
On failure it reports the stage, removes the incomplete temporary file where
possible, and retains the capture for a retry after 30 seconds. At the cap,
other pending captures are explicitly discarded. A sudden power loss can leave
a temporary file.

Timestamp rejection fields retain the first rejection in an unresolved episode:
`timestamp_source` is 0 none, 1 GPS, 2 RTC; `timestamp_check` is 0 none,
1 missing, 2 nonfinite, 3 epoch range, 4 non-monotonic at millisecond
precision. The parsed GPS, selected, and previous epochs are seconds;
`timestamp_delta_ms` is selected minus previous. Unavailable or nonfinite
values are JSON `null`. `timestamp_ingress_s` is the receiver's monotonic
ingress timestamp, not a GPS UTC value. First-point status, rejection count,
sequence, and RTC decode status are also recorded.

A `GGA` without its own date reuses the last dated `RMC` when that was received
within 5 s and its time of day is within 5 s (midnight rollover included); such
points report `timestamp_source` 1. Otherwise the RTC is used. An `RMC`/`GGA`
pair with the same timestamp is stored as one point, adding the `GGA` altitude.

The raw RMC time/date and GGA time fields are hex-encoded byte strings, up to
20 bytes per field; `timestamp_raw_truncated` indicates truncation. These are
the last fields of each type in the datagram and may not be the sentence the
parser selected. `timestamp_rtc_raw_hex` is the 11 register bytes already read
for the existing RTC fallback; an empty value and `timestamp_has_rtc_raw=0`
mean unavailable. The recorder diagnostics do not initiate RTC reads or
sync; the separate GPS-driven RTC sync path is described in the hardware
README. No RTC drift checks are performed by the ring buffer.

`timestamp_recovery` is 0 none, 1 pending, 2 later fix buffered, 3 GPX saved,
4 recording ended without a later fix, or 5 save failed after buffering.
Samples show the state at their sample time. If recovery occurs after the
post-trigger window, a `type: timestamp_recovery` event is appended to the
same incident file and synced, keyed by `timestamp_rejected_seq`. Later save
outcomes may add another event. Append failures are reported, rolled back where
possible, and retried after 30 seconds. If rollback fails, retries stop to avoid
further damage; a close failure can result in a duplicate event with the same
sequence and state.

`udp_reject_reason` is 0 none, 1 oversized, 2 incomplete, 3 checksum format,
4 checksum mismatch, 5 invalid time, 6 invalid date, 7 invalid fields,
8 unsupported, 9 empty, 10 invalid frame, 11 local sequence exhausted, or
12 other. The last rejection's packet length, received length (-1 if unknown),
NMEA header, time, and receiver-generated sequence candidate are included.
The sequence candidate is not a sender sequence, and these fields cannot reveal
packets lost before the receiver sees them.

An orderly software shutdown writes pending captures with fewer than 10 post
samples. Sudden power loss, failure to mount SD at boot, or SD failure during
the dump can prevent persistence; errors are printed on serial. RTC sync and
drift are not ring-buffer triggers.
