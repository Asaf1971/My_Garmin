import math
import os
import sys
from pathlib import Path
import pytest

# מניעת פתיחת חלון גרפי או אודיו בזמן הרצת pytest
os.environ.setdefault("SDL_VIDEODRIVER", "dummy")
os.environ.setdefault("SDL_AUDIODRIVER", "dummy")

PROJECT_ROOT = Path(__file__).resolve().parent.parent
for candidate in (PROJECT_ROOT / "amoled_Pysim", PROJECT_ROOT):
    if candidate.exists() and str(candidate) not in sys.path:
        sys.path.insert(0, str(candidate))

import nav_core
from state_machine import SystemState, NavSubState, PowerLevel, NavigationStateMachine
from comm_and_io import (
    SAFE_MODE_BRIGHTNESS_PCT,
    DeterministicCommandQueue,
    GpxRecorder,
    load_track_points,
    voltage_to_battery_pct,
)
from esp32_budget_sim import BatteryIoAdapter, Esp32BudgetSimulator


def _make_fsm_ready(boot_sec: float = 0.0) -> NavigationStateMachine:
    fsm = NavigationStateMachine(boot_duration_sec=boot_sec)
    if boot_sec > 0.0:
        fsm.update(boot_sec + 0.05)
    else:
        fsm.update(0.01)
    assert fsm.state == SystemState.MAIN_MENU
    return fsm


# ---------------------------------------------------------------------------
# TC-01: מכונת מצבים תפעולית (REQ-11..13)
# ---------------------------------------------------------------------------
def test_tc01_full_operational_state_machine_lifecycle():
    fsm = NavigationStateMachine(boot_duration_sec=1.0)
    assert fsm.state == SystemState.POWER_ON

    # במהלך POWER_ON נשארים באתחול עד השלמת זמן האתחול
    fsm.update(0.5)
    assert fsm.state == SystemState.POWER_ON

    fsm.update(0.6)
    assert fsm.state == SystemState.MAIN_MENU

    # מעבר לניווט: הקלטה כבויה בכניסה (IDLE_NAV)
    fsm.handle_event("TRANSITION", {"target_state": SystemState.NAV_RECORDING, "reason": "Start Nav"})
    assert fsm.state == SystemState.NAV_RECORDING
    assert fsm.nav_substate == NavSubState.IDLE_NAV

    # התחלת הקלטה -> השהיה -> המשך -> עצירה -> חזרה לתפריט ראשי
    fsm.handle_event("TOGGLE_RECORD", {"point_idx": 0})
    assert fsm.nav_substate == NavSubState.RECORDING

    fsm.handle_event("TOGGLE_RECORD", {"point_idx": 1})
    assert fsm.nav_substate == NavSubState.PAUSED

    fsm.handle_event("TOGGLE_RECORD", {"point_idx": 2})
    assert fsm.nav_substate == NavSubState.RECORDING

    fsm.handle_event("STOP_RECORD", {})
    assert fsm.nav_substate == NavSubState.IDLE_NAV

    fsm.handle_event("TRANSITION", {"target_state": SystemState.MAIN_MENU, "reason": "ESC"})
    assert fsm.state == SystemState.MAIN_MENU


# ---------------------------------------------------------------------------
# TC-02: זום מעוגן, גרירה (PAN) ומרכוז (REQ-06..07, REQ-14)
# ---------------------------------------------------------------------------
def test_tc02_anchored_zoom_pan_and_recenter():
    fsm = _make_fsm_ready()
    fsm.handle_event("TRANSITION", {"target_state": SystemState.NAV_RECORDING, "reason": "Start Nav"})

    # גרירה ידנית ב-4 כיוונים
    for dx, dy in [(25.0, 0.0), (-15.0, 30.0), (0.0, -20.0), (10.0, 5.0)]:
        fsm.handle_event("PAN", {"dx_px": dx, "dy_px": dy})

    assert fsm.pan_active is True
    assert math.hypot(*fsm.pan_offset_px) > 0.0

    # בדיקת חישוב זום מעוגן (Z15 -> Z16) ללא קפיצה או קריסה
    curr_lat, curr_lon = 32.794000, 34.989600
    look_lat, look_lon = 32.795200, 34.991000
    raw_pan = nav_core.compute_anchored_zoom_pan(
        curr_lat=curr_lat,
        curr_lon=curr_lon,
        look_lat=look_lat,
        look_lon=look_lon,
        new_zoom_idx=5,
        screen_w=368,
        heading_up=False,
        active_map_angle=0.0,
    )
    if isinstance(raw_pan, (list, tuple)) and len(raw_pan) == 2 and isinstance(raw_pan[0], (list, tuple)):
        new_dx, new_dy = float(raw_pan[0][0]), float(raw_pan[0][1])
    else:
        new_dx, new_dy = float(raw_pan[0]), float(raw_pan[1])

    assert math.isfinite(new_dx) and math.isfinite(new_dy)

    # מרכוז מחזיר מיידית לרוכב
    fsm.handle_event("RECENTER", {})
    assert fsm.pan_active is False
    assert list(fsm.pan_offset_px) == [0.0, 0.0]


# ---------------------------------------------------------------------------
# TC-03 & TC-07: ניהול אריחים ב-RAM ומגבלת מקסימום 5 אריחים (REQ-04..05, REQ-20)
# ---------------------------------------------------------------------------
def test_tc03_tc07_ram_tile_cache_limit_and_eviction():
    load_calls = []

    def _mock_loader(zoom_idx: int, tx: int, ty: int):
        load_calls.append((zoom_idx, tx, ty))
        return f"TILE_{zoom_idx}_{tx}_{ty}"

    cache = nav_core.RAMTileCache(_mock_loader, max_tiles=nav_core.MAX_RAM_TILES)
    assert nav_core.MAX_RAM_TILES == 5

    # חתימת select_top5_tiles ב-nav_core.py:
    # select_top5_tiles(lat, lon, bearing_deg, zoom_idx, lat0, lon0, tile_size_m, max_tiles=MAX_RAM_TILES)
    _, _, wanted1 = nav_core.select_top5_tiles(
        lat=32.7940,
        lon=34.9896,
        bearing_deg=45.0,
        zoom_idx=4,
        lat0=32.7900,
        lon0=34.9850,
        tile_size_m=nav_core.TILE_SIZE_M[4],
        max_tiles=nav_core.MAX_RAM_TILES,
    )
    assert len(wanted1) <= 5
    cache.update_tiles(wanted1)
    assert len(cache.tiles) <= 5
    calls_after_first = len(load_calls)

    # קריאה חוזרת עם אותו סט בדיוק -> אפס טעינות נוספות
    cache.update_tiles(wanted1)
    assert len(load_calls) == calls_after_first

    # מעבר על פני אריחים מרובים -> המטמון לעולם לא חורג מ-5
    for step in range(1, 10):
        keys = [(4, step + i, step * 2) for i in range(5)]
        cache.update_tiles(keys)
        assert len(cache.tiles) <= 5


# ---------------------------------------------------------------------------
# TC-04 & TC-12: החלקה מעגלית 359°<->1° ודיוק מרחק/היסטים (REQ-04, REQ-08..10)
# ---------------------------------------------------------------------------
def test_tc04_tc12_circular_angle_smoothing_and_distance_offset():
    # חציית 359 -> 1 ללא קפיצה דרך 180
    ang = nav_core.smooth_angle_deg(359.0, 1.0, 0.5)
    assert ang == pytest.approx(0.0, abs=1e-6)

    ang_rev = nav_core.smooth_angle_deg(1.0, 359.0, 0.5)
    assert ang_rev == pytest.approx(0.0, abs=1e-6)

    # בדיקת חישוב היסטים מקומיים (מיועד לפיקסלים קצרי טווח סביב הרוכב, REQ-04/10)
    lat_a, lon_a = 32.7940, 34.9896
    lat_b, lon_b = 32.7955, 34.9912
    dx_e, dy_n = nav_core.offset_meters(lat_a, lon_a, lat_b, lon_b)
    dist_m = math.hypot(dx_e, dy_n)
    assert 200.0 < dist_m < 250.0

    lat_rt, lon_rt = nav_core.meters_to_latlon(lat_a, lon_a, dx_e, dy_n)
    assert lat_rt == pytest.approx(lat_b, abs=1e-6)
    assert lon_rt == pytest.approx(lon_b, abs=1e-6)


# ---------------------------------------------------------------------------
# TC-05: דטרמיניסטיות של תור הפקודות ושכבת המוח (REQ-17..18)
# ---------------------------------------------------------------------------
def test_tc05_deterministic_command_queue_replay():
    script = [
        ("TRANSITION", {"target_state": SystemState.NAV_RECORDING, "reason": "Start"}, 1.0),
        ("TOGGLE_RECORD", {"point_idx": 0}, 2.0),
        ("GPS_FIX", {"point_idx": 1}, 3.0),
        ("PAN", {"dx_px": 14.0, "dy_px": -8.0}, 4.0),
        ("CYCLE_BRIGHTNESS", {}, 5.0),
        ("RECENTER", {}, 6.0),
        ("STOP_RECORD", {}, 7.0),
    ]

    def _run_once():
        q = DeterministicCommandQueue(max_queue_len=64)
        for msg_type, payload, ts in script:
            q.push(msg_type, payload, ts)
        fsm = _make_fsm_ready()
        for msg in q.pop_all():
            fsm.handle_event(msg.msg_type, msg.payload)
        return (
            fsm.state,
            fsm.nav_substate,
            fsm.brightness_pct,
            list(fsm.pan_offset_px),
            list(fsm.recorded_points),
            fsm.session_counter,
        )

    assert _run_once() == _run_once()


# ---------------------------------------------------------------------------
# TC-06 & TC-08: תקציב זמן לטיק (33ms), לוג CSV והתאוששות משגיאת ERROR (REQ-15, 19..22)
# ---------------------------------------------------------------------------
def test_tc06_tc08_budget_telemetry_and_error_recovery(tmp_path: Path):
    log_path = tmp_path / "sim_budget_e2e.csv"
    budget = Esp32BudgetSimulator(tick_budget_ms=33.0, csv_log_path=log_path, flush_every=1)

    report = budget.evaluate_tick(
        compute_ms=1.5,
        io_ms=0.5,
        cache_len=5,
        max_cache_tiles=5,
        recorded_points_len=12,
        queue_len=2,
        max_queue_len=64,
        substep_measured_ms={
            "udp_poll": 0.1,
            "nav_calc": 0.8,
            "cache_update": 0.7,
            "gpx_sync": 0.4,
            "render": 0.0,
        },
        elapsed_sim_s=1.0,
        state="NAV_RECORDING",
        sub_state="RECORDING",
    )
    budget.close(print_summary=False)

    assert report.budget_ms == 33.0
    assert report.over_budget is False
    assert log_path.exists()
    assert "NAV_RECORDING" in log_path.read_text(encoding="utf-8")

    # הזרקת תקלת ERROR והתאוששות מסודרת ל-MAIN_MENU
    fsm = _make_fsm_ready()
    fsm.handle_event("TRANSITION", {"target_state": SystemState.NAV_RECORDING, "reason": "Start"})
    fsm.handle_event("ERROR", {"message": "Simulated SD Write Fault"})
    assert fsm.state == SystemState.ERROR

    fsm.handle_event("RECOVER", {})
    assert fsm.state == SystemState.MAIN_MENU


# ---------------------------------------------------------------------------
# TC-09: חסימת FIRMWARE_UPDATE מניווט או מסוללה לא תקינה (REQ-15..16, REQ-25)
# ---------------------------------------------------------------------------
def test_tc09_firmware_update_access_guards():
    fsm = _make_fsm_ready()

    # 1. חסימה מוחלטת מתוך NAV_RECORDING גם כשהסוללה תקינה (NORMAL)
    fsm.handle_event("TRANSITION", {"target_state": SystemState.NAV_RECORDING, "reason": "Start"})
    fsm.update_battery_logic(battery_pct=90.0, battery_voltage_v=21.6, charger_connected=False)
    fsm.handle_event("TRANSITION", {"target_state": SystemState.FIRMWARE_UPDATE, "reason": "Blocked Nav"})
    assert fsm.state == SystemState.NAV_RECORDING

    # 2. חסימה מתוך MAIN_MENU כאשר PowerLevel == LOW_POWER
    fsm.handle_event("TRANSITION", {"target_state": SystemState.MAIN_MENU, "reason": "Menu"})
    fsm.update_battery_logic(battery_pct=15.0, battery_voltage_v=4.2, charger_connected=False)
    assert fsm.power_level == PowerLevel.LOW_POWER
    fsm.handle_event("TRANSITION", {"target_state": SystemState.FIRMWARE_UPDATE, "reason": "Blocked LowBat"})
    assert fsm.state == SystemState.MAIN_MENU

    # 3. חסימה מתוך SETTINGS כאשר PowerLevel == LOW_POWER
    fsm.handle_event("TRANSITION", {"target_state": SystemState.SETTINGS, "reason": "Settings"})
    fsm.handle_event("TRANSITION", {"target_state": SystemState.FIRMWARE_UPDATE, "reason": "Blocked Settings LowBat"})
    assert fsm.state == SystemState.SETTINGS

    # 4. אישור כניסה רק כשחוזרים ל-NORMAL
    fsm.update_battery_logic(battery_pct=85.0, battery_voltage_v=20.4, charger_connected=True)
    assert fsm.power_level == PowerLevel.NORMAL
    fsm.handle_event("TRANSITION", {"target_state": SystemState.FIRMWARE_UPDATE, "reason": "Allowed"})
    assert fsm.state == SystemState.FIRMWARE_UPDATE


# ---------------------------------------------------------------------------
# TC-10A: בהירות ידנית ב-LOW_POWER עם דגל כיוון לפי רמות ה-UI
# ---------------------------------------------------------------------------
def test_tc10a_low_power_manual_brightness_and_direction_vector():
    fsm = _make_fsm_ready()
    fsm.handle_event("TRANSITION", {"target_state": SystemState.NAV_RECORDING, "reason": "Start"})
    assert fsm.brightness_pct == 100

    # כניסה אוטומטית ל-LOW_POWER -> בהירות יורדת ל-20% בלי להחליף מסך
    fsm.update_battery_logic(battery_pct=15.0, battery_voltage_v=4.2, charger_connected=False)
    assert fsm.state == SystemState.NAV_RECORDING
    assert fsm.power_level == PowerLevel.LOW_POWER
    assert fsm.brightness_pct == 20

    # לחיצות עוקבות: עלייה הדרגתית לקצה העליון ואז ירידה הדרגתית ללא קפיצה מ-100 ל-20
    expected_steps = [80, 60, 40, 20, 5, 20, 40]
    for expected in expected_steps:
        fsm.handle_event("CYCLE_BRIGHTNESS", {})
        assert fsm.brightness_pct == expected
        # טיק סוללה נוסף אינו דורס את הבחירה הידנית של המפעיל
        fsm.update_battery_logic(battery_pct=14.0, battery_voltage_v=4.0, charger_connected=False)
        assert fsm.power_level == PowerLevel.LOW_POWER
        assert fsm.brightness_pct == expected


# ---------------------------------------------------------------------------
# TC-10B: מודל סוללה RC + מעבר SAFE_MODE -> LOW_POWER -> NORMAL דרך היסטרזיס (REQ-23, 25)
# ---------------------------------------------------------------------------
def test_tc10b_battery_rc_model_and_safe_to_low_to_normal_hysteresis():
    battery = BatteryIoAdapter(initial_voltage_v=6.0, brightness_pct=100, charger_connected=False)
    r_bright = battery.step_and_read(1.0, brightness_pct=100, charger_connected=False)
    r_dim = battery.step_and_read(1.0, brightness_pct=20, charger_connected=False)
    # קבוע זמן פריקה ב-20% בהירות ארוך יותר מאשר ב-100% בהירות
    assert r_dim.tau_discharge_s > r_bright.tau_discharge_s

    fsm = _make_fsm_ready()
    fsm.handle_event("TRANSITION", {"target_state": SystemState.NAV_RECORDING, "reason": "Start"})

    # 1. ירידה מתחת לסף קריטי ללא מטען -> כניסה ל-SAFE_MODE (בהירות מינימלית)
    crit_v = fsm.SAFE_MODE_ENTER_VOLT - 0.2
    fsm.update_battery_logic(
        battery_pct=voltage_to_battery_pct(crit_v),
        battery_voltage_v=crit_v,
        charger_connected=False,
    )
    assert fsm.power_level == PowerLevel.SAFE_MODE
    assert fsm.brightness_pct == SAFE_MODE_BRIGHTNESS_PCT

    # 2. חיבור מטען כשהאחוז עדיין מתחת לסף היציאה של LOW_POWER (נניח 22% < LOW_POWER_EXIT_PCT)
    # חובה לצאת ל-LOW_POWER (ולא לקפוץ ישר ל-NORMAL)
    below_exit_pct = max(5.0, fsm.LOW_POWER_EXIT_PCT - 5.0)
    fsm.update_battery_logic(
        battery_pct=below_exit_pct,
        battery_voltage_v=6.5,
        charger_connected=True,
    )
    assert fsm.power_level == PowerLevel.LOW_POWER
    assert fsm.brightness_pct == fsm.LOW_POWER_MIN_BRIGHTNESS_PCT

    # 3. ניתוק מטען לפני חציית סף היציאה -> נשאר ב-LOW_POWER
    fsm.update_battery_logic(
        battery_pct=below_exit_pct - 1.0,
        battery_voltage_v=6.2,
        charger_connected=False,
    )
    assert fsm.power_level == PowerLevel.LOW_POWER

    # 4. חיבור מטען וחציית סף ההיסטרזיס -> יציאה ל-NORMAL
    fsm.update_battery_logic(
        battery_pct=fsm.LOW_POWER_EXIT_PCT + 1.0,
        battery_voltage_v=10.0,
        charger_connected=True,
    )
    assert fsm.power_level == PowerLevel.NORMAL


# ---------------------------------------------------------------------------
# TC-10C: שמירת הקלטת GPX וסגירה מסודרת מתוך SAFE_MODE (REQ-13, 25)
# ---------------------------------------------------------------------------
def test_tc10c_gpx_recording_integrity_and_stop_inside_safe_mode(tmp_path: Path):
    fsm = _make_fsm_ready()
    recorder = GpxRecorder(tmp_path)
    q = DeterministicCommandQueue(max_queue_len=64)

    q.push("TRANSITION", {"target_state": SystemState.NAV_RECORDING, "reason": "Start"}, 0.1)
    q.push("TOGGLE_RECORD", {"point_idx": 0}, 0.2)
    for msg in q.pop_all():
        fsm.handle_event(msg.msg_type, msg.payload)

    assert fsm.nav_substate == NavSubState.RECORDING
    recorder.start_new()

    sample_points = [
        {"lat": 32.794000, "lon": 34.989600, "ele": 110.0, "time": "2026-12-04T12:00:00Z"},
        {"lat": 32.794300, "lon": 34.989900, "ele": 111.0, "time": "2026-12-04T12:00:01Z"},
        {"lat": 32.794600, "lon": 34.990200, "ele": 112.0, "time": "2026-12-04T12:00:02Z"},
    ]
    for i, pt in enumerate(sample_points):
        fsm.handle_event("GPS_FIX", {"point_idx": i})
        recorder.record_point(pt)

    # ירידה ל-LOW_POWER ואז ל-SAFE_MODE בזמן הקלטה פעילה
    fsm.update_battery_logic(battery_pct=12.0, battery_voltage_v=3.8, charger_connected=False)
    assert fsm.power_level == PowerLevel.LOW_POWER
    assert fsm.nav_substate == NavSubState.RECORDING

    crit_v = fsm.SAFE_MODE_ENTER_VOLT - 0.2
    fsm.update_battery_logic(battery_pct=2.0, battery_voltage_v=crit_v, charger_connected=False)
    assert fsm.power_level == PowerLevel.SAFE_MODE
    assert fsm.nav_substate == NavSubState.RECORDING

    # הוספת נקודה תחת SAFE_MODE ולחיצה על עצירת הקלטה מתוך SAFE_MODE
    pt_safe = {"lat": 32.794900, "lon": 34.990500, "ele": 113.0, "time": "2026-12-04T12:00:03Z"}
    fsm.handle_event("GPS_FIX", {"point_idx": 3})
    recorder.record_point(pt_safe)

    q.push("STOP_RECORD", {}, 1.0)
    for msg in q.pop_all():
        fsm.handle_event(msg.msg_type, msg.payload)

    assert fsm.nav_substate == NavSubState.IDLE_NAV
    saved_path = recorder.close()

    assert recorder.points_written == 4
    gpx_files = list(tmp_path.glob("*.gpx"))
    assert len(gpx_files) >= 1
    target_file = saved_path if (saved_path and saved_path.exists()) else gpx_files[-1]
    gpx_xml = target_file.read_text(encoding="utf-8")
    assert "32.794000" in gpx_xml
    assert "32.794900" in gpx_xml


# ---------------------------------------------------------------------------
# TC-11: טעינת נקודות GPX וברירת מחדל למיקום אחרון בהיעדר אות (REQ-03)
# ---------------------------------------------------------------------------
def test_tc11_gpx_track_loading_and_last_known_fallback():
    gpx_file = PROJECT_ROOT / "data" / "Track02.GPX"
    if not gpx_file.exists():
        pytest.skip("Track02.GPX not present in test environment")

    points = load_track_points(gpx_file)
    assert len(points) > 0
    first = points[0]
    assert "lat" in first and "lon" in first and "bearing_deg" in first
