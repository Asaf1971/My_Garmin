from enum import Enum
import math

try:
    from .comm_and_io import (
        BRIGHTNESS_LEVELS_PCT,
        LOW_POWER_BRIGHTNESS_PCT as COMM_LOW_POWER_BRIGHTNESS_PCT,
        MainMenuCard,
        POWER_OFF_HOLD_MIN_MS as COMM_POWER_OFF_HOLD_MIN_MS,
        POWER_ON_HOLD_MIN_MS as COMM_POWER_ON_HOLD_MIN_MS,
        SAFE_MODE_BRIGHTNESS_PCT as COMM_SAFE_MODE_BRIGHTNESS_PCT,
        TOP_STOP_LONG_MAX_MS,
        TOP_STOP_LONG_MIN_MS,
        quantize_brightness_pct,
    )
except ImportError:
    from comm_and_io import (
        BRIGHTNESS_LEVELS_PCT,
        LOW_POWER_BRIGHTNESS_PCT as COMM_LOW_POWER_BRIGHTNESS_PCT,
        MainMenuCard,
        POWER_OFF_HOLD_MIN_MS as COMM_POWER_OFF_HOLD_MIN_MS,
        POWER_ON_HOLD_MIN_MS as COMM_POWER_ON_HOLD_MIN_MS,
        SAFE_MODE_BRIGHTNESS_PCT as COMM_SAFE_MODE_BRIGHTNESS_PCT,
        TOP_STOP_LONG_MAX_MS,
        TOP_STOP_LONG_MIN_MS,
        quantize_brightness_pct,
    )


class SystemState(Enum):
    POWER_ON = "POWER_ON"
    POWER_OFF = "POWER_OFF"
    MAIN_MENU = "MAIN_MENU"
    NAV_RECORDING = "NAV_RECORDING"
    SETTINGS = "SETTINGS"
    FIRMWARE_UPDATE = "FIRMWARE_UPDATE"
    ERROR = "ERROR"


class PowerLevel(Enum):
    NORMAL = "NORMAL"
    LOW_POWER = "LOW_POWER"
    SAFE_MODE = "SAFE_MODE"


class NavSubState(Enum):
    IDLE_NAV = "IDLE_NAV"      # בתוך ניווט, לפני לחיצה על התחלת הקלטה (או אחרי STOP)
    RECORDING = "RECORDING"    # הקלטת מסלול פעילה
    PAUSED = "PAUSED"          # הקלטת מסלול מושהית


class NavigationStateMachine:
    """
    מכונת מצבים נקייה עם הפרדה בין מצב תפעולי (SystemState) לרמת הספק (PowerLevel).
    """

    LOW_POWER_ENTER_PCT: float = 20.0
    LOW_POWER_EXIT_PCT: float = 35.0
    LOW_POWER_MIN_BRIGHTNESS_PCT: int = COMM_LOW_POWER_BRIGHTNESS_PCT
    SAFE_MODE_BRIGHTNESS_PCT: int = COMM_SAFE_MODE_BRIGHTNESS_PCT
    SAFE_MODE_ENTER_VOLT: float = 2.4
    POWER_OFF_HOLD_MIN_MS: int = COMM_POWER_OFF_HOLD_MIN_MS
    POWER_ON_HOLD_MIN_MS: int = COMM_POWER_ON_HOLD_MIN_MS

    def __init__(self, boot_duration_sec: float = 1.0):
        self.boot_duration_sec = boot_duration_sec
        self.state = SystemState.POWER_ON
        self.prev_state = SystemState.MAIN_MENU
        self.power_level = PowerLevel.NORMAL
        self.battery_pct = 100.0
        self.charger_connected = False
        self.nav_substate = NavSubState.IDLE_NAV
        self._nav_substate_before_menu = NavSubState.IDLE_NAV

        # מצבי תפעול בתוך NAV_RECORDING
        self.pan_active = False
        self.pan_offset_px = [0.0, 0.0]  # [dx_px, dy_px]
        self.brightness_pct = 100        # 0%..100%
        self._user_brightness_pct = self.brightness_pct
        self._manual_brightness_in_low_power = False
        self._brightness_step_dir = 1
        self._auto_low_power_active = False

        # סטטוס ותקלות
        self.boot_elapsed_sec = 0.0
        self.recording_elapsed_sec = 0.0
        self.recorded_points = []
        self.session_counter = 1
        self.error_message = ""
        self.firmware_progress_pct = 0

        self._on_enter_state(self.state, from_state=None)

    @property
    def recorded_points_count(self) -> int:
        return len(self.recorded_points)

    @property
    def user_brightness_pct(self) -> int:
        return self._user_brightness_pct

    def _on_enter_state(self, new_state: SystemState, from_state):
        if new_state == SystemState.POWER_ON:
            self.boot_elapsed_sec = 0.0
            self.error_message = ""
        elif new_state in (SystemState.MAIN_MENU, SystemState.POWER_OFF):
            self.pan_active = False
            self.pan_offset_px = [0.0, 0.0]
        elif new_state == SystemState.NAV_RECORDING:
            if from_state != SystemState.SETTINGS:
                self.pan_active = False
                self.pan_offset_px = [0.0, 0.0]
            if from_state == SystemState.SETTINGS:
                pass
            elif from_state == SystemState.MAIN_MENU and self._nav_substate_before_menu != NavSubState.IDLE_NAV:
                if self._nav_substate_before_menu == NavSubState.RECORDING:
                    self.nav_substate = NavSubState.RECORDING
                    print("[NAV] Recording auto-resumed upon return from Menu")
                else:
                    self.nav_substate = self._nav_substate_before_menu
            else:
                self.nav_substate = NavSubState.IDLE_NAV
        elif new_state == SystemState.FIRMWARE_UPDATE:
            if self.nav_substate == NavSubState.RECORDING:
                self.nav_substate = NavSubState.PAUSED
            self.firmware_progress_pct = 0
        elif new_state == SystemState.ERROR:
            if self.nav_substate == NavSubState.RECORDING:
                self.nav_substate = NavSubState.PAUSED

    def _on_exit_state(self, old_state: SystemState, target_state: SystemState):
        if old_state == SystemState.NAV_RECORDING:
            if target_state != SystemState.SETTINGS:
                self.pan_active = False
                self.pan_offset_px = [0.0, 0.0]
            if target_state == SystemState.MAIN_MENU:
                self._nav_substate_before_menu = self.nav_substate
        elif (old_state == SystemState.SETTINGS and target_state == SystemState.MAIN_MENU
              and self.prev_state == SystemState.NAV_RECORDING):
            self._nav_substate_before_menu = self.nav_substate

    def transition_to(self, target_state: SystemState, reason: str = "") -> bool:
        if target_state == self.state:
            return False

        if target_state == SystemState.POWER_OFF:
            if self.state in (SystemState.POWER_ON, SystemState.FIRMWARE_UPDATE):
                print(f"[FSM BLOCKED] {self.state.value} -> {target_state.value}")
                return False
            old = self.state
            self._on_exit_state(old, target_state)
            self.prev_state = old
            self.state = target_state
            self._on_enter_state(target_state, from_state=old)
            note = f" ({reason})" if reason else ""
            print(f"[FSM] {old.value} -> {target_state.value}{note}")
            return True

        # חסימת כניסה לעדכון קושחה מתוך ניווט או כשרמת ההספק אינה NORMAL
        if target_state == SystemState.FIRMWARE_UPDATE:
            if self.state not in (SystemState.MAIN_MENU, SystemState.SETTINGS):
                print(f"[FSM BLOCKED] {self.state.value} -> {target_state.value} (not allowed from {self.state.value})")
                return False
            if self.power_level != PowerLevel.NORMAL:
                print(f"[FSM BLOCKED] {self.state.value} -> {target_state.value} (power_level={self.power_level.value})")
                return False

        allowed = {
            SystemState.POWER_OFF: {SystemState.POWER_ON},
            SystemState.POWER_ON: {SystemState.MAIN_MENU, SystemState.ERROR},
            SystemState.MAIN_MENU: {
                SystemState.NAV_RECORDING,
                SystemState.SETTINGS,
                SystemState.FIRMWARE_UPDATE,
                SystemState.ERROR,
            },
            SystemState.NAV_RECORDING: {
                SystemState.MAIN_MENU,
                SystemState.SETTINGS,
                SystemState.ERROR,
            },
            SystemState.SETTINGS: {
                SystemState.MAIN_MENU,
                SystemState.NAV_RECORDING,
                SystemState.FIRMWARE_UPDATE,
                SystemState.ERROR,
            },
            SystemState.FIRMWARE_UPDATE: {
                SystemState.POWER_ON,
                SystemState.MAIN_MENU,
                SystemState.ERROR,
            },
            SystemState.ERROR: {
                SystemState.MAIN_MENU,
                SystemState.POWER_ON,
            },
        }

        if target_state not in allowed.get(self.state, set()):
            print(f"[FSM BLOCKED] {self.state.value} -> {target_state.value}")
            return False

        old = self.state
        self._on_exit_state(old, target_state)
        self.prev_state = old
        self.state = target_state
        self._on_enter_state(target_state, from_state=old)
        note = f" ({reason})" if reason else ""
        print(f"[FSM] {old.value} -> {target_state.value}{note}")
        return True

    def advance_recording_time(self, dt_sec: float) -> None:
        if self.nav_substate == NavSubState.RECORDING:
            self.recording_elapsed_sec += dt_sec

    def update(self, dt_sec: float):
        self.advance_recording_time(dt_sec)
        if self.state == SystemState.POWER_ON:
            self.boot_elapsed_sec += dt_sec
            if self.boot_elapsed_sec >= self.boot_duration_sec:
                self.transition_to(SystemState.MAIN_MENU, "Boot OK")
        elif self.state == SystemState.FIRMWARE_UPDATE:
            if self.power_level != PowerLevel.NORMAL:
                self.transition_to(SystemState.MAIN_MENU, "Battery below normal during FW update")
                return
            if self.firmware_progress_pct < 100:
                self.firmware_progress_pct = min(100, self.firmware_progress_pct + int(dt_sec * 35))

    def handle_event(self, event_type: str, payload: dict | None = None) -> bool:
        payload = payload or {}
        if event_type == "TICK":
            self.update(float(payload.get("dt_sec", 0.0)))
            return True
        if event_type == "BTN_TOP_LONG":
            hold_ms = payload.get("hold_ms", 0)
            if isinstance(hold_ms, bool) or not isinstance(hold_ms, int):
                return False
            if self.state != SystemState.NAV_RECORDING:
                return False
            if (
                TOP_STOP_LONG_MIN_MS <= hold_ms <= TOP_STOP_LONG_MAX_MS
                and self.nav_substate in (NavSubState.RECORDING, NavSubState.PAUSED)
            ):
                self.stop_recording()
            return True
        if event_type == "BTN_TOP_SHORT":
            if self.state != SystemState.NAV_RECORDING:
                return False
            self.toggle_record_or_pause(payload.get("point_idx"))
            return True
        if event_type == "BTN_BOTTOM_SHORT":
            return True
        if event_type in ("BTN_BOTTOM_LONG", "BTN_BOTTOM_POWER_OFF"):
            hold_ms = payload.get("hold_ms", 0)
            if isinstance(hold_ms, bool) or not isinstance(hold_ms, int):
                return False
            if hold_ms >= self.POWER_OFF_HOLD_MIN_MS:
                if self.state == SystemState.POWER_OFF:
                    if hold_ms >= self.POWER_ON_HOLD_MIN_MS:
                        return self.transition_to(SystemState.POWER_ON, "Wake from power-off")
                    return False
                if self.state not in (
                    SystemState.MAIN_MENU,
                    SystemState.NAV_RECORDING,
                    SystemState.SETTINGS,
                    SystemState.ERROR,
                ):
                    return False
                if self.nav_substate in (NavSubState.RECORDING, NavSubState.PAUSED):
                    self.stop_recording()
                return self.transition_to(SystemState.POWER_OFF, "Bottom-button power-off")
            if event_type == "BTN_BOTTOM_POWER_OFF":
                return False
            if self.state in (SystemState.POWER_ON, SystemState.POWER_OFF):
                return False
            if self.state == SystemState.NAV_RECORDING:
                target_state = SystemState.MAIN_MENU
            elif self.state == SystemState.MAIN_MENU:
                target_state = SystemState.NAV_RECORDING
            elif self.state == SystemState.SETTINGS:
                target_state = SystemState.MAIN_MENU
            else:
                target_state = SystemState.MAIN_MENU
            return self.transition_to(target_state, "Bottom-button navigation")
        if event_type == "STOP_RECORD":
            if (
                self.state == SystemState.NAV_RECORDING
                and self.nav_substate in (NavSubState.RECORDING, NavSubState.PAUSED)
            ):
                self.stop_recording()
            return True
        if event_type == "TRANSITION":
            target = payload.get("target_state")
            if isinstance(target, str):
                target = SystemState[target]
            return self.transition_to(target, str(payload.get("reason", "")))
        if event_type == "TOGGLE_RECORD":
            self.toggle_record_or_pause(payload.get("point_idx"))
            return True
        if event_type == "CYCLE_RECORDING":
            if self.state != SystemState.NAV_RECORDING:
                return False
            if self.nav_substate == NavSubState.PAUSED:
                self.stop_recording()
            else:
                self.toggle_record_or_pause(payload.get("point_idx"))
            return True
        if event_type == "GPS_FIX":
            point_idx = payload.get("point_idx")
            if point_idx is not None:
                self.on_new_track_sample(int(point_idx))
            return True
        if event_type == "PAN":
            self.apply_touch_pan(float(payload.get("dx_px", 0.0)), float(payload.get("dy_px", 0.0)))
            return True
        if event_type == "SET_MAP_PAN":
            pan = payload.get("pan_offset_px")
            pan_active = payload.get("pan_active")
            if (
                self.state not in (SystemState.NAV_RECORDING, SystemState.SETTINGS)
                or not isinstance(pan, (tuple, list))
                or len(pan) != 2
                or not isinstance(pan_active, bool)
                or any(
                    isinstance(value, bool)
                    or not isinstance(value, (int, float))
                    or not math.isfinite(float(value))
                    for value in pan
                )
            ):
                return False
            self.pan_offset_px = [float(pan[0]), float(pan[1])]
            self.pan_active = pan_active
            return True
        if event_type == "RECENTER":
            self.recenter_map()
            return True
        if event_type in ("SELECT_MAIN_MENU_CARD", "ACTIVATE_MAIN_MENU_CARD"):
            card = payload.get("card")
            if self.state != SystemState.MAIN_MENU or not isinstance(card, MainMenuCard):
                return False
            if event_type == "SELECT_MAIN_MENU_CARD":
                return True
            if card == MainMenuCard.NAVIGATION:
                return self.transition_to(SystemState.NAV_RECORDING, "Menu navigation")
            if card == MainMenuCard.SETTINGS:
                return self.transition_to(SystemState.SETTINGS, "Menu settings")
            return True
        if event_type == "ADJUST_MAIN_MENU_BRIGHTNESS":
            if self.state != SystemState.MAIN_MENU:
                return False
            delta = payload.get("delta")
            if isinstance(delta, bool) or not isinstance(delta, int) or delta not in (-1, 1):
                return False
            if self.power_level == PowerLevel.LOW_POWER and self._auto_low_power_active:
                _, current = quantize_brightness_pct(self.brightness_pct)
                index = max(0, min(len(BRIGHTNESS_LEVELS_PCT) - 1, BRIGHTNESS_LEVELS_PCT.index(current) + delta))
                return self.set_brightness_pct(BRIGHTNESS_LEVELS_PCT[index])
            return self.adjust_brightness(delta)
        if event_type == "OPEN_SETTINGS":
            if self.state not in (SystemState.MAIN_MENU, SystemState.NAV_RECORDING):
                return False
            return self.transition_to(SystemState.SETTINGS, "Open settings")
        if event_type == "CLOSE_SETTINGS":
            if self.state != SystemState.SETTINGS:
                return False
            target = (
                self.prev_state
                if self.prev_state in (SystemState.MAIN_MENU, SystemState.NAV_RECORDING)
                else SystemState.MAIN_MENU
            )
            return self.transition_to(target, "Close settings")
        if event_type == "ADJUST_BRIGHTNESS":
            if self.state != SystemState.SETTINGS:
                return False
            return self.adjust_brightness(payload.get("delta"))
        if event_type == "CYCLE_BRIGHTNESS":
            self.cycle_brightness()
            return True
        if event_type == "SET_BRIGHTNESS_PCT":
            return self.set_brightness_pct(payload.get("pct"))
        if event_type == "ERROR":
            self.trigger_error(str(payload.get("message", "Critical Fault")))
            return True
        if event_type == "RECOVER":
            self.recover_from_error()
            return True
        return False

    def toggle_record_or_pause(self, current_point_idx: int = None):
        if self.state != SystemState.NAV_RECORDING:
            return
        if self.nav_substate == NavSubState.IDLE_NAV:
            self.nav_substate = NavSubState.RECORDING
            self.recording_elapsed_sec = 0.0
            self.recorded_points = []
            if current_point_idx is not None:
                self.recorded_points.append(current_point_idx)
            print(f"[NAV] Recording STARTED (Session #{self.session_counter})")
        elif self.nav_substate == NavSubState.RECORDING:
            self.nav_substate = NavSubState.PAUSED
            print("[NAV] Recording PAUSED (arrow keeps moving, trail paused)")
        elif self.nav_substate == NavSubState.PAUSED:
            self.nav_substate = NavSubState.RECORDING
            if current_point_idx is not None and (not self.recorded_points or self.recorded_points[-1] != current_point_idx):
                self.recorded_points.append(current_point_idx)
            print("[NAV] Recording RESUMED")

    def stop_recording(self):
        if self.nav_substate in (NavSubState.RECORDING, NavSubState.PAUSED):
            print(f"[NAV] Recording STOPPED & SAVED Session #{self.session_counter} ({self.recorded_points_count} pts)")
            self.session_counter += 1
            self.nav_substate = NavSubState.IDLE_NAV
            self._nav_substate_before_menu = NavSubState.IDLE_NAV
            self.recording_elapsed_sec = 0.0
            self.recorded_points = []
            for recorder_name in ("gpx_recorder", "_gpx_recorder"):
                recorder = getattr(self, recorder_name, None)
                if recorder is not None:
                    close = getattr(recorder, "close", None)
                    if callable(close):
                        close()

    def on_new_track_sample(self, point_idx: int):
        if self.state == SystemState.NAV_RECORDING and self.nav_substate == NavSubState.RECORDING:
            if not self.recorded_points or self.recorded_points[-1] != point_idx:
                self.recorded_points.append(point_idx)

    def apply_touch_pan(self, dx_px: float, dy_px: float):
        if self.state != SystemState.NAV_RECORDING:
            return
        self.pan_active = True
        self.pan_offset_px = [
            float(self.pan_offset_px[0]) + float(dx_px),
            float(self.pan_offset_px[1]) + float(dy_px),
        ]

    def recenter_map(self):
        if self.pan_active or self.pan_offset_px != [0.0, 0.0]:
            self.pan_active = False
            self.pan_offset_px = [0.0, 0.0]
            print("[NAV] Map RECENTERED on rider")

    def adjust_brightness(self, delta: object) -> bool:
        if isinstance(delta, bool) or not isinstance(delta, int) or delta not in (-1, 1):
            return False
        _, current_pct = quantize_brightness_pct(self._user_brightness_pct)
        level_index = BRIGHTNESS_LEVELS_PCT.index(current_pct)
        next_index = max(
            0,
            min(len(BRIGHTNESS_LEVELS_PCT) - 1, level_index + delta),
        )
        return self.set_brightness_pct(BRIGHTNESS_LEVELS_PCT[next_index])

    def set_brightness_pct(self, raw_pct: object) -> bool:
        valid, pct = quantize_brightness_pct(raw_pct)
        if not valid:
            return False

        self._user_brightness_pct = pct
        if self.power_level == PowerLevel.SAFE_MODE:
            self.brightness_pct = self.SAFE_MODE_BRIGHTNESS_PCT
        elif self.power_level == PowerLevel.LOW_POWER:
            self.brightness_pct = pct
            self._manual_brightness_in_low_power = True
            self._auto_low_power_active = False
        else:
            self.brightness_pct = pct
        return True

    def cycle_brightness(self):
        _, current_pct = quantize_brightness_pct(self._user_brightness_pct)
        level_index = BRIGHTNESS_LEVELS_PCT.index(current_pct)
        if level_index >= len(BRIGHTNESS_LEVELS_PCT) - 1:
            self._brightness_step_dir = -1
        elif level_index <= 0:
            self._brightness_step_dir = 1
        next_pct = BRIGHTNESS_LEVELS_PCT[level_index + self._brightness_step_dir]
        self.set_brightness_pct(next_pct)

        print(
            f"[DISPLAY] Brightness set to {self.brightness_pct}% "
            f"(user={self._user_brightness_pct}%, power={self.power_level.value})"
        )

    def trigger_error(self, msg: str):
        self.error_message = msg
        self.transition_to(SystemState.ERROR, msg)

    def recover_from_error(self):
        if self.state == SystemState.ERROR:
            self.error_message = ""
            self.transition_to(SystemState.MAIN_MENU, "Recovered")

    def update_battery_logic(
        self,
        battery_pct: float,
        battery_voltage_v: float,
        charger_connected: bool,
    ) -> dict:
        pct = float(battery_pct)
        voltage_v = float(battery_voltage_v)
        if not math.isfinite(pct) or not math.isfinite(voltage_v):
            raise ValueError("battery percentage and voltage must be finite")
        has_charger = bool(charger_connected)
        self.battery_pct = max(0.0, min(100.0, pct))
        self.charger_connected = has_charger
        prev_brightness = self.brightness_pct
        prev_level = self.power_level

        # 1. בדיקת מצב חירום SAFE_MODE (< 2.0V ללא מטען)
        if (not has_charger) and (voltage_v < self.SAFE_MODE_ENTER_VOLT):
            if self.power_level != PowerLevel.SAFE_MODE:
                if self.power_level != PowerLevel.LOW_POWER:
                    self._user_brightness_pct = self.brightness_pct
                self.power_level = PowerLevel.SAFE_MODE
                print(f"[PWR] -> SAFE_MODE (V={voltage_v:.2f}V < {self.SAFE_MODE_ENTER_VOLT:.1f}V)")
            self.brightness_pct = self.SAFE_MODE_BRIGHTNESS_PCT
            return {
                "power_changed": self.power_level != prev_level,
                "brightness_changed": self.brightness_pct != prev_brightness,
                "brightness_pct": self.brightness_pct,
                "power_level": self.power_level,
            }

        # יציאה מ-SAFE_MODE -> קודם ל-LOW_POWER אם מתחת להיסטרזיס / נמוך ללא מטען, ורק אז ל-NORMAL
        if self.power_level == PowerLevel.SAFE_MODE:
            if has_charger and (pct >= self.LOW_POWER_EXIT_PCT):
                self.power_level = PowerLevel.NORMAL
                self._auto_low_power_active = False
                self._manual_brightness_in_low_power = False
                self.brightness_pct = self._user_brightness_pct
                print(f"[PWR] Exit SAFE_MODE -> NORMAL (V={voltage_v:.2f}V, pct={pct:.1f}%, CHG={has_charger})")
            else:
                self.power_level = PowerLevel.LOW_POWER
                self._auto_low_power_active = True
                self._manual_brightness_in_low_power = False
                self._brightness_step_dir = 1
                self.brightness_pct = self.LOW_POWER_MIN_BRIGHTNESS_PCT
                print(f"[PWR] Exit SAFE_MODE -> LOW_POWER (V={voltage_v:.2f}V, pct={pct:.1f}%, CHG={has_charger})")
            return {
                "power_changed": self.power_level != prev_level,
                "brightness_changed": self.brightness_pct != prev_brightness,
                "brightness_pct": self.brightness_pct,
                "power_level": self.power_level,
            }

        # 2. ניהול LOW_POWER (< 20% ללא מטען; יציאה בחיבור מטען ו-pct >= LOW_POWER_EXIT_PCT)
        if self.power_level == PowerLevel.LOW_POWER:
            if has_charger and pct >= self.LOW_POWER_EXIT_PCT:
                self.power_level = PowerLevel.NORMAL
                self._auto_low_power_active = False
                self._manual_brightness_in_low_power = False
                self.brightness_pct = self._user_brightness_pct
                print(f"[PWR] LOW_POWER -> NORMAL (pct={pct:.1f}%, CHG={has_charger})")
            elif self._manual_brightness_in_low_power:
                self._auto_low_power_active = False
                self.brightness_pct = self._user_brightness_pct
            else:
                self.brightness_pct = self.LOW_POWER_MIN_BRIGHTNESS_PCT
        else:
            if (not has_charger) and (pct < self.LOW_POWER_ENTER_PCT):
              self.power_level = PowerLevel.LOW_POWER
              self._auto_low_power_active = True
              self._manual_brightness_in_low_power = False
              self.brightness_pct = self.LOW_POWER_MIN_BRIGHTNESS_PCT
              print(f"[PWR] NORMAL -> LOW_POWER (pct={pct:.1f}% < {self.LOW_POWER_ENTER_PCT:.0f}%)")

        return {
            "power_changed": self.power_level != prev_level,
            "brightness_changed": self.brightness_pct != prev_brightness,
            "brightness_pct": self.brightness_pct,
            "power_level": self.power_level,
        }