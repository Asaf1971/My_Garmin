from enum import Enum


class SystemState(Enum):
    POWER_ON = "POWER_ON"
    MAIN_MENU = "MAIN_MENU"
    NAV_RECORDING = "NAV_RECORDING"
    SETTINGS = "SETTINGS"
    LOW_POWER = "LOW_POWER"
    SAFE_MODE = "SAFE_MODE"
    FIRMWARE_UPDATE = "FIRMWARE_UPDATE"
    ERROR = "ERROR"


class LowPowerSubMode(Enum):
    NONE = "NONE"
    AUTO = "AUTO"
    MANUAL = "MANUAL"


class NavSubState(Enum):
    IDLE_NAV = "IDLE_NAV"      # בתוך ניווט, לפני לחיצה על התחלת הקלטה (או אחרי STOP)
    RECORDING = "RECORDING"    # הקלטת מסלול פעילה
    PAUSED = "PAUSED"          # הקלטת מסלול מושהית


class NavigationStateMachine:
    """
    מכונת מצבים נקייה ומוכנה לתרגום ל-.ino עבור מחשבון הניווט.
    """

    def __init__(self, boot_duration_sec: float = 1.0):
        self.boot_duration_sec = boot_duration_sec
        self.state = SystemState.POWER_ON
        self.prev_state = SystemState.MAIN_MENU
        self.nav_substate = NavSubState.IDLE_NAV
        self._nav_substate_before_menu = NavSubState.IDLE_NAV

        # מצבי תפעול בתוך NAV_RECORDING
        self.pan_active = False
        self.pan_offset_px = [0.0, 0.0]  # [dx_px, dy_px]
        self.brightness_pct = 100        # 20%..100% לחיסכון בסוללה
        self._user_brightness_pct = self.brightness_pct
        self._auto_low_power_active = False

        # סטטוס ותקלות
        self.boot_elapsed_sec = 0.0
        self.recorded_points = []        # רשימת אינדקסים של נקודות שהוקלטו בסשן הנוכחי
        self.session_counter = 1
        self.error_message = ""
        self.firmware_progress_pct = 0

        self._on_enter_state(self.state, from_state=None)

    @property
    def recorded_points_count(self) -> int:
        return len(self.recorded_points)

    def _on_enter_state(self, new_state: SystemState, from_state):
        if new_state == SystemState.POWER_ON:
            self.boot_elapsed_sec = 0.0
            self.error_message = ""
        elif new_state == SystemState.MAIN_MENU:
            self.pan_active = False
            self.pan_offset_px = [0.0, 0.0]
        elif new_state == SystemState.NAV_RECORDING:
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
        elif new_state == SystemState.LOW_POWER:
            pass
        elif new_state == SystemState.ERROR:
            if self.nav_substate == NavSubState.RECORDING:
                self.nav_substate = NavSubState.PAUSED

    def _on_exit_state(self, old_state: SystemState, target_state: SystemState):
        if old_state == SystemState.NAV_RECORDING:
            self.pan_active = False
            self.pan_offset_px = [0.0, 0.0]
            if target_state == SystemState.MAIN_MENU:
                self._nav_substate_before_menu = self.nav_substate

    def transition_to(self, target_state: SystemState, reason: str = "") -> bool:
        if target_state == self.state:
            return False

        allowed = {
            SystemState.POWER_ON: {SystemState.MAIN_MENU, SystemState.ERROR},
            SystemState.MAIN_MENU: {
                SystemState.NAV_RECORDING,
                SystemState.SETTINGS,
                SystemState.FIRMWARE_UPDATE,
                SystemState.LOW_POWER,
                SystemState.ERROR,
            },
            SystemState.NAV_RECORDING: {
                SystemState.MAIN_MENU,
                SystemState.SETTINGS,
                SystemState.LOW_POWER,
                SystemState.ERROR,
            },
            SystemState.SETTINGS: {
                SystemState.MAIN_MENU,
                SystemState.NAV_RECORDING,
                SystemState.FIRMWARE_UPDATE,
                SystemState.LOW_POWER,
                SystemState.ERROR,
            },
            SystemState.LOW_POWER: {
                SystemState.MAIN_MENU,
                SystemState.NAV_RECORDING,
                SystemState.SETTINGS,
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
            SystemState.SAFE_MODE: {
                SystemState.MAIN_MENU,
                SystemState.NAV_RECORDING,
                SystemState.SETTINGS,
                SystemState.LOW_POWER,
                SystemState.ERROR,
            },  
                      
        }

        if target_state not in allowed.get(self.state, set()):
            print(f"[FSM BLOCKED] {self.state.value} -> {target_state.value}")
            return False

        old = self.state
        self._on_exit_state(old, target_state)
        if target_state != SystemState.LOW_POWER:
            self.prev_state = old
        self.state = target_state
        self._on_enter_state(target_state, from_state=old)
        note = f" ({reason})" if reason else ""
        print(f"[FSM] {old.value} -> {target_state.value}{note}")
        return True

    def update(self, dt_sec: float):
        if self.state == SystemState.POWER_ON:
            self.boot_elapsed_sec += dt_sec
            if self.boot_elapsed_sec >= self.boot_duration_sec:
                self.transition_to(SystemState.MAIN_MENU, "Boot OK")
        elif self.state == SystemState.FIRMWARE_UPDATE:
            if self.firmware_progress_pct < 100:
                self.firmware_progress_pct = min(100, self.firmware_progress_pct + int(dt_sec * 35))

    def handle_event(self, event_type: str, payload: dict | None = None) -> bool:
        """ממשק אירועים דטרמיניסטי עבור תור הפקודות והסימולטור המודולרי."""
        payload = payload or {}
        if event_type == "TICK":
            self.update(float(payload.get("dt_sec", 0.0)))
            return True
        if event_type == "TRANSITION":
            target = payload.get("target_state")
            if isinstance(target, str):
                target = SystemState[target]
            return self.transition_to(target, str(payload.get("reason", "")))
        if event_type == "TOGGLE_RECORD":
            self.toggle_record_or_pause(payload.get("point_idx"))
            return True
        if event_type == "STOP_RECORD":
            self.stop_recording()
            return True
        if event_type == "GPS_FIX":
            point_idx = payload.get("point_idx")
            if point_idx is not None:
                self.on_new_track_sample(int(point_idx))
            return True
        if event_type == "PAN":
            self.apply_touch_pan(float(payload.get("dx_px", 0.0)), float(payload.get("dy_px", 0.0)))
            return True
        if event_type == "RECENTER":
            self.recenter_map()
            return True
        if event_type == "CYCLE_BRIGHTNESS":
            self.cycle_brightness()
            return True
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
        if self.state != SystemState.NAV_RECORDING:
            return
        if self.nav_substate in (NavSubState.RECORDING, NavSubState.PAUSED):
            print(f"[NAV] Recording STOPPED & SAVED Session #{self.session_counter} ({self.recorded_points_count} pts)")
            self.session_counter += 1
            self.nav_substate = NavSubState.IDLE_NAV
            self._nav_substate_before_menu = NavSubState.IDLE_NAV
            self.recorded_points = []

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

    def cycle_brightness(self):
        levels = [100, 70, 40, 20]
        try:
            idx = levels.index(self.brightness_pct)
            self.brightness_pct = levels[(idx + 1) % len(levels)]
        except ValueError:
            self.brightness_pct = 100
        self._user_brightness_pct = self.brightness_pct
        print(f"[DISPLAY] Brightness set to {self.brightness_pct}%")

    def trigger_error(self, msg: str):
        self.error_message = msg
        self.transition_to(SystemState.ERROR, msg)

    def recover_from_error(self):
        if self.state == SystemState.ERROR:
            self.error_message = ""
            self.transition_to(SystemState.MAIN_MENU, "Recovered")

    LOW_POWER_ENTER_PCT: float = 20.0
    LOW_POWER_EXIT_PCT: float = 50.0
    LOW_POWER_MIN_BRIGHTNESS_PCT: int = 20
    SAFE_MODE_VOLTAGE_V: float = 2.0

    def cycle_brightness(self):
        levels = [100, 70, 40, 20]
        try:
            idx = levels.index(self.brightness_pct)
            self.brightness_pct = levels[(idx + 1) % len(levels)]
        except ValueError:
            self.brightness_pct = 100
        self._user_brightness_pct = self.brightness_pct
        if self.state == SystemState.LOW_POWER:
            self._auto_low_power_active = False
        print(f"[DISPLAY] Brightness set to {self.brightness_pct}%")

    def _restore_prev_state(self) -> SystemState:
        if self.prev_state not in (
            None,
            SystemState.POWER_ON,
            SystemState.LOW_POWER,
            SystemState.SAFE_MODE,
            SystemState.FIRMWARE_UPDATE,
            SystemState.ERROR,
        ):
            return self.prev_state
        return SystemState.MAIN_MENU

    def update_battery_logic(
        self,
        battery_pct: float,
        battery_voltage_v: float,
        charger_connected: bool,
    ) -> dict:
        pct = float(battery_pct)
        voltage_v = float(battery_voltage_v)
        has_charger = bool(charger_connected)
        prev_brightness = self.brightness_pct
        prev_state = self.state
        state_changed = False

        if self.state == SystemState.SAFE_MODE:
            self.brightness_pct = 0
            if voltage_v >= self.SAFE_MODE_VOLTAGE_V:
                target = self._restore_prev_state()
                moved = self.transition_to(
                    target,
                    f"Voltage {voltage_v:.2f}V >= {self.SAFE_MODE_VOLTAGE_V:.2f}V (exit SAFE_MODE)",
                )
                if moved:
                    state_changed = True
                    self.brightness_pct = self._user_brightness_pct
                    if has_charger and pct < self.LOW_POWER_ENTER_PCT:
                        self._auto_low_power_active = False
            return {
                "state_changed": state_changed or (self.state != prev_state),
                "brightness_changed": self.brightness_pct != prev_brightness,
                "brightness_pct": self.brightness_pct,
                "low_power_active": self.state == SystemState.LOW_POWER,
                "safe_mode_active": self.state == SystemState.SAFE_MODE,
            }

        if voltage_v < self.SAFE_MODE_VOLTAGE_V:
            self.brightness_pct = 0
            if self.state != SystemState.SAFE_MODE:
                moved = self.transition_to(
                    SystemState.SAFE_MODE,
                    f"Voltage {voltage_v:.2f}V < {self.SAFE_MODE_VOLTAGE_V:.2f}V (SAFE_MODE)",
                )
                state_changed = moved
            return {
                "state_changed": state_changed or (self.state != prev_state),
                "brightness_changed": self.brightness_pct != prev_brightness,
                "brightness_pct": self.brightness_pct,
                "low_power_active": False,
                "safe_mode_active": self.state == SystemState.SAFE_MODE,
            }

        if self.state != SystemState.LOW_POWER:
            if (not has_charger) and (pct < self.LOW_POWER_ENTER_PCT):
                self._user_brightness_pct = self.brightness_pct
                moved = self.transition_to(
                    SystemState.LOW_POWER,
                    f"Battery {pct:.1f}% < {self.LOW_POWER_ENTER_PCT:.0f}% without charger",
                )
                self._auto_low_power_active = True
                if self.brightness_pct != self.LOW_POWER_MIN_BRIGHTNESS_PCT:
                    self.brightness_pct = self.LOW_POWER_MIN_BRIGHTNESS_PCT
                state_changed = moved
        else:
            if self._auto_low_power_active and pct >= self.LOW_POWER_EXIT_PCT:
                target = self._restore_prev_state()
                moved = self.transition_to(
                    target,
                    f"Battery {pct:.1f}% >= {self.LOW_POWER_EXIT_PCT:.0f}% (exit LOW_POWER)",
                )
                if moved:
                    state_changed = True
                    self._auto_low_power_active = False
                    self.brightness_pct = self._user_brightness_pct

        return {
            "state_changed": state_changed or (self.state != prev_state),
            "brightness_changed": self.brightness_pct != prev_brightness,
            "brightness_pct": self.brightness_pct,
            "low_power_active": self.state == SystemState.LOW_POWER,
            "safe_mode_active": self.state == SystemState.SAFE_MODE,
        }