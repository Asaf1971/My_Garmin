from pathlib import Path
import math
import time
import pygame

try:
    from . import nav_core
    from . import comm_and_io
    from . import esp32_budget_sim
    from .state_machine import SystemState, NavSubState, PowerLevel, NavigationStateMachine
    from .gps_udp_receiver import LiveGpsUdpReceiver
    from .comm_and_io import voltage_to_battery_pct
except ImportError:
    import nav_core
    import comm_and_io
    import esp32_budget_sim
    from state_machine import SystemState, NavSubState, PowerLevel, NavigationStateMachine
    from gps_udp_receiver import LiveGpsUdpReceiver
    from comm_and_io import voltage_to_battery_pct

# --- מידות מסך AMOLED-1.8 ---
SCREEN_W = 368
SCREEN_H = 448
CENTER_X = SCREEN_W // 2
CENTER_Y = SCREEN_H // 2

# --- 6 רמות זום (OSM z=11..16) ---
ZOOM_LEVELS_M = [24000.0, 12000.0, 5000.0, 2500.0, 600.0, 150.0]
ZOOM_NAMES = ["Z11: 24km", "Z12: 12km", "Z13: 5km", "Z14: 2.5km", "Z15: 600m", "Z16: 150m"]
TILE_PX = 256
SIM_TO_OSM_ZOOM = [11, 12, 13, 14, 15, 16]

TICK_SECONDS = 1.0
HEADING_SMOOTH_FACTOR = 0.18
UDP_PORT = 11123


class PygameTileStore:
    """שכבת טעינת אריחי תצוגה עבור pygame המשתלבת עם nav_core.RAMTileCache."""

    def __init__(self, font_small, real_tiles_dir: Path, lat0: float, lon0: float):
        self.font_small = font_small
        self.real_tiles_dir = Path(real_tiles_dir)
        self.lat0 = lat0
        self.lon0 = lon0
        self._osm_cache = {}
        self.use_real_map = True

    def set_real_map(self, enabled: bool):
        self.use_real_map = enabled

    def load_sim_tile(self, zoom_idx: int, tx: int, ty: int) -> pygame.Surface:
        surf = pygame.Surface((TILE_PX, TILE_PX))
        parity = (abs(tx) + abs(ty)) % 2
        base_color = (26, 35, 48) if parity == 0 else (32, 43, 58)
        surf.fill(base_color)

        step = TILE_PX // 4
        for i in range(1, 4):
            pygame.draw.line(surf, (44, 58, 78), (i * step, 0), (i * step, TILE_PX), 1)
            pygame.draw.line(surf, (44, 58, 78), (0, i * step), (TILE_PX, i * step), 1)

        pygame.draw.rect(surf, (70, 100, 130), (0, 0, TILE_PX, TILE_PX), 1)
        osm_z = SIM_TO_OSM_ZOOM[min(zoom_idx, len(SIM_TO_OSM_ZOOM) - 1)]
        label = self.font_small.render(f"Z{osm_z} [{tx},{ty}]", True, (175, 200, 225))
        surf.blit(label, (8, 8))
        return surf

    def load_osm_tile(self, osm_z: int, ox: int, oy: int):
        key = (osm_z, ox, oy)
        if key in self._osm_cache:
            return self._osm_cache[key]

        primary_candidate = self.real_tiles_dir / str(osm_z) / str(ox) / f"{oy}.png"
        legacy_candidate = self.real_tiles_dir / f"z{osm_z}" / str(ox) / f"{oy}.png"

        chosen = (
            primary_candidate
            if primary_candidate.exists()
            else (legacy_candidate if legacy_candidate.exists() else None)
        )
        if chosen is not None and chosen.stat().st_size > 0:
            try:
                raw_img = pygame.image.load(str(chosen)).convert()
                self._osm_cache[key] = raw_img
                return raw_img
            except pygame.error:
                pass

        self._osm_cache[key] = None
        return None


def draw_heading_arrow(surface, cx: int, cy: int, angle_deg_screen: float):
    rad = math.radians(angle_deg_screen)
    tip = (cx + math.sin(rad) * 14, cy - math.cos(rad) * 14)
    left = (cx + math.sin(rad - 2.4) * 10, cy - math.cos(rad - 2.4) * 10)
    right = (cx + math.sin(rad + 2.4) * 10, cy - math.cos(rad + 2.4) * 10)
    pygame.draw.polygon(surface, (0, 230, 140), [tip, left, right])
    pygame.draw.circle(surface, (255, 255, 255), (cx, cy), 3)


def draw_button(
    surface,
    rect: pygame.Rect,
    text: str,
    font,
    bg_color,
    border_color=(95, 130, 170),
    text_color=(240, 245, 250),
):
    pygame.draw.rect(surface, bg_color, rect, border_radius=8)
    pygame.draw.rect(surface, border_color, rect, width=1, border_radius=8)
    lbl = font.render(text, True, text_color)
    lbl_rect = lbl.get_rect(center=rect.center)
    surface.blit(lbl, lbl_rect)


def apply_brightness_overlay(screen: pygame.Surface, brightness_pct: int):
    if brightness_pct >= 100:
        return
    darkness = int(round((100 - brightness_pct) * 1.4))
    darkness = max(0, min(120, darkness))
    dim_surf = pygame.Surface((SCREEN_W, SCREEN_H), pygame.SRCALPHA)
    dim_surf.fill((0, 0, 0, darkness))
    screen.blit(dim_surf, (0, 0))


def main():
    base_dir = Path(__file__).resolve().parent.parent
    gpx_path = base_dir / "data" / "Track02.GPX"
    real_tiles_dir = base_dir / "map_tiles"
    recordings_dir = base_dir / "recordings"

    gpx_points = comm_and_io.load_track_points(gpx_path)
    print(f"נטענו {len(gpx_points)} נקודות מתוך {gpx_path.name}")
    print(f"תיקיית אריחים פעילה: {real_tiles_dir} (רמות זום: {SIM_TO_OSM_ZOOM})")

    active_points = list(gpx_points)
    live_points = []
    use_live_gps = False
    last_printed_pos = None

    gpx_recorder = comm_and_io.GpxRecorder(recordings_dir)
    last_tracked_substate = NavSubState.IDLE_NAV
    last_recorded_sample_key = None

    cmd_queue = comm_and_io.DeterministicCommandQueue(max_queue_len=64)
    gps_rx = LiveGpsUdpReceiver(host="0.0.0.0", port=UDP_PORT)
    udp_bridge = comm_and_io.UdpGpsBridge(gps_rx, cmd_queue)
    udp_bridge.start()

    budget_log_path = base_dir / "logs" / "sim_budget.csv"
    budget_sim = esp32_budget_sim.Esp32BudgetSimulator(
    tick_budget_ms=33.0,
    csv_log_path=budget_log_path,
    flush_every=25,
    )
    #budget_sim = esp32_budget_sim.Esp32BudgetSimulator(tick_budget_ms=33.0)
    last_budget_report = None

    pygame.init()
    screen = pygame.display.set_mode((SCREEN_W, SCREEN_H))
    pygame.display.set_caption("AMOLED-1.8 Modular Sim (nav_core + comm_and_io + budget)")
    title_font = pygame.font.SysFont("consolas", 18, bold=True)
    font = pygame.font.SysFont("consolas", 14)
    small_font = pygame.font.SysFont("consolas", 12)
    clock = pygame.time.Clock()

    lat0 = active_points[0]["lat"]
    lon0 = active_points[0]["lon"]

    tile_store = PygameTileStore(small_font, real_tiles_dir, lat0, lon0)
    ram_cache = nav_core.RAMTileCache(tile_store.load_sim_tile, max_tiles=nav_core.MAX_RAM_TILES)
    fsm = NavigationStateMachine(boot_duration_sec=1.0)
    
    battery_io = esp32_budget_sim.BatteryIoAdapter(
        initial_voltage_v=24.0,
        brightness_pct=fsm.brightness_pct,
        charger_connected=False,
        tau_charge=1.0,
        command_queue=cmd_queue,
    )
    
    # will be deleted after succsesssful E2E test of the new battery_io logic
    # charger_connected = battery_io.read_charger_connected()
    # battery_voltage_v = battery_io.read_voltage()
    # battery_pct = esp32_budget_sim.BatteryIoAdapter.voltage_to_pct(battery_voltage_v)
    btn_charger = pygame.Rect(SCREEN_W - 188, 32, 74, 20)
    charger_connected = False
    idx = 0
    zoom_idx = 4
    heading_up = False
    accum_sec = 0.0
    sim_time_sec = 0.0
    smoothed_heading_deg = active_points[0]["bearing_deg"]

    last_curr_pt = active_points[0]
    last_look_lat = active_points[0]["lat"]
    last_look_lon = active_points[0]["lon"]
    last_active_map_angle = 0.0

    dragging_map = False
    last_drag_pos = (0, 0)
    drag_distance_accum = 0.0

    btn_menu_nav = pygame.Rect(44, 120, 280, 44)
    btn_menu_set = pygame.Rect(44, 178, 280, 44)
    btn_menu_fw = pygame.Rect(44, 236, 280, 44)
    btn_menu_err = pygame.Rect(44, 352, 280, 40)

    btn_sub_back = pygame.Rect(44, 360, 280, 44)
    btn_set_mode = pygame.Rect(44, 124, 280, 42)
    btn_set_zoom = pygame.Rect(44, 176, 280, 42)
    btn_set_bright = pygame.Rect(44, 228, 280, 42)
    btn_set_gps_src = pygame.Rect(44, 280, 280, 42)

    btn_nav_src = pygame.Rect(SCREEN_W - 196, 6, 56, 24)
    btn_nav_set = pygame.Rect(SCREEN_W - 134, 6, 52, 24)
    btn_nav_bright = pygame.Rect(SCREEN_W - 76, 6, 68, 24)

    btn_nav_rec = pygame.Rect(6, SCREEN_H - 42, 102, 34)
    btn_nav_stop = pygame.Rect(114, SCREEN_H - 42, 68, 34)
    btn_nav_center = pygame.Rect(188, SCREEN_H - 42, 86, 34)
    btn_nav_menu = pygame.Rect(280, SCREEN_H - 42, 82, 34)

    def apply_zoom_preserving_look(new_zoom_idx: int):
        nonlocal zoom_idx
        if new_zoom_idx == zoom_idx:
            return
        raw_pan = nav_core.compute_anchored_zoom_pan(
        curr_lat=last_curr_pt["lat"],
        curr_lon=last_curr_pt["lon"],
        look_lat=last_look_lat,
        look_lon=last_look_lon,
        new_zoom_idx=new_zoom_idx,
        screen_w=SCREEN_W,
        heading_up=heading_up,
        active_map_angle=last_active_map_angle,
        )
        
        if isinstance(raw_pan, (list, tuple)) and len(raw_pan) == 2 and isinstance(raw_pan[0], (list, tuple)):
            new_pan_dx, new_pan_dy = float(raw_pan[0][0]), float(raw_pan[0][1])
        else:
            new_pan_dx, new_pan_dy = float(raw_pan[0]), float(raw_pan[1])
        
        fsm.pan_offset_px = [new_pan_dx, new_pan_dy]
        fsm.pan_active = math.hypot(new_pan_dx, new_pan_dy) >= 1.0
        zoom_idx = new_zoom_idx
             
    
    def recenter_view():
        cmd_queue.push("RECENTER", {}, timestamp_sec=sim_time_sec)

    def sync_gpx_recorder_with_fsm(current_pt: dict | None = None):
        """
        Synchronizes the GPX recorder state with the navigation state machine.

        Args:
            current_pt (dict | None): The current GPS point to potentially record.
        """
        nonlocal last_tracked_substate, last_recorded_sample_key
        sub = fsm.nav_substate
        if sub != last_tracked_substate:
            if sub == NavSubState.RECORDING and not gpx_recorder.active:
                gpx_recorder.start_new()
                last_recorded_sample_key = None
            elif sub == NavSubState.RECORDING and gpx_recorder.active and gpx_recorder.paused:
                gpx_recorder.set_paused(False)
            elif sub == NavSubState.PAUSED and gpx_recorder.active:
                gpx_recorder.set_paused(True)
            elif sub == NavSubState.IDLE_NAV and gpx_recorder.active:
                gpx_recorder.close()
                last_recorded_sample_key = None
            last_tracked_substate = sub

        if sub == NavSubState.RECORDING and gpx_recorder.active and not gpx_recorder.paused and current_pt is not None:
            sample_key = (
                round(float(current_pt["lat"]), 7),
                round(float(current_pt["lon"]), 7),
                str(current_pt.get("time")),
            )
            if sample_key != last_recorded_sample_key:
                try:
                    gpx_recorder.record_point(current_pt)
                except ValueError as exc:
                    print(f"[GPX] Rejected recording point: {exc}")
                last_recorded_sample_key = sample_key

    def switch_gps_source(live: bool):
        nonlocal use_live_gps, active_points, idx, lat0, lon0, smoothed_heading_deg, last_recorded_sample_key
        if live == use_live_gps:
            return
        if fsm.nav_substate != NavSubState.IDLE_NAV:
            fsm.stop_recording()
            sync_gpx_recorder_with_fsm(None)
        use_live_gps = live
        last_recorded_sample_key = None
        if use_live_gps:
            snap = gps_rx.get_snapshot()
            if snap["point"] is not None and not live_points:
                live_points.append(snap["point"])
            active_points = live_points if live_points else [gpx_points[0]]
            idx = len(active_points) - 1
            print("[SRC] Switched GPS source to LIVE UDP (iPhone)")
        else:
            active_points = list(gpx_points)
            idx = 0
            print("[SRC] Switched GPS source to GPX File")
        lat0 = active_points[0]["lat"]
        lon0 = active_points[0]["lon"]
        tile_store.lat0 = lat0
        tile_store.lon0 = lon0
        ram_cache.invalidate()
        smoothed_heading_deg = active_points[idx]["bearing_deg"]

    running = True
    try:
        while running:
            #print(f"state={fsm.state} boot={getattr(fsm, 'boot_elapsed_sec', None)}/{getattr(fsm, 'boot_duration_sec', None)} v={battery_voltage_v:.2f}")
            dt_frame = clock.tick(30) / 1000.0
            sim_time_sec += dt_frame
            compute_ms_accum = 0.0
            io_ms_accum = 0.0

            # 1. דגימת UDP דרך UdpGpsBridge לתוך DeterministicCommandQueue
            _, bridge_io_ms = budget_sim.run_substep(udp_bridge.poll, sim_time_sec)
            io_ms_accum += bridge_io_ms
            gps_snap = gps_rx.get_snapshot()

            # 2. read the battery voltage and charger state, and update the FSM accordingly
            #charger_connected = battery_io.read_charger_connected()
            reading = battery_io.step_and_read(
                dt_frame,
                brightness_pct=fsm.brightness_pct,
                charger_connected=charger_connected,
            )
            battery_pct = voltage_to_battery_pct(reading.voltage_v)

            if fsm.state != SystemState.POWER_ON:
                fsm.update_battery_logic(
                battery_pct=battery_pct,
                battery_voltage_v=reading.voltage_v,
                charger_connected=charger_connected,
                )

            # print(
            #     f"[DBG] state={fsm.state.name} boot={fsm.boot_elapsed_sec:.2f}/{fsm.boot_duration_sec:.2f} "
            #     f"v={reading.voltage_v:.2f} pct={battery_pct:.1f} brt={fsm.brightness_pct} chg={charger_connected}"
            # )
            fsm.update(dt_frame)
            
            # 3. קליטת אירועי קלט מ-pygame והמרתם לפקודות בתור הדטרמיניסטי
            for event in pygame.event.get():
                if event.type == pygame.QUIT:
                    running = False

                elif event.type == pygame.KEYDOWN:
                    if event.key == pygame.K_ESCAPE:
                        if fsm.state == SystemState.NAV_RECORDING:
                            cmd_queue.push("TRANSITION", {"target_state": SystemState.MAIN_MENU, "reason": "ESC"}, sim_time_sec)
                        elif fsm.state == SystemState.SETTINGS:
                            target = fsm.prev_state if fsm.prev_state == SystemState.NAV_RECORDING else SystemState.MAIN_MENU
                            cmd_queue.push("TRANSITION", {"target_state": target, "reason": "Back from Settings"}, sim_time_sec)
                        elif fsm.state == SystemState.ERROR:
                            cmd_queue.push("RECOVER", {}, sim_time_sec)

                    elif fsm.state == SystemState.MAIN_MENU:
                        if event.key in (pygame.K_1, pygame.K_RETURN):
                            cmd_queue.push("TRANSITION", {"target_state": SystemState.NAV_RECORDING, "reason": "Start Nav"}, sim_time_sec)
                        elif event.key == pygame.K_2:
                            cmd_queue.push("TRANSITION", {"target_state": SystemState.SETTINGS, "reason": "Open Settings"}, sim_time_sec)
                        elif event.key == pygame.K_3:
                            cmd_queue.push("TRANSITION", {"target_state": SystemState.FIRMWARE_UPDATE, "reason": "Firmware Update"}, sim_time_sec)
                        elif event.key == pygame.K_l:
                            switch_gps_source(not use_live_gps)
                        elif event.key == pygame.K_e:
                            cmd_queue.push("ERROR", {"message": "Simulated SD/Sensor Error"}, sim_time_sec)

                    elif fsm.state == SystemState.NAV_RECORDING:
                        if event.key == pygame.K_UP:
                            apply_zoom_preserving_look(min(len(ZOOM_LEVELS_M) - 1, zoom_idx + 1))
                        elif event.key == pygame.K_DOWN:
                            apply_zoom_preserving_look(max(0, zoom_idx - 1))
                        elif event.key == pygame.K_m:
                            heading_up = not heading_up
                            smoothed_heading_deg = active_points[idx]["bearing_deg"]
                        elif event.key == pygame.K_t:
                            tile_store.set_real_map(not tile_store.use_real_map)
                        elif event.key == pygame.K_l:
                            switch_gps_source(not use_live_gps)
                        elif event.key == pygame.K_SPACE:
                            cmd_queue.push("TOGGLE_RECORD", {"point_idx": idx}, sim_time_sec)
                        elif event.key == pygame.K_s:
                            cmd_queue.push("STOP_RECORD", {}, sim_time_sec)
                        elif event.key == pygame.K_c:
                            recenter_view()
                        elif event.key == pygame.K_b:
                            cmd_queue.push("CYCLE_BRIGHTNESS", {}, sim_time_sec)
                        elif event.key == pygame.K_g:
                            cmd_queue.push("TRANSITION", {"target_state": SystemState.SETTINGS, "reason": "Quick Settings"}, sim_time_sec)
                        elif event.key == pygame.K_RIGHT and not use_live_gps:
                            idx = min(len(active_points) - 1, idx + 1)
                            cmd_queue.push("GPS_FIX", {"point_idx": idx}, sim_time_sec)
                        elif event.key == pygame.K_LEFT and not use_live_gps:
                            idx = max(0, idx - 1)

                    elif fsm.state == SystemState.SETTINGS:
                        if event.key == pygame.K_m:
                            heading_up = not heading_up
                        elif event.key == pygame.K_UP:
                            apply_zoom_preserving_look(min(len(ZOOM_LEVELS_M) - 1, zoom_idx + 1))
                        elif event.key == pygame.K_DOWN:
                            apply_zoom_preserving_look(max(0, zoom_idx - 1))
                        elif event.key == pygame.K_b:
                            cmd_queue.push("CYCLE_BRIGHTNESS", {}, sim_time_sec)
                        elif event.key == pygame.K_l:
                            switch_gps_source(not use_live_gps)

                    
                    elif fsm.state == SystemState.FIRMWARE_UPDATE:
                        if event.key == pygame.K_RETURN and fsm.firmware_progress_pct >= 100:
                            cmd_queue.push("TRANSITION", {"target_state": SystemState.POWER_ON, "reason": "Reboot after FW"}, sim_time_sec)

                elif event.type == pygame.MOUSEBUTTONDOWN and event.button == 1:
                    pos = event.pos
                    if btn_charger.collidepoint(pos):
                        charger_connected = not charger_connected
                        if hasattr(battery_io, "set_charger_connected"):
                            battery_io.set_charger_connected(charger_connected)
                        print(f"[IO] Charger toggled -> {'ON' if charger_connected else 'OFF'}")
                    
                    # will be deleted after succsesssful E2E test of the new battery_io logic
                    # if btn_charger.collidepoint(pos):
                    #     charger_connected = battery_io.toggle_charger(sim_time_sec)
                    #     print(f"[IO] Charger toggled -> {'ON' if charger_connected else 'OFF'}")
                    
                    if fsm.state == SystemState.MAIN_MENU:
                        if btn_menu_nav.collidepoint(pos):
                            cmd_queue.push("TRANSITION", {"target_state": SystemState.NAV_RECORDING, "reason": "Touch Nav"}, sim_time_sec)
                        elif btn_menu_set.collidepoint(pos):
                            cmd_queue.push("TRANSITION", {"target_state": SystemState.SETTINGS, "reason": "Touch Settings"}, sim_time_sec)
                        elif btn_menu_fw.collidepoint(pos):
                            cmd_queue.push("TRANSITION", {"target_state": SystemState.FIRMWARE_UPDATE, "reason": "Touch FW"}, sim_time_sec)
                        
                        elif btn_menu_err.collidepoint(pos):
                            cmd_queue.push("ERROR", {"message": "Simulated Hardware Fault"}, sim_time_sec)

                    elif fsm.state == SystemState.SETTINGS:
                        if btn_set_mode.collidepoint(pos):
                            heading_up = not heading_up
                        elif btn_set_zoom.collidepoint(pos):
                            apply_zoom_preserving_look((zoom_idx + 1) % len(ZOOM_LEVELS_M))
                        elif btn_set_bright.collidepoint(pos):
                            cmd_queue.push("CYCLE_BRIGHTNESS", {}, sim_time_sec)
                        elif btn_set_gps_src.collidepoint(pos):
                            switch_gps_source(not use_live_gps)
                        elif btn_sub_back.collidepoint(pos):
                            target = fsm.prev_state if fsm.prev_state == SystemState.NAV_RECORDING else SystemState.MAIN_MENU
                            cmd_queue.push("TRANSITION", {"target_state": target, "reason": "Save & Back"}, sim_time_sec)

                    # will be deleted after succsesssful E2E test of the new battery_io logic
                    # elif fsm.state == SystemState.LOW_POWER:
                    #     cmd_queue.push("TRANSITION", {"target_state": fsm.prev_state, "reason": "Touch Wake"}, sim_time_sec)

                    elif fsm.state == SystemState.FIRMWARE_UPDATE:
                        if btn_sub_back.collidepoint(pos):
                            target = SystemState.POWER_ON if fsm.firmware_progress_pct >= 100 else SystemState.MAIN_MENU
                            cmd_queue.push("TRANSITION", {"target_state": target, "reason": "FW Exit"}, sim_time_sec)

                    elif fsm.state == SystemState.ERROR:
                        if btn_sub_back.collidepoint(pos):
                            cmd_queue.push("RECOVER", {}, sim_time_sec)

                    elif fsm.state == SystemState.NAV_RECORDING:
                        if btn_nav_src.collidepoint(pos):
                            switch_gps_source(not use_live_gps)
                        elif btn_nav_set.collidepoint(pos):
                            cmd_queue.push("TRANSITION", {"target_state": SystemState.SETTINGS, "reason": "Touch Quick Settings"}, sim_time_sec)
                        elif btn_nav_bright.collidepoint(pos):
                            cmd_queue.push("CYCLE_BRIGHTNESS", {}, sim_time_sec)
                        elif btn_nav_rec.collidepoint(pos):
                            cmd_queue.push("TOGGLE_RECORD", {"point_idx": idx}, sim_time_sec)
                        elif btn_nav_stop.collidepoint(pos):
                            cmd_queue.push("STOP_RECORD", {}, sim_time_sec)
                        elif btn_nav_center.collidepoint(pos):
                            recenter_view()
                        elif btn_nav_menu.collidepoint(pos):
                            cmd_queue.push("TRANSITION", {"target_state": SystemState.MAIN_MENU, "reason": "Touch Menu"}, sim_time_sec)
                        elif 58 <= pos[1] <= SCREEN_H - 48:
                            dragging_map = True
                            last_drag_pos = pos
                            drag_distance_accum = 0.0

                elif event.type == pygame.MOUSEMOTION and dragging_map:
                    if fsm.state == SystemState.NAV_RECORDING:
                        dx = event.pos[0] - last_drag_pos[0]
                        dy = event.pos[1] - last_drag_pos[1]
                        last_drag_pos = event.pos
                        drag_distance_accum += math.hypot(dx, dy)
                        if drag_distance_accum >= 3.0:
                            cmd_queue.push("PAN", {"dx_px": dx, "dy_px": dy}, sim_time_sec)

                elif event.type == pygame.MOUSEBUTTONUP and event.button == 1:
                    dragging_map = False

            # 4. עיבוד דטרמיניסטי של כל הפקודות בתור לפי הסדר
            queued_msgs = cmd_queue.pop_all()
            for msg in queued_msgs:
                if msg.msg_type == "GPS_FIX" and "point" in msg.payload:
                    pt = msg.payload["point"]
                    live_points.append(pt)
                    print(f"[GPS-LIVE] Lat: {pt['lat']:.6f}, Lon: {pt['lon']:.6f} | Speed: {pt['speed_mps'] * 3.6:.1f} km/h")
                    if use_live_gps:
                        active_points = live_points
                        idx = len(active_points) - 1
                        if len(active_points) == 1:
                            lat0 = active_points[0]["lat"]
                            lon0 = active_points[0]["lon"]
                            tile_store.lat0 = lat0
                            tile_store.lon0 = lon0
                            ram_cache.invalidate()
                        if fsm.state in (SystemState.NAV_RECORDING, SystemState.SETTINGS):
                            fsm.handle_event("GPS_FIX", {"point_idx": idx})
                else:
                    fsm.handle_event(msg.msg_type, msg.payload)

            if not use_live_gps:
                if fsm.state == SystemState.SETTINGS and fsm.nav_substate == NavSubState.RECORDING:
                    accum_sec += dt_frame
                    while accum_sec >= TICK_SECONDS:
                        accum_sec -= TICK_SECONDS
                        idx = (idx + 1) if idx < len(active_points) - 1 else 0
                        fsm.handle_event("GPS_FIX", {"point_idx": idx})

            curr_active_pt = active_points[idx] if active_points else None
            _, gpx_io_ms = budget_sim.run_substep(sync_gpx_recorder_with_fsm, curr_active_pt)
            io_ms_accum += gpx_io_ms

            # 5. ציור המסך בהתאם למצב המכונה
            screen.fill((18, 24, 34))

            if fsm.state == SystemState.POWER_ON:
                pygame.draw.rect(screen, (28, 38, 54), (34, 150, 300, 140), border_radius=12)
                screen.blit(title_font.render("AMOLED-1.8 NAV", True, (0, 230, 140)), (102, 175))
                screen.blit(font.render("POWER_ON: Self Check...", True, (220, 230, 240)), (86, 212))
                bar_w = int(240 * min(1.0, fsm.boot_elapsed_sec / fsm.boot_duration_sec))
                pygame.draw.rect(screen, (45, 60, 82), (64, 248, 240, 14), border_radius=6)
                pygame.draw.rect(screen, (0, 210, 130), (64, 248, bar_w, 14), border_radius=6)

            elif fsm.state == SystemState.MAIN_MENU:
                session_num = fsm.session_counter
                src_txt = "LIVE-UDP" if use_live_gps else "GPX"
                udp_txt = f"UDP:{gps_snap['sentences']}msg" if gps_snap["sentences"] > 0 else f"UDP:{UDP_PORT} wait"
                screen.blit(title_font.render("MAIN MENU", True, (240, 245, 250)), (130, 28))
                screen.blit(small_font.render(f"SRC:{src_txt} | {udp_txt} | S#{session_num}", True, (150, 185, 215)), (44, 62))
                nav_lbl = "[1] Resume Navigation" if fsm.recorded_points_count > 0 else "[1] Start Navigation"
                draw_button(screen, btn_menu_nav, nav_lbl, font, (28, 82, 62), (0, 200, 130))
                draw_button(screen, btn_menu_set, "[2] Settings", font, (32, 48, 70))
                draw_button(screen, btn_menu_fw, "[3] Firmware Update", font, (32, 48, 70))
                draw_button(screen, btn_menu_err, "[E] Test Error State", small_font, (75, 34, 40), (190, 80, 90))

            elif fsm.state == SystemState.SETTINGS:
                screen.blit(title_font.render("SETTINGS", True, (240, 245, 250)), (136, 34))
                if fsm.nav_substate == NavSubState.RECORDING:
                    screen.blit(small_font.render(f"Recording active ({gpx_recorder.points_written}pt)", True, (0, 230, 130)), (78, 68))
                mode_txt = "HEAD-UP" if heading_up else "NORTH-UP"
                src_lbl = "LIVE UDP (iPhone)" if use_live_gps else "GPX Simulation"
                draw_button(screen, btn_set_mode, f"Map Mode: {mode_txt} [M]", font, (32, 48, 70))
                draw_button(screen, btn_set_zoom, f"Default Zoom: {ZOOM_NAMES[zoom_idx]}", font, (32, 48, 70))
                draw_button(screen, btn_set_bright, f"Brightness: {fsm.brightness_pct}% [B]", font, (32, 48, 70))
                
                draw_button(
                screen,
                btn_charger,
                f"CHG:{'ON' if charger_connected else 'OFF'}",
                small_font,
                (26, 92, 62) if charger_connected else (58, 42, 46),
                )
                bat_text = (
                    f"{voltage_to_battery_pct(reading.voltage_v):4.0f}% {reading.voltage_v:4.1f}V"
                    f"{' [CHG]' if charger_connected else ''}"
                )
                if fsm.power_level == PowerLevel.SAFE_MODE:
                    bat_color = (255, 110, 110)
                elif fsm.power_level == PowerLevel.LOW_POWER:
                    bat_color = (255, 195, 70)
                else:
                    bat_color = (210, 230, 245)
                
                screen.blit(small_font.render(bat_text, True, bat_color), (SCREEN_W - 106, 35))
                
                draw_button(screen, btn_set_gps_src, f"GPS: {src_lbl} [L]", font, (28, 68, 92))
                back_lbl = "Back to Navigation [ESC]" if fsm.prev_state == SystemState.NAV_RECORDING else "Back to Menu [ESC]"
                draw_button(screen, btn_sub_back, back_lbl, font, (28, 78, 60), (0, 200, 130))

                            
            elif fsm.state == SystemState.FIRMWARE_UPDATE:
                screen.blit(title_font.render("FIRMWARE UPDATE", True, (255, 195, 70)), (96, 56))
                screen.blit(font.render("Nav & Tiles Suspended", True, (210, 220, 230)), (92, 110))
                bar_w = int(260 * (fsm.firmware_progress_pct / 100.0))
                pygame.draw.rect(screen, (40, 52, 70), (54, 170, 260, 22), border_radius=8)
                pygame.draw.rect(screen, (245, 175, 50), (54, 170, bar_w, 22), border_radius=8)
                screen.blit(font.render(f"Progress: {fsm.firmware_progress_pct}%", True, (240, 245, 250)), (126, 206))
                btn_lbl = "Reboot Device" if fsm.firmware_progress_pct >= 100 else "Cancel Update"
                draw_button(screen, btn_sub_back, btn_lbl, font, (42, 58, 82))

            elif fsm.state == SystemState.ERROR:
                screen.fill((36, 16, 20))
                screen.blit(title_font.render("SYSTEM ERROR", True, (255, 100, 110)), (112, 70))
                screen.blit(font.render(fsm.error_message or "Critical Fault", True, (245, 210, 215)), (56, 145))
                draw_button(screen, btn_sub_back, "Acknowledge & Menu", font, (95, 36, 44), (220, 100, 110))

            elif fsm.state == SystemState.NAV_RECORDING:
                if not use_live_gps:
                    accum_sec += dt_frame
                    while accum_sec >= TICK_SECONDS:
                        accum_sec -= TICK_SECONDS
                        idx = (idx + 1) if idx < len(active_points) - 1 else 0
                        fsm.handle_event("GPS_FIX", {"point_idx": idx})
                        _, tick_gpx_ms = budget_sim.run_substep(sync_gpx_recorder_with_fsm, active_points[idx])
                        io_ms_accum += tick_gpx_ms

                curr = active_points[idx]
                
                if fsm.power_level == PowerLevel.SAFE_MODE:
                    screen.fill((0, 0, 0))
                    speed_kmh = curr["speed_mps"] * 3.6
                    pygame.draw.rect(screen, (18, 23, 31), (0, 0, SCREEN_W, 56))
                    draw_button(
                        screen,
                        btn_charger,
                        f"CHG:{'ON' if charger_connected else 'OFF'}",
                        small_font,
                        (45, 165, 105) if charger_connected else (190, 65, 75),
                        border_color=(245, 250, 255),
                    )
                    bat_text = f"{voltage_to_battery_pct(reading.voltage_v):3.0f}% {reading.voltage_v:4.1f}V [SAFE]"
                    screen.blit(small_font.render(bat_text, True, (255, 110, 110)), (SCREEN_W - 135, 35))
                    screen.blit(font.render("SAFE MODE - MIN POWER", True, (255, 110, 110)), (48, 170))
                    if fsm.nav_substate == NavSubState.IDLE_NAV:
                        safe_rec_lbl = "REC [SPC]"
                    elif fsm.nav_substate == NavSubState.RECORDING:
                        safe_rec_lbl = "PAUSE [SPC]"
                    else:
                        safe_rec_lbl = "RESUME [SPC]"

                    #drawing essential buttons in SAFE MODE
                    draw_button(
                        screen,
                        btn_nav_rec,
                        safe_rec_lbl,
                        small_font,
                        (25, 25, 25),
                        border_color=(255, 255, 255),
                        text_color=(255, 255, 255),
                    )
                    draw_button(
                        screen,
                        btn_nav_stop,
                        "STOP [S]",
                        small_font,
                        (25, 25, 25),
                        border_color=(255, 255, 255),
                        text_color=(255, 255, 255),
                    )
                    draw_button(
                        screen,
                        btn_nav_center,
                        "CENTER [C]",
                        small_font,
                        (25, 25, 25),
                        border_color=(255, 255, 255),
                        text_color=(255, 255, 255),
                    )
                    draw_button(
                        screen,
                        btn_nav_menu,
                        "MENU [ESC]",
                        small_font,
                        (25, 25, 25),
                        border_color=(255, 255, 255),
                        text_color=(255, 255, 255),
                    )
                    screen.blit(small_font.render(f"GPS/REC ACTIVE | {speed_kmh:4.1f} km/h | PT:{gpx_recorder.points_written}", True, (200, 210, 220)), (44, 205))
                else:
                
                    pos_key = (round(curr["lat"], 6), round(curr["lon"], 6))
                    if pos_key != last_printed_pos:
                        last_printed_pos = pos_key
                        src_tag = "LIVE" if use_live_gps else f"GPX[{idx}]"
                        print(f"[{src_tag}] Lat: {curr['lat']:.6f}, Lon: {curr['lon']:.6f}")

                    smoothed_heading_deg = nav_core.smooth_angle_deg(
                        smoothed_heading_deg,
                        curr["bearing_deg"],
                        HEADING_SMOOTH_FACTOR,
                    )
                                        
                    active_map_angle = smoothed_heading_deg if heading_up else 0.0

                    view_width_m = ZOOM_LEVELS_M[zoom_idx]
                    tile_size_m = nav_core.TILE_SIZE_M[zoom_idx]
                    px_per_m = SCREEN_W / view_width_m

                    pan_dx_px, pan_dy_px = fsm.pan_offset_px
                    if heading_up:
                        rad_h = math.radians(-active_map_angle)
                        wx_px = pan_dx_px * math.cos(rad_h) - pan_dy_px * math.sin(rad_h)
                        wy_px = pan_dx_px * math.sin(rad_h) + pan_dy_px * math.cos(rad_h)
                    else:
                        wx_px, wy_px = pan_dx_px, pan_dy_px

                    east_m = -wx_px / px_per_m
                    north_m = wy_px / px_per_m
                    look_lat, look_lon = nav_core.meters_to_latlon(curr["lat"], curr["lon"], east_m, north_m)

                    last_curr_pt = curr
                    last_look_lat = look_lat
                    last_look_lon = look_lon
                    last_active_map_angle = active_map_angle

                    (_, _, wanted_keys), nav_calc_ms = budget_sim.run_substep(
                        nav_core.select_top5_tiles,
                        look_lat,
                        look_lon,
                        curr["bearing_deg"],
                        zoom_idx,
                        lat0,
                        lon0,
                        tile_size_m,
                        nav_core.MAX_RAM_TILES,
                    )
                    compute_ms_accum += nav_calc_ms

                    tile_events, cache_ms = budget_sim.run_substep(ram_cache.update_tiles, wanted_keys)
                    compute_ms_accum += cache_ms
                    if tile_events:
                        print(" | ".join(tile_events))

                    screen.fill((0, 0, 0))

                    side_px = max(1, int(round(tile_size_m * px_per_m)))
                    diag_px = int(math.ceil(math.hypot(SCREEN_W, SCREEN_H))) + side_px * 2 + 40
                    if diag_px % 2 == 1:
                        diag_px += 1

                    world_surf = pygame.Surface((diag_px, diag_px))
                    world_surf.fill((0, 0, 0))
                    w_cx = diag_px // 2
                    w_cy = diag_px // 2

                    if tile_store.use_real_map:
                        osm_z = SIM_TO_OSM_ZOOM[min(zoom_idx, len(SIM_TO_OSM_ZOOM) - 1)]
                        center_ox, center_oy, _, _ = nav_core.resolve_center_tile_and_anchor(look_lat, look_lon, osm_z)
                        lat_t0, lon_l0, lat_b0, lon_r0 = nav_core.osm_tile_bounds_latlon(center_ox, center_oy, osm_z)
                        osm_w_m, osm_h_m = nav_core.offset_meters(lat_b0, lon_l0, lat_t0, lon_r0)
                        osm_tile_m = max(10.0, min(abs(osm_w_m), abs(osm_h_m)))
                        radius_tiles = max(2, int(math.ceil((diag_px / px_per_m) / osm_tile_m)) + 1)

                        for ox in range(center_ox - radius_tiles, center_ox + radius_tiles + 1):
                            for oy in range(center_oy - radius_tiles, center_oy + radius_tiles + 1):
                                lat_t, lon_l, lat_b, lon_r = nav_core.osm_tile_bounds_latlon(ox, oy, osm_z)
                                dx_l, dy_t = nav_core.offset_meters(look_lat, look_lon, lat_t, lon_l)
                                dx_r, dy_b = nav_core.offset_meters(look_lat, look_lon, lat_b, lon_r)

                                x1 = int(round(w_cx + dx_l * px_per_m))
                                y1 = int(round(w_cy - dy_t * px_per_m))
                                x2 = int(round(w_cx + dx_r * px_per_m))
                                y2 = int(round(w_cy - dy_b * px_per_m))

                                rect_w = max(1, (x2 - x1) + 1)
                                rect_h = max(1, (y2 - y1) + 1)

                                raw_img = tile_store.load_osm_tile(osm_z, ox, oy)
                                if raw_img is None:
                                    pygame.draw.rect(world_surf, (0, 0, 0), pygame.Rect(x1, y1, rect_w, rect_h))
                                else:
                                    scaled = pygame.transform.smoothscale(raw_img, (rect_w, rect_h))
                                    world_surf.blit(scaled, (x1, y1))
                    else:
                        #start measuring tile shift time
                        t_shift_start = time.perf_counter()
                        #tile_geom_list = []
                        
                        for (_, tx, ty), tile_surf in ram_cache.tiles.items():
                            x_min_m, x_max_m, y_min_m, y_max_m = nav_core.tile_bounds_meters(tx, ty, tile_size_m)
                            lat_top, lon_left = nav_core.meters_to_latlon(lat0, lon0, x_min_m, y_max_m)
                            lat_bot, lon_right = nav_core.meters_to_latlon(lat0, lon0, x_max_m, y_min_m)

                            dx_left, dy_top = nav_core.offset_meters(look_lat, look_lon, lat_top, lon_left)
                            dx_right, dy_bot = nav_core.offset_meters(look_lat, look_lon, lat_bot, lon_right)
                            #tile_geom_list.append((tx, ty, tile_surf, dx_left, dy_top, dx_right, dy_bot))
                            x1 = int(round(w_cx + dx_left * px_per_m))
                            y1 = int(round(w_cy - dy_top * px_per_m))
                            x2 = int(round(w_cx + dx_right * px_per_m))
                            y2 = int(round(w_cy - dy_bot * px_per_m))
                        
                        tile_shift_ms = (time.perf_counter() - t_shift_start) * 1000.0
                        compute_ms_accum += tile_shift_ms
                        # end measuring tile shift time
                                        
                        prep_angle = active_map_angle if heading_up else 0.0
                        _ = math.cos(math.radians(prep_angle))
                        _ = math.sin(math.radians(prep_angle))
                        
                        #start measuring tile rotation calculation time
                        t_rot_prep_start = time.perf_counter()
                        if heading_up:
                            _ = nav_core.rotate_screen_around_point(
                                CENTER_X + (curr["lon"] - look_lon) * 0.0,
                                CENTER_Y,
                                CENTER_X,
                                CENTER_Y,
                                prep_angle,
                            )
                        rot_prep_ms = (time.perf_counter() - t_rot_prep_start) * 1000.0
                        compute_ms_accum += rot_prep_ms
                        #end measuring tile rotation calculation time
                        
                        scaled = pygame.transform.scale(tile_surf, (max(1, (x2 - x1) + 1), max(1, (y2 - y1) + 1)))
                        world_surf.blit(scaled, (x1, y1))
                                                            

                    if heading_up:
                        rotated_world = pygame.transform.rotate(world_surf, active_map_angle)
                        rot_rect = rotated_world.get_rect(center=(CENTER_X, CENTER_Y))
                        screen.blit(rotated_world, rot_rect.topleft)
                    else:
                        screen.blit(world_surf, (CENTER_X - w_cx, CENTER_Y - w_cy))

                    if len(fsm.recorded_points) > 1:
                        rec_screen_pts = []
                        for pt_idx in fsm.recorded_points:
                            if 0 <= pt_idx < len(active_points):
                                p = active_points[pt_idx]
                                dx_m, dy_m = nav_core.offset_meters(look_lat, look_lon, p["lat"], p["lon"])
                                ux = CENTER_X + dx_m * px_per_m
                                uy = CENTER_Y - dy_m * px_per_m
                                if heading_up:
                                    ux, uy = nav_core.rotate_screen_around_point(ux, uy, CENTER_X, CENTER_Y, active_map_angle)
                                rec_screen_pts.append((ux, uy))

                        if len(rec_screen_pts) > 1:
                            trail_color = (235, 55, 65) if fsm.nav_substate == NavSubState.RECORDING else (65, 155, 245)
                            pygame.draw.lines(screen, trail_color, False, rec_screen_pts, 4)

                    rider_dx_m, rider_dy_m = nav_core.offset_meters(look_lat, look_lon, curr["lat"], curr["lon"])
                    rider_sx = CENTER_X + rider_dx_m * px_per_m
                    rider_sy = CENTER_Y - rider_dy_m * px_per_m
                    if heading_up:
                        rider_sx, rider_sy = nav_core.rotate_screen_around_point(rider_sx, rider_sy, CENTER_X, CENTER_Y, active_map_angle)

                    arrow_angle = (curr["bearing_deg"] - active_map_angle) % 360.0 if heading_up else curr["bearing_deg"]
                    draw_heading_arrow(screen, int(round(rider_sx)), int(round(rider_sy)), arrow_angle)

                    speed_kmh = curr["speed_mps"] * 3.6
                    mode_str = "H-UP" if heading_up else "N-UP"
                    sub_colors = {
                        NavSubState.IDLE_NAV: (160, 195, 225),
                        NavSubState.RECORDING: (0, 230, 130),
                        NavSubState.PAUSED: (255, 195, 65),
                    }
                    session_num = fsm.session_counter

                    pygame.draw.rect(screen, (18, 23, 31), (0, 0, SCREEN_W, 56))
                    pygame.draw.rect(screen, (18, 23, 31), (0, SCREEN_H - 48, SCREEN_W, 48))

                    screen.blit(font.render(f"{ZOOM_NAMES[zoom_idx]}|{mode_str}", True, (240, 245, 250)), (8, 8))

                    src_lbl = "LIVE" if use_live_gps else "GPX"
                    src_bg = (
                        (24, 92, 65)
                        if (use_live_gps and gps_snap["age_sec"] < 4.0)
                        else ((120, 75, 24) if use_live_gps else (34, 48, 68))
                    )
                    draw_button(screen, btn_nav_src, f"{src_lbl}[L]", small_font, src_bg)
                    draw_button(screen, btn_nav_set, "SET[G]", small_font, (34, 48, 68))
                    draw_button(screen, btn_nav_bright, f"BRT {fsm.brightness_pct}%", small_font, (34, 48, 68))

                    if use_live_gps:
                        age_s = gps_snap["age_sec"]
                        fix_txt = f"FIX:{age_s:.1f}s" if gps_snap["point"] else f"WAIT UDP:{UDP_PORT}"
                        status_line = f"{fsm.nav_substate.value[:4]} | {fix_txt} | {speed_kmh:4.1f}km/h"
                    else:
                        status_line = f"{fsm.nav_substate.value[:4]} | S#{session_num}:{gpx_recorder.points_written}pt | {speed_kmh:4.1f}km/h"
                    screen.blit(small_font.render(status_line, True, sub_colors[fsm.nav_substate]), (8, 34))
                    
                    #Charger status and battery info
                    draw_button(
                    screen,
                    btn_charger,
                    f"CHG:{'ON' if charger_connected else 'OFF'}",
                    small_font,
                    (26, 92, 62) if charger_connected else (75, 40, 46),
                    )
                    
                    pwr_tag = " [LOW]" if fsm.power_level == PowerLevel.LOW_POWER else (" [SAFE]" if fsm.power_level == PowerLevel.SAFE_MODE else "")
                    bat_text = f"{voltage_to_battery_pct(reading.voltage_v):3.0f}% {reading.voltage_v:4.1f}V{pwr_tag}"
                    if fsm.power_level == PowerLevel.SAFE_MODE:
                        bat_color = (255, 110, 110)
                    elif fsm.power_level == PowerLevel.LOW_POWER:
                        bat_color = (255, 195, 70)
                    else:
                        bat_color = (210, 230, 245)
                        
                    screen.blit(small_font.render(bat_text, True, bat_color), (SCREEN_W - 108, 35))

                    is_panned = math.hypot(pan_dx_px, pan_dy_px) >= 1.0 or fsm.pan_active
                    coord_bg = pygame.Surface((246, 20), pygame.SRCALPHA)
                    coord_bg.fill((14, 19, 26, 190))
                    screen.blit(coord_bg, (6, 60))
                    coord_prefix = "PAN " if is_panned else ""
                    coord_txt = f"{coord_prefix}{look_lat:.6f}, {look_lon:.6f}"
                    screen.blit(small_font.render(coord_txt, True, (255, 210, 110) if is_panned else (185, 225, 245)), (10, 63))

                    if last_budget_report is not None:
                        b_color = (255, 95, 105) if last_budget_report.over_budget else (140, 230, 185)
                        b_txt = f"ESP:{last_budget_report.estimated_esp32_ms:.1f}/{last_budget_report.budget_ms:.0f}ms"
                        b_surf = small_font.render(b_txt, True, b_color)
                        box_w = b_surf.get_width() + 10
                        box_h = 20
                        box_x = SCREEN_W - box_w - 6
                        box_y = 60
                        budget_bg = pygame.Surface((box_w, box_h), pygame.SRCALPHA)
                        budget_bg.fill((14, 19, 26, 200))
                        screen.blit(budget_bg, (box_x, box_y))
                        screen.blit(b_surf, (box_x + 5, box_y + 3))

                    if fsm.nav_substate == NavSubState.IDLE_NAV:
                        rec_lbl, rec_bg = "REC [SPACE]", (26, 95, 65)
                    elif fsm.nav_substate == NavSubState.RECORDING:
                        rec_lbl, rec_bg = "PAUSE [SPC]", (130, 92, 22)
                    else:
                        rec_lbl, rec_bg = "RESUME [SP]", (26, 95, 65)

                    draw_button(screen, btn_nav_rec, rec_lbl, small_font, rec_bg)
                    draw_button(screen, btn_nav_stop, "STOP [S]", small_font, (85, 36, 42))
                    center_bg = (36, 92, 135) if is_panned else (30, 42, 58)
                    draw_button(screen, btn_nav_center, "CENTER [C]", small_font, center_bg)
                    draw_button(screen, btn_nav_menu, "MENU [ESC]", small_font, (38, 50, 68))

            # 6. הערכת תקציב חומרה לכל טיק
            substep_measured_ms = {
                "udp_poll": bridge_io_ms,
                "nav_calc": nav_calc_ms if "nav_calc_ms" in locals() else 0.0,
                "cache_update": (cache_ms if "cache_ms" in locals() else 0.0)
                + (tile_shift_ms if "tile_shift_ms" in locals() else 0.0)
                + (rot_prep_ms if "rot_prep_ms" in locals() else 0.0),
                "gpx_sync": gpx_io_ms + (tick_gpx_ms if "tick_gpx_ms" in locals() else 0.0),
                "render": 0.0,
            }
            last_budget_report = budget_sim.evaluate_tick(
                compute_ms=compute_ms_accum,
                io_ms=io_ms_accum,
                cache_len=len(ram_cache.tiles),
                max_cache_tiles=nav_core.MAX_RAM_TILES,
                recorded_points_len=fsm.recorded_points_count,
                queue_len=len(cmd_queue),
                max_queue_len=cmd_queue.max_queue_len,
                substep_measured_ms=substep_measured_ms,
                elapsed_sim_s=sim_time_sec,
                state=fsm.state.name if hasattr(fsm.state, "name") else str(fsm.state),
                sub_state=fsm.nav_substate.name
                if hasattr(fsm, "nav_substate") and fsm.nav_substate is not None
                else "",
            )
            if last_budget_report.warnings:
                print(f"[ESP32-BUDGET] {', '.join(last_budget_report.warnings)}")

            apply_brightness_overlay(screen, fsm.brightness_pct)
            # draw charger button highlight if in SAFE_MODE
            if fsm.power_level == PowerLevel.SAFE_MODE:
                draw_button(
                    screen,
                    btn_charger,
                    f"CHG:{'ON' if charger_connected else 'OFF'}",
                    small_font,
                    (45, 165, 105) if charger_connected else (190, 65, 75),
                    border_color=(245, 250, 255),
                )
            
            pygame.display.flip()
    finally:
        budget_sim.close(print_summary=True)
        gpx_recorder.close()
        gps_rx.stop()
        pygame.quit()


if __name__ == "__main__":
    main()
