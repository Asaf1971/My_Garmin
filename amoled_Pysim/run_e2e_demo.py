from pathlib import Path
import sys

PROJECT_ROOT = Path(__file__).resolve().parents[1]
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from amoled_Pysim.Render_display import DisplayRenderer
from amoled_Pysim.comm_and_io import SettingKey, UiEventType
from amoled_Pysim.step_schedular import StepScheduler
from amoled_Pysim.state_machine import SystemState
from amoled_Pysim.ui_controls import UiControlAction

TOTAL_STEPS = 5000
TARGET_FPS = 30
CONTROLLER_WINDOW_SIZE = (320, 160)


def _set_power_window(pygame_module, renderer: DisplayRenderer, powered_off: bool):
    pygame_module.display.quit()
    pygame_module.display.init()
    if powered_off:
        return pygame_module.display.set_mode(CONTROLLER_WINDOW_SIZE)
    return pygame_module.display.set_mode((renderer.width, renderer.height))


def _sync_power_window(
    pygame_module,
    renderer: DisplayRenderer,
    state: SystemState,
    controller_window: bool,
):
    powered_off = state == SystemState.POWER_OFF
    if powered_off == controller_window:
        return None, controller_window
    return _set_power_window(pygame_module, renderer, powered_off), powered_off


def _draw_power_off_controller(pygame_module, screen) -> None:
    screen.fill((10, 14, 22))
    font = pygame_module.font.Font(None, 24)
    small_font = pygame_module.font.Font(None, 19)
    screen.blit(font.render("DEVICE POWERED OFF", True, (230, 238, 250)), (28, 30))
    screen.blit(
        small_font.render("Hold Down for 4000ms to wake", True, (150, 195, 255)),
        (28, 74),
    )
    screen.blit(
        small_font.render("Esc: close demo", True, (175, 185, 200)),
        (28, 108),
    )


def main() -> None:
    import pygame

    base_dir = Path(__file__).resolve().parent.parent
    gpx_path = base_dir / "data" / "Track02.GPX"

    renderer = DisplayRenderer(mode="pygame")
    scheduler = StepScheduler(
        route_path=gpx_path if gpx_path.exists() else None,
        renderer=renderer,
        boot_duration_sec=1.0,
        zoom_level=14,
    )
    pygame.init()
    screen = pygame.display.set_mode((renderer.width, renderer.height))
    pygame.display.set_caption(
        "E2E StepScheduler + Render_display "
        "(M: map, R: record, S/gear: settings, C: recenter, "
        "top-left: brightness, top-right: zoom, "
        "hold Up/Down: top/bottom buttons)"
    )
    clock = pygame.time.Clock()

    step_num = 0
    running = True
    controller_window = False

    try:
        while running and step_num < TOTAL_STEPS:
            dt_sec = clock.tick(TARGET_FPS) / 1000.0
            if dt_sec <= 0.0:
                dt_sec = 1.0 / TARGET_FPS

            manual_toggle = False
            cycle_recording = False
            for event in pygame.event.get():
                if event.type == pygame.QUIT:
                    running = False
                elif event.type == pygame.KEYDOWN:
                    if event.key == pygame.K_ESCAPE:
                        running = False
                    elif event.key == pygame.K_m:
                        manual_toggle = True
                    elif event.key == pygame.K_r:
                        cycle_recording = True
                    elif event.key == pygame.K_s:
                        scheduler.toggle_settings()
                    elif event.key == pygame.K_c:
                        scheduler.handle_ui_event(UiEventType.MAP_RECENTER)
                    elif event.key in (pygame.K_LEFT, pygame.K_RIGHT):
                        if scheduler.state_machine.state == SystemState.SETTINGS:
                            scheduler.handle_ui_event(
                                UiEventType.ADJUST_SETTING,
                                {
                                    "setting": scheduler.ui_controls.settings_selection,
                                    "delta": 1 if event.key == pygame.K_RIGHT else -1,
                                },
                            )
                    elif event.key in (pygame.K_1, pygame.K_2, pygame.K_3):
                        if scheduler.state_machine.state == SystemState.SETTINGS:
                            setting = {
                                pygame.K_1: SettingKey.BRIGHTNESS,
                                pygame.K_2: SettingKey.ZOOM,
                                pygame.K_3: SettingKey.MAP_ORIENTATION,
                            }[event.key]
                            scheduler.handle_ui_event(
                                UiEventType.SELECT_SETTING,
                                {"setting": setting},
                            )
                    elif event.key in (pygame.K_UP, pygame.K_DOWN):
                        button = "TOP" if event.key == pygame.K_UP else "BOTTOM"
                        scheduler.update_button_state(
                            button,
                            True,
                            pygame.time.get_ticks(),
                        )
                elif event.type == pygame.KEYUP:
                    if event.key in (pygame.K_UP, pygame.K_DOWN):
                        button = "TOP" if event.key == pygame.K_UP else "BOTTOM"
                        scheduler.update_button_state(
                            button,
                            False,
                            pygame.time.get_ticks(),
                        )
                elif event.type == pygame.MOUSEBUTTONDOWN and event.button == 1:
                    action = scheduler.handle_ui_pointer_down(
                        event.pos,
                        pygame.time.get_ticks(),
                    )
                    if action == UiControlAction.UNHANDLED:
                        renderer.handle_click(event.pos)
                elif event.type == pygame.MOUSEMOTION:
                    scheduler.handle_ui_pointer_move(event.pos)
                elif event.type == pygame.MOUSEBUTTONUP and event.button == 1:
                    scheduler.handle_ui_pointer_up(pygame.time.get_ticks())

            if not running:
                break

            pressed_keys = pygame.key.get_pressed()
            held_timestamp_ms = pygame.time.get_ticks()
            scheduler.update_button_state(
                "TOP",
                bool(pressed_keys[pygame.K_UP]),
                held_timestamp_ms,
            )
            scheduler.update_button_state(
                "BOTTOM",
                bool(pressed_keys[pygame.K_DOWN]),
                held_timestamp_ms,
            )

            updated_screen, controller_window = _sync_power_window(
                pygame,
                renderer,
                scheduler.state_machine.state,
                controller_window,
            )
            if updated_screen is not None:
                screen = updated_screen

            if controller_window:
                _draw_power_off_controller(pygame, screen)
                pygame.display.set_caption(
                    f"POWER_OFF | Step {step_num}/{TOTAL_STEPS} | "
                    f"idx={scheduler.route_index} | {scheduler.map_orientation.value} | "
                    f"REC={scheduler.state_machine.nav_substate.value} | "
                    "Hold Down >=4000ms to wake | Esc: close demo"
                )
                pygame.display.flip()
                continue

            step_num += 1
            result = scheduler.run_step(
                dt_sec=dt_sec,
                toggle_orientation=manual_toggle,
                cycle_recording=cycle_recording,
            )
            renderer.draw(screen, result.frame)

            ori = getattr(
                result.snapshot.map_orientation,
                "value",
                result.snapshot.map_orientation,
            )
            overlay = getattr(
                result.snapshot.active_overlay,
                "value",
                result.snapshot.active_overlay,
            )
            pygame.display.set_caption(
                f"Step {step_num}/{TOTAL_STEPS} | state={result.system_state.value} | "
                f"idx={result.route_index} | "
                f"{ori} | BRT={result.snapshot.brightness_pct}% | "
                f"Z={result.snapshot.zoom} | UI={overlay} | "
                f"REC={result.snapshot.rec_state} | M=map R=record "
                f"| setting={result.snapshot.settings_selection.value} "
                "| S/gear=settings C=recenter, top-left=brightness, "
                "top-right=zoom, hold UP/DOWN=buttons"
            )
            pygame.display.flip()
    finally:
        pygame.quit()


if __name__ == "__main__":
    main()