from pathlib import Path
import sys
import pygame

PROJECT_ROOT = Path(__file__).resolve().parents[1]
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from amoled_Pysim.Render_display import DisplayRenderer
from amoled_Pysim.step_schedular import StepScheduler
from amoled_Pysim.ui_controls import UiControlAction

TOTAL_STEPS = 5000
TARGET_FPS = 30


def main() -> None:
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
        "(M: map, R: record, top-left: brightness, top-right: zoom, Up/Down: active slider)"
    )
    clock = pygame.time.Clock()

    step_num = 0
    running = True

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
                    elif event.key == pygame.K_UP:
                        scheduler.step_active_overlay(1)
                    elif event.key == pygame.K_DOWN:
                        scheduler.step_active_overlay(-1)
                elif event.type == pygame.MOUSEBUTTONDOWN and event.button == 1:
                    action = scheduler.handle_ui_pointer_down(event.pos)
                    if action == UiControlAction.UNHANDLED:
                        renderer.handle_click(event.pos)
                elif event.type == pygame.MOUSEMOTION:
                    scheduler.handle_ui_pointer_move(event.pos)
                elif event.type == pygame.MOUSEBUTTONUP and event.button == 1:
                    scheduler.ui_controls.handle_pointer_up()

            if not running:
                break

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
                f"Step {step_num}/{TOTAL_STEPS} | idx={result.route_index} | "
                f"{ori} | BRT={result.snapshot.brightness_pct}% | "
                f"Z={result.snapshot.zoom} | UI={overlay} | "
                f"REC={result.snapshot.rec_state} | M=map R=record "
                "| top-left=brightness, top-right=zoom, UP/DOWN=active"
            )
            pygame.display.flip()
    finally:
        pygame.quit()


if __name__ == "__main__":
    main()