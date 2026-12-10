from pathlib import Path
import sys
import pygame

PROJECT_ROOT = Path(__file__).resolve().parents[1]
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from amoled_Pysim.Render_display import DisplayRenderer
from amoled_Pysim.step_schedular import StepScheduler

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
    pygame.display.set_caption("E2E StepScheduler + Render_display (Manual HU/NU)")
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
                elif event.type == pygame.MOUSEBUTTONDOWN and event.button == 1:
                    renderer.handle_click(event.pos)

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
            pygame.display.set_caption(
                f"Step {step_num}/{TOTAL_STEPS} | idx={result.route_index} | "
                f"{ori} | REC={result.snapshot.rec_state} | M=map R=record cycle"
            )
            pygame.display.flip()
    finally:
        pygame.quit()


if __name__ == "__main__":
    main()