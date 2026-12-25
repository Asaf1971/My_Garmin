from __future__ import annotations

import argparse
from functools import lru_cache
import math
import os
from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from PIL import Image, ImageDraw, ImageFont

SCREEN_W = 368
SCREEN_H = 448
TOP_BAR_END_Y = 36
BOTTOM_BAR_START_Y = 408
RECENTER_CONTROL_BOUNDS = (10, 386, 54, 430)
ORIENTATION_CONTROL_BOUNDS = RECENTER_CONTROL_BOUNDS
REC_STATUS_BOUNDS = (310, 387, 352, 429)
ZOOM_IN_CONTROL_BOUNDS = (322, 163, 358, 199)
ZOOM_OUT_CONTROL_BOUNDS = (322, 209, 358, 245)
PAGE_DOT_BOUNDS = ((345, 15, 355, 25), (345, 28, 355, 38))
CLOCK_BOUNDS = (273, 9, 333, 35)
MAIN_MENU_CARD_BOUNDS = {
    "NAVIGATION": (16, 98, 177, 253),
    "BATTERY": (191, 98, 352, 253),
    "BRIGHTNESS": (16, 268, 177, 423),
    "SETTINGS": (191, 268, 352, 423),
}
MAIN_MENU_BRIGHTNESS_BOUNDS = {
    "DECREASE": (28, 381, 75, 414),
    "INCREASE": (118, 381, 165, 414),
}
SETTINGS_CONTROL_BOUNDS = (56, 6, 88, 34)
SETTINGS_PANEL_BOUNDS = (40, 66, 328, 350)
SETTINGS_ROW_BOUNDS = {
    "BRIGHTNESS": (52, 110, 316, 160),
    "ZOOM": (52, 168, 316, 218),
    "MAP_ORIENTATION": (52, 226, 316, 276),
}
SETTINGS_ADJUSTMENT_BOUNDS = {
    "BRIGHTNESS": ((244, 118, 270, 152), (278, 118, 304, 152)),
    "ZOOM": ((244, 176, 270, 210), (278, 176, 304, 210)),
    "MAP_ORIENTATION": ((244, 234, 270, 268), (278, 234, 304, 268)),
}
BRIGHTNESS_OVERLAY_OPEN_BOUNDS = (0, 0, 48, 48)
BRIGHTNESS_SLIDER_BOUNDS = (8, 70, 56, 340)
BRIGHTNESS_SLIDER_TRACK_BOUNDS = (42, 106, 42, 314)
ZOOM_OVERLAY_OPEN_BOUNDS = (320, 0, 368, 48)
ZOOM_SLIDER_BOUNDS = (261, 70, 309, 340)
ZOOM_SLIDER_TRACK_BOUNDS = (275, 106, 275, 314)
MAP_VIEWPORT_BOUNDS = (0, 0, SCREEN_W, SCREEN_H)

# פלטת 3 צבעים עקבית לשורת המידע התחתונה (על רקע שחור מלא #000000)
COL_DIST = (251, 191, 36, 255)        # זהב / ענבר (#FBBF24) - מרחק (km)
COL_SPD  = (34, 211, 238, 255)        # טורקיז / ציאן (#22D3EE) - מהירות (km/h)
COL_ELEV = (52, 211, 153, 255)        # ירוק מנטה / אמרלד (#34D399) - טיפוס מצטבר (+m)
COL_UNIT = (163, 177, 198, 255)       # יחידות מידה
COL_ORI_ACTIVE = (125, 211, 252, 255) # כחול בהיר (#7DD3FC) - בורר כיוון מפה (HU / NU)


def _find_ttf_font(bold: bool = True) -> str | None:
    candidates = [
        "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf" if bold else "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf",
        "/usr/share/fonts/truetype/liberation/LiberationSans-Bold.ttf" if bold else "/usr/share/fonts/truetype/liberation/LiberationSans-Regular.ttf",
        r"C:\Windows\Fonts\arialbd.ttf" if bold else r"C:\Windows\Fonts\arial.ttf",
    ]
    for path in candidates:
        if os.path.exists(path):
            return path
    return None


def _load_scaled_font(size: int, bold: bool = True):
    from PIL import ImageFont

    path = _find_ttf_font(bold=bold)
    if path:
        return ImageFont.truetype(path, size=size)
    return ImageFont.load_default()


def draw_gear_icon(
    draw: ImageDraw.ImageDraw,
    cx: int,
    cy: int,
    outer_r: int = 10,
    inner_r: int = 6,
    hole_r: int = 2,
    teeth: int = 8,
    color=(255, 255, 255, 255),
) -> None:
    for i in range(teeth):
        angle = math.radians(i * (360.0 / teeth))
        tx = cx + int((outer_r + 1) * math.cos(angle))
        ty = cy + int((outer_r + 1) * math.sin(angle))
        draw.rectangle([(tx - 2, ty - 2), (tx + 2, ty + 2)], fill=color)
    draw.ellipse([(cx - outer_r, cy - outer_r), (cx + outer_r, cy + outer_r)], outline=color, width=2)
    draw.ellipse([(cx - inner_r, cy - inner_r), (cx + inner_r, cy + inner_r)], fill=(0, 0, 0, 255), outline=color, width=1)
    draw.ellipse([(cx - hole_r, cy - hole_r), (cx + hole_r, cy + hole_r)], fill=color)


def draw_map_orientation_icon(
    draw: ImageDraw.ImageDraw,
    x0: int,
    y0: int,
    x1: int,
    y1: int,
    map_orientation: str = "HEAD_UP",
    color=COL_ORI_ACTIVE,
) -> None:
    """
    מצייר את בורר כיוון המפה בשורה העליונה (REQ-UI-18):
    - HEAD_UP: אייקון חץ כיוון קדמי למעלה.
    - NORTH_UP: אייקון מצפן עם מחט צפון.
    """
    draw.rounded_rectangle(
        [(x0, y0), (x1, y1)],
        radius=4,
        fill=(15, 23, 42, 255),
        outline=(71, 85, 105, 255),
        width=1,
    )
    cx = (x0 + x1) // 2
    cy = (y0 + y1) // 2

    if map_orientation == "NORTH_UP":
        r = 8
        draw.ellipse([(cx - r, cy - r), (cx + r, cy + r)], outline=color, width=1)
        draw.polygon([(cx, cy - r + 2), (cx - 3, cy), (cx + 3, cy)], fill=(239, 68, 68, 255))
        draw.polygon([(cx, cy + r - 2), (cx - 3, cy), (cx + 3, cy)], fill=(203, 213, 225, 255))
        draw.ellipse([(cx - 1, cy - 1), (cx + 1, cy + 1)], fill=(255, 255, 255, 255))
    else:
        tip_y = y0 + 5
        tail_y = y1 - 5
        head_base_y = y0 + 12
        draw.line([(cx, tip_y), (cx, tail_y)], fill=color, width=2)
        draw.polygon([(cx, tip_y), (cx - 6, head_base_y), (cx + 6, head_base_y)], fill=color)


def draw_settings_panel(
    draw: ImageDraw.ImageDraw,
    *,
    brightness_pct: int,
    zoom_level: int,
    map_orientation: str,
    selected_setting: str,
    font: ImageFont.ImageFont | ImageFont.FreeTypeFont,
) -> None:
    x0, y0, x1, y1 = SETTINGS_PANEL_BOUNDS
    draw.rounded_rectangle(
        [(x0, y0), (x1, y1)],
        radius=9,
        fill=(7, 15, 27, 248),
        outline=(71, 85, 105, 255),
        width=2,
    )
    draw.text((60, 80), "SETTINGS", fill=(226, 232, 240, 255), font=font)
    values = {
        "BRIGHTNESS": ("Brightness", f"{max(0, min(100, int(brightness_pct)))}%"),
        "ZOOM": ("Map zoom", f"Z{int(zoom_level)}"),
        "MAP_ORIENTATION": (
            "Orientation",
            "HEAD UP" if map_orientation == "HEAD_UP" else "NORTH UP",
        ),
    }
    for key, (label, value) in values.items():
        row = SETTINGS_ROW_BOUNDS[key]
        selected = selected_setting == key
        draw.rounded_rectangle(
            [(row[0], row[1]), (row[2], row[3])],
            radius=5,
            fill=(20, 37, 54, 255) if selected else (11, 22, 36, 255),
            outline=(34, 211, 238, 255) if selected else (51, 65, 85, 255),
            width=1,
        )
        draw.text((62, row[1] + 15), label, fill=(226, 232, 240, 255), font=font)
        draw.text((164, row[1] + 15), value, fill=(125, 211, 252, 255), font=font)
        decrement, increment = SETTINGS_ADJUSTMENT_BOUNDS[key]
        for bounds, symbol in ((decrement, "-"), (increment, "+")):
            draw.rounded_rectangle(
                [(bounds[0], bounds[1]), (bounds[2], bounds[3])],
                radius=4,
                fill=(30, 41, 59, 255),
                outline=(100, 116, 139, 255),
                width=1,
            )
            draw.text((bounds[0] + 9, bounds[1] + 8), symbol, fill=(255, 255, 255, 255), font=font)
    draw.text((62, 300), "Tap +/- or use Left/Right", fill=(163, 177, 198, 255), font=font)


def _centered_text(draw, bounds, text, font, fill) -> None:
    x0, y0, x1, y1 = bounds
    box = draw.textbbox((0, 0), text, font=font)
    draw.text(((x0 + x1 - box[2] - box[0]) // 2,
               (y0 + y1 - box[3] - box[1]) // 2), text, font=font, fill=fill)


@lru_cache(maxsize=16)
def _hud_sprite(kind: str, state: str) -> Image.Image:
    from PIL import Image, ImageDraw, ImageFilter

    scale, padding = 4, 6
    bounds = {
        "zoom_in": ZOOM_IN_CONTROL_BOUNDS,
        "zoom_out": ZOOM_OUT_CONTROL_BOUNDS,
        "recenter": RECENTER_CONTROL_BOUNDS,
        "record": REC_STATUS_BOUNDS,
        "page_dot": PAGE_DOT_BOUNDS[0],
    }[kind]
    width, height = bounds[2] - bounds[0] + 1, bounds[3] - bounds[1] + 1
    size = ((width + 2 * padding) * scale, (height + 2 * padding) * scale)
    left = top = padding * scale
    right, bottom = left + width * scale - 1, top + height * scale - 1
    cx, cy = (left + right) // 2, (top + bottom) // 2
    shape = (left, top, right, bottom)
    shadow = Image.new("RGBA", size)
    shadow_draw = ImageDraw.Draw(shadow)
    shadow_shape = (left, top + scale, right, bottom + scale)
    shadow_draw.ellipse(shadow_shape, fill=(0, 0, 0, 90))
    shadow = shadow.filter(ImageFilter.GaussianBlur(1.5 * scale))
    foreground = Image.new("RGBA", size)
    draw = ImageDraw.Draw(foreground)
    if kind == "page_dot":
        active = state == "active"
        draw.ellipse(shape, fill=(255, 112, 62, 255) if active else (7, 15, 27, 255),
                     outline=(255, 230, 215, 255) if active else (156, 163, 175, 255), width=scale)
    elif kind == "record":
        color = {"REC": (239, 68, 68, 255), "PAUSE": (234, 179, 8, 255),
                 "IDLE": (190, 200, 205, 255)}[state]
        draw.ellipse(shape, fill=(13, 22, 36, 195), outline=color, width=scale)
        if state == "REC":
            draw.ellipse((cx - 6 * scale, cy - 6 * scale, cx + 6 * scale, cy + 6 * scale), fill=color)
        elif state == "PAUSE":
            for dx in (-5, 2):
                draw.rounded_rectangle((cx + dx * scale, cy - 7 * scale,
                                        cx + (dx + 3) * scale, cy + 7 * scale),
                                       radius=scale, fill=color)
        else:
            draw.ellipse((cx - 6 * scale, cy - 6 * scale, cx + 6 * scale, cy + 6 * scale),
                         outline=color, width=2 * scale)
    else:
        ring = (125, 211, 252, 220) if kind == "recenter" and state == "panned" else (127, 166, 201, 150)
        draw.ellipse(shape, fill=(13, 22, 36, 195), outline=ring, width=scale)
        if kind == "recenter":
            ink = (225, 238, 247, 235)
            draw.ellipse((cx - 10 * scale, cy - 10 * scale, cx + 10 * scale, cy + 10 * scale),
                         outline=ink, width=2 * scale)
            draw.ellipse((cx - 3 * scale, cy - 3 * scale, cx + 3 * scale, cy + 3 * scale),
                         fill=(125, 211, 252, 255) if state == "panned" else ink)
            for line in ((cx, cy - 15 * scale, cx, cy - 10 * scale),
                         (cx, cy + 10 * scale, cx, cy + 15 * scale),
                         (cx - 15 * scale, cy, cx - 10 * scale, cy),
                         (cx + 10 * scale, cy, cx + 15 * scale, cy)):
                draw.line(line, fill=ink, width=2 * scale)
            if state == "north":
                draw.ellipse((right - 9 * scale, top + 5 * scale, right - 5 * scale, top + 9 * scale),
                             fill=(125, 211, 252, 255))
        else:
            ink = (230, 240, 248, 255)
            draw.line((cx - 8 * scale, cy, cx + 8 * scale, cy), fill=ink, width=2 * scale)
            if kind == "zoom_in":
                draw.line((cx, cy - 8 * scale, cx, cy + 8 * scale), fill=ink, width=2 * scale)
    shadow.alpha_composite(foreground)
    return shadow.resize((width + 2 * padding, height + 2 * padding), Image.Resampling.LANCZOS)


def _paste_hud_sprite(canvas: Image.Image, kind: str, state: str, bounds: tuple[int, int, int, int]) -> None:
    sprite = _hud_sprite(kind, state)
    canvas.paste(sprite, (bounds[0] - 6, bounds[1] - 6), sprite)


def _draw_page_indicator(canvas: Image.Image, page: str) -> None:
    for bounds, active in zip(PAGE_DOT_BOUNDS, (page == "MAP", page == "STATS")):
        _paste_hud_sprite(canvas, "page_dot", "active" if active else "inactive", bounds)


def _clock_label(clock_hhmm: str | None) -> str:
    if (not isinstance(clock_hhmm, str) or len(clock_hhmm) != 5
            or clock_hhmm[2] != ":" or not clock_hhmm.isascii()
            or not (clock_hhmm[:2] + clock_hhmm[3:]).isdigit()):
        return "--:--"
    minutes = (int(clock_hhmm[:2]) * 60 + int(clock_hhmm[3:])) % (24 * 60)
    return f"{minutes // 60:02d}:{minutes % 60:02d}"


@lru_cache(maxsize=1)
def _load_clock_font():
    from PIL import ImageFont

    for path in (r"C:\Windows\Fonts\consolab.ttf",
                 "/usr/share/fonts/truetype/dejavu/DejaVuSansMono-Bold.ttf"):
        if os.path.exists(path):
            return ImageFont.truetype(path, size=48)
    return _load_scaled_font(48)


@lru_cache(maxsize=128)
def _clock_sprite(label: str) -> Image.Image:
    from PIL import Image, ImageDraw

    scale = 4
    width = CLOCK_BOUNDS[2] - CLOCK_BOUNDS[0] + 1
    height = CLOCK_BOUNDS[3] - CLOCK_BOUNDS[1] + 1
    image = Image.new("RGBA", (width * scale, height * scale))
    draw = ImageDraw.Draw(image)
    bounds = (0, 0, width * scale - 1, height * scale - 1)
    draw.rounded_rectangle(bounds, radius=13 * scale, fill=(13, 22, 36, 200),
                           outline=(127, 166, 201, 145), width=scale)
    _centered_text(draw, bounds, label, _load_clock_font(), (230, 240, 248, 255))
    return image.resize((width, height), Image.Resampling.LANCZOS)


def _draw_clock(canvas: Image.Image, clock_hhmm: str | None) -> None:
    sprite = _clock_sprite(_clock_label(clock_hhmm))
    canvas.paste(sprite, CLOCK_BOUNDS[:2], sprite)


def draw_boot_screen(progress: float = 0.0, version: str = "1.8.0",
                     clock_hhmm: str | None = None) -> Image.Image:
    from PIL import Image, ImageDraw

    image = Image.new("RGB", (SCREEN_W, SCREEN_H), (7, 15, 27))
    draw = ImageDraw.Draw(image)
    draw.text((28, 94), "CYCLING COMPUTER", font=_load_scaled_font(21), fill="white")
    draw.text((28, 121), "STARTING UP...", font=_load_scaled_font(21), fill="white")
    draw.rounded_rectangle((24, 178, 344, 350), radius=14,
                           fill=(24, 35, 48), outline=(79, 94, 109), width=2)
    font = _load_scaled_font(16, bold=False)
    for y, label in ((196, "BOOTING SYSTEM"), (226, "LOADING MAP TILES"),
                     (256, "GPS INITIALIZING"), (286, f"VER. {version}")):
        draw.text((42, y), label, font=font, fill=(202, 211, 221))
    draw.rounded_rectangle((42, 324, 326, 333), radius=4, fill=(53, 67, 80))
    end = 42 + round(284 * max(0.0, min(1.0, progress)))
    if end > 42:
        draw.rounded_rectangle((42, 324, end, 333), radius=4, fill=(153, 170, 179))
    _draw_clock(image, clock_hhmm)
    return image


@lru_cache(maxsize=4)
def _menu_icon(kind: str) -> Image.Image:
    from PIL import Image, ImageDraw

    scale = 4
    image = Image.new("RGBA", (36 * scale, 36 * scale))
    draw = ImageDraw.Draw(image)
    color = (255, 112, 62, 255)
    def line(points, width=2):
        draw.line([(x * scale, y * scale) for x, y in points],
                  fill=color, width=width * scale, joint="curve")
    def ellipse(box, **kwargs):
        draw.ellipse(tuple(value * scale for value in box), **kwargs)
    if kind == "NAVIGATION":
        draw.polygon([(18 * scale, 3 * scale), (31 * scale, 31 * scale),
                      (18 * scale, 25 * scale), (5 * scale, 31 * scale)], outline=color, width=2 * scale)
        line(((18, 8), (18, 24)))
    elif kind == "BATTERY":
        draw.rounded_rectangle((4 * scale, 10 * scale, 30 * scale, 27 * scale),
                               radius=3 * scale, outline=color, width=2 * scale)
        draw.rectangle((30 * scale, 15 * scale, 33 * scale, 22 * scale), fill=color)
        draw.rectangle((8 * scale, 14 * scale, 22 * scale, 23 * scale), fill=color)
    elif kind == "BRIGHTNESS":
        ellipse((11, 11, 25, 25), outline=color, width=2 * scale)
        for angle in range(0, 360, 45):
            rad = math.radians(angle)
            line(((18 + 11 * math.cos(rad), 18 + 11 * math.sin(rad)),
                  (18 + 15 * math.cos(rad), 18 + 15 * math.sin(rad))))
    elif kind == "SETTINGS":
        ellipse((8, 8, 28, 28), outline=color, width=3 * scale)
        ellipse((15, 15, 21, 21), fill=color)
        for angle in range(0, 360, 45):
            rad = math.radians(angle)
            line(((18 + 10 * math.cos(rad), 18 + 10 * math.sin(rad)),
                  (18 + 15 * math.cos(rad), 18 + 15 * math.sin(rad))), 3)
    return image.resize((36, 36), Image.Resampling.LANCZOS)


def draw_main_menu_screen(
    batt_pct: int = 100,
    charging: bool = False,
    power_level: str = "NORMAL",
    brightness_pct: int = 80,
    rec_state: str = "IDLE",
    selection: str = "NAVIGATION",
    clock_hhmm: str | None = None,
) -> Image.Image:
    from PIL import Image, ImageDraw

    image = Image.new("RGB", (SCREEN_W, SCREEN_H), (7, 15, 27))
    draw = ImageDraw.Draw(image)
    _draw_cycling_icon(image)
    draw.text((63, 24), "MAIN MENU", font=_load_scaled_font(22), fill="white")
    _draw_clock(image, clock_hhmm)
    draw.line((16, 82, 352, 82), fill=(65, 70, 76), width=2)
    for card, bounds in MAIN_MENU_CARD_BOUNDS.items():
        x0, y0 = bounds[:2]
        selected = card == selection
        draw.rounded_rectangle(bounds, radius=14,
                               fill=(35, 38, 41) if selected else (16, 29, 39),
                               outline=(255, 112, 62) if selected else (70, 78, 81),
                               width=2 if selected else 1)
        icon = _menu_icon(card)
        image.paste(icon, (x0 + 12, y0 + 11), icon)
        draw.text((x0 + 12, y0 + 54), card, font=_load_scaled_font(14), fill=(238, 242, 245))
    small = _load_scaled_font(12, False)
    draw.text((28, 180), "Map & tracking", font=small, fill=(163, 177, 198))
    status = {"RECORDING": "REC", "REC": "REC", "PAUSED": "PAUSE", "PAUSE": "PAUSE"}.get(rec_state, "IDLE")
    status_color = {"REC": (239, 68, 68), "PAUSE": (234, 179, 8), "IDLE": (125, 140, 150)}[status]
    draw.ellipse((29, 216, 37, 224), fill=status_color)
    draw.text((44, 211), status, font=small, fill=status_color)
    draw.text((203, 180), f"{batt_pct}%  {'CHG' if charging else 'BAT'}",
              font=_load_scaled_font(17), fill=(238, 242, 245))
    draw.text((203, 212), power_level.replace("_", " "), font=small, fill=(163, 177, 198))
    _centered_text(draw, (28, 345, 165, 377), f"{brightness_pct}%", _load_scaled_font(20), (238, 242, 245))
    for action, bounds in MAIN_MENU_BRIGHTNESS_BOUNDS.items():
        draw.rounded_rectangle(bounds, radius=7, fill=(29, 44, 58), outline=(91, 111, 126), width=1)
        _centered_text(draw, bounds, "-" if action == "DECREASE" else "+",
                       _load_scaled_font(18), (235, 242, 248))
    draw.text((203, 350), "Device options", font=small, fill=(163, 177, 198))
    return image


def _format_recording_elapsed(elapsed_sec: float) -> str:
    total = int(elapsed_sec)
    hours, remainder = divmod(total, 3600)
    minutes, seconds = divmod(remainder, 60)
    return f"{hours:02d}:{minutes:02d}:{seconds:02d}"


def _draw_cycling_icon(image: Image.Image) -> None:
    from PIL import Image, ImageDraw

    scale = 4
    icon = Image.new("RGBA", (36 * scale, 36 * scale))
    draw = ImageDraw.Draw(icon)
    color = (255, 112, 62, 255)
    for x in (8, 28):
        draw.ellipse(((x - 6) * scale, 22 * scale, (x + 6) * scale, 34 * scale),
                     outline=color, width=2 * scale)
    draw.line([(8 * scale, 28 * scale), (16 * scale, 17 * scale), (22 * scale, 28 * scale),
               (8 * scale, 28 * scale), (18 * scale, 28 * scale), (28 * scale, 28 * scale),
               (24 * scale, 17 * scale), (20 * scale, 17 * scale)], fill=color, width=2 * scale,
              joint="curve")
    draw.ellipse((16 * scale, 2 * scale, 21 * scale, 7 * scale), fill=color)
    draw.line([(18 * scale, 9 * scale), (14 * scale, 15 * scale), (21 * scale, 19 * scale)],
              fill=color, width=2 * scale, joint="curve")
    icon = icon.resize((36, 36), Image.Resampling.LANCZOS)
    image.paste(icon, (19, 20), icon)


def draw_stats_table_screen(
    distance_km: float = 0.0,
    speed_kmh: float = 0.0,
    elev_gain_m: float = 0.0,
    elevation_m: float | None = None,
    rec_state: str = "IDLE",
    recording_elapsed_sec: float = 0.0,
    clock_hhmm: str | None = None,
) -> Image.Image:
    from PIL import Image, ImageDraw

    image = Image.new("RGB", (SCREEN_W, SCREEN_H), (0, 0, 0))
    draw = ImageDraw.Draw(image)
    _draw_cycling_icon(image)
    draw.text((63, 20), "ACTIVITY STATS", font=_load_scaled_font(22), fill="white")
    status = {"RECORDING": "REC", "REC": "REC", "PAUSED": "PAUSE", "PAUSE": "PAUSE"}.get(rec_state, "IDLE")
    status_color = {"REC": (239, 68, 68), "PAUSE": (234, 179, 8), "IDLE": (125, 140, 150)}[status]
    draw.ellipse((64, 57, 70, 63), fill=status_color)
    draw.text((78, 51), _format_recording_elapsed(recording_elapsed_sec),
              font=_load_scaled_font(14, False), fill=(190, 202, 211))
    draw.line((16, 82, 352, 82), fill=(65, 70, 76), width=2)
    _draw_clock(image, clock_hhmm)
    _draw_page_indicator(image, "STATS")
    cards = (
        ((16, 98, 177, 253), "DISTANCE", f"{distance_km:.1f}", "km", (126, 172, 196), (16, 29, 39)),
        ((191, 98, 352, 253), "SPEED", f"{speed_kmh:.1f}", "km/h", (241, 190, 96), (30, 29, 24)),
        ((16, 268, 177, 423), "ELEVATION", "--" if elevation_m is None else f"{elevation_m:.0f}", "m", (111, 201, 160), (13, 36, 34)),
        ((191, 268, 352, 423), "ELEV. GAIN", f"{elev_gain_m:+.0f}", "m", (244, 133, 95), (32, 29, 29)),
    )
    for bounds, label, value, unit, accent, background in cards:
        x0, y0, x1, y1 = bounds
        draw.rounded_rectangle(bounds, radius=14, fill=background, outline=(70, 78, 81), width=2)
        _centered_text(draw, (x0, y0 + 13, x1, y0 + 40), label, _load_scaled_font(14), accent)
        size = 42
        value_font = _load_scaled_font(size)
        while size > 16 and draw.textbbox((0, 0), value, font=value_font)[2] > x1 - x0 - 12:
            size -= 2
            value_font = _load_scaled_font(size)
        _centered_text(draw, (x0, y0 + 42, x1, y0 + 108), value, value_font, (255, 255, 255))
        _centered_text(draw, (x0, y0 + 115, x1, y1 - 5), unit, _load_scaled_font(15, False), (160, 170, 178))
    return image


def render_amoled_hud(
    map_img: Image.Image,
    gps_status: str = "GREEN_FIX",
    batt_pct: int = 84,
    charging: bool = False,
    map_orientation: str = "HEAD_UP",
    rec_state: str = "REC",
    distance_km: float = 18.4,
    speed_kmh: float = 24.6,
    elev_gain_m: int = 340,
    draw_center_box: bool = False,
    brightness_pct: int = 80,
    brightness_slider_y: int | None = None,
    zoom_level: int = 14,
    active_overlay: str = "NONE",
    zoom_slider_y: int | None = None,
    zoom_min_level: int | None = None,
    zoom_max_level: int | None = None,
    state: str = "IDLE_NAV",
    settings_selection: str = "BRIGHTNESS",
    page: str = "MAP",
    elevation_m: float | None = None,
    boot_progress: float = 0.0,
    boot_version: str = "1.8.0",
    pan_active: bool = False,
    recording_elapsed_sec: float = 0.0,
    power_level: str = "NORMAL",
    main_menu_selection: str = "NAVIGATION",
    clock_hhmm: str | None = None,
) -> Image.Image:
    from PIL import Image, ImageDraw, ImageOps

    if state in ("POWER_ON", "BOOT"):
        return draw_boot_screen(boot_progress, boot_version, clock_hhmm)
    if state == "MAIN_MENU":
        return draw_main_menu_screen(batt_pct, charging, power_level, brightness_pct, rec_state,
                                     main_menu_selection, clock_hhmm)
    if state in ("STATS", "DATA_TABLE") or (page == "STATS" and state != "SETTINGS"):
        return draw_stats_table_screen(distance_km, speed_kmh, elev_gain_m, elevation_m, rec_state,
                                       recording_elapsed_sec, clock_hhmm)

    canvas = ImageOps.fit(map_img.convert("RGB"), (SCREEN_W, SCREEN_H), method=Image.Resampling.LANCZOS)
    draw = ImageDraw.Draw(canvas, "RGBA")
    _draw_clock(canvas, clock_hhmm)
    _draw_page_indicator(canvas, "MAP")
    _paste_hud_sprite(canvas, "zoom_in", "", ZOOM_IN_CONTROL_BOUNDS)
    _paste_hud_sprite(canvas, "zoom_out", "", ZOOM_OUT_CONTROL_BOUNDS)
    recenter_state = "panned" if pan_active else "north" if map_orientation == "NORTH_UP" else "centered"
    _paste_hud_sprite(canvas, "recenter", recenter_state, RECENTER_CONTROL_BOUNDS)
    rec_label = {"RECORDING": "REC", "REC": "REC", "PAUSED": "PAUSE", "PAUSE": "PAUSE"}.get(rec_state, "IDLE")
    _paste_hud_sprite(canvas, "record", rec_label, REC_STATUS_BOUNDS)
    if draw_center_box:
        draw.rectangle((134, 174, 234, 274), outline=(37, 99, 235, 220), width=1)
    if state == "SETTINGS":
        draw_settings_panel(draw, brightness_pct=brightness_pct, zoom_level=zoom_level,
                            map_orientation=map_orientation, selected_setting=settings_selection, font=_load_scaled_font(12))
    return canvas


def _build_sample_map(width: int = 368, height: int = 448) -> Image.Image:
    from PIL import Image, ImageDraw

    img = Image.new("RGB", (width, height), (28, 36, 46))
    draw = ImageDraw.Draw(img)
    for x in range(0, width, 32):
        draw.line([(x, 0), (x, height)], fill=(40, 52, 66), width=1)
    for y in range(0, height, 32):
        draw.line([(0, y), (width, y)], fill=(40, 52, 66), width=1)
    draw.line([(40, 380), (140, 260), (250, 210), (330, 90)], fill=(96, 165, 250), width=4)
    return img


if __name__ == "__main__":
    from PIL import Image

    parser = argparse.ArgumentParser(description="Preview AMOLED 1.8 HUD with Head-Up / North-Up toggle")
    parser.add_argument("--map", type=str, default="", help="Optional path to a map image file")
    parser.add_argument("--out", type=str, default="hud_preview_hu_nu.png", help="Output preview PNG path")
    parser.add_argument("--no-show", action="store_true", help="Save image without calling Image.show()")
    args = parser.parse_args()

    if args.map and os.path.exists(args.map):
        base_map = Image.open(args.map)
    else:
        base_map = _build_sample_map()

    left_hu = render_amoled_hud(
        base_map,
        gps_status="GREEN_FIX",
        batt_pct=84,
        map_orientation="HEAD_UP",
        rec_state="REC",
        draw_center_box=True,
    )
    right_nu = render_amoled_hud(
        base_map,
        gps_status="YELLOW_IMU",
        batt_pct=19,
        map_orientation="NORTH_UP",
        rec_state="PAUSE",
        draw_center_box=False,
    )

    gap = 16
    combined = Image.new("RGB", (368 * 2 + gap, 448), (15, 23, 42))
    combined.paste(left_hu, (0, 0))
    combined.paste(right_nu, (368 + gap, 0))
    combined.save(args.out)
    print(f"Saved preview to: {os.path.abspath(args.out)}")

    if not args.no_show:
        combined.show()