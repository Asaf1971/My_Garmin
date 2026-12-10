from __future__ import annotations

import argparse
import math
import os
from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from PIL import Image, ImageDraw, ImageFont

SCREEN_W = 368
SCREEN_H = 448
TOP_BAR_END_Y = 36
BOTTOM_BAR_START_Y = 408
ORIENTATION_CONTROL_BOUNDS = (196, 4, 234, 32)
REC_STATUS_BOUNDS = (248, 2, 304, 34)
SETTINGS_CONTROL_BOUNDS = (6, 412, 62, 444)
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
ZOOM_SLIDER_BOUNDS = (312, 70, 360, 340)
ZOOM_SLIDER_TRACK_BOUNDS = (326, 106, 326, 314)
MAP_VIEWPORT_BOUNDS = (0, TOP_BAR_END_Y + 1, SCREEN_W, BOTTOM_BAR_START_Y)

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


def draw_zoom_overlay(
    draw: ImageDraw.ImageDraw,
    zoom_level: int,
    slider_y: int,
    min_level: int,
    max_level: int,
    font: ImageFont.ImageFont | ImageFont.FreeTypeFont,
) -> None:
    x0, y0, x1, y1 = ZOOM_SLIDER_BOUNDS
    track_x, track_y0, _, track_y1 = ZOOM_SLIDER_TRACK_BOUNDS
    level = max(min_level, min(max_level, int(zoom_level)))
    knob_y = max(track_y0, min(track_y1, slider_y))

    draw.rounded_rectangle(
        [(x0, y0), (x1, y1)],
        radius=7,
        fill=(7, 15, 27, 245),
        outline=(71, 85, 105, 255),
        width=1,
    )
    draw.text((318, 78), f"Z{level}", fill=(226, 232, 240, 255), font=font)
    draw.line(
        [(track_x, track_y0), (track_x, track_y1)],
        fill=(71, 85, 105, 255),
        width=4,
    )
    draw.line(
        [(track_x, knob_y), (track_x, track_y1)],
        fill=(34, 211, 238, 255),
        width=4,
    )
    draw.ellipse(
        [(track_x - 6, knob_y - 6), (track_x + 6, knob_y + 6)],
        fill=(34, 211, 238, 255),
        outline=(255, 255, 255, 255),
        width=1,
    )
    draw.text(
        (338, track_y0 - 5),
        str(max_level),
        fill=(163, 177, 198, 255),
        font=font,
    )
    draw.text(
        (338, track_y1 - 5),
        str(min_level),
        fill=(163, 177, 198, 255),
        font=font,
    )


def draw_brightness_overlay(
    draw: ImageDraw.ImageDraw,
    brightness_pct: int,
    slider_y: int,
    font: ImageFont.ImageFont | ImageFont.FreeTypeFont,
) -> None:
    x0, y0, x1, y1 = BRIGHTNESS_SLIDER_BOUNDS
    track_x, track_y0, _, track_y1 = BRIGHTNESS_SLIDER_TRACK_BOUNDS
    pct = max(0, min(100, int(brightness_pct)))
    knob_y = max(track_y0, min(track_y1, slider_y))
    accent = (251, 191, 36, 255)

    draw.rounded_rectangle(
        [(x0, y0), (x1, y1)],
        radius=7,
        fill=(7, 15, 27, 245),
        outline=(71, 85, 105, 255),
        width=1,
    )
    draw.text((11, 78), f"{pct}%", fill=(226, 232, 240, 255), font=font)
    draw.line(
        [(track_x, track_y0), (track_x, track_y1)],
        fill=(71, 85, 105, 255),
        width=4,
    )
    draw.line(
        [(track_x, knob_y), (track_x, track_y1)],
        fill=accent,
        width=4,
    )
    draw.ellipse(
        [(track_x - 6, knob_y - 6), (track_x + 6, knob_y + 6)],
        fill=accent,
        outline=(255, 255, 255, 255),
        width=1,
    )
    draw.text((11, track_y0 - 5), "100", fill=(163, 177, 198, 255), font=font)
    draw.text((18, track_y1 - 5), "0", fill=(163, 177, 198, 255), font=font)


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


def render_amoled_hud(
    map_img: Image.Image,
    gps_status: str = "GREEN_FIX",         # "GREEN_FIX" | "YELLOW_IMU" | "RED_NO_FIX"
    batt_pct: int = 84,
    charging: bool = False,
    map_orientation: str = "HEAD_UP",    # "HEAD_UP" (חץ) | "NORTH_UP" (מצפן)
    rec_state: str = "REC",               # "REC" | "PAUSE" | "IDLE" (ב-IDLE לא מוצגת תגית הקלטה)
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
) -> Image.Image:
    from PIL import Image, ImageDraw, ImageOps

    width, height = SCREEN_W, SCREEN_H
    canvas = ImageOps.fit(map_img.convert("RGB"), (width, height), method=Image.Resampling.LANCZOS)
    draw = ImageDraw.Draw(canvas, "RGBA")

    f_top_bold = _load_scaled_font(12, bold=True)
    f_top_sm = _load_scaled_font(11, bold=True)
    f_bot_num = _load_scaled_font(15, bold=True)
    f_bot_unit = _load_scaled_font(12, bold=True)

    # 1. שורה עליונה קבועה (y: 0..36) - שחור מלא (#000000) לחיסכון ב-AMOLED
    top_h = TOP_BAR_END_Y
    draw.rectangle([(0, 0), (width, top_h)], fill=(0, 0, 0, 255))
    draw.line([(0, top_h), (width, top_h)], fill=(51, 65, 85, 255), width=1)

    draw.text((8, 12), "BRT", fill=(203, 213, 225, 255), font=f_top_sm)
    draw.text((340, 12), "ZM", fill=(203, 213, 225, 255), font=f_top_sm)

    # סוללה (x: 52..114)
    batt_clamped = max(0, min(100, batt_pct))
    if batt_clamped > 25:
        batt_col = (34, 197, 94, 255)
    elif batt_clamped > 12:
        batt_col = (234, 179, 8, 255)
    else:
        batt_col = (239, 68, 68, 255)

    draw.rectangle([(52, 11), (72, 25)], outline=(241, 245, 249, 255), width=2)
    draw.rectangle([(72, 15), (75, 21)], fill=(241, 245, 249, 255))
    fill_w = max(2, int(14 * batt_clamped / 100))
    draw.rectangle([(55, 14), (55 + fill_w, 22)], fill=batt_col)
    chg_suffix = "+" if charging else ""
    draw.text((78, 12), f"{batt_clamped}%{chg_suffix}", fill=(255, 255, 255, 255), font=f_top_bold)

    # חיווי GPS תלת-מצבי (x: 118..190)
    gps_lookup = {
        "GREEN_FIX": ((34, 197, 94, 255), "GPS"),
        "YELLOW_IMU": ((234, 179, 8, 255), "IMU"),
        "RED_NO_FIX": ((239, 68, 68, 255), "NO-GPS"),
    }
    gps_col, gps_txt = gps_lookup.get(gps_status, ((239, 68, 68, 255), "NO-GPS"))
    draw.ellipse([(118, 12), (130, 24)], fill=gps_col)
    draw.text((134, 12), gps_txt, fill=gps_col, font=f_top_bold)

    # פקד מגע ותצוגה חדש: כיוון מפה ליד ה-GPS (x: 196..234, y: 4..32) — חץ (HEAD_UP) / מצפן (NORTH_UP)
    control_x0, control_y0, control_x1, control_y1 = ORIENTATION_CONTROL_BOUNDS
    draw_map_orientation_icon(
        draw,
        x0=control_x0,
        y0=control_y0,
        x1=control_x1,
        y1=control_y1,
        map_orientation=map_orientation,
    )

    # Recording substates arrive as RECORDING/PAUSED; legacy snapshots use REC/PAUSE.
    rec_label = {
        "REC": "REC",
        "RECORDING": "REC",
        "PAUSE": "PAUSE",
        "PAUSED": "PAUSE",
    }.get(rec_state)
    if rec_label is not None:
        rec_col = (239, 68, 68, 255) if rec_label == "REC" else (234, 179, 8, 255)
        x0, y0, x1, y1 = REC_STATUS_BOUNDS
        draw.rounded_rectangle(
            [(x0, y0), (x1, y1)],
            radius=5,
            fill=(18, 18, 20, 255),
            outline=rec_col,
            width=2,
        )
        text_bounds = draw.textbbox((0, 0), rec_label, font=f_top_sm)
        text_width = text_bounds[2] - text_bounds[0]
        text_height = text_bounds[3] - text_bounds[1]
        text_x = (x0 + x1 - text_width) // 2 - text_bounds[0]
        text_y = (y0 + y1 - text_height) // 2 - text_bounds[1]
        draw.text((text_x, text_y), rec_label, fill=rec_col, font=f_top_sm)

    if state == "SETTINGS":
        draw_settings_panel(
            draw,
            brightness_pct=brightness_pct,
            zoom_level=zoom_level,
            map_orientation=map_orientation,
            selected_setting=settings_selection,
            font=_load_scaled_font(12, bold=True),
        )

    if active_overlay == "BRIGHTNESS":
        if brightness_slider_y is None:
            raise ValueError("brightness slider position is required when active")
        draw_brightness_overlay(
            draw,
            brightness_pct,
            brightness_slider_y,
            _load_scaled_font(9, bold=True),
        )
    elif active_overlay == "ZOOM":
        if (
            zoom_slider_y is None
            or zoom_min_level is None
            or zoom_max_level is None
        ):
            raise ValueError("zoom slider position and limits are required when active")
        draw_zoom_overlay(
            draw,
            zoom_level,
            zoom_slider_y,
            zoom_min_level,
            zoom_max_level,
            _load_scaled_font(9, bold=True),
        )

    # 2. שורה תחתונה קבועה (y: 408..448) - שחור מלא (#000000) + אייקון גלגל שיניים + 3 צבעים
    bot_y = BOTTOM_BAR_START_Y
    draw.rectangle([(0, bot_y), (width, height)], fill=(0, 0, 0, 255))
    draw.line([(0, bot_y), (width, bot_y)], fill=(51, 65, 85, 255), width=1)

    draw.rectangle([(6, 412), (62, 444)], outline=(100, 116, 139, 255), width=1)
    draw_gear_icon(draw, cx=34, cy=428, outer_r=10, inner_r=6, hole_r=2, teeth=8, color=(255, 255, 255, 255))
    draw.line([(68, 413), (68, 443)], fill=(51, 65, 85, 255), width=1)

    # מרחק -> זהב/ענבר
    draw.text((74, 419), f"{distance_km:.1f}", fill=COL_DIST, font=f_bot_num)
    draw.text((116, 422), "km", fill=COL_UNIT, font=f_bot_unit)
    draw.line([(139, 416), (139, 440)], fill=(51, 65, 85, 255), width=1)

    # מהירות -> טורקיז/ציאן
    draw.text((147, 419), f"{speed_kmh:.1f}", fill=COL_SPD, font=f_bot_num)
    draw.text((189, 422), "km/h", fill=COL_UNIT, font=f_bot_unit)
    draw.line([(224, 416), (224, 440)], fill=(51, 65, 85, 255), width=1)

    # טיפוס מצטבר -> ירוק אמרלד
    draw.text((232, 419), f"+{elev_gain_m}", fill=COL_ELEV, font=f_bot_num)
    draw.text((274, 422), "m", fill=COL_UNIT, font=f_bot_unit)

    if draw_center_box:
        draw.rectangle([(134, 174), (234, 274)], outline=(37, 99, 235, 220), width=1)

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