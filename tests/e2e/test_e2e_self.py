"""Isolated offline self-test suite for KEPLER-E84 E2E verification (Tiers 1-4).

All temporary files and synthetic PNG/C/Makefile/serial fixtures live strictly inside
tests/e2e/.selftest_work/ and are cleaned up in try/finally / tearDown.
"""

from __future__ import annotations

import json
import math
import shutil
import struct
import sys
import unittest
import zlib
from pathlib import Path

import numpy as np

E2E_DIR = Path(__file__).resolve().parent
if str(E2E_DIR) not in sys.path:
    sys.path.insert(0, str(E2E_DIR))

from e2e_common import (  # noqa: E402
    HUD_H,
    HUD_W,
    PNG_SIG,
    _png_chunk,
    capture_swd_framebuffers,
    detect_rgb565_endian,
    draw_stroke_text,
    make_contact_sheet,
    read_png,
    read_serial_lines,
    rgb565_bytes_to_rgb888,
    rgb888_to_rgb565_bytes,
    run_mtb_make,
    strip_c_comments,
    write_png,
    zoom_crops,
)
from tier1_integrity import (  # noqa: E402
    check_t1_1_pure_hal,
    check_t1_2_no_fake_data,
    check_t1_3_no_verbatim_dumps,
    check_t1_4_build_and_isolation,
)
from tier2_layout_bounds import (  # noqa: E402
    MAIN_WAVE_CARD,
    check_t2_1_frame_sanity,
    check_t2_2_panel_occupancy,
    check_t2_3_border_and_gutters,
    check_t2_4_header_non_collision,
    check_t2_5_graph_headroom,
    check_t2_6_offline_badges,
    check_t2_7_corner_cases,
)
from tier3_cross_feature import (  # noqa: E402
    check_t3_1_themes,
    check_t3_2_screens_and_widgets,
    check_t3_3_touch_hitboxes,
)
from tier4_hardware_rubric import (  # noqa: E402
    evaluate_telemetry_gate,
    package_rubric_artifacts,
)

SELFTEST_WORK = E2E_DIR / ".selftest_work"


# ---------------------------------------------------------------------------
# Synthetic HUD Frame Generators (for Tier 2-4 Offline Positive/Negative Tests)
# ---------------------------------------------------------------------------

THEMES_RGB = {
    0: {
        "bg": (8, 12, 8),
        "panel": (16, 26, 18),
        "primary": (60, 235, 90),
        "accent": (140, 255, 190),
        "dim": (24, 65, 32),
        "warn": (255, 190, 40),
        "danger": (255, 65, 50),
    },
    1: {
        "bg": (8, 8, 22),
        "panel": (18, 16, 40),
        "primary": (0, 235, 255),
        "accent": (255, 60, 235),
        "dim": (30, 40, 88),
        "warn": (245, 240, 60),
        "danger": (255, 55, 70),
    },
    2: {
        "bg": (14, 12, 8),
        "panel": (26, 24, 18),
        "primary": (255, 175, 35),
        "accent": (110, 230, 255),
        "dim": (70, 52, 20),
        "warn": (255, 210, 40),
        "danger": (255, 60, 40),
    },
}


def _fill_box(img: np.ndarray, x: int, y: int, w: int, h: int, fill, border=None) -> None:
    img[y : y + h, x : x + w] = fill
    if border is not None:
        img[y, x : x + w] = border
        img[y + h - 1, x : x + w] = border
        img[y : y + h, x] = border
        img[y : y + h, x + w - 1] = border


def _draw_line(img: np.ndarray, x0: int, y0: int, x1: int, y1: int, col) -> None:
    dx = abs(x1 - x0)
    dy = -abs(y1 - y0)
    sx = 1 if x0 < x1 else -1
    sy = 1 if y0 < y1 else -1
    err = dx + dy
    x, y = x0, y0
    while True:
        if 0 <= y < img.shape[0] and 0 <= x < img.shape[1]:
            img[y, x] = col
        if x == x1 and y == y1:
            break
        e2 = 2 * err
        if e2 >= dy:
            err += dy
            x += sx
        if e2 <= dx:
            err += dx
            y += sy


def _draw_orb(img: np.ndarray, x: int, y: int, w: int, h: int, pal: dict[str, tuple[int, int, int]]) -> None:
    _fill_box(img, x, y, w, h, pal["bg"], pal["dim"])
    cx, cy = x + w // 2, y + h // 2
    yy, xx = np.ogrid[:h, :w]
    dist = np.sqrt((xx - w / 2.0) ** 2 + (yy - h / 2.0) ** 2)
    core = dist < 11.0
    ring = (dist >= 16.0) & (dist < 22.0)
    reticle = (dist >= 34.0) & (dist < 36.0)
    sub = img[y : y + h, x : x + w]
    sub[ring] = pal["primary"]
    sub[core] = pal["accent"]
    sub[reticle] = pal["dim"]
    # Diagonal plasma filaments
    for ang in range(0, 360, 45):
        rad = math.radians(ang)
        _draw_line(img, cx, cy, int(cx + 25 * math.cos(rad)), int(cy + 25 * math.sin(rad)), pal["primary"])


def make_synthetic_main(
    theme_id: int = 0,
    wave_src: int = 0,
    headroom_frac: float = 0.25,
    collide_header: bool = False,
    offline: bool = False,
    pct: int = 50,
    flat_mid: bool = False,
) -> np.ndarray:
    pal = THEMES_RGB[theme_id]
    img = np.zeros((HUD_H, HUD_W, 3), dtype=np.uint8)
    img[:, :] = pal["bg"]

    # Top bar (y=2..21) + Theme pill (x>=244)
    _fill_box(img, 2, 2, 316, 20, pal["panel"], pal["dim"])
    draw_stroke_text(img, 8, 9, "KEPLER E84", pal["accent"])
    _fill_box(img, 246, 4, 70, 16, pal["dim"], pal["primary"])
    draw_stroke_text(img, 254, 9, f"THM{theme_id}", pal["accent"])

    # Wave card (4, 24, 108, 96)
    wx, wy, ww, wh = MAIN_WAVE_CARD
    _fill_box(img, wx, wy, ww, wh, pal["panel"], pal["primary"])
    if collide_header:
        draw_stroke_text(img, wx + 4, wy + 4, "WAVE:60G RDR", pal["accent"])
        draw_stroke_text(img, wx + 54, wy + 4, "0.0..5.0", pal["warn"])
    else:
        draw_stroke_text(img, wx + 4, wy + 4, f"W{wave_src}", pal["accent"])
        draw_stroke_text(img, wx + 76, wy + 4, "5.0", pal["primary"])

    # Plot well inside wave card: gx0=7, gy0=38, gw=102, gh=79
    gx0, gy0, gw, gh = wx + 3, wy + 14, ww - 6, wh - 17
    img[gy0 + gh // 2, gx0 : gx0 + gw] = pal["dim"]
    if offline:
        _fill_box(img, gx0 + 18, gy0 + 28, 66, 18, pal["danger"], pal["warn"])
        draw_stroke_text(img, gx0 + 24, gy0 + 34, "NO CONN", (255, 255, 255))
    else:
        y_top = gy0 + max(2, int(round(headroom_frac * gh)))
        y_bot = gy0 + gh - 6
        if flat_mid:
            ym = gy0 + gh // 2
            _draw_line(img, gx0 + 2, ym, gx0 + gw - 3, ym, pal["accent"])
        else:
            pts = []
            for i in range(24):
                px = gx0 + 2 + (i * (gw - 5)) // 23
                phase = (i * 0.45) + wave_src * 1.4
                norm = 0.5 + 0.5 * math.sin(phase)
                py = int(y_top + norm * (y_bot - y_top))
                pts.append((px, py))
            for k in range(len(pts) - 1):
                _draw_line(img, pts[k][0], pts[k][1], pts[k + 1][0], pts[k + 1][1], pal["accent"])

    # Left buttons (sensor menu, scan, mute)
    _fill_box(img, 4, 122, 108, 40, pal["panel"], pal["primary"])
    draw_stroke_text(img, 24, 139, "SENSORS", pal["accent"])
    _fill_box(img, 4, 166, 52, 48, pal["panel"], pal["primary"])
    draw_stroke_text(img, 14, 187, "SCAN", pal["accent"])
    _fill_box(img, 60, 166, 52, 48, pal["panel"], pal["primary"])
    draw_stroke_text(img, 70, 187, "MUTE", pal["accent"])

    # Orb well (120, 36, 88, 84)
    _draw_orb(img, 120, 36, 88, 84, pal)

    # IMU & ENV gauges (116, 132, 46, 84) & (166, 132, 46, 84)
    _fill_box(img, 116, 132, 46, 82, pal["panel"], pal["primary"])
    draw_stroke_text(img, 124, 140, "IMU", pal["accent"])
    _fill_box(img, 124, 160, 30, 30, pal["dim"], pal["primary"])
    _fill_box(img, 166, 132, 46, 82, pal["panel"], pal["primary"])
    draw_stroke_text(img, 174, 140, "ENV", pal["accent"])
    _fill_box(img, 174, 160, 30, 30, pal["dim"], pal["accent"])

    # Wave 2x2 quadrants (216, 24, 100, 72)
    q_coords = [(216, 24), (266, 24), (216, 60), (266, 60)]
    for qi, (qx, qy) in enumerate(q_coords):
        bdr = pal["accent"] if qi == wave_src else pal["dim"]
        fill = pal["dim"] if qi == wave_src else pal["panel"]
        _fill_box(img, qx + 1, qy + 1, 48, 34, fill, bdr)
        draw_stroke_text(img, qx + 14, qy + 15, f"Q{qi}", pal["primary"])

    # Atmos/RF (216, 98, 100, 48)
    _fill_box(img, 216, 98, 100, 48, pal["panel"], pal["dim"])
    draw_stroke_text(img, 224, 110, "RF OK", pal["primary"])

    # Sys load bars (216, 150, 100, 64)
    _fill_box(img, 216, 150, 100, 64, pal["panel"], pal["dim"])
    draw_stroke_text(img, 222, 168, "M33", pal["primary"])
    draw_stroke_text(img, 222, 190, "M55", pal["primary"])
    lit_segs = max(0, min(10, round(pct / 10)))
    for seg in range(10):
        sx = 250 + seg * 6
        col = pal["accent"] if seg < lit_segs else pal["dim"]
        _fill_box(img, sx, 168, 4, 10, col)
        _fill_box(img, sx, 190, 4, 10, col)

    # Footer (4, 219, 312, 19)
    _fill_box(img, 4, 219, 312, 18, pal["panel"], pal["dim"])
    draw_stroke_text(img, 12, 225, "UP 00:12 OK", pal["primary"])
    return img


def make_synthetic_sensors(theme_id: int = 0) -> np.ndarray:
    pal = THEMES_RGB[theme_id]
    img = np.zeros((HUD_H, HUD_W, 3), dtype=np.uint8)
    img[:, :] = pal["bg"]
    _fill_box(img, 2, 2, 316, 22, pal["panel"], pal["dim"])
    _fill_box(img, 4, 4, 68, 18, pal["dim"], pal["primary"])
    draw_stroke_text(img, 10, 10, "< HOME", pal["accent"])

    names = ("RADAR", "IMU", "ENV", "MAG", "MIC", "WIFI", "BLE")
    for idx, nm in enumerate(names):
        col = idx // 4
        row = idx % 4
        x = 6 + col * 156
        y = 30 + row * 48
        _fill_box(img, x, y, 148, 44, pal["panel"], pal["primary"])
        draw_stroke_text(img, x + 10, y + 18, nm, pal["accent"])

    # Vol - and Vol + matching main.c hitboxes (164..206, 174..216) & (270..312, 174..216)
    _fill_box(img, 164, 174, 42, 42, pal["dim"], pal["primary"])
    draw_stroke_text(img, 178, 192, "-", pal["accent"])
    _fill_box(img, 270, 174, 42, 42, pal["dim"], pal["primary"])
    draw_stroke_text(img, 284, 192, "+", pal["accent"])
    return img


def make_synthetic_detail(kind: str, theme_id: int = 0) -> np.ndarray:
    pal = THEMES_RGB[theme_id]
    img = np.zeros((HUD_H, HUD_W, 3), dtype=np.uint8)
    img[:, :] = pal["bg"]

    # Header with < LIST (<=75), < PREV (244..278), NEXT > (280..316)
    _fill_box(img, 2, 2, 316, 22, pal["panel"], pal["dim"])
    _fill_box(img, 4, 4, 68, 18, pal["dim"], pal["primary"])
    draw_stroke_text(img, 10, 10, "< LIST", pal["accent"])
    draw_stroke_text(img, 110, 10, kind.upper(), pal["primary"])
    _fill_box(img, 244, 4, 34, 18, pal["dim"], pal["primary"])
    draw_stroke_text(img, 250, 10, "<", pal["accent"])
    _fill_box(img, 280, 4, 36, 18, pal["dim"], pal["primary"])
    draw_stroke_text(img, 294, 10, ">", pal["accent"])

    if kind == "radar":
        # Dark polar scope well on left + 3 stacked KPI cards on right
        _fill_box(img, 8, 30, 140, 184, pal["bg"], pal["primary"])
        cx, cy = 78, 122
        yy, xx = np.ogrid[:HUD_H, :HUD_W]
        dist = np.sqrt((xx - cx) ** 2 + (yy - cy) ** 2)
        img[(dist >= 50) & (dist < 52)] = pal["primary"]
        img[(dist >= 28) & (dist < 30)] = pal["dim"]
        img[dist < 10] = pal["accent"]
        for ang in range(0, 360, 45):
            r = math.radians(ang)
            _draw_line(img, cx, cy, int(cx + 52 * math.cos(r)), int(cy + 52 * math.sin(r)), pal["primary"])
        for row in range(3):
            _fill_box(img, 156, 30 + row * 62, 156, 56, pal["panel"], pal["dim"])
            draw_stroke_text(img, 166, 48 + row * 62, f"RDR K{row}", pal["accent"])
    elif kind == "mic":
        _fill_box(img, 6, 28, 308, 110, pal["panel"], pal["dim"])
        for b in range(11):
            bx = 16 + b * 26
            bh = 20 + ((b * 17) % 60)
            _fill_box(img, bx, 128 - bh, 16, bh, pal["accent"], pal["primary"])
        _fill_box(img, 6, 144, 308, 70, pal["bg"], pal["primary"])
        draw_stroke_text(img, 18, 170, "AUDIO EQ", pal["primary"])
    elif kind == "mag":
        _fill_box(img, 8, 30, 126, 184, pal["panel"], pal["dim"])
        cx, cy = 71, 122
        yy, xx = np.ogrid[:HUD_H, :HUD_W]
        dist = np.sqrt((xx - cx) ** 2 + (yy - cy) ** 2)
        img[(dist >= 44) & (dist < 47)] = pal["accent"]
        for ang in range(0, 360, 45):
            r = math.radians(ang)
            _draw_line(img, cx, cy, int(cx + 46 * math.cos(r)), int(cy + 46 * math.sin(r)), pal["accent"])
        _fill_box(img, 142, 30, 170, 88, pal["bg"], pal["primary"])
        draw_stroke_text(img, 156, 60, "HDG 214", pal["accent"])
        _fill_box(img, 142, 124, 170, 90, pal["dim"], pal["primary"])
        draw_stroke_text(img, 156, 160, "XYZ UT", pal["primary"])
    elif kind == "env":
        for idx, lbl in enumerate(("24.5C", "52%", "1013")):
            cx = 6 + idx * 104
            _fill_box(img, cx, 30, 98, 40, pal["dim"], pal["accent"])
            draw_stroke_text(img, cx + 14, 46, lbl, pal["accent"])
        _fill_box(img, 6, 78, 150, 136, pal["panel"], pal["primary"])
        _fill_box(img, 164, 78, 150, 136, pal["bg"], pal["primary"])
        draw_stroke_text(img, 20, 130, "TEMP", pal["primary"])
        draw_stroke_text(img, 180, 130, "PRES", pal["accent"])
    elif kind == "imu":
        # Dual stacked 3-axis graphs (top ACC + bottom GYRO)
        _fill_box(img, 4, 28, 224, 92, pal["panel"], pal["primary"])
        draw_stroke_text(img, 10, 32, "ACC", pal["accent"])
        draw_stroke_text(img, 180, 32, "1.0G", pal["primary"])
        _fill_box(img, 4, 124, 224, 90, pal["panel"], pal["dim"])
        _fill_box(img, 234, 28, 82, 186, pal["dim"], pal["primary"])
        draw_stroke_text(img, 244, 60, "IMU", pal["accent"])
        gy0, gh = 42, 75
        y_top = gy0 + int(0.25 * gh)
        y_bot = gy0 + gh - 6
        for i in range(30):
            x0 = 10 + (i * 210) // 30
            x1 = 10 + ((i + 1) * 210) // 30
            y0 = int(y_top + (0.5 + 0.5 * math.sin(i * 0.4)) * (y_bot - y_top))
            y1 = int(y_top + (0.5 + 0.5 * math.sin((i + 1) * 0.4)) * (y_bot - y_top))
            _draw_line(img, x0, y0, x1, y1, pal["accent"])
    elif kind == "wifi":
        # Top graph + bottom AP RSSI horizontal bars
        _fill_box(img, 4, 28, 312, 100, pal["panel"], pal["primary"])
        draw_stroke_text(img, 10, 32, "WIFI", pal["accent"])
        draw_stroke_text(img, 240, 32, "-54DBM", pal["primary"])
        gy0, gh = 42, 83
        y_top = gy0 + int(0.25 * gh)
        y_bot = gy0 + gh - 6
        for i in range(40):
            x0 = 10 + (i * 290) // 40
            x1 = 10 + ((i + 1) * 290) // 40
            y0 = int(y_top + (0.5 + 0.5 * math.cos(i * 0.35)) * (y_bot - y_top))
            y1 = int(y_top + (0.5 + 0.5 * math.cos((i + 1) * 0.35)) * (y_bot - y_top))
            _draw_line(img, x0, y0, x1, y1, pal["accent"])
        for row in range(3):
            _fill_box(img, 8, 136 + row * 26, 180 + row * 40, 20, pal["dim"], pal["accent"])
    else:  # ble
        # Left proximity arc card + right top graph + bottom device table
        _fill_box(img, 4, 28, 110, 186, pal["dim"], pal["accent"])
        draw_stroke_text(img, 18, 110, "1.5M", pal["accent"])
        _fill_box(img, 120, 28, 196, 100, pal["panel"], pal["primary"])
        draw_stroke_text(img, 126, 32, "BLE", pal["accent"])
        draw_stroke_text(img, 250, 32, "-62", pal["primary"])
        gy0, gh = 42, 83
        y_top = gy0 + int(0.25 * gh)
        y_bot = gy0 + gh - 6
        for i in range(30):
            x0 = 126 + (i * 180) // 30
            x1 = 126 + ((i + 1) * 180) // 30
            y0 = int(y_top + (0.5 + 0.5 * math.sin(i * 0.6 + 1.0)) * (y_bot - y_top))
            y1 = int(y_top + (0.5 + 0.5 * math.sin((i + 1) * 0.6 + 1.0)) * (y_bot - y_top))
            _draw_line(img, x0, y0, x1, y1, pal["accent"])
        _fill_box(img, 120, 134, 196, 80, pal["bg"], pal["primary"])
        draw_stroke_text(img, 132, 166, "ADV 2", pal["primary"])

    _fill_box(img, 4, 219, 312, 18, pal["panel"], pal["dim"])
    draw_stroke_text(img, 12, 225, "DETAIL FOOTER", pal["primary"])
    return img


def _encode_png_with_filter(rgba: np.ndarray, filter_type: int) -> bytes:
    """Encode RGBA8888 PNG using an explicit PNG scanline filter (0..4) for decoder testing."""
    h, w, bpp = rgba.shape
    assert bpp == 4
    stride = w * bpp
    raw = bytearray()
    prev = bytearray(stride)

    for y in range(h):
        row = rgba[y].tobytes()
        raw.append(filter_type)
        for i in range(stride):
            x = row[i]
            a = row[i - bpp] if i >= bpp else 0
            b = prev[i]
            c = prev[i - bpp] if i >= bpp else 0
            if filter_type == 0:
                filt = x
            elif filter_type == 1:
                filt = (x - a) & 0xFF
            elif filter_type == 2:
                filt = (x - b) & 0xFF
            elif filter_type == 3:
                filt = (x - ((a + b) >> 1)) & 0xFF
            elif filter_type == 4:
                p = a + b - c
                pa, pb, pc = abs(p - a), abs(p - b), abs(p - c)
                pr = a if (pa <= pb and pa <= pc) else (b if pb <= pc else c)
                filt = (x - pr) & 0xFF
            else:
                raise ValueError(filter_type)
            raw.append(filt)
        prev = bytearray(row)

    ihdr = struct.pack(">IIBBBBB", w, h, 8, 6, 0, 0, 0)
    return PNG_SIG + _png_chunk(b"IHDR", ihdr) + _png_chunk(b"IDAT", zlib.compress(bytes(raw))) + _png_chunk(b"IEND", b"")


# ---------------------------------------------------------------------------
# Self-Test Cases
# ---------------------------------------------------------------------------

class E2ESelfTest(unittest.TestCase):
    def setUp(self) -> None:
        if SELFTEST_WORK.exists():
            shutil.rmtree(SELFTEST_WORK, ignore_errors=True)
        SELFTEST_WORK.mkdir(parents=True, exist_ok=True)

    def tearDown(self) -> None:
        shutil.rmtree(SELFTEST_WORK, ignore_errors=True)

    # --- e2e_common ---
    def test_png_all_5_filters_and_rgba(self) -> None:
        rng = np.random.default_rng(42)
        rgba = rng.integers(0, 256, size=(24, 32, 4), dtype=np.uint8)
        for ftype in range(5):
            raw_png = _encode_png_with_filter(rgba, ftype)
            decoded = read_png(raw_png)
            self.assertEqual(decoded.shape, (24, 32, 3))
            np.testing.assert_array_equal(decoded, rgba[:, :, :3])

        p = SELFTEST_WORK / "roundtrip.png"
        write_png(p, rgba[:, :, :3])
        np.testing.assert_array_equal(read_png(p), rgba[:, :, :3])

    def test_rgb565_le_be_and_auto_endian(self) -> None:
        frame = make_synthetic_main(theme_id=0)
        for end in ("big", "little"):
            raw565 = rgb888_to_rgb565_bytes(frame, endian=end)
            self.assertEqual(detect_rgb565_endian(raw565, HUD_W, HUD_H), end)
            dec = rgb565_bytes_to_rgb888(raw565, HUD_W, HUD_H, endian="auto")
            self.assertEqual(dec.shape, (HUD_H, HUD_W, 3))
            # Quantization error <= 7 per channel
            self.assertLessEqual(int(np.max(np.abs(dec.astype(np.int16) - frame.astype(np.int16)))), 7)

    def test_contact_sheet_zoom_and_comment_stripper(self) -> None:
        tiles = [(f"T{i}", make_synthetic_main(theme_id=i % 3)) for i in range(12)]
        sheet = make_contact_sheet(tiles, cols=4, pad=8, label_h=18)
        self.assertEqual(sheet.shape, (806, 1320, 3))
        crops = zoom_crops(tiles[0][1], {"orb": (120, 36, 88, 84)}, scale=2)
        self.assertEqual(crops["orb"].shape, (168, 176, 3))

        src = '/* line1\n   cy_pdl.h */\nconst char *s = "/* keep */"; // Cy_GPIO_\nint x = 1;'
        stripped = strip_c_comments(src)
        self.assertEqual(stripped.count("\n"), src.count("\n"))
        self.assertIn('"/* keep */"', stripped)
        self.assertNotIn("cy_pdl.h", stripped)
        self.assertNotIn("Cy_GPIO_", stripped)

    def test_hardware_safety_guards(self) -> None:
        with self.assertRaises(RuntimeError):
            capture_swd_framebuffers(SELFTEST_WORK, hardware_enabled=False)
        with self.assertRaises(RuntimeError):
            read_serial_lines(hardware_enabled=False)
        with self.assertRaises(RuntimeError):
            run_mtb_make("program", allow_program=False)

    # --- Tier 1 Positive & Negative ---
    def test_t1_1_pure_hal_pos_neg(self) -> None:
        repo = SELFTEST_WORK / "t1_1"
        (repo / "common_ui").mkdir(parents=True)
        (repo / "common_ui" / "hud_render.h").write_text(
            "/* Do NOT use cy_pdl.h or Cy_GPIO_ here */\n"
            "#include <stdint.h>\n"
            "typedef struct { int dummy; } hud_state_t;\n"
            "static inline void hud_render_dynamic(const hud_state_t *st) { (void)st; }\n",
            encoding="utf-8",
        )
        (repo / "common_ui" / "orb_render.h").write_text(
            "#include <stdint.h>\n"
            "static inline void orb_render_frame(uint16_t *fb) { (void)fb; }\n",
            encoding="utf-8",
        )
        self.assertEqual(check_t1_1_pure_hal(repo).status, "PASS")

        # Negative 1: forbidden include
        (repo / "common_ui" / "hud_render.h").write_text(
            '#include "cy_pdl.h"\ntypedef struct { int x; } hud_state_t;\n'
            "static inline void hud_render_dynamic(const hud_state_t *st) { (void)st; }\n",
            encoding="utf-8",
        )
        self.assertEqual(check_t1_1_pure_hal(repo).status, "FAIL")

        # Negative 2: hardware token SCB->CFSR + mutable hud_state_t *
        (repo / "common_ui" / "hud_render.h").write_text(
            "#include <stdint.h>\ntypedef struct { int x; } hud_state_t;\n"
            "static inline void hud_render_dynamic(hud_state_t *st) { st->x = (int)SCB->CFSR; }\n",
            encoding="utf-8",
        )
        self.assertEqual(check_t1_1_pure_hal(repo).status, "FAIL")

    def test_t1_2_fake_data_pos_neg(self) -> None:
        repo = SELFTEST_WORK / "t1_2"
        (repo / "proj_cm33_ns").mkdir(parents=True)
        main_c = repo / "proj_cm33_ns" / "main.c"
        clean_src = (
            "static int16_t q15_sin_lut[360];\n"
            "void hud_init_lut(void) { for (int i=0;i<360;i++) q15_sin_lut[i]=(int16_t)(sinf(i)*32767.0f); }\n"
            "void synth_sine_glide(void) { float v = sinf(0.5f); (void)v; }\n"
            "void wifi_scan_cb(void) { snprintf(g_st.wifi_aps[0].ssid, 20, \"%s\", \"LAB\"); }\n"
            "void poll(hud_state_t *st) {\n"
            "  if (!st->mag_ok) { st->mag_x = 0.0f; strcpy(st->wifi_status, \"OFFLINE\"); }\n"
            "}\n"
            "int main(void) { g_st.temp_c = 25.0f; g_st.hum_pct = 50.0f; return 0; }\n"
        )
        main_c.write_text(clean_src, encoding="utf-8")
        self.assertEqual(check_t1_2_no_fake_data(repo).status, "PASS")

        # Negative cases
        for bad_snippet in (
            "void bad(hud_state_t *st) { st->f_rdr[0] = sinf(1.0f); }\n",
            "void bad(hud_state_t *st) { if (!st->mag_ok) { st->mag_x = 12.5f; } }\n",
            "#define FAKE_RADAR 1\n",
            'void bad_rf(void) { strcpy(g_st.wifi_aps[0].ssid, "SPOOF_AP"); }\n',
        ):
            main_c.write_text(clean_src + bad_snippet, encoding="utf-8")
            self.assertEqual(check_t1_2_no_fake_data(repo).status, "FAIL", msg=bad_snippet)

    def test_t1_3_no_dumps_pos_neg(self) -> None:
        repo = SELFTEST_WORK / "t1_3"
        (repo / "proj_cm33_ns").mkdir(parents=True)
        hud_h = repo / "proj_cm33_ns" / "cyber_hud.h"

        minimal_init = (
            "void hud_display_init(void) {\n"
            "  cmd(0x01U); cmd(0x11U); cmd(0x20U); cmd(0x3AU); cmd(0x36U); cmd(0x13U); cmd(0x29U);\n"
            "}\n"
            "void hud_set_win(void) { cmd(0x2AU); cmd(0x2BU); cmd(0x2CU); }\n"
        )
        hud_h.write_text(minimal_init, encoding="utf-8")
        self.assertEqual(check_t1_3_no_verbatim_dumps(repo).status, "PASS")

        # Negative 1: font5x7 table
        pad_bytes = ", ".join(["0x00"] * 400)
        hud_h.write_text(
            minimal_init + f"static const uint8_t my_font[] = {{ 0x3E, 0x51, 0x49, 0x45, 0x3E, 0x7E, 0x11, 0x11, 0x11, 0x7E, {pad_bytes} }};\n",
            encoding="utf-8",
        )
        self.assertEqual(check_t1_3_no_verbatim_dumps(repo).status, "FAIL")

        # Negative 2: extended ILI9341 init dump
        hud_h.write_text(
            "void ili_init(void) { cmd(0xEF); cmd(0xCF); cmd(0xE0); cmd(0xE1); }\n",
            encoding="utf-8",
        )
        self.assertEqual(check_t1_3_no_verbatim_dumps(repo).status, "FAIL")

        # Negative-false-positive guard: Ethos-U55 TFLite model blob must NOT trigger T1.3
        hud_h.write_text(minimal_init, encoding="utf-8")
        (repo / "proj_cm55" / "va").mkdir(parents=True)
        model_bytes = ", ".join(["0xCB, 0xCF, 0xE0, 0xE1, 0xE8, 0xEF"] * 120)
        (repo / "proj_cm55" / "va" / "LED_Demo_U55_WWmodel.c").write_text(
            f"const uint8_t tflite_model[] = {{ {model_bytes} }};\n",
            encoding="utf-8",
        )
        self.assertEqual(check_t1_3_no_verbatim_dumps(repo).status, "PASS")

    def test_t1_4_o2_and_isolation_pos_neg(self) -> None:
        repo = SELFTEST_WORK / "t1_4"
        (repo / "proj_cm55" / "build").mkdir(parents=True)
        (repo / "proj_cm55" / "Makefile").write_text("CFLAGS+=-O2 -Wall\n", encoding="utf-8")
        (repo / "proj_cm55" / "build" / ".cflags").write_text("-Og -Wall -O2", encoding="utf-8")
        (repo / "Makefile").write_text("MTB_PROJECTS=proj_cm33_ns proj_cm55\n", encoding="utf-8")
        res = check_t1_4_build_and_isolation(repo)
        by_id = {r.check_id: r.status for r in res}
        self.assertEqual(by_id["T1.4a"], "PASS")
        self.assertEqual(by_id["T1.4b"], "PASS")

        # Negative: drop -O2 and add tests/e2e reference
        (repo / "proj_cm55" / "Makefile").write_text("CFLAGS+=-Wall\n", encoding="utf-8")
        (repo / "Makefile").write_text("SOURCES+=tests/e2e/bad.c\n", encoding="utf-8")
        res_bad = check_t1_4_build_and_isolation(repo)
        by_id_bad = {r.check_id: r.status for r in res_bad}
        self.assertEqual(by_id_bad["T1.4a"], "FAIL")
        self.assertEqual(by_id_bad["T1.4b"], "FAIL")

    # --- Tier 2 Positive & Negative ---
    def test_t2_layout_bounds_pos_neg(self) -> None:
        main_ok = make_synthetic_main(theme_id=0, headroom_frac=0.25)
        sens_ok = make_synthetic_sensors(theme_id=0)
        det_ok = make_synthetic_detail("imu", theme_id=0)

        # T2.1
        self.assertEqual(check_t2_1_frame_sanity([("main", main_ok)]).status, "PASS")
        blank = np.zeros((HUD_H, HUD_W, 3), dtype=np.uint8)
        self.assertEqual(check_t2_1_frame_sanity([("blank", blank)]).status, "FAIL")
        # Byte-swapped RGB565 frame (bright greenish-yellow bg)
        bright_swap = np.full((HUD_H, HUD_W, 3), (200, 210, 190), dtype=np.uint8)
        self.assertEqual(check_t2_1_frame_sanity([("swap", bright_swap)]).status, "FAIL")

        # T2.2
        self.assertEqual(check_t2_2_panel_occupancy([("main", main_ok)], [("sens", sens_ok)], [("det", det_ok)]).status, "PASS")
        no_orb = main_ok.copy()
        no_orb[36:120, 120:208] = THEMES_RGB[0]["bg"]
        self.assertEqual(check_t2_2_panel_occupancy([("no_orb", no_orb)], [], []).status, "FAIL")

        # T2.3
        self.assertEqual(check_t2_3_border_and_gutters([("main", main_ok)], [("main", main_ok)]).status, "PASS")
        clip = main_ok.copy()
        clip[0, 10:30] = (255, 255, 255)
        self.assertEqual(check_t2_3_border_and_gutters([("clip", clip)], [("clip", clip)]).status, "FAIL")
        bleed = main_ok.copy()
        bleed[40:160, 114] = (255, 255, 255)
        self.assertEqual(check_t2_3_border_and_gutters([("bleed", bleed)], [("bleed", bleed)]).status, "FAIL")

        # T2.4
        self.assertEqual(check_t2_4_header_non_collision([("main", main_ok, MAIN_WAVE_CARD)]).status, "PASS")
        coll = make_synthetic_main(theme_id=0, collide_header=True)
        self.assertEqual(check_t2_4_header_non_collision([("coll", coll, MAIN_WAVE_CARD)]).status, "FAIL")

        # T2.5
        self.assertEqual(check_t2_5_graph_headroom([("main", main_ok, MAIN_WAVE_CARD)]).status, "PASS")
        low_hr = make_synthetic_main(theme_id=0, headroom_frac=0.05)
        self.assertEqual(check_t2_5_graph_headroom([("low_hr", low_hr, MAIN_WAVE_CARD)]).status, "FAIL")

        # T2.6
        off_ok = make_synthetic_main(theme_id=0, offline=True)
        self.assertEqual(check_t2_6_offline_badges([("main_offline", off_ok)]).status, "PASS")
        self.assertEqual(check_t2_6_offline_badges([("main_fake_online", main_ok)]).status, "FAIL")

        # T2.7
        corners = [
            ("flat_zero", make_synthetic_main(flat_mid=True)),
            ("flat_high", make_synthetic_main(flat_mid=True)),
            ("all_negative", make_synthetic_main(headroom_frac=0.25)),
            ("extreme_span", make_synthetic_main(headroom_frac=0.25)),
            ("pct_0", make_synthetic_main(pct=0)),
            ("pct_100", make_synthetic_main(pct=100)),
        ]
        self.assertEqual(check_t2_7_corner_cases(corners).status, "PASS")
        bad_corners = [("pct_0", make_synthetic_main(pct=80)), ("pct_100", make_synthetic_main(pct=80))]
        self.assertEqual(check_t2_7_corner_cases(bad_corners).status, "FAIL")

    # --- Tier 3 Positive & Negative ---
    def test_t3_themes_screens_touch_pos_neg(self) -> None:
        # T3.1
        themes = {tid: make_synthetic_main(theme_id=tid) for tid in (0, 1, 2)}
        self.assertEqual(check_t3_1_themes(themes).status, "PASS")
        dup_themes = {0: themes[0], 1: themes[0], 2: themes[0]}
        self.assertEqual(check_t3_1_themes(dup_themes).status, "FAIL")

        # T3.2
        screens = {
            "scr_main": make_synthetic_main(theme_id=0),
            "scr_sensors": make_synthetic_sensors(theme_id=0),
            "sens_radar": make_synthetic_detail("radar"),
            "sens_imu": make_synthetic_detail("imu"),
            "sens_env": make_synthetic_detail("env"),
            "sens_mag": make_synthetic_detail("mag"),
            "sens_mic": make_synthetic_detail("mic"),
            "sens_wifi": make_synthetic_detail("wifi"),
            "sens_ble": make_synthetic_detail("ble"),
        }
        waves = {w: make_synthetic_main(theme_id=0, wave_src=w) for w in range(4)}
        self.assertEqual(check_t3_2_screens_and_widgets(screens, waves).status, "PASS")

        dup_screens = dict(screens)
        dup_screens["sens_ble"] = dup_screens["sens_wifi"]
        self.assertEqual(check_t3_2_screens_and_widgets(dup_screens, waves).status, "FAIL")

        # T3.3
        good_main_c = SELFTEST_WORK / "good_main.c"
        good_main_c.write_text(
            """
            if (g_st.screen == SCR_MAIN) {
                if (tx >= 244U && ty <= 24U) { g_st.theme_id = 1; }
                else if (tx >= 4U && tx <= 112U && ty >= 122U && ty <= 162U) { g_st.screen = SCR_SENSORS; }
                else if (tx >= 4U && tx <= 56U && ty >= 166U && ty <= 214U) { hud_show_toast(&g_st, "ACTIVE SCAN..."); }
                else if (tx >= 60U && tx <= 112U && ty >= 166U && ty <= 214U) { g_st.muted = !g_st.muted; }
                else if (tx >= 216U && ty >= 24U && ty <= 96U) { g_st.wave_src = 0; }
            } else if (g_st.screen == SCR_SENSORS) {
                if (tx <= 75U && ty <= 26U) { g_st.screen = SCR_MAIN; }
                else if (tx >= 164U && tx <= 206U && ty >= 174U && ty <= 216U) { g_st.vol_pct -= 10U; }
                else if (tx >= 270U && tx <= 312U && ty >= 174U && ty <= 216U) { g_st.vol_pct += 10U; }
                else if (ty >= 30U && ty <= 220U) {
                    int idx = ((tx >= 160U) ? 4 : 0) + ((int)ty - 30) / 48;
                    if (idx >= 0 && idx < 7) { g_st.detail_id = idx; g_st.screen = SCR_DETAIL; }
                }
            } else if (g_st.screen == SCR_DETAIL) {
                if (tx <= 75U && ty <= 26U) { g_st.screen = SCR_SENSORS; }
                else if (tx >= 244U && tx <= 278U && ty <= 26U) { g_st.detail_id = g_st.detail_id - 1; }
                else if (tx >= 280U && tx <= 316U && ty <= 26U) { g_st.detail_id = g_st.detail_id + 1; }
            }
            """,
            encoding="utf-8",
        )
        self.assertEqual(check_t3_3_touch_hitboxes(good_main_c, screens).status, "PASS")

        # Negative: missing < PREV and NEXT >
        bad_main_c = SELFTEST_WORK / "bad_main.c"
        bad_main_c.write_text(
            """
            if (g_st.screen == SCR_MAIN) {
                if (tx >= 244U && ty <= 24U) { g_st.theme_id = 1; }
                else if (tx >= 4U && tx <= 112U && ty >= 122U && ty <= 162U) { g_st.screen = SCR_SENSORS; }
                else if (tx >= 4U && tx <= 56U && ty >= 166U && ty <= 214U) { hud_show_toast(&g_st, "ACTIVE SCAN..."); }
                else if (tx >= 60U && tx <= 112U && ty >= 166U && ty <= 214U) { g_st.muted = !g_st.muted; }
                else if (tx >= 216U && ty >= 24U && ty <= 96U) { g_st.wave_src = 0; }
            } else if (g_st.screen == SCR_SENSORS) {
                if (tx <= 75U && ty <= 26U) { g_st.screen = SCR_MAIN; }
                else if (tx >= 164U && tx <= 206U && ty >= 174U && ty <= 216U) { g_st.vol_pct -= 10U; }
                else if (tx >= 270U && tx <= 312U && ty >= 174U && ty <= 216U) { g_st.vol_pct += 10U; }
                else if (ty >= 30U && ty <= 220U) {
                    int idx = ((tx >= 160U) ? 4 : 0) + ((int)ty - 30) / 48;
                    if (idx >= 0 && idx < 7) { g_st.detail_id = idx; g_st.screen = SCR_DETAIL; }
                }
            } else if (g_st.screen == SCR_DETAIL && tx <= 75U && ty <= 26U) {
                g_st.screen = SCR_SENSORS;
            }
            """,
            encoding="utf-8",
        )
        self.assertEqual(check_t3_3_touch_hitboxes(bad_main_c, screens).status, "FAIL")

        # Negative 2: overlapping < PREV and NEXT > hitboxes
        overlap_main_c = SELFTEST_WORK / "overlap_main.c"
        overlap_main_c.write_text(
            good_main_c.read_text(encoding="utf-8").replace(
                "tx >= 280U && tx <= 316U", "tx >= 265U && tx <= 316U"
            ),
            encoding="utf-8",
        )
        self.assertEqual(check_t3_3_touch_hitboxes(overlap_main_c, screens).status, "FAIL")

        # Negative 3: misaligned hitbox placed over empty gap (between Vol - and Vol +)
        shift_main_c = SELFTEST_WORK / "shift_main.c"
        shift_main_c.write_text(
            good_main_c.read_text(encoding="utf-8").replace(
                "tx >= 164U && tx <= 206U", "tx >= 214U && tx <= 260U"
            ),
            encoding="utf-8",
        )
        self.assertEqual(check_t3_3_touch_hitboxes(shift_main_c, screens).status, "FAIL")

    # --- Tier 4 Positive & Negative ---
    def test_t4_rubric_packager_and_com14_pos_neg(self) -> None:
        cap_dir = SELFTEST_WORK / "caps"
        cap_dir.mkdir(parents=True)
        for i in range(12):
            arr = make_synthetic_main(theme_id=i % 3, wave_src=i % 4)
            write_png(cap_dir / f"{i + 1:02d}_main_t{i % 3}_w{i % 4}.png", arr)

        res, manifest = package_rubric_artifacts(cap_dir)
        self.assertEqual(res.status, "PASS")
        pack = cap_dir / "rubric_pack"
        self.assertTrue((pack / "contact_sheet_4x3.png").exists())
        sheet_img = read_png(pack / "contact_sheet_4x3.png")
        self.assertEqual(sheet_img.shape, (806, 1320, 3))
        self.assertTrue((pack / "rubric_manifest.json").exists())
        self.assertTrue((pack / "RUBRIC_REVIEW_TEMPLATE.md").exists())
        self.assertEqual(len(manifest["screens"]), 12)
        loaded_manifest = json.loads((pack / "rubric_manifest.json").read_text(encoding="utf-8"))
        self.assertEqual(len(loaded_manifest["categories"]), 5)

        empty_dir = SELFTEST_WORK / "empty_caps"
        empty_dir.mkdir()
        bad_res, _ = package_rubric_artifacts(empty_dir)
        self.assertEqual(bad_res.status, "FAIL")

        # COM14 parser positive
        good_log = [
            "=== KEPLER-E84 FREERTOS LAUNCH ===",
            "CM55 ESPEAK READY: sr=22050 voice=1 va_npu=1 va_err=0x0",
            "RADAR LIVE! CHIP_ID=0x001301",
            "T=26.40C P=1012.30hPa ACC=1.01g MAG=44.2uT RDR_MOV=1.2 M33=22% M55=11% BLE=ADV(2) -61dBm(1.5m)",
            "T=26.42C P=1012.31hPa ACC=1.00g MAG=44.1uT RDR_MOV=1.5 M33=24% M55=12% BLE=ADV(2) -60dBm(1.4m)",
            "T=26.41C P=1012.29hPa ACC=1.02g MAG=44.3uT RDR_MOV=0.8 M33=21% M55=10% BLE=ADV(2) -62dBm(1.6m)",
        ]
        self.assertEqual(evaluate_telemetry_gate(good_log).status, "PASS")

        # COM14 parser negative: high CM33, HARDFAULT, double boot
        high_cpu_log = [
            "T=26.40C P=1012.30hPa ACC=1.01g MAG=44.2uT RDR_MOV=1.2 M33=57% M55=11% BLE=ADV(2) -61dBm(1.5m)",
            "T=26.42C P=1012.31hPa ACC=1.00g MAG=44.1uT RDR_MOV=1.5 M33=55% M55=12% BLE=ADV(2) -60dBm(1.4m)",
            "T=26.41C P=1012.29hPa ACC=1.02g MAG=44.3uT RDR_MOV=0.8 M33=58% M55=10% BLE=ADV(2) -62dBm(1.6m)",
        ]
        self.assertEqual(evaluate_telemetry_gate(high_cpu_log).status, "FAIL")
        fault_log = good_log + ["!!! HARDFAULT !!!"]
        self.assertEqual(evaluate_telemetry_gate(fault_log).status, "FAIL")


if __name__ == "__main__":
    unittest.main()
