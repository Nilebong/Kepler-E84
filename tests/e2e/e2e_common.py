"""Shared utilities for the KEPLER-E84 opaque-box E2E test suite.

Provides:
- Pure-Python PNG codec (numpy + zlib + struct; RGB888 & RGBA8888, all 5 filters)
- RGB565 (big/little/auto) <-> RGB888 conversion
- 4x3 contact-sheet generator with minimal 4x6 stroke/segment glyph renderer
- 2x nearest-neighbor zoom crop generator
- C comment stripper (preserving line numbers and string literals)
- ModusToolbox 3.9 build/program wrapper (program strictly guarded)
- Non-resetting SWD openocd framebuffer capture wrapper (strictly --hardware guarded)
- COM14 @ 115200 reader (pyserial or Win32 kernel32 ctypes, strictly --hardware guarded)
- Exact proj_cm33_ns/main.c serial telemetry/fault/boot regex parsers
"""

from __future__ import annotations

import ctypes
import math
import os
import re
import struct
import subprocess
import time
import zlib
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Iterable, Optional, Sequence

import numpy as np

# ---------------------------------------------------------------------------
# Paths & Constants
# ---------------------------------------------------------------------------

REPO_ROOT = Path(__file__).resolve().parents[2]
HUD_W = 320
HUD_H = 240
HUD_FB_BYTES = HUD_W * HUD_H * 2  # 153,600 bytes

ORB_W = 88
ORB_H = 84
ORB_FB_BYTES = ORB_W * ORB_H * 2  # 14,784 bytes
ORB_FB_ADDR_DEFAULT = 0x2631C140
TILE_FB_ADDR_DEFAULT = 0x26480000

CY_TOOLS_PATHS = "C:/Users/Dipesh/ModusToolbox/tools_3.9"
CY_COMPILER_GCC_ARM_DIR = "E:/modustoobox/mtbgccpackage/gcc"
MODUS_SHELL_BIN = Path(r"C:\Users\Dipesh\ModusToolbox\tools_3.9\modus-shell\bin")
MAKE_EXE = MODUS_SHELL_BIN / "make.exe"

ARM_GCC_EXE = Path(r"E:\modustoobox\mtbgccpackage\gcc\bin\arm-none-eabi-gcc.exe")
ARM_NM_EXE = Path(r"E:\modustoobox\mtbgccpackage\gcc\bin\arm-none-eabi-nm.exe")

OPENOCD_EXE = Path(r"E:\modustoobox\modustoolboxprogtools\openocd\bin\openocd.exe")
OPENOCD_SCRIPTS = Path(r"E:\modustoobox\modustoolboxprogtools\openocd\scripts")

PNG_SIG = b"\x89PNG\r\n\x1a\n"


@dataclass
class CheckResult:
    tier: str
    check_id: str
    title: str
    status: str  # "PASS", "FAIL", "SKIP"
    detail: str
    metrics: dict[str, Any] = field(default_factory=dict)

    def to_dict(self) -> dict[str, Any]:
        return {
            "tier": self.tier,
            "check_id": self.check_id,
            "title": self.title,
            "status": self.status,
            "detail": self.detail,
            "metrics": self.metrics,
        }


# ---------------------------------------------------------------------------
# Pure-Python PNG Codec (RGB888 & RGBA8888, all 5 PNG filters)
# ---------------------------------------------------------------------------

def _png_chunk(tag: bytes, data: bytes) -> bytes:
    crc = zlib.crc32(tag + data) & 0xFFFFFFFF
    return struct.pack(">I", len(data)) + tag + data + struct.pack(">I", crc)


def write_png(path: Path | str, rgb: np.ndarray) -> Path:
    """Write an (H, W, 3) or (H, W, 4) uint8 numpy array to a PNG file."""
    out_path = Path(path)
    arr = np.asarray(rgb)
    if arr.ndim != 3 or arr.shape[2] not in (3, 4) or arr.dtype != np.uint8:
        raise ValueError(f"Expected (H, W, 3|4) uint8 array, got {arr.shape} {arr.dtype}")

    h, w, c = arr.shape
    color_type = 2 if c == 3 else 6
    raw = np.zeros((h, w * c + 1), dtype=np.uint8)
    raw[:, 1:] = np.ascontiguousarray(arr).reshape(h, w * c)
    idat = zlib.compress(raw.tobytes(), level=6)

    ihdr = struct.pack(">IIBBBBB", w, h, 8, color_type, 0, 0, 0)
    payload = (
        PNG_SIG
        + _png_chunk(b"IHDR", ihdr)
        + _png_chunk(b"IDAT", idat)
        + _png_chunk(b"IEND", b"")
    )
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_bytes(payload)
    return out_path


def _paeth(a: int, b: int, c: int) -> int:
    p = a + b - c
    pa = abs(p - a)
    pb = abs(p - b)
    pc = abs(p - c)
    if pa <= pb and pa <= pc:
        return a
    if pb <= pc:
        return b
    return c


def read_png(path_or_bytes: Path | str | bytes) -> np.ndarray:
    """Decode an 8-bit RGB888 (type 2) or RGBA8888 (type 6) PNG into (H, W, 3) uint8."""
    if isinstance(path_or_bytes, (bytes, bytearray, memoryview)):
        data = bytes(path_or_bytes)
    else:
        data = Path(path_or_bytes).read_bytes()

    if len(data) < 8 or data[:8] != PNG_SIG:
        raise ValueError("Invalid PNG signature")

    pos = 8
    width = height = bit_depth = color_type = interlace = -1
    idat_parts: list[bytes] = []
    seen_ihdr = False
    seen_iend = False

    while pos + 8 <= len(data):
        length, tag = struct.unpack(">I4s", data[pos : pos + 8])
        pos += 8
        if pos + length + 4 > len(data):
            raise ValueError(f"Truncated PNG chunk {tag!r}")
        chunk_data = data[pos : pos + length]
        pos += length
        (crc_expected,) = struct.unpack(">I", data[pos : pos + 4])
        pos += 4
        crc_actual = zlib.crc32(tag + chunk_data) & 0xFFFFFFFF
        if crc_actual != crc_expected:
            raise ValueError(f"CRC mismatch in PNG chunk {tag!r}")

        if tag == b"IHDR":
            if length != 13:
                raise ValueError("Invalid IHDR length")
            width, height, bit_depth, color_type, comp, filt, interlace = struct.unpack(
                ">IIBBBBB", chunk_data
            )
            if bit_depth != 8 or color_type not in (2, 6) or comp != 0 or filt != 0 or interlace != 0:
                raise ValueError(
                    f"Unsupported PNG format: depth={bit_depth} type={color_type} interlace={interlace}"
                )
            seen_ihdr = True
        elif tag == b"IDAT":
            idat_parts.append(chunk_data)
        elif tag == b"IEND":
            seen_iend = True
            break

    if not seen_ihdr or not seen_iend or not idat_parts:
        raise ValueError("Missing required PNG chunks (IHDR/IDAT/IEND)")

    bpp = 3 if color_type == 2 else 4
    stride = width * bpp
    raw = zlib.decompress(b"".join(idat_parts))
    expected_len = height * (1 + stride)
    if len(raw) != expected_len:
        raise ValueError(f"Decompressed PNG size {len(raw)} != expected {expected_len}")

    out = bytearray(height * stride)
    prev_row = bytearray(stride)

    for y in range(height):
        row_start = y * (1 + stride)
        ftype = raw[row_start]
        src = raw[row_start + 1 : row_start + 1 + stride]
        cur = bytearray(stride)
        if ftype == 0:  # None
            cur[:] = src
        elif ftype == 1:  # Sub
            for i in range(stride):
                a = cur[i - bpp] if i >= bpp else 0
                cur[i] = (src[i] + a) & 0xFF
        elif ftype == 2:  # Up
            for i in range(stride):
                cur[i] = (src[i] + prev_row[i]) & 0xFF
        elif ftype == 3:  # Average
            for i in range(stride):
                a = cur[i - bpp] if i >= bpp else 0
                b = prev_row[i]
                cur[i] = (src[i] + ((a + b) >> 1)) & 0xFF
        elif ftype == 4:  # Paeth
            for i in range(stride):
                a = cur[i - bpp] if i >= bpp else 0
                b = prev_row[i]
                c = prev_row[i - bpp] if i >= bpp else 0
                cur[i] = (src[i] + _paeth(a, b, c)) & 0xFF
        else:
            raise ValueError(f"Unsupported PNG filter type: {ftype}")
        out[y * stride : (y + 1) * stride] = cur
        prev_row = cur

    arr = np.frombuffer(bytes(out), dtype=np.uint8).reshape(height, width, bpp)
    if bpp == 4:
        return arr[:, :, :3].copy()
    return arr.copy()


# ---------------------------------------------------------------------------
# RGB565 <-> RGB888 Conversion & Endianness Auto-Detection
# ---------------------------------------------------------------------------

def _decode_rgb565_fixed(buf: bytes, width: int, height: int, endian: str) -> np.ndarray:
    need = width * height * 2
    if len(buf) < need:
        raise ValueError(f"RGB565 buffer too short: {len(buf)} < {need}")
    dtype = ">u2" if endian == "big" else "<u2"
    px = np.frombuffer(buf, dtype=dtype, count=width * height).reshape(height, width).astype(np.uint16)
    r = (px >> 11) & 0x1F
    r = ((r << 3) | (r >> 2)).astype(np.uint8)
    g = (px >> 5) & 0x3F
    g = ((g << 2) | (g >> 4)).astype(np.uint8)
    b = px & 0x1F
    b = ((b << 3) | (b >> 2)).astype(np.uint8)
    return np.stack([r, g, b], axis=-1)


def modal_color(rgb: np.ndarray) -> np.ndarray:
    """Return the most frequent RGB triplet in an (H, W, 3) uint8 image."""
    flat = rgb.reshape(-1, 3).astype(np.uint32)
    packed = (flat[:, 0] << 16) | (flat[:, 1] << 8) | flat[:, 2]
    vals, counts = np.unique(packed, return_counts=True)
    best = int(vals[int(np.argmax(counts))])
    return np.array([(best >> 16) & 0xFF, (best >> 8) & 0xFF, best & 0xFF], dtype=np.uint8)


def rgb_luma(rgb: np.ndarray) -> np.ndarray:
    f = rgb.astype(np.float32)
    return 0.299 * f[..., 0] + 0.587 * f[..., 1] + 0.114 * f[..., 2]


def detect_rgb565_endian(buf: bytes, width: int = HUD_W, height: int = HUD_H) -> str:
    """Detect whether an RGB565 buffer is big-endian or little-endian via dark background luma."""
    scores: dict[str, tuple[float, float]] = {}
    for end in ("big", "little"):
        rgb = _decode_rgb565_fixed(buf, width, height, end)
        bg = modal_color(rgb)
        bg_luma = float(rgb_luma(bg))
        border_luma = float(
            np.mean(
                np.concatenate(
                    [
                        rgb_luma(rgb[0, :]),
                        rgb_luma(rgb[-1, :]),
                        rgb_luma(rgb[:, 0]),
                        rgb_luma(rgb[:, -1]),
                    ]
                )
            )
        )
        scores[end] = (bg_luma, border_luma)

    big_bg, big_bdr = scores["big"]
    lit_bg, lit_bdr = scores["little"]
    if (lit_bg < 45.0) != (big_bg < 45.0):
        return "little" if lit_bg < 45.0 else "big"
    if abs(lit_bg - big_bg) > 1.5:
        return "little" if lit_bg < big_bg else "big"
    return "little" if lit_bdr < big_bdr else "big"


def rgb565_bytes_to_rgb888(
    buf: bytes, width: int = HUD_W, height: int = HUD_H, endian: str = "auto"
) -> np.ndarray:
    if endian == "auto":
        endian = detect_rgb565_endian(buf, width, height)
    elif endian not in ("big", "little"):
        raise ValueError(f"Unsupported endian '{endian}' (expected auto|big|little)")
    return _decode_rgb565_fixed(buf, width, height, endian)


def rgb888_to_rgb565_bytes(rgb: np.ndarray, endian: str = "big") -> bytes:
    arr = np.asarray(rgb)
    if arr.ndim != 3 or arr.shape[2] != 3 or arr.dtype != np.uint8:
        raise ValueError(f"Expected (H, W, 3) uint8 array, got {arr.shape} {arr.dtype}")
    if endian not in ("big", "little"):
        raise ValueError(f"Unsupported endian '{endian}'")
    r5 = (arr[:, :, 0].astype(np.uint16) >> 3) << 11
    g6 = (arr[:, :, 1].astype(np.uint16) >> 2) << 5
    b5 = arr[:, :, 2].astype(np.uint16) >> 3
    dtype = ">u2" if endian == "big" else "<u2"
    return (r5 | g6 | b5).astype(dtype).tobytes()


def load_frame(path: Path | str, endian: str = "auto", width: int = HUD_W, height: int = HUD_H) -> np.ndarray:
    p = Path(path)
    suf = p.suffix.lower()
    if suf == ".png":
        return read_png(p)
    if suf in (".bin", ".rgb565", ".raw"):
        return rgb565_bytes_to_rgb888(p.read_bytes(), width=width, height=height, endian=endian)
    raise ValueError(f"Unsupported frame format: {p}")


# ---------------------------------------------------------------------------
# Minimal 4x6 Stroke/Segment Glyph Drawer (no font5x7 bitmap table)
# ---------------------------------------------------------------------------

# Coordinates inside a 4x6 cell: x in 0..3, y in 0..5.
# Each glyph is a tuple of line segments (x0, y0, x1, y1).
_STROKE_GLYPHS: dict[str, tuple[tuple[int, int, int, int], ...]] = {
    " ": (),
    "A": ((0, 5, 0, 1), (0, 1, 1, 0), (1, 0, 2, 0), (2, 0, 3, 1), (3, 1, 3, 5), (0, 3, 3, 3)),
    "B": ((0, 0, 0, 5), (0, 0, 2, 0), (2, 0, 3, 1), (2, 2, 0, 2), (2, 2, 3, 3), (3, 3, 3, 4), (0, 5, 2, 5), (2, 5, 3, 4)),
    "C": ((3, 1, 2, 0), (2, 0, 1, 0), (1, 0, 0, 1), (0, 1, 0, 4), (0, 4, 1, 5), (1, 5, 2, 5), (2, 5, 3, 4)),
    "D": ((0, 0, 0, 5), (0, 0, 2, 0), (2, 0, 3, 1), (3, 1, 3, 4), (3, 4, 2, 5), (2, 5, 0, 5)),
    "E": ((0, 0, 0, 5), (0, 0, 3, 0), (0, 2, 2, 2), (0, 5, 3, 5)),
    "F": ((0, 0, 0, 5), (0, 0, 3, 0), (0, 2, 2, 2)),
    "G": ((3, 1, 2, 0), (2, 0, 1, 0), (1, 0, 0, 1), (0, 1, 0, 4), (0, 4, 1, 5), (1, 5, 3, 5), (3, 5, 3, 3), (3, 3, 2, 3)),
    "H": ((0, 0, 0, 5), (3, 0, 3, 5), (0, 2, 3, 2)),
    "I": ((0, 0, 2, 0), (1, 0, 1, 5), (0, 5, 2, 5)),
    "J": ((3, 0, 3, 4), (3, 4, 2, 5), (2, 5, 1, 5), (1, 5, 0, 4)),
    "K": ((0, 0, 0, 5), (3, 0, 0, 3), (1, 2, 3, 5)),
    "L": ((0, 0, 0, 5), (0, 5, 3, 5)),
    "M": ((0, 5, 0, 0), (0, 0, 1, 2), (1, 2, 2, 2), (2, 2, 3, 0), (3, 0, 3, 5)),
    "N": ((0, 5, 0, 0), (0, 0, 3, 5), (3, 5, 3, 0)),
    "O": ((1, 0, 2, 0), (2, 0, 3, 1), (3, 1, 3, 4), (3, 4, 2, 5), (2, 5, 1, 5), (1, 5, 0, 4), (0, 4, 0, 1), (0, 1, 1, 0)),
    "P": ((0, 0, 0, 5), (0, 0, 2, 0), (2, 0, 3, 1), (3, 1, 3, 2), (3, 2, 2, 3), (2, 3, 0, 3)),
    "Q": ((1, 0, 2, 0), (2, 0, 3, 1), (3, 1, 3, 4), (3, 4, 2, 5), (2, 5, 1, 5), (1, 5, 0, 4), (0, 4, 0, 1), (0, 1, 1, 0), (2, 3, 3, 5)),
    "R": ((0, 0, 0, 5), (0, 0, 2, 0), (2, 0, 3, 1), (3, 1, 2, 2), (2, 2, 0, 2), (1, 2, 3, 5)),
    "S": ((3, 0, 1, 0), (1, 0, 0, 1), (0, 1, 1, 2), (1, 2, 2, 2), (2, 2, 3, 3), (3, 3, 3, 4), (3, 4, 2, 5), (2, 5, 0, 5)),
    "T": ((0, 0, 3, 0), (1, 0, 1, 5)),
    "U": ((0, 0, 0, 4), (0, 4, 1, 5), (1, 5, 2, 5), (2, 5, 3, 4), (3, 4, 3, 0)),
    "V": ((0, 0, 0, 3), (0, 3, 1, 5), (1, 5, 2, 5), (2, 5, 3, 3), (3, 3, 3, 0)),
    "W": ((0, 0, 0, 5), (0, 5, 1, 3), (1, 3, 2, 3), (2, 3, 3, 5), (3, 5, 3, 0)),
    "X": ((0, 0, 3, 5), (3, 0, 0, 5)),
    "Y": ((0, 0, 1, 2), (3, 0, 2, 2), (1, 2, 1, 5)),
    "Z": ((0, 0, 3, 0), (3, 0, 0, 5), (0, 5, 3, 5)),
    "0": ((1, 0, 2, 0), (2, 0, 3, 1), (3, 1, 3, 4), (3, 4, 2, 5), (2, 5, 1, 5), (1, 5, 0, 4), (0, 4, 0, 1), (0, 1, 1, 0), (0, 4, 3, 1)),
    "1": ((0, 1, 1, 0), (1, 0, 1, 5), (0, 5, 2, 5)),
    "2": ((0, 1, 1, 0), (1, 0, 2, 0), (2, 0, 3, 1), (3, 1, 0, 5), (0, 5, 3, 5)),
    "3": ((0, 0, 2, 0), (2, 0, 3, 1), (3, 1, 2, 2), (1, 2, 2, 2), (2, 2, 3, 3), (3, 3, 3, 4), (3, 4, 2, 5), (2, 5, 0, 5)),
    "4": ((0, 0, 0, 3), (0, 3, 3, 3), (2, 0, 2, 5)),
    "5": ((3, 0, 0, 0), (0, 0, 0, 2), (0, 2, 2, 2), (2, 2, 3, 3), (3, 3, 3, 4), (3, 4, 2, 5), (2, 5, 0, 5)),
    "6": ((2, 0, 1, 0), (1, 0, 0, 1), (0, 1, 0, 4), (0, 4, 1, 5), (1, 5, 2, 5), (2, 5, 3, 4), (3, 4, 3, 3), (3, 3, 2, 2), (2, 2, 0, 2)),
    "7": ((0, 0, 3, 0), (3, 0, 1, 5)),
    "8": ((1, 0, 2, 0), (0, 1, 0, 2), (3, 1, 3, 2), (1, 2, 2, 2), (0, 3, 0, 4), (3, 3, 3, 4), (1, 5, 2, 5), (0, 1, 1, 0), (2, 0, 3, 1), (0, 4, 1, 5), (2, 5, 3, 4)),
    "9": ((1, 0, 2, 0), (2, 0, 3, 1), (3, 1, 3, 4), (3, 4, 2, 5), (2, 5, 1, 5), (0, 1, 0, 2), (0, 1, 1, 0), (0, 2, 1, 3), (1, 3, 3, 3)),
    "-": ((0, 2, 3, 2),),
    "_": ((0, 5, 3, 5),),
    ".": ((1, 5, 1, 5),),
    ":": ((1, 1, 1, 1), (1, 4, 1, 4)),
    "/": ((0, 5, 3, 0),),
    "+": ((1, 1, 1, 4), (0, 2, 3, 2)),
    "<": ((3, 0, 0, 2), (0, 2, 3, 5)),
    ">": ((0, 0, 3, 2), (3, 2, 0, 5)),
    "%": ((0, 0, 0, 1), (3, 0, 0, 5), (3, 4, 3, 5)),
}


def _draw_segment(img: np.ndarray, x0: int, y0: int, x1: int, y1: int, color: tuple[int, int, int]) -> None:
    h, w, _ = img.shape
    dx = abs(x1 - x0)
    dy = -abs(y1 - y0)
    sx = 1 if x0 < x1 else -1
    sy = 1 if y0 < y1 else -1
    err = dx + dy
    x, y = x0, y0
    while True:
        if 0 <= x < w and 0 <= y < h:
            img[y, x] = color
        if x == x1 and y == y1:
            break
        e2 = 2 * err
        if e2 >= dy:
            err += dy
            x += sx
        if e2 <= dx:
            err += dx
            y += sy


def draw_stroke_text(
    img: np.ndarray,
    x: int,
    y: int,
    text: str,
    color: tuple[int, int, int] = (210, 245, 255),
    scale: int = 1,
) -> None:
    """Draw uppercase ASCII text using a minimal 4x6 stroke/segment glyph drawer."""
    cx = x
    step = 6 * scale
    for ch in text.upper():
        segs = _STROKE_GLYPHS.get(ch, _STROKE_GLYPHS["-"])
        for x0, y0, x1, y1 in segs:
            _draw_segment(
                img,
                cx + x0 * scale,
                y + y0 * scale,
                cx + x1 * scale,
                y + y1 * scale,
                color,
            )
        cx += step


# ---------------------------------------------------------------------------
# Contact-Sheet & Zoom Crop Builders
# ---------------------------------------------------------------------------

def make_contact_sheet(
    tiles: Sequence[tuple[str, np.ndarray]],
    cols: int = 4,
    pad: int = 8,
    label_h: int = 18,
    bg_color: tuple[int, int, int] = (10, 14, 20),
    header_color: tuple[int, int, int] = (18, 28, 40),
    border_color: tuple[int, int, int] = (50, 90, 110),
    text_color: tuple[int, int, int] = (210, 245, 255),
) -> np.ndarray:
    """Build a 4x3 (or arbitrary cols) contact sheet with 8px gutters and 18px header bars."""
    if not tiles:
        raise ValueError("tiles must not be empty")
    tw = int(tiles[0][1].shape[1])
    th = int(tiles[0][1].shape[0])
    rows = max(1, math.ceil(len(tiles) / cols))

    sheet_w = cols * tw + (cols + 1) * pad
    sheet_h = rows * (th + label_h) + (rows + 1) * pad
    canvas = np.zeros((sheet_h, sheet_w, 3), dtype=np.uint8)
    canvas[:, :] = bg_color

    for idx, (label, frame) in enumerate(tiles):
        if frame.shape[0] != th or frame.shape[1] != tw:
            raise ValueError(f"Tile '{label}' shape {frame.shape} != expected ({th}, {tw}, 3)")
        r = idx // cols
        c = idx % cols
        x0 = pad + c * (tw + pad)
        y0 = pad + r * (th + label_h + pad)

        # Header bar
        canvas[y0 : y0 + label_h, x0 : x0 + tw] = header_color
        # 1px top/left/right border around header+frame
        canvas[y0, x0 : x0 + tw] = border_color
        canvas[y0 + label_h - 1, x0 : x0 + tw] = border_color
        # Frame paste
        canvas[y0 + label_h : y0 + label_h + th, x0 : x0 + tw] = frame[:, :, :3]
        # 1px outer frame edge
        canvas[y0 : y0 + label_h + th, x0] = border_color
        canvas[y0 : y0 + label_h + th, x0 + tw - 1] = border_color
        canvas[y0 + label_h + th - 1, x0 : x0 + tw] = border_color

        max_chars = max(1, (tw - 8) // 6)
        draw_stroke_text(canvas, x0 + 5, y0 + 6, label[:max_chars], color=text_color, scale=1)

    return canvas


def zoom_crops(
    rgb: np.ndarray,
    rois: dict[str, tuple[int, int, int, int]],
    scale: int = 2,
) -> dict[str, np.ndarray]:
    """Return nearest-neighbor zoomed crops for named (x, y, w, h) ROIs."""
    h, w, _ = rgb.shape
    out: dict[str, np.ndarray] = {}
    for name, (x, y, rw, rh) in rois.items():
        x0 = max(0, x)
        y0 = max(0, y)
        x1 = min(w, x + rw)
        y1 = min(h, y + rh)
        if x1 <= x0 or y1 <= y0:
            continue
        crop = rgb[y0:y1, x0:x1, :3]
        out[name] = np.repeat(np.repeat(crop, scale, axis=0), scale, axis=1)
    return out


# ---------------------------------------------------------------------------
# Comment-Stripping C Lexer
# ---------------------------------------------------------------------------

def strip_c_comments(text: str) -> str:
    """Strip /* ... */ and // ... comments while preserving line numbers and string literals."""
    out: list[str] = []
    n = len(text)
    i = 0
    in_line = False
    in_block = False
    in_str = False
    in_chr = False

    while i < n:
        ch = text[i]
        nxt = text[i + 1] if i + 1 < n else ""

        if in_line:
            if ch == "\n":
                in_line = False
                out.append("\n")
            i += 1
        elif in_block:
            if ch == "*" and nxt == "/":
                in_block = False
                out.append("  ")
                i += 2
            else:
                out.append("\n" if ch == "\n" else " ")
                i += 1
        elif in_str:
            out.append(ch)
            if ch == "\\" and i + 1 < n:
                out.append(nxt)
                i += 2
            else:
                if ch == '"':
                    in_str = False
                i += 1
        elif in_chr:
            out.append(ch)
            if ch == "\\" and i + 1 < n:
                out.append(nxt)
                i += 2
            else:
                if ch == "'":
                    in_chr = False
                i += 1
        else:
            if ch == "/" and nxt == "/":
                in_line = True
                out.append("  ")
                i += 2
            elif ch == "/" and nxt == "*":
                in_block = True
                out.append("  ")
                i += 2
            elif ch == '"':
                in_str = True
                out.append(ch)
                i += 1
            elif ch == "'":
                in_chr = True
                out.append(ch)
                i += 1
            else:
                out.append(ch)
                i += 1

    return "".join(out)


# ---------------------------------------------------------------------------
# ModusToolbox 3.9 Build / Program Wrapper
# ---------------------------------------------------------------------------

def mtb_env(base_env: Optional[dict[str, str]] = None) -> dict[str, str]:
    env = dict(os.environ if base_env is None else base_env)
    env["CY_TOOLS_PATHS"] = CY_TOOLS_PATHS
    env["CY_COMPILER_GCC_ARM_DIR"] = CY_COMPILER_GCC_ARM_DIR
    shell_str = str(MODUS_SHELL_BIN)
    cur_path = env.get("PATH", "")
    if shell_str.lower() not in cur_path.lower():
        env["PATH"] = shell_str + os.pathsep + cur_path
    return env


def run_mtb_make(
    target: str = "build",
    jobs: int = 4,
    repo_root: Path = REPO_ROOT,
    allow_program: bool = False,
    timeout: int = 300,
) -> subprocess.CompletedProcess[str]:
    """Invoke ModusToolbox 3.9 make.exe. Refuses 'program' unless allow_program=True."""
    if target == "program" and not allow_program:
        raise RuntimeError("Safety guard: 'make program' is forbidden without --hardware")
    if target not in ("build", "qbuild", "program", "clean"):
        raise ValueError(f"Unsupported make target: {target}")
    if not MAKE_EXE.exists():
        raise FileNotFoundError(f"ModusToolbox make.exe not found at {MAKE_EXE}")

    cmd = [str(MAKE_EXE), f"-j{jobs}", target]
    return subprocess.run(
        cmd,
        cwd=str(repo_root),
        env=mtb_env(),
        text=True,
        capture_output=True,
        timeout=timeout,
    )


# ---------------------------------------------------------------------------
# Non-Resetting SWD OpenOCD Capture (Strictly --hardware Guarded)
# ---------------------------------------------------------------------------

def resolve_fb_addresses(repo_root: Path = REPO_ROOT) -> dict[str, tuple[int, int]]:
    """Dynamically resolve framebuffer addresses from ELF -> map -> cyber_hud.h -> defaults."""
    resolved: dict[str, tuple[int, int]] = {}
    elf_candidates = [
        repo_root / "proj_cm33_ns" / "build" / "last_config" / "proj_cm33_ns.elf",
        repo_root / "build" / "project_hex" / "proj_cm33_ns.elf",
    ]
    targets = ("work_fb", "static_fb", "tile_fb")

    if ARM_NM_EXE.exists():
        for elf in elf_candidates:
            if elf.exists():
                proc = subprocess.run(
                    [str(ARM_NM_EXE), "-n", str(elf)],
                    text=True,
                    capture_output=True,
                    timeout=15,
                )
                if proc.returncode == 0:
                    for line in proc.stdout.splitlines():
                        parts = line.split()
                        if len(parts) >= 3 and parts[2] in targets:
                            resolved[parts[2]] = (int(parts[0], 16), HUD_FB_BYTES)
                break

    map_path = repo_root / "proj_cm33_ns" / "build" / "APP_KIT_PSE84_AI" / "Debug" / "proj_cm33_ns.map"
    if map_path.exists():
        txt = map_path.read_text(encoding="utf-8", errors="ignore")
        for sym in targets:
            if sym not in resolved:
                m = re.search(rf"\b0x([0-9a-fA-F]+)\s+{re.escape(sym)}\b", txt)
                if m:
                    resolved[sym] = (int(m.group(1), 16), HUD_FB_BYTES)

    hud_h = repo_root / "proj_cm33_ns" / "cyber_hud.h"
    if hud_h.exists():
        txt = hud_h.read_text(encoding="utf-8", errors="ignore")
        for sym in targets:
            if sym not in resolved:
                m = re.search(rf"#\s*define\s+{re.escape(sym)}\b.*?0x([0-9a-fA-F]+)", txt)
                if m:
                    resolved[sym] = (int(m.group(1), 16), HUD_FB_BYTES)

    if "work_fb" not in resolved and "tile_fb" not in resolved:
        resolved["tile_fb"] = (TILE_FB_ADDR_DEFAULT, HUD_FB_BYTES)

    # Resolve orb_fb from aegis_tts_ipc.h base + offsetof(orb_fb) if possible, else 0x2631C140
    ipc_h = repo_root / "proj_cm33_ns" / "aegis_tts_ipc.h"
    orb_addr = ORB_FB_ADDR_DEFAULT
    if ipc_h.exists():
        txt = ipc_h.read_text(encoding="utf-8", errors="ignore")
        m = re.search(r"#\s*define\s+AEGIS_TTS_IPC_ADDR\s+\(?0x([0-9a-fA-F]+)", txt)
        if m:
            base = int(m.group(1), 16)
            m_off = re.search(r"offsetof\s*\(\s*aegis_tts_ipc_t\s*,\s*orb_fb\s*\)\s*==\s*0x([0-9a-fA-F]+)", txt)
            if m_off:
                orb_addr = base + int(m_off.group(1), 16)
            elif base == 0x262FC000:
                orb_addr = 0x2631C140
    resolved["orb_fb"] = (orb_addr, ORB_FB_BYTES)
    return resolved


def capture_swd_framebuffers(
    out_dir: Path,
    repo_root: Path = REPO_ROOT,
    hardware_enabled: bool = False,
    timeout: int = 20,
) -> dict[str, Path]:
    """Capture live framebuffers via non-resetting SWD openocd dump_image.

    Strictly refuses execution unless hardware_enabled=True (--hardware).
    """
    if not hardware_enabled:
        raise RuntimeError("Safety guard: SWD openocd capture is forbidden without --hardware")
    if not OPENOCD_EXE.exists():
        raise FileNotFoundError(f"openocd.exe not found at {OPENOCD_EXE}")

    out_dir.mkdir(parents=True, exist_ok=True)
    addrs = resolve_fb_addresses(repo_root)
    hud_sym = "work_fb" if "work_fb" in addrs else "tile_fb"
    hud_addr, hud_size = addrs[hud_sym]
    orb_addr, orb_size = addrs["orb_fb"]

    hud_bin = out_dir / f"{hud_sym}.bin"
    orb_bin = out_dir / "orb_fb.bin"

    cmd = [
        str(OPENOCD_EXE),
        "-s",
        str(OPENOCD_SCRIPTS).replace("\\", "/"),
        "-c",
        "source [find interface/kitprog3.cfg]",
        "-c",
        "transport select swd",
        "-c",
        "set ENABLE_ACQUIRE 0; set ENABLE_CM55 0",
        "-c",
        "source [find target/infineon/pse84xgxs2.cfg]",
        "-c",
        "adapter speed 4000",
        "-c",
        "init; targets cat1d.cm33; halt",
        "-c",
        f"dump_image {hud_bin.as_posix()} 0x{hud_addr:08X} {hud_size}",
        "-c",
        f"dump_image {orb_bin.as_posix()} 0x{orb_addr:08X} {orb_size}",
        "-c",
        "resume; shutdown",
    ]

    halted_maybe = True
    try:
        proc = subprocess.run(cmd, text=True, capture_output=True, timeout=timeout)
        if proc.returncode != 0:
            raise RuntimeError(f"openocd failed ({proc.returncode}): {proc.stderr or proc.stdout}")
        halted_maybe = False
        return {"hud_bin": hud_bin, "orb_bin": orb_bin}
    finally:
        if halted_maybe:
            rec_cmd = [
                str(OPENOCD_EXE),
                "-s",
                str(OPENOCD_SCRIPTS).replace("\\", "/"),
                "-c",
                "source [find interface/kitprog3.cfg]",
                "-c",
                "transport select swd",
                "-c",
                "set ENABLE_ACQUIRE 0; set ENABLE_CM55 0",
                "-c",
                "source [find target/infineon/pse84xgxs2.cfg]",
                "-c",
                "init; targets cat1d.cm33; resume; shutdown",
            ]
            try:
                subprocess.run(rec_cmd, text=True, capture_output=True, timeout=10)
            except Exception:
                pass


# ---------------------------------------------------------------------------
# COM14 @ 115200 Serial Reader (Strictly --hardware Guarded) & Log Parsers
# ---------------------------------------------------------------------------

RE_TELEM = re.compile(
    r"T=(?P<temp_c>[-+]?\d+\.\d+)C\s+"
    r"P=(?P<press_hpa>\d+\.\d+)hPa\s+"
    r"ACC=(?P<accel_g>\d+\.\d+)g\s+"
    r"MAG=(?P<mag_tot>\d+\.\d+)uT\s+"
    r"(?:RDR_SNR=(?P<radar_snr_db>[-+]?\d+\.\d+)DB\s+RDR_SPD=(?P<radar_speed_mps>[-+]?\d+\.\d+)M/S|"
    r"RDR_MOV=(?P<radar_mov>[-+]?\d+\.\d+))\s+"
    r"M33=(?P<m33_pct>\d+)%\s+"
    r"M55=(?P<m55_pct>\d+)%"
    r"(?:\s+(?P<extra_mid>.*?))?"
    r"\s+BLE=(?P<ble_status>[^(\r\n]+?)\((?P<ble_cnt>\d+)\)"
    r"(?:\s+(?P<ble_rssi>-?\d+)dBm\((?P<ble_dist>\d+\.\d+)m\))?"
    r"(?P<extra_tail>.*)$"
)
RE_ESPEAK = re.compile(
    r"CM55 ESPEAK READY:\s+sr=(?P<sr>\d+)\s+voice=(?P<voice>-?\d+)\s+"
    r"va_npu=(?P<va_npu>\d+)\s+va_err=0x(?P<va_err>[0-9A-Fa-f]+)"
)
RE_RADAR_OK = re.compile(r"RADAR LIVE!\s+CHIP_ID=0x(?P<chip_id>[0-9A-Fa-f]+)")
RE_VA = re.compile(r'VA_NPU:\s+ev=(?P<ev>\d+)\s+intent=(?P<intent>-?\d+)\s+cmd="(?P<cmd>[^"]*)"')
RE_TTS_DONE = re.compile(
    r"TTS_RX DONE:\s+played=(?P<played>\d+)\s+cm55_samples=(?P<samples>\d+)\s+peak=(?P<peak>-?\d+)"
)
RE_FAULTS = re.compile(
    r"(!!! HARDFAULT !!!|!!! STACK OVERFLOW:.*!!!|!!! MALLOC FAILED !!!|"
    r"HYPERRAM:.*err=|RADAR FIFO ERR:|CY_ASSERT)"
)
RE_BOOT = re.compile(r"=== KEPLER-E84 FREERTOS LAUNCH ===")


class _DCB(ctypes.Structure):
    _fields_ = [
        ("DCBlength", ctypes.c_uint32),
        ("BaudRate", ctypes.c_uint32),
        ("fBitFields", ctypes.c_uint32),
        ("wReserved", ctypes.c_uint16),
        ("XonLim", ctypes.c_uint16),
        ("XoffLim", ctypes.c_uint16),
        ("ByteSize", ctypes.c_uint8),
        ("Parity", ctypes.c_uint8),
        ("StopBits", ctypes.c_uint8),
        ("XonChar", ctypes.c_char),
        ("XoffChar", ctypes.c_char),
        ("ErrorChar", ctypes.c_char),
        ("EofChar", ctypes.c_char),
        ("EvtChar", ctypes.c_char),
        ("wReserved1", ctypes.c_uint16),
    ]


class _COMMTIMEOUTS(ctypes.Structure):
    _fields_ = [
        ("ReadIntervalTimeout", ctypes.c_uint32),
        ("ReadTotalTimeoutMultiplier", ctypes.c_uint32),
        ("ReadTotalTimeoutConstant", ctypes.c_uint32),
        ("WriteTotalTimeoutMultiplier", ctypes.c_uint32),
        ("WriteTotalTimeoutConstant", ctypes.c_uint32),
    ]


def read_serial_lines(
    port: str = "COM14",
    baud: int = 115200,
    duration_s: float = 12.0,
    hardware_enabled: bool = False,
) -> list[str]:
    """Read serial lines from COM port. Strictly refused unless hardware_enabled=True."""
    if not hardware_enabled:
        raise RuntimeError("Safety guard: serial COM port access is forbidden without --hardware")

    try:
        import serial  # type: ignore

        buf = bytearray()
        with serial.Serial(port, baudrate=baud, timeout=0.25) as ser:
            deadline = time.monotonic() + duration_s
            while time.monotonic() < deadline:
                chunk = ser.read(1024)
                if chunk:
                    buf.extend(chunk)
        return buf.decode("utf-8", errors="replace").splitlines()
    except ImportError:
        pass

    kernel32 = ctypes.windll.kernel32
    invalid_handle = ctypes.c_void_p(-1).value
    dev_path = port if port.startswith(r"\\.") else f"\\\\.\\{port}"
    handle = kernel32.CreateFileW(dev_path, 0x80000000, 0, None, 3, 0, None)
    if handle == invalid_handle or handle is None:
        err = ctypes.GetLastError()
        raise OSError(f"Failed to open {dev_path} (Win32 err={err})")

    chunks: list[bytes] = []
    try:
        dcb = _DCB()
        dcb.DCBlength = ctypes.sizeof(_DCB)
        if not kernel32.GetCommState(handle, ctypes.byref(dcb)):
            raise OSError(f"GetCommState failed (err={ctypes.GetLastError()})")
        dcb.BaudRate = baud
        dcb.ByteSize = 8
        dcb.Parity = 0
        dcb.StopBits = 0
        dcb.fBitFields = 0x0001  # fBinary=1
        if not kernel32.SetCommState(handle, ctypes.byref(dcb)):
            raise OSError(f"SetCommState failed (err={ctypes.GetLastError()})")

        timeouts = _COMMTIMEOUTS(50, 10, 200, 0, 0)
        kernel32.SetCommTimeouts(handle, ctypes.byref(timeouts))
        kernel32.PurgeComm(handle, 0x000F)

        read_buf = ctypes.create_string_buffer(1024)
        bytes_read = ctypes.c_uint32(0)
        deadline = time.monotonic() + duration_s
        while time.monotonic() < deadline:
            ok = kernel32.ReadFile(handle, read_buf, 1024, ctypes.byref(bytes_read), None)
            if ok and bytes_read.value > 0:
                chunks.append(read_buf.raw[: bytes_read.value])
    finally:
        kernel32.CloseHandle(handle)

    return b"".join(chunks).decode("utf-8", errors="replace").splitlines()


def parse_telemetry_log(lines: Iterable[str]) -> dict[str, Any]:
    """Parse captured COM14 serial lines against exact proj_cm33_ns/main.c printf formats."""
    telem_samples: list[dict[str, Any]] = []
    espeak_events: list[dict[str, Any]] = []
    radar_live: list[str] = []
    va_events: list[dict[str, Any]] = []
    tts_done: list[dict[str, Any]] = []
    faults: list[str] = []
    boot_count = 0

    for raw in lines:
        line = raw.strip()
        if not line:
            continue
        if RE_BOOT.search(line):
            boot_count += 1
        mf = RE_FAULTS.search(line)
        if mf:
            faults.append(line)
        mt = RE_TELEM.search(line)
        if mt:
            extras = " ".join(
                p for p in (mt.group("extra_mid"), mt.group("extra_tail")) if p
            ).strip()
            sample: dict[str, Any] = {
                "temp_c": float(mt.group("temp_c")),
                "press_hpa": float(mt.group("press_hpa")),
                "accel_g": float(mt.group("accel_g")),
                "mag_tot": float(mt.group("mag_tot")),
                "radar_mov": float(mt.group("radar_mov")) if mt.group("radar_mov") is not None else None,
                "radar_snr_db": float(mt.group("radar_snr_db")) if mt.group("radar_snr_db") is not None else None,
                "radar_speed_mps": float(mt.group("radar_speed_mps")) if mt.group("radar_speed_mps") is not None else None,
                "m33_pct": int(mt.group("m33_pct")),
                "m55_pct": int(mt.group("m55_pct")),
                "ble_status": mt.group("ble_status"),
                "ble_cnt": int(mt.group("ble_cnt")),
                "ble_rssi": int(mt.group("ble_rssi")) if mt.group("ble_rssi") is not None else None,
                "ble_dist": float(mt.group("ble_dist")) if mt.group("ble_dist") is not None else None,
            }
            if extras:
                m_aud = re.search(r"\bAI_AUD=(?P<cls>[A-Za-z0-9_]+):(?P<conf>\d+)%", extras)
                if m_aud:
                    sample["ai_aud_class"] = m_aud.group("cls")
                    sample["ai_aud_conf_pct"] = int(m_aud.group("conf"))
                m_warn = re.search(r"\bWARN=(?P<w>[A-Za-z0-9_]+)\b", extras)
                if m_warn:
                    sample["warn_level"] = m_warn.group("w")
                m_risk = re.search(r"\b(?:RISK|CONT)=(?P<r>\d+)%?", extras)
                if m_risk:
                    sample["risk_pct"] = int(m_risk.group("r"))
                m_fl = re.search(r"\bFL=(?P<fl>[A-Za-z0-9_]+)\b", extras)
                if m_fl:
                    sample["fl_mode"] = m_fl.group("fl")
                m_srv = re.search(r"\bSRV=(?P<srv>-?\d+)D?\b", extras)
                if m_srv:
                    sample["servo_deg"] = int(m_srv.group("srv"))
            telem_samples.append(sample)
        me = RE_ESPEAK.search(line)
        if me:
            espeak_events.append(
                {
                    "sr": int(me.group("sr")),
                    "voice": int(me.group("voice")),
                    "va_npu": int(me.group("va_npu")),
                    "va_err": int(me.group("va_err"), 16),
                }
            )
        mr = RE_RADAR_OK.search(line)
        if mr:
            radar_live.append(mr.group("chip_id"))
        mv = RE_VA.search(line)
        if mv:
            va_events.append(
                {"ev": int(mv.group("ev")), "intent": int(mv.group("intent")), "cmd": mv.group("cmd")}
            )
        mtd = RE_TTS_DONE.search(line)
        if mtd:
            tts_done.append(
                {
                    "played": int(mtd.group("played")),
                    "samples": int(mtd.group("samples")),
                    "peak": int(mtd.group("peak")),
                }
            )

    return {
        "telem_samples": telem_samples,
        "m33_pcts": [s["m33_pct"] for s in telem_samples],
        "m55_pcts": [s["m55_pct"] for s in telem_samples],
        "espeak_events": espeak_events,
        "radar_live": radar_live,
        "va_events": va_events,
        "tts_done": tts_done,
        "faults": faults,
        "boot_count": boot_count,
    }
