#!/usr/bin/env python3
"""Direct-from-C live SWD framebuffer capture for KEPLER-E84 (KIT_PSE84_AI).

Reads hud_fb_desc_t at 0x2633C000 via OpenOCD non-resetting SWD attachment,
dumps work_fb (320x240 RGB565), and encodes a 24-bit PNG using numpy + stdlib zlib.
"""

import argparse
from pathlib import Path
import struct
import subprocess
import sys
import tempfile
import time
import zlib

import numpy as np

OPENOCD_EXE = Path("E:/modustoobox/modustoolboxprogtools/openocd/bin/openocd.exe")
OPENOCD_SCRIPTS = Path("E:/modustoobox/modustoolboxprogtools/openocd/scripts")
HUD_FB_DESC_ADDR = 0x2633C000
HUD_FB_DESC_SIZE = 20
HUD_FB_MAGIC = 0x48554446  # "HUDF"


def run_openocd(tcl_cmds: list[str]) -> str:
    if not OPENOCD_EXE.exists():
        raise FileNotFoundError(f"openocd.exe not found at {OPENOCD_EXE}")
    script = (
        "source [find interface/kitprog3.cfg]; "
        "transport select swd; "
        "set ENABLE_CM55 0; "
        "set ENABLE_ACQUIRE 0; "
        "source [find target/infineon/pse84xgxs2.cfg]; "
        "init; "
        "targets cat1d.sys; "
        + " ".join(tcl_cmds)
        + " shutdown"
    )
    cmd = [
        str(OPENOCD_EXE),
        "-s",
        OPENOCD_SCRIPTS.as_posix(),
        "-c",
        script,
    ]
    res = subprocess.run(cmd, capture_output=True, text=True, timeout=15)
    if res.returncode != 0:
        raise RuntimeError(
            f"OpenOCD failed (rc={res.returncode}):\n{res.stdout}\n{res.stderr}"
        )
    return res.stdout + "\n" + res.stderr


def parse_desc(raw: bytes) -> dict:
    if len(raw) < HUD_FB_DESC_SIZE:
        raise ValueError(f"Short descriptor read: {len(raw)} bytes")
    magic, width, height, fmt, meta, work_fb_addr, frame_seq = struct.unpack(
        "<IHHHHII", raw[:HUD_FB_DESC_SIZE]
    )
    return {
        "magic": magic,
        "width": width,
        "height": height,
        "fmt": fmt,
        "meta": meta,
        "screen": meta & 0x0F,
        "detail_id": (meta >> 4) & 0x0F,
        "theme_id": (meta >> 8) & 0x0F,
        "work_fb_addr": work_fb_addr,
        "frame_seq": frame_seq,
    }


def read_desc(tmp_dir: Path) -> dict:
    desc_path = (tmp_dir / "desc.bin").as_posix()
    run_openocd([f"dump_image {desc_path} 0x{HUD_FB_DESC_ADDR:08x} {HUD_FB_DESC_SIZE};"])
    return parse_desc(Path(desc_path).read_bytes())


def png_chunk(chunk_type: bytes, data: bytes) -> bytes:
    crc = zlib.crc32(chunk_type + data) & 0xFFFFFFFF
    return struct.pack(">I", len(data)) + chunk_type + data + struct.pack(">I", crc)


def write_png_rgb888(out_path: Path, rgb: np.ndarray) -> None:
    height, width, channels = rgb.shape
    assert channels == 3
    raw_rows = b"".join(b"\x00" + rgb[y].tobytes() for y in range(height))
    compressed = zlib.compress(raw_rows, level=6)
    ihdr = struct.pack(">IIBBBBB", width, height, 8, 2, 0, 0, 0)
    png_bytes = (
        b"\x89PNG\r\n\x1a\n"
        + png_chunk(b"IHDR", ihdr)
        + png_chunk(b"IDAT", compressed)
        + png_chunk(b"IEND", b"")
    )
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_bytes(png_bytes)


def decode_rgb565(raw: bytes, width: int, height: int, fmt: int) -> np.ndarray:
    dtype = ">u2" if (fmt & 1) else "<u2"
    px = np.frombuffer(raw, dtype=dtype, count=width * height).reshape((height, width))
    r5 = (px >> 11) & 0x1F
    g6 = (px >> 5) & 0x3F
    b5 = px & 0x1F
    r = ((r5 << 3) | (r5 >> 2)).astype(np.uint8)
    g = ((g6 << 2) | (g6 >> 4)).astype(np.uint8)
    b = ((b5 << 3) | (b5 >> 2)).astype(np.uint8)
    return np.stack([r, g, b], axis=-1)


def capture_frame(out_path: Path, no_halt: bool = False) -> dict:
    sim_dir = Path(__file__).resolve().parent
    with tempfile.TemporaryDirectory(prefix="swd_cap_", dir=sim_dir) as td:
        tmp_dir = Path(td)
        desc0 = read_desc(tmp_dir)
        if desc0["magic"] != HUD_FB_MAGIC:
            raise RuntimeError(
                f"Invalid hud_fb_desc magic 0x{desc0['magic']:08X} (expected 0x{HUD_FB_MAGIC:08X})"
            )
        w = desc0["width"]
        h = desc0["height"]
        nbytes = w * h * 2
        addr = desc0["work_fb_addr"]

        desc_bin = (tmp_dir / "desc_cap.bin").as_posix()
        fb_bin = (tmp_dir / "work_fb.bin").as_posix()

        if not no_halt:
            run_openocd([
                "targets cat1d.cm33;",
                "halt;",
                "targets cat1d.sys;",
                f"dump_image {desc_bin} 0x{HUD_FB_DESC_ADDR:08x} {HUD_FB_DESC_SIZE};",
                f"dump_image {fb_bin} 0x{addr:08x} {nbytes};",
                "targets cat1d.cm33;",
                "resume;",
            ])
            desc = parse_desc(Path(desc_bin).read_bytes())
            raw_fb = Path(fb_bin).read_bytes()
        else:
            desc = desc0
            raw_fb = b""
            for _ in range(4):
                desc_after_bin = (tmp_dir / "desc_after.bin").as_posix()
                run_openocd([
                    f"dump_image {desc_bin} 0x{HUD_FB_DESC_ADDR:08x} {HUD_FB_DESC_SIZE};",
                    f"dump_image {fb_bin} 0x{addr:08x} {nbytes};",
                    f"dump_image {desc_after_bin} 0x{HUD_FB_DESC_ADDR:08x} {HUD_FB_DESC_SIZE};",
                ])
                d1 = parse_desc(Path(desc_bin).read_bytes())
                d2 = parse_desc(Path(desc_after_bin).read_bytes())
                if d1["frame_seq"] == d2["frame_seq"]:
                    desc = d1
                    raw_fb = Path(fb_bin).read_bytes()
                    break
            else:
                desc = d2
                raw_fb = Path(fb_bin).read_bytes()

        rgb = decode_rgb565(raw_fb, desc["width"], desc["height"], desc["fmt"])
        write_png_rgb888(out_path, rgb)
        return desc


def check_live() -> dict:
    sim_dir = Path(__file__).resolve().parent
    with tempfile.TemporaryDirectory(prefix="swd_chk_", dir=sim_dir) as td:
        tmp_dir = Path(td)
        d1 = read_desc(tmp_dir)
        if d1["magic"] != HUD_FB_MAGIC:
            raise RuntimeError(
                f"Invalid hud_fb_desc magic 0x{d1['magic']:08X} (expected 0x{HUD_FB_MAGIC:08X})"
            )
        time.sleep(0.25)
        d2 = read_desc(tmp_dir)
        if d2["frame_seq"] <= d1["frame_seq"]:
            raise RuntimeError(
                f"frame_seq did not advance ({d1['frame_seq']} -> {d2['frame_seq']})"
            )
        return d2


def main() -> int:
    parser = argparse.ArgumentParser(description="Capture KEPLER-E84 live work_fb via SWD")
    parser.add_argument("--out", type=Path, default=Path("sim/captures/live_frame.png"))
    parser.add_argument("--check-only", action="store_true")
    parser.add_argument("--no-halt", action="store_true")
    args = parser.parse_args()

    if args.check_only:
        d = check_live()
        print(
            f"SWD_OK magic=0x{d['magic']:08X} {d['width']}x{d['height']} fmt={d['fmt']} "
            f"work_fb=0x{d['work_fb_addr']:08X} screen={d['screen']} detail={d['detail_id']} "
            f"theme={d['theme_id']} frame_seq={d['frame_seq']}"
        )
        return 0

    d = capture_frame(args.out, no_halt=args.no_halt)
    print(
        f"CAPTURED {args.out} ({d['width']}x{d['height']} fmt={d['fmt']} "
        f"screen={d['screen']} detail={d['detail_id']} theme={d['theme_id']} frame_seq={d['frame_seq']})"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
