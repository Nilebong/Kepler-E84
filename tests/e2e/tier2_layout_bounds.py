"""Tier 2 — Boundary, Layout, Geometry & Corner-Case verification.

Opaque-box pixel assertions on 320x240 RGB888 frames:
- T2.1 Frame & endianness sanity
- T2.2 Panel ROI occupancy across SCR_MAIN, SCR_SENSORS, SCR_DETAIL (incl. 88x84 orb well)
- T2.3 1px screen border clipping & 2px vertical/footer gutter purity
- T2.4 Header vs KPI/range 1D horizontal & vertical non-collision (>=3px gap)
- T2.5 >=20% upper graph headroom on waveform wells
- T2.6 Offline / NO CONN warm badge check & zero horizontal trace when offline
- T2.7 Corner-case range checks (flat_zero, flat_high, all_negative, extreme_span, pct_0, pct_100)
"""

from __future__ import annotations

import math
from pathlib import Path
from typing import Any, Optional

import numpy as np

from e2e_common import (
    CheckResult,
    HUD_H,
    HUD_W,
    load_frame,
    modal_color,
    rgb_luma,
)

# Canonical SCR_MAIN ROIs (x, y, w, h)
MAIN_ROIS: dict[str, tuple[int, int, int, int]] = {
    "top_bar": (2, 2, 316, 20),
    "wave_card": (4, 24, 108, 96),
    "sensor_menu": (4, 122, 108, 42),
    "scan_btn": (4, 166, 52, 50),
    "mute_btn": (60, 166, 52, 50),
    "orb_well": (120, 36, 88, 84),
    "imu_gauge": (116, 132, 46, 84),
    "env_gauge": (166, 132, 46, 84),
    "wave_q0": (216, 24, 50, 36),
    "wave_q1": (266, 24, 50, 36),
    "wave_q2": (216, 60, 50, 36),
    "wave_q3": (266, 60, 50, 36),
    "atmos_rf": (216, 96, 100, 54),
    "sys_load": (216, 150, 100, 66),
    "footer": (4, 219, 312, 19),
}

MAIN_WAVE_CARD = (4, 24, 108, 96)
DETAIL_GRAPH_DEFAULT = (4, 28, 312, 100)


def analyze_frame_base(rgb: np.ndarray) -> dict[str, Any]:
    # Sample outer 2px perimeter for true canvas background so large dark panels don't eclipse bg
    margin_px = np.concatenate(
        [
            rgb[:2, :, :].reshape(-1, 3),
            rgb[-2:, :, :].reshape(-1, 3),
            rgb[:, :2, :].reshape(-1, 3),
            rgb[:, -2:, :].reshape(-1, 3),
        ],
        axis=0,
    )
    bg = modal_color(margin_px.reshape(1, -1, 3))
    bg_luma = float(rgb_luma(bg))
    diff = np.max(np.abs(rgb.astype(np.int16) - bg.astype(np.int16)), axis=-1)
    fg_mask = diff > 20
    luma = rgb_luma(rgb)
    bright_mask = luma > 70.0
    return {
        "bg": bg,
        "bg_luma": bg_luma,
        "fg_mask": fg_mask,
        "luma": luma,
        "bright_mask": bright_mask,
    }


def _discover_frames(capture_dir: Path, endian: str = "auto") -> dict[str, np.ndarray]:
    """Load 320x240 frames keyed by stem from capture_dir."""
    frames: dict[str, np.ndarray] = {}
    if not capture_dir.exists():
        return frames
    for fp in sorted(capture_dir.rglob("*")):
        if not fp.is_file():
            continue
        if "rubric_pack" in fp.parts or "zoom_crops" in fp.parts:
            continue
        if fp.suffix.lower() not in (".png", ".bin", ".rgb565"):
            continue
        if "orb_fb" in fp.name or "contact_sheet" in fp.name:
            continue
        try:
            arr = load_frame(fp, endian=endian)
            if arr.shape == (HUD_H, HUD_W, 3):
                frames[fp.stem.lower()] = arr
        except Exception:
            continue
    return frames


def _classify_frames(frames: dict[str, np.ndarray]) -> dict[str, list[tuple[str, np.ndarray]]]:
    groups: dict[str, list[tuple[str, np.ndarray]]] = {
        "all": list(frames.items()),
        "main": [],
        "sensors": [],
        "detail": [],
        "offline": [],
        "corners": [],
    }
    corner_keys = ("flat_zero", "flat_high", "all_negative", "extreme_span", "pct_0", "pct_100")
    detail_keys = ("detail", "radar", "imu", "env", "mag", "mic", "wifi", "ble")

    for name, arr in frames.items():
        if any(ck in name for ck in corner_keys):
            groups["corners"].append((name, arr))
            continue
        if "offline" in name or "noconn" in name or "no_conn" in name:
            groups["offline"].append((name, arr))
            continue
        if "sensors" in name or name.endswith("_list"):
            groups["sensors"].append((name, arr))
        elif any(dk in name for dk in detail_keys):
            groups["detail"].append((name, arr))
        elif "main" in name or "theme" in name or "wave" in name:
            groups["main"].append((name, arr))
    return groups


# ---------------------------------------------------------------------------
# Individual Check Functions (callable directly by self-tests and Tier 2)
# ---------------------------------------------------------------------------

def check_t2_1_frame_sanity(named_frames: list[tuple[str, np.ndarray]]) -> CheckResult:
    if not named_frames:
        return CheckResult("Tier 2", "T2.1", "Frame & Endianness Sanity", "SKIP", "No 320x240 frames available")

    failures: list[str] = []
    for name, rgb in named_frames:
        if rgb.shape != (HUD_H, HUD_W, 3):
            failures.append(f"{name}: shape {rgb.shape} != (240, 320, 3)")
            continue
        base = analyze_frame_base(rgb)
        packed = (
            (rgb[:, :, 0].astype(np.uint32) << 16)
            | (rgb[:, :, 1].astype(np.uint32) << 8)
            | rgb[:, :, 2].astype(np.uint32)
        )
        uniq = int(np.unique(packed).size)
        fg_ratio = float(np.mean(base["fg_mask"]))
        if uniq < 4:
            failures.append(f"{name}: unique_colors={uniq} < 4")
        elif base["bg_luma"] >= 45.0:
            failures.append(f"{name}: bg_luma={base['bg_luma']:.1f} >= 45 (possible RGB565 byte-swap)")
        elif not (0.05 <= fg_ratio <= 0.92):
            failures.append(f"{name}: fg_ratio={fg_ratio:.2%} outside [5%, 92%]")

    if failures:
        return CheckResult("Tier 2", "T2.1", "Frame & Endianness Sanity", "FAIL", "; ".join(failures[:4]))
    return CheckResult(
        "Tier 2",
        "T2.1",
        "Frame & Endianness Sanity",
        "PASS",
        f"All {len(named_frames)} frames passed (240,320,3), >=4 colors, dark bg <45, 5%..92% fg",
    )


def check_t2_2_panel_occupancy(
    main_frames: list[tuple[str, np.ndarray]],
    sensor_frames: list[tuple[str, np.ndarray]],
    detail_frames: list[tuple[str, np.ndarray]],
) -> CheckResult:
    if not (main_frames or sensor_frames or detail_frames):
        return CheckResult("Tier 2", "T2.2", "Panel ROI Occupancy & Orb Well", "SKIP", "No classified screen frames")

    failures: list[str] = []

    for name, rgb in main_frames:
        base = analyze_frame_base(rgb)
        for roi_name, (x, y, w, h) in MAIN_ROIS.items():
            sub_fg = base["fg_mask"][y : y + h, x : x + w]
            sub_luma = base["luma"][y : y + h, x : x + w]
            fg_ratio = float(np.mean(sub_fg))
            luma_std = float(np.std(sub_luma))
            if fg_ratio < 0.03 or luma_std < 5.0:
                failures.append(f"{name}[{roi_name}]: fg={fg_ratio:.2%}, std={luma_std:.1f}")
            if roi_name == "orb_well":
                bright_px = int(np.sum(base["bright_mask"][y : y + h, x : x + w]))
                dark_neg = float(np.mean(sub_luma < 45.0))
                if bright_px < 80 or dark_neg < 0.25:
                    failures.append(
                        f"{name}[orb_well]: bright_px={bright_px} (<80) or dark_neg={dark_neg:.2%} (<25%)"
                    )

    for name, rgb in sensor_frames:
        base = analyze_frame_base(rgb)
        rois: dict[str, tuple[int, int, int, int]] = {"top_bar": (2, 2, 316, 24), "vol": (162, 174, 152, 44)}
        for idx in range(7):
            col = idx // 4
            row = idx % 4
            rois[f"card_{idx}"] = (6 + col * 156, 30 + row * 48, 150, 44)
        for rname, (x, y, w, h) in rois.items():
            fg_r = float(np.mean(base["fg_mask"][y : y + h, x : x + w]))
            l_std = float(np.std(base["luma"][y : y + h, x : x + w]))
            if fg_r < 0.03 or l_std < 5.0:
                failures.append(f"{name}[{rname}]: fg={fg_r:.2%}, std={l_std:.1f}")

    for name, rgb in detail_frames:
        base = analyze_frame_base(rgb)
        for rname, (x, y, w, h) in {
            "top_bar": (2, 2, 316, 24),
            "body": (4, 28, 312, 190),
            "footer": (4, 219, 312, 19),
        }.items():
            fg_r = float(np.mean(base["fg_mask"][y : y + h, x : x + w]))
            l_std = float(np.std(base["luma"][y : y + h, x : x + w]))
            if fg_r < 0.03 or l_std < 5.0:
                failures.append(f"{name}[{rname}]: fg={fg_r:.2%}, std={l_std:.1f}")

    if failures:
        return CheckResult("Tier 2", "T2.2", "Panel ROI Occupancy & Orb Well", "FAIL", "; ".join(failures[:4]))
    checked = len(main_frames) + len(sensor_frames) + len(detail_frames)
    return CheckResult(
        "Tier 2",
        "T2.2",
        "Panel ROI Occupancy & Orb Well",
        "PASS",
        f"Verified panel ROIs and 88x84 orb well across {checked} screen frames",
    )


def check_t2_3_border_and_gutters(
    all_frames: list[tuple[str, np.ndarray]],
    main_frames: list[tuple[str, np.ndarray]],
) -> CheckResult:
    if not all_frames:
        return CheckResult("Tier 2", "T2.3", "Border Clipping & Gutter Purity", "SKIP", "No frames to inspect")

    failures: list[str] = []
    for name, rgb in all_frames:
        base = analyze_frame_base(rgb)
        fg = base["fg_mask"]
        # 1px outer perimeter (avoid double-counting corners)
        perim = np.zeros_like(fg, dtype=bool)
        perim[0, :] = True
        perim[-1, :] = True
        perim[:, 0] = True
        perim[:, -1] = True
        clip_px = int(np.sum(fg & perim))
        if clip_px > 2:
            failures.append(f"{name}: outer 1px border clip count={clip_px} (>2)")

    for name, rgb in main_frames:
        base = analyze_frame_base(rgb)
        fg = base["fg_mask"]
        gutters = {
            "v_left": fg[26:215, 113:116],
            "v_right": fg[26:215, 213:216],
            "h_footer": fg[216:219, 4:316],
        }
        for gname, gmask in gutters.items():
            purity = 1.0 - float(np.mean(gmask))
            if purity < 0.98:
                failures.append(f"{name}[{gname}]: bg purity={purity:.2%} (<98%)")

    if failures:
        return CheckResult("Tier 2", "T2.3", "Border Clipping & Gutter Purity", "FAIL", "; ".join(failures[:4]))
    return CheckResult(
        "Tier 2",
        "T2.3",
        "Border Clipping & Gutter Purity",
        "PASS",
        f"Verified zero 1px border clipping across {len(all_frames)} frames and >=98% gutter purity",
    )


def _check_single_header_non_collision(rgb: np.ndarray, card_rect: tuple[int, int, int, int]) -> tuple[bool, str]:
    cx, cy, cw, ch = card_rect
    bg = modal_color(rgb)
    well = rgb[cy + 14 : cy + ch - 3, cx + 3 : cx + cw - 3]
    panel = modal_color(well) if well.size else bg

    hdr_y0 = cy + 2
    hdr_y1 = cy + 12
    ix0 = cx + 3
    ix1 = cx + cw - 3
    hdr = rgb[hdr_y0:hdr_y1, ix0:ix1]
    if hdr.size == 0:
        return False, "empty header ROI"

    dist_bg = np.max(np.abs(hdr.astype(np.int16) - bg.astype(np.int16)), axis=-1)
    dist_panel = np.max(np.abs(hdr.astype(np.int16) - panel.astype(np.int16)), axis=-1)
    active = (dist_bg > 22) & (dist_panel > 22)

    col_on = np.any(active, axis=0).astype(np.uint8)
    if not np.any(col_on):
        return False, "no active pixels in header row"

    # Detect colliding/overlapping glyphs: unbridged horizontal run >= 7px that is NOT a solid L-tab/pill
    w = len(col_on)
    i = 0
    while i < w:
        if col_on[i]:
            j = i
            while j < w and col_on[j]:
                j += 1
            run_w = j - i
            if run_w >= 7:
                patch = hdr[:, i:j]
                patch_act = active[:, i:j]
                row_fill = float(np.mean(patch_act))
                # A solid L-tab/pill fills >=75% of the header height; overlapping text is sparser (<70%)
                if row_fill < 0.75:
                    return False, f"overlapping header glyphs detected (unbridged run {run_w}px, fill={row_fill:.0%})"
            i = j
        else:
            i += 1

    # Bridge <=2px gaps (intra-word glyph spacing); >=3px gap splits left title from right KPI
    bridged = col_on.copy()
    i = 0
    while i < w:
        if bridged[i] == 0:
            j = i
            while j < w and bridged[j] == 0:
                j += 1
            if i > 0 and j < w and (j - i) <= 2:
                bridged[i:j] = 1
            i = j
        else:
            i += 1

    clusters: list[tuple[int, int]] = []
    in_c = False
    c_start = 0
    for x in range(w):
        if bridged[x] and not in_c:
            in_c = True
            c_start = x
        elif not bridged[x] and in_c:
            in_c = False
            clusters.append((c_start, x - 1))
    if in_c:
        clusters.append((c_start, w - 1))

    if len(clusters) == 1:
        span = clusters[0][1] - clusters[0][0] + 1
        if span > 0.60 * w:
            return False, f"header text merged into single blob ({span}/{w} px > 60%)"
    elif len(clusters) >= 2:
        max_span = max(c[1] - c[0] + 1 for c in clusters)
        if max_span > 0.60 * w:
            return False, f"header cluster oversized ({max_span}/{w} px > 60%, likely collision)"
        # Look for a >=3px gap separating substantial left & right clusters (not around 1-2px punctuation)
        valid_gaps = []
        for k in range(len(clusters) - 1):
            g_start = clusters[k][1] + 1
            g_end = clusters[k + 1][0] - 1
            gap = g_end - g_start + 1
            gap_mid = 0.5 * (g_start + g_end)
            left_w = clusters[k][1] - clusters[k][0] + 1
            right_w = clusters[k + 1][1] - clusters[k + 1][0] + 1
            if gap >= 3 and (0.25 * w <= gap_mid <= 0.85 * w) and (left_w >= 3 and right_w >= 3):
                valid_gaps.append(gap)
        total_span = clusters[-1][1] - clusters[0][0] + 1
        if total_span > 0.60 * w and not valid_gaps:
            return False, f"no >=3px separation gap between left header and right KPI (span={total_span}/{w}px)"

    # Vertical clearance: find lowest bright header row in cy+2..cy+12, require >=1 clear row before well trace
    hdr_ext = rgb[cy + 2 : cy + 16, ix0:ix1]
    luma_ext = rgb_luma(hdr_ext)
    dist_p_ext = np.max(np.abs(hdr_ext.astype(np.int16) - panel.astype(np.int16)), axis=-1)
    bright_rows = np.any((luma_ext > 75.0) & (dist_p_ext > 40), axis=1)
    # Rows 0..9 are header rows (cy+2..cy+11); row 10+ are boundary/well top (cy+12..cy+15)
    hdr_active_rows = np.where(bright_rows[:10])[0]
    if hdr_active_rows.size > 0:
        last_hdr_row = int(hdr_active_rows[-1])
        # Must have at least 1 clean row after last_hdr_row within rows 0..11
        has_gap_row = any(not bright_rows[r] for r in range(last_hdr_row + 1, min(len(bright_rows), 13)))
        if not has_gap_row:
            return False, "zero vertical clearance between header text and well border/trace"

    return True, "ok"


def check_t2_4_header_non_collision(
    graph_frames: list[tuple[str, np.ndarray, tuple[int, int, int, int]]],
) -> CheckResult:
    if not graph_frames:
        return CheckResult("Tier 2", "T2.4", "Header vs KPI/Range Non-Collision", "SKIP", "No graph frames available")

    failures: list[str] = []
    for name, rgb, rect in graph_frames:
        ok, msg = _check_single_header_non_collision(rgb, rect)
        if not ok:
            failures.append(f"{name}: {msg}")

    if failures:
        return CheckResult("Tier 2", "T2.4", "Header vs KPI/Range Non-Collision", "FAIL", "; ".join(failures[:4]))
    return CheckResult(
        "Tier 2",
        "T2.4",
        "Header vs KPI/Range Non-Collision",
        "PASS",
        f"Verified >=3px horizontal separation and vertical clearance on {len(graph_frames)} graph cards",
    )


def _locate_trace_in_well(rgb: np.ndarray, card_rect: tuple[int, int, int, int]) -> tuple[np.ndarray, int, int, int, int]:
    cx, cy, cw, ch = card_rect
    gx0 = cx + 3
    gy0 = cy + 14
    gw = cw - 6
    gh = ch - 17
    well = rgb[gy0 : gy0 + gh, gx0 : gx0 + gw]
    panel = modal_color(well)
    luma = rgb_luma(well)
    dist_panel = np.max(np.abs(well.astype(np.int16) - panel.astype(np.int16)), axis=-1)

    # Identify horizontal grid rows (>=60% pixels non-panel & dim/uniform)
    grid_cand = (dist_panel > 8) & (luma <= 85.0)
    row_cov = np.mean(grid_cand, axis=1)
    grid_rows = row_cov >= 0.60

    trace_mask = (dist_panel > 65) & (luma > 70.0)
    trace_mask[grid_rows, :] = False
    # Exclude 1px inner edges and optional 14px left/right tick-label margin on wide graphs
    trace_mask[0, :] = False
    trace_mask[-1, :] = False
    trace_mask[:, 0] = False
    trace_mask[:, -1] = False
    if gw >= 140:
        trace_mask[:, :14] = False
        trace_mask[:, -14:] = False

    return trace_mask, gx0, gy0, gw, gh


def check_t2_5_graph_headroom(
    graph_frames: list[tuple[str, np.ndarray, tuple[int, int, int, int]]],
) -> CheckResult:
    if not graph_frames:
        return CheckResult("Tier 2", "T2.5", ">=20% Upper Graph Headroom", "SKIP", "No graph frames available")

    failures: list[str] = []
    min_headroom_seen = 1.0
    for name, rgb, rect in graph_frames:
        trace_mask, _gx0, _gy0, _gw, gh = _locate_trace_in_well(rgb, rect)
        ys, _xs = np.where(trace_mask)
        if ys.size == 0:
            failures.append(f"{name}: no bright waveform trace pixels detected in plot well")
            continue
        y_min = int(np.min(ys))
        y_max = int(np.max(ys))
        req_pad = math.floor(0.20 * gh) - 1
        headroom_pct = y_min / float(gh)
        min_headroom_seen = min(min_headroom_seen, headroom_pct)
        if y_min < req_pad:
            failures.append(f"{name}: upper headroom {y_min}/{gh}px ({headroom_pct:.1%}) < 20% (need >= {req_pad}px)")
        if y_max > gh - 1:
            failures.append(f"{name}: trace exceeds bottom well bound ({y_max} > {gh - 1})")

    if failures:
        return CheckResult("Tier 2", "T2.5", ">=20% Upper Graph Headroom", "FAIL", "; ".join(failures[:4]))
    return CheckResult(
        "Tier 2",
        "T2.5",
        ">=20% Upper Graph Headroom",
        "PASS",
        f"All {len(graph_frames)} graph wells maintain >=20% top headroom (min observed {min_headroom_seen:.1%})",
        {"min_headroom_pct": round(min_headroom_seen * 100.0, 2)},
    )


def check_t2_6_offline_badges(
    offline_frames: list[tuple[str, np.ndarray]],
    wave_card_rect: tuple[int, int, int, int] = MAIN_WAVE_CARD,
) -> CheckResult:
    if not offline_frames:
        return CheckResult("Tier 2", "T2.6", "Offline / NO CONN Badge & Zero Trace", "SKIP", "No offline frames provided")

    failures: list[str] = []
    for name, rgb in offline_frames:
        r = rgb[:, :, 0].astype(np.int16)
        g = rgb[:, :, 1].astype(np.int16)
        b = rgb[:, :, 2].astype(np.int16)
        warm_mask = (r > g + 40) | ((r > 160) & (b < 90))
        warm_count = int(np.sum(warm_mask))
        if warm_count < 20:
            failures.append(f"{name}: warm NO CONN/danger badge pixels={warm_count} (<20)")

        # Check wave card well (if main/detail offline) has no horizontal spanning waveform trace
        if "sensors" not in name:
            rect = wave_card_rect if ("main" in name or "wave" in name) else DETAIL_GRAPH_DEFAULT
            trace_mask, _gx0, _gy0, gw, _gh = _locate_trace_in_well(rgb, rect)
            # Remove warm badge pixels from trace check
            wy0 = rect[1] + 14
            wx0 = rect[0] + 3
            warm_sub = warm_mask[wy0 : wy0 + trace_mask.shape[0], wx0 : wx0 + trace_mask.shape[1]]
            non_badge_trace = trace_mask & (~warm_sub)
            x_cov = float(np.mean(np.any(non_badge_trace, axis=0)))
            if x_cov >= 0.55:
                failures.append(f"{name}: horizontal waveform trace present while offline (x_cov={x_cov:.1%})")

    if failures:
        return CheckResult("Tier 2", "T2.6", "Offline / NO CONN Badge & Zero Trace", "FAIL", "; ".join(failures[:4]))
    return CheckResult(
        "Tier 2",
        "T2.6",
        "Offline / NO CONN Badge & Zero Trace",
        "PASS",
        f"Verified warm NO CONN badges and zero fake traces across {len(offline_frames)} offline frames",
    )


def check_t2_7_corner_cases(
    corner_frames: list[tuple[str, np.ndarray]],
    card_rect: tuple[int, int, int, int] = MAIN_WAVE_CARD,
) -> CheckResult:
    if not corner_frames:
        return CheckResult("Tier 2", "T2.7", "Corner-Case Range Rendering", "SKIP", "No corner-case frames provided")

    failures: list[str] = []
    pct0_lit: Optional[int] = None
    pct100_lit: Optional[int] = None

    for name, rgb in corner_frames:
        # Border clip check on all corner frames
        base = analyze_frame_base(rgb)
        perim = np.zeros_like(base["fg_mask"], dtype=bool)
        perim[0, :] = perim[-1, :] = perim[:, 0] = perim[:, -1] = True
        if int(np.sum(base["fg_mask"] & perim)) > 2:
            failures.append(f"{name}: border clip detected")

        if any(k in name for k in ("flat_zero", "flat_high", "all_negative", "extreme_span")):
            trace_mask, _gx0, _gy0, _gw, gh = _locate_trace_in_well(rgb, card_rect)
            ys, _xs = np.where(trace_mask)
            if ys.size == 0:
                failures.append(f"{name}: no trace rendered in plot well")
                continue
            y_min = int(np.min(ys))
            req_pad = math.floor(0.20 * gh) - 1
            if y_min < req_pad:
                failures.append(f"{name}: headroom {y_min}/{gh} < 20%")
            if "flat_zero" in name or "flat_high" in name:
                y_mean = float(np.mean(ys))
                y_span = int(np.max(ys)) - y_min
                if not (0.20 * gh <= y_mean <= 0.80 * gh) or y_span > 8:
                    failures.append(f"{name}: flat series y_mean={y_mean:.1f}/{gh}, span={y_span}px")

        if "pct_0" in name or "pct_100" in name:
            # Inspect Sys Load 10-block bar track area (x=248..312, y=166..212)
            bar_roi = rgb[166:212, 248:312]
            bar_luma = rgb_luma(bar_roi)
            lit = int(np.sum(bar_luma > 85.0))
            if "pct_0" in name:
                pct0_lit = lit
                if lit > 60:
                    failures.append(f"{name}: pct_0 bar region still shows {lit} lit pixels (>60)")
            else:
                pct100_lit = lit
                if lit < 80:
                    failures.append(f"{name}: pct_100 bar region has only {lit} lit pixels (<80)")

    if pct0_lit is not None and pct100_lit is not None and pct100_lit <= pct0_lit + 40:
        failures.append(f"pct_100 ({pct100_lit}) not meaningfully brighter than pct_0 ({pct0_lit})")

    if failures:
        return CheckResult("Tier 2", "T2.7", "Corner-Case Range Rendering", "FAIL", "; ".join(failures[:4]))
    return CheckResult(
        "Tier 2",
        "T2.7",
        "Corner-Case Range Rendering",
        "PASS",
        f"Verified {len(corner_frames)} corner-case range & bar/gauge frames",
    )


def run_tier2(
    capture_dir: Optional[Path] = None,
    endian: str = "auto",
    strict: bool = False,
) -> list[CheckResult]:
    if capture_dir is None or not capture_dir.exists():
        status = "FAIL" if strict else "SKIP"
        msg = "No --capture-dir provided for Tier 2 pixel geometry checks"
        return [
            CheckResult("Tier 2", "T2.1", "Frame & Endianness Sanity", status, msg),
            CheckResult("Tier 2", "T2.2", "Panel ROI Occupancy & Orb Well", status, msg),
            CheckResult("Tier 2", "T2.3", "Border Clipping & Gutter Purity", status, msg),
            CheckResult("Tier 2", "T2.4", "Header vs KPI/Range Non-Collision", status, msg),
            CheckResult("Tier 2", "T2.5", ">=20% Upper Graph Headroom", status, msg),
            CheckResult("Tier 2", "T2.6", "Offline / NO CONN Badge & Zero Trace", status, msg),
            CheckResult("Tier 2", "T2.7", "Corner-Case Range Rendering", status, msg),
        ]

    frames = _discover_frames(capture_dir, endian=endian)
    groups = _classify_frames(frames)

    graph_targets: list[tuple[str, np.ndarray, tuple[int, int, int, int]]] = []
    for name, arr in groups["main"]:
        graph_targets.append((name, arr, MAIN_WAVE_CARD))
    for name, arr in groups["detail"]:
        if any(k in name for k in ("imu", "radar", "wifi", "ble")):
            graph_targets.append((name, arr, DETAIL_GRAPH_DEFAULT))

    results = [
        check_t2_1_frame_sanity(groups["all"]),
        check_t2_2_panel_occupancy(groups["main"], groups["sensors"], groups["detail"]),
        check_t2_3_border_and_gutters(groups["all"], groups["main"]),
        check_t2_4_header_non_collision(graph_targets),
        check_t2_5_graph_headroom(graph_targets),
        check_t2_6_offline_badges(groups["offline"]),
        check_t2_7_corner_cases(groups["corners"]),
    ]

    if strict:
        for r in results:
            if r.status == "SKIP":
                r.status = "FAIL"
                r.detail = f"[strict] {r.detail}"
    return results
