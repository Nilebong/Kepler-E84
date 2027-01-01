"""Tier 3 — Cross-Feature & Touch Coverage verification.

Checks:
- T3.1: 3-theme palette differentiation (Matrix Green, Neon Synth, Containment Amber)
- T3.2: 9-screen (+ optional SCR_FLASHLIGHT) & 4-wave-source distinctiveness + domain-widget ROIs
        (SENS_RADAR polar scope, SENS_MIC 11-band EQ, SENS_MAG compass, SENS_ENV 3-card hero)
- T3.3: proj_cm33_ns/main.c touch hitbox parser, bounds, zero overlap, required hitboxes
        (SCR_MAIN SPEC.md §3.2 FL/MUTE/PATH MAP/SCAN/SENSOR MENU/SET/THEME/wave_2x2,
         SCR_SENSORS, SCR_DETAIL < PREV / NEXT >, SCR_FLASHLIGHT), and visual centroid alignment
"""

from __future__ import annotations

import math
import re
from pathlib import Path
from typing import Any, Optional

import numpy as np

from e2e_common import (
    CheckResult,
    HUD_H,
    HUD_W,
    REPO_ROOT,
    load_frame,
    modal_color,
    rgb_luma,
    strip_c_comments,
)
from tier2_layout_bounds import analyze_frame_base


# ---------------------------------------------------------------------------
# Helpers
# ---------------------------------------------------------------------------

SCREEN_KEYS = (
    "scr_main",
    "scr_sensors",
    "sens_radar",
    "sens_imu",
    "sens_env",
    "sens_mag",
    "sens_mic",
    "sens_wifi",
    "sens_ble",
)


def _discover_named_pngs(capture_dir: Path, endian: str = "auto") -> dict[str, np.ndarray]:
    out: dict[str, np.ndarray] = {}
    if not capture_dir.exists():
        return out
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
                out[fp.stem.lower()] = arr
        except Exception:
            continue
    return out


def _diff_stats(a: np.ndarray, b: np.ndarray, thresh: int = 15) -> tuple[float, float]:
    delta = np.abs(a.astype(np.int16) - b.astype(np.int16))
    pct_diff = float(np.mean(np.max(delta, axis=-1) > thresh))
    mean_delta = float(np.mean(delta))
    return pct_diff, mean_delta


def _quadrant_fg_counts(fg_mask: np.ndarray, rect: tuple[int, int, int, int]) -> list[int]:
    x, y, w, h = rect
    sub = fg_mask[y : y + h, x : x + w]
    mh, mw = sub.shape[0] // 2, sub.shape[1] // 2
    return [
        int(np.sum(sub[:mh, :mw])),
        int(np.sum(sub[:mh, mw:])),
        int(np.sum(sub[mh:, :mw])),
        int(np.sum(sub[mh:, mw:])),
    ]


# ---------------------------------------------------------------------------
# T3.1: 3-Theme Palette Differentiation
# ---------------------------------------------------------------------------

def check_t3_1_themes(theme_frames: dict[int, np.ndarray]) -> CheckResult:
    if not all(tid in theme_frames for tid in (0, 1, 2)):
        have = sorted(theme_frames.keys())
        return CheckResult(
            "Tier 3",
            "T3.1",
            "3-Theme Palette Differentiation",
            "SKIP",
            f"Need theme 0, 1, 2 captures (found: {have})",
        )

    failures: list[str] = []
    for a_id, b_id in ((0, 1), (1, 2), (0, 2)):
        pct_all, _ = _diff_stats(theme_frames[a_id], theme_frames[b_id], thresh=4)
        fg_a = analyze_frame_base(theme_frames[a_id])["fg_mask"]
        fg_b = analyze_frame_base(theme_frames[b_id])["fg_mask"]
        fg_union = fg_a | fg_b
        delta = np.max(
            np.abs(theme_frames[a_id].astype(np.int16) - theme_frames[b_id].astype(np.int16)),
            axis=-1,
        )
        fg_pct_diff = float(np.mean(delta[fg_union] > 25)) if np.any(fg_union) else 0.0
        if pct_all < 0.25 or fg_pct_diff < 0.60:
            failures.append(
                f"T{a_id} vs T{b_id}: palette_diff={pct_all:.1%} (<25%) or fg_diff={fg_pct_diff:.1%} (<60%)"
            )

    for tid in (0, 1, 2):
        rgb = theme_frames[tid]
        # Sample canvas/gutter bg from outer 2px margin so large dark panels don't eclipse canvas bg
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
        well = rgb[38:116, 7:109]
        panel = modal_color(well)
        bg_panel_dist = float(np.linalg.norm(bg.astype(np.float32) - panel.astype(np.float32)))
        if bg_panel_dist < 4.0:
            failures.append(f"T{tid}: bg vs panel distance={bg_panel_dist:.1f} (<4.0)")

        luma = rgb_luma(rgb)
        bright_px = rgb[luma > 90.0]
        if bright_px.shape[0] < 80:
            failures.append(f"T{tid}: insufficient bright pixels ({bright_px.shape[0]} < 80)")
            continue

        r = bright_px[:, 0].astype(np.int16)
        g = bright_px[:, 1].astype(np.int16)
        b = bright_px[:, 2].astype(np.int16)

        if tid == 0:
            med_r, med_g, med_b = float(np.median(r)), float(np.median(g)), float(np.median(b))
            if not (med_g > med_r and med_g > med_b):
                failures.append(f"T0 Matrix Green chromatic fail: median RGB=({med_r:.0f},{med_g:.0f},{med_b:.0f})")
        elif tid == 1:
            cyan = int(np.sum((g > 120) & (b > 120) & (r < 90)))
            magenta = int(np.sum((r > 120) & (b > 120) & (g < 90)))
            if cyan < 40 and magenta < 40:
                failures.append(f"T1 Neon Synth lacks cyan/magenta bright accents (cyan={cyan}, mag={magenta})")
        elif tid == 2:
            amber = int(np.sum((r > 140) & (g > 90) & (b < 90)))
            ice = int(np.sum((b > 140) & (g > 120)))
            if amber < 40 and ice < 40:
                failures.append(f"T2 Containment Amber lacks gold/ice-cyan bright accents (amber={amber}, ice={ice})")

        # >= 2 distinct bright accent clusters
        quant = (bright_px >> 4) << 4
        vals, counts = np.unique(quant, axis=0, return_counts=True)
        major = vals[counts >= 30]
        has_two_accents = False
        for i in range(len(major)):
            for j in range(i + 1, len(major)):
                if float(np.linalg.norm(major[i].astype(np.float32) - major[j].astype(np.float32))) >= 35.0:
                    has_two_accents = True
                    break
            if has_two_accents:
                break
        if not has_two_accents:
            failures.append(f"T{tid}: fewer than 2 distinct bright accent clusters")

    if failures:
        return CheckResult("Tier 3", "T3.1", "3-Theme Palette Differentiation", "FAIL", "; ".join(failures[:4]))
    return CheckResult(
        "Tier 3",
        "T3.1",
        "3-Theme Palette Differentiation",
        "PASS",
        "All 3 themes (Matrix Green, Neon Synth, Containment Amber) differ >=25% and pass chromatic & accent checks",
    )


# ---------------------------------------------------------------------------
# T3.2: 9-Screen & 4-Wave-Source Distinctiveness + Domain Widgets
# ---------------------------------------------------------------------------

def check_t3_2_screens_and_widgets(
    screen_frames: dict[str, np.ndarray],
    wave_frames: dict[int, np.ndarray],
) -> CheckResult:
    if not screen_frames and not wave_frames:
        return CheckResult(
            "Tier 3",
            "T3.2",
            "9-Screen, 4-Wave & Domain-Widget Checks",
            "SKIP",
            "No screen/wave captures available",
        )

    failures: list[str] = []

    missing_screens = [k for k in SCREEN_KEYS if k not in screen_frames]
    if missing_screens:
        failures.append(f"Missing screens for 9-screen check: {', '.join(missing_screens)}")
    else:
        keys = list(SCREEN_KEYS)
        min_pair = 1.0
        for i in range(len(keys)):
            for j in range(i + 1, len(keys)):
                pct, _ = _diff_stats(screen_frames[keys[i]], screen_frames[keys[j]])
                min_pair = min(min_pair, pct)
                if pct < 0.08:
                    failures.append(f"{keys[i]} vs {keys[j]} diff={pct:.1%} (<8%)")

    # Domain-widget ROIs
    if "sens_radar" in screen_frames:
        fg = analyze_frame_base(screen_frames["sens_radar"])["fg_mask"]
        qcounts = _quadrant_fg_counts(fg, (6, 28, 144, 202))
        if min(qcounts) < 20:
            failures.append(f"SENS_RADAR polar scope quadrant empty: {qcounts}")

    if "sens_mic" in screen_frames:
        fg = analyze_frame_base(screen_frames["sens_mic"])["fg_mask"]
        eq_roi = fg[36:132, 8:312]
        # Count distinct vertical bar columns separated by dark gaps along x
        col_heights = np.sum(eq_roi, axis=0)
        bar_active = col_heights >= 4
        bars = 0
        in_bar = False
        for v in bar_active:
            if v and not in_bar:
                bars += 1
                in_bar = True
            elif not v and in_bar:
                in_bar = False
        if bars < 5:
            failures.append(f"SENS_MIC EQ detected only {bars} separated bar columns (<5)")

    if "sens_mag" in screen_frames:
        fg = analyze_frame_base(screen_frames["sens_mag"])["fg_mask"]
        qcounts = _quadrant_fg_counts(fg, (6, 28, 130, 202))
        if min(qcounts) < 20:
            failures.append(f"SENS_MAG compass quadrant empty: {qcounts}")

    if "sens_env" in screen_frames:
        fg = analyze_frame_base(screen_frames["sens_env"])["fg_mask"]
        top_row = fg[30:70, 4:316]
        col_on = np.sum(top_row, axis=0) >= 4
        # Bridge <=2px gaps inside card content; require >=3 separated card clusters
        bridged = col_on.copy()
        i = 0
        w = len(bridged)
        while i < w:
            if not bridged[i]:
                j = i
                while j < w and not bridged[j]:
                    j += 1
                if i > 0 and j < w and (j - i) <= 2:
                    bridged[i:j] = True
                i = j
            else:
                i += 1
        cards = 0
        in_c = False
        for v in bridged:
            if v and not in_c:
                cards += 1
                in_c = True
            elif not v and in_c:
                in_c = False
        if cards < 3:
            failures.append(f"SENS_ENV top row detected {cards} separated KPI cards (<3)")

    # Optional SCR_FLASHLIGHT capture verification
    if "scr_flashlight" in screen_frames:
        fl_rgb = screen_frames["scr_flashlight"]
        for sk in SCREEN_KEYS:
            if sk in screen_frames:
                pct, _ = _diff_stats(fl_rgb, screen_frames[sk])
                if pct < 0.08:
                    failures.append(f"scr_flashlight vs {sk} diff={pct:.1%} (<8%)")
        fl_base = analyze_frame_base(fl_rgb)
        fl_rois = {
            "mode_0": (8, 30, 96, 56),
            "mode_1": (112, 30, 96, 56),
            "mode_2": (216, 30, 96, 56),
            "mode_3": (8, 94, 148, 56),
            "mode_4": (164, 94, 148, 56),
            "status_card": (8, 158, 304, 56),
        }
        for rname, (rx, ry, rw, rh) in fl_rois.items():
            fg_r = float(np.mean(fl_base["fg_mask"][ry : ry + rh, rx : rx + rw]))
            if fg_r < 0.03:
                failures.append(f"SCR_FLASHLIGHT[{rname}]: fg_ratio={fg_r:.2%} (<3%)")

    # 4 wave sources
    if wave_frames:
        if not all(w in wave_frames for w in (0, 1, 2, 3)):
            failures.append(f"Missing wave_src 0..3 captures (found: {sorted(wave_frames.keys())})")
        else:
            for a in range(4):
                for b in range(a + 1, 4):
                    wa = wave_frames[a][24:120, 4:112]
                    wb = wave_frames[b][24:120, 4:112]
                    sa = wave_frames[a][24:96, 216:316]
                    sb = wave_frames[b][24:96, 216:316]
                    pw, _ = _diff_stats(wa, wb)
                    ps, _ = _diff_stats(sa, sb)
                    if pw < 0.03 or ps < 0.03:
                        failures.append(f"wave_src {a} vs {b}: wave_card={pw:.1%}, selector={ps:.1%} (<3%)")

    if failures:
        return CheckResult(
            "Tier 3",
            "T3.2",
            "9-Screen, 4-Wave & Domain-Widget Checks",
            "FAIL",
            "; ".join(failures[:4]),
        )
    return CheckResult(
        "Tier 3",
        "T3.2",
        "9-Screen, 4-Wave & Domain-Widget Checks",
        "PASS",
        "All 9 screens, 4 wave sources, and domain widgets (Radar/Mic/Mag/Env) verified distinctive",
    )


# ---------------------------------------------------------------------------
# T3.3: proj_cm33_ns/main.c Touch Hitbox Parser, Overlap & Alignment
# ---------------------------------------------------------------------------

def _extract_rect_from_cond(cond: str) -> tuple[int, int, int, int]:
    x0, x1, y0, y1 = 0, HUD_W - 1, 0, HUD_H - 1
    for m in re.finditer(r"\btx\s*(>=|>|<=|<)\s*(\d+)", cond):
        op, val = m.group(1), int(m.group(2))
        if op == ">=":
            x0 = max(x0, val)
        elif op == ">":
            x0 = max(x0, val + 1)
        elif op == "<=":
            x1 = min(x1, val)
        elif op == "<":
            x1 = min(x1, val - 1)
    for m in re.finditer(r"\bty\s*(>=|>|<=|<)\s*(\d+)", cond):
        op, val = m.group(1), int(m.group(2))
        if op == ">=":
            y0 = max(y0, val)
        elif op == ">":
            y0 = max(y0, val + 1)
        elif op == "<=":
            y1 = min(y1, val)
        elif op == "<":
            y1 = min(y1, val - 1)
    return (x0, y0, x1, y1)


def _find_matching_brace(text: str, open_idx: int) -> int:
    depth = 0
    for i in range(open_idx, len(text)):
        if text[i] == "{":
            depth += 1
        elif text[i] == "}":
            depth -= 1
            if depth == 0:
                return i
    return -1


def _find_matching_paren(text: str, open_idx: int) -> int:
    depth = 0
    for i in range(open_idx, len(text)):
        if text[i] == "(":
            depth += 1
        elif text[i] == ")":
            depth -= 1
            if depth == 0:
                return i
    return -1


def _parse_if_chain(block: str) -> list[tuple[str, str]]:
    """Parse top-level if / else if (cond) { body } chain inside a screen block."""
    items: list[tuple[str, str]] = []
    pos = 0
    n = len(block)
    while pos < n:
        m = re.search(r"\b(?:else\s+)?if\s*\(", block[pos:])
        if not m:
            break
        p_open = pos + m.end() - 1
        p_close = _find_matching_paren(block, p_open)
        if p_close < 0:
            break
        cond = block[p_open + 1 : p_close]
        b_open = block.find("{", p_close)
        if b_open < 0:
            break
        b_close = _find_matching_brace(block, b_open)
        if b_close < 0:
            break
        body = block[b_open + 1 : b_close]
        items.append((cond, body))
        pos = b_close + 1
    return items


def _parse_int_array(block: str, var_name: str) -> Optional[list[int]]:
    m = re.search(rf"\b{re.escape(var_name)}\s*\[\s*\d*\s*\]\s*=\s*\{{([^}}]+)\}}", block)
    if not m:
        return None
    vals = [int(x) for x in re.findall(r"\b(\d+)[uUlL]*\b", m.group(1))]
    return vals if vals else None


def _parse_flashlight_mode_idx(body: str) -> Optional[int]:
    mode_map = {"FL_OFF": 0, "FL_LOW": 1, "FL_MED": 2, "FL_HIGH": 3, "FL_STROBE": 4}
    for tok, idx in mode_map.items():
        if re.search(rf"\b{tok}\b", body):
            return idx
    m = re.search(r"flashlight_mode\s*=\s*(?:\([^)]+\)\s*)?(\d+)[uUlL]*\b", body)
    if m:
        val = int(m.group(1))
        if 0 <= val <= 4:
            return val
    return None


def parse_touch_hitboxes(main_c_text: str) -> dict[str, dict[str, tuple[int, int, int, int]]]:
    """Parse SCR_MAIN, SCR_SENSORS, SCR_DETAIL, and SCR_FLASHLIGHT touch hitboxes from main.c."""
    clean = strip_c_comments(main_c_text)
    parsed: dict[str, dict[str, tuple[int, int, int, int]]] = {
        "SCR_MAIN": {},
        "SCR_SENSORS": {},
        "SCR_DETAIL": {},
        "SCR_FLASHLIGHT": {},
    }

    # Find touch dispatch block starting at SCR_MAIN
    m_main = re.search(r"\bif\s*\(\s*(?:g_st\.)?screen\s*==\s*SCR_MAIN\s*\)\s*\{", clean)
    if not m_main:
        return parsed

    main_b_open = m_main.end() - 1
    main_b_close = _find_matching_brace(clean, main_b_open)
    if main_b_close > 0:
        main_block = clean[main_b_open + 1 : main_b_close]
        prev_theme_y1: Optional[int] = None
        for cond, body in _parse_if_chain(main_block):
            if "tx" not in cond and "ty" not in cond:
                continue
            rect = _extract_rect_from_cond(cond)
            if "SCR_SETTINGS" in body:
                parsed["SCR_MAIN"]["set"] = rect
            elif "theme_id" in body:
                parsed["SCR_MAIN"]["theme"] = rect
                prev_theme_y1 = rect[3]
            elif "SCR_SENSORS" in body:
                parsed["SCR_MAIN"]["sensor_menu"] = rect
            elif "SCR_FLASHLIGHT" in body or "flashlight_mode" in body or "fl_mode" in body:
                parsed["SCR_MAIN"]["fl"] = rect
            elif "ACTIVE SCAN" in body or "radar_init_live" in body:
                parsed["SCR_MAIN"]["scan"] = rect
            elif "SENS_MAG" in body or "path_map_mode" in body:
                parsed["SCR_MAIN"]["path_map"] = rect
            elif "muted" in body:
                parsed["SCR_MAIN"]["mute"] = rect
            elif "wave_src" in body:
                # In an if/else-if chain, exact 1px boundary ty<=24 followed by ty>=24 resolves to ty>=25
                if prev_theme_y1 is not None and rect[1] == prev_theme_y1:
                    rect = (rect[0], rect[1] + 1, rect[2], rect[3])
                parsed["SCR_MAIN"]["wave_2x2"] = rect
            elif "warn_ack" in body or "alert_ack" in body:
                parsed["SCR_MAIN"]["ack"] = rect

    # Search forward from m_main for SCR_SENSORS, SCR_DETAIL, and SCR_FLASHLIGHT
    tail = clean[m_main.start() :]
    m_sens = re.search(r"\belse\s+if\s*\(\s*(?:g_st\.)?screen\s*==\s*SCR_SENSORS\s*\)\s*\{", tail)
    if m_sens:
        sb_open = m_sens.end() - 1
        sb_close = _find_matching_brace(tail, sb_open)
        if sb_close > 0:
            sens_block = tail[sb_open + 1 : sb_close]
            for cond, body in _parse_if_chain(sens_block):
                rect = _extract_rect_from_cond(cond)
                if "SCR_MAIN" in body:
                    parsed["SCR_SENSORS"]["home"] = rect
                elif "vol_pct" in body and ("-=" in body or "> 10" in body or "--" in body):
                    parsed["SCR_SENSORS"]["vol_minus"] = rect
                elif "vol_pct" in body and ("+=" in body or "< 100" in body or "++" in body):
                    parsed["SCR_SENSORS"]["vol_plus"] = rect
                elif "detail_id" in body and "SCR_DETAIL" in body:
                    # Handle formula-based 7 cards or individual card branches
                    if "idx" in body and "/ 48" in body:
                        x0, y0, x1, y1 = rect
                        # Split into 7 cards (left column idx 0..3, right column idx 4..6)
                        split_m = re.search(r"tx\s*>=\s*(\d+)", body)
                        split_x = int(split_m.group(1)) if split_m else 160
                        for idx in range(7):
                            col = idx // 4
                            row = idx % 4
                            cx0 = x0 if col == 0 else split_x
                            cx1 = (split_x - 1) if col == 0 else x1
                            cy0 = max(y0, 30 + row * 48)
                            cy1 = min(y1, 30 + (row + 1) * 48 - 1)
                            parsed["SCR_SENSORS"][f"card_{idx}"] = (cx0, cy0, cx1, cy1)
                    else:
                        # Explicit per-card branch
                        card_idx = len([k for k in parsed["SCR_SENSORS"] if k.startswith("card_")])
                        parsed["SCR_SENSORS"][f"card_{card_idx}"] = rect

    # SCR_DETAIL can be a single `else if (g_st.screen == SCR_DETAIL && tx <= 75 && ty <= 26)`
    # OR `else if (g_st.screen == SCR_DETAIL) { if (...) ... }`
    m_det_inline = re.search(
        r"\belse\s+if\s*\(\s*(?P<cond>[^)]*\bSCR_DETAIL\b[^)]*)\)\s*\{",
        tail,
    )
    if m_det_inline:
        cond = m_det_inline.group("cond")
        db_open = m_det_inline.end() - 1
        db_close = _find_matching_brace(tail, db_open)
        det_body = tail[db_open + 1 : db_close] if db_close > 0 else ""
        if "tx" in cond or "ty" in cond:
            rect = _extract_rect_from_cond(cond)
            if "SCR_SENSORS" in det_body:
                parsed["SCR_DETAIL"]["list"] = rect
        else:
            for sub_cond, sub_body in _parse_if_chain(det_body):
                rect = _extract_rect_from_cond(sub_cond)
                if "SCR_SENSORS" in sub_body:
                    parsed["SCR_DETAIL"]["list"] = rect
                elif "detail_id" in sub_body and (
                    "- 1" in sub_body or "--" in sub_body or "-=" in sub_body or "+ 6" in sub_body or "SENS_BLE" in sub_body
                ):
                    parsed["SCR_DETAIL"]["prev"] = rect
                elif "detail_id" in sub_body and (
                    "+ 1" in sub_body or "++" in sub_body or "+=" in sub_body or "% 7" in sub_body
                ):
                    parsed["SCR_DETAIL"]["next"] = rect

    m_fl = re.search(r"\belse\s+if\s*\(\s*(?:g_st\.)?screen\s*==\s*SCR_FLASHLIGHT\s*\)\s*\{", tail)
    if m_fl:
        fb_open = m_fl.end() - 1
        fb_close = _find_matching_brace(tail, fb_open)
        if fb_close > 0:
            fl_block = tail[fb_open + 1 : fb_close]
            for cond, body in _parse_if_chain(fl_block):
                if "tx" not in cond and "ty" not in cond:
                    continue
                rect = _extract_rect_from_cond(cond)
                if "SCR_MAIN" in body or "SCR_SETTINGS" in body or "prev_screen" in body:
                    parsed["SCR_FLASHLIGHT"]["back"] = rect
                    continue
                midx = _parse_flashlight_mode_idx(body)
                if midx is not None and "if (" not in body:
                    parsed["SCR_FLASHLIGHT"][f"mode_{midx}"] = rect
                else:
                    # Handle nested row -> column sub-conditions
                    for sub_cond, sub_body in _parse_if_chain(body):
                        sub_rect = _extract_rect_from_cond(sub_cond)
                        comb = (
                            max(rect[0], sub_rect[0]),
                            max(rect[1], sub_rect[1]),
                            min(rect[2], sub_rect[2]),
                            min(rect[3], sub_rect[3]),
                        )
                        smidx = _parse_flashlight_mode_idx(sub_body)
                        if smidx is not None:
                            parsed["SCR_FLASHLIGHT"][f"mode_{smidx}"] = comb

            # Handle array/loop-driven mode buttons (bx[5], by[5], bw[5], bh)
            if not any(k.startswith("mode_") for k in parsed["SCR_FLASHLIGHT"]):
                bx = _parse_int_array(fl_block, "bx")
                by = _parse_int_array(fl_block, "by")
                bw = _parse_int_array(fl_block, "bw")
                m_bh = re.search(r"\bbh\s*=\s*(\d+)[uUlL]*", fl_block)
                bh = int(m_bh.group(1)) if m_bh else 56
                if bx and by and bw and min(len(bx), len(by), len(bw)) >= 5:
                    for m in range(5):
                        parsed["SCR_FLASHLIGHT"][f"mode_{m}"] = (
                            bx[m],
                            by[m],
                            bx[m] + bw[m] - 1,
                            by[m] + bh - 1,
                        )

    return parsed


def _rect_intersection(a: tuple[int, int, int, int], b: tuple[int, int, int, int]) -> int:
    ix0 = max(a[0], b[0])
    iy0 = max(a[1], b[1])
    ix1 = min(a[2], b[2])
    iy1 = min(a[3], b[3])
    if ix1 < ix0 or iy1 < iy0:
        return 0
    return (ix1 - ix0 + 1) * (iy1 - iy0 + 1)


def check_t3_3_touch_hitboxes(
    main_c_path: Path,
    screen_frames: Optional[dict[str, np.ndarray]] = None,
) -> CheckResult:
    if not main_c_path.exists():
        return CheckResult("Tier 3", "T3.3", "Touch Hitbox Coverage & Alignment", "FAIL", f"{main_c_path} missing")

    raw_c = main_c_path.read_text(encoding="utf-8", errors="ignore")
    clean_c = strip_c_comments(raw_c)
    parsed = parse_touch_hitboxes(raw_c)
    failures: list[str] = []

    is_repo_main = main_c_path.resolve() == (REPO_ROOT / "proj_cm33_ns" / "main.c").resolve()
    is_spec_v2 = is_repo_main or any(
        tok in clean_c for tok in ("SCR_FLASHLIGHT", "SCR_SETTINGS", "flashlight_mode", "path_map_mode")
    )

    if is_spec_v2:
        required: dict[str, tuple[str, ...]] = {
            "SCR_MAIN": ("set", "theme", "sensor_menu", "fl", "mute", "scan", "path_map", "wave_2x2"),
            "SCR_SENSORS": ("home", "vol_minus", "vol_plus", "card_0", "card_1", "card_2", "card_3", "card_4", "card_5", "card_6"),
            "SCR_DETAIL": ("list", "prev", "next"),
            "SCR_FLASHLIGHT": ("back", "mode_0", "mode_1", "mode_2", "mode_3", "mode_4"),
        }
    else:
        required = {
            "SCR_MAIN": ("theme", "sensor_menu", "scan", "mute", "wave_2x2"),
            "SCR_SENSORS": ("home", "vol_minus", "vol_plus", "card_0", "card_1", "card_2", "card_3", "card_4", "card_5", "card_6"),
            "SCR_DETAIL": ("list", "prev", "next"),
        }

    total_boxes = 0
    for scr, req_names in required.items():
        boxes = parsed.get(scr, {})
        for rname in req_names:
            if rname not in boxes:
                failures.append(f"{scr}: missing required touch hitbox '{rname}'")

        # Bounds & minimum size check
        for bname, (x0, y0, x1, y1) in boxes.items():
            total_boxes += 1
            w = x1 - x0 + 1
            h = y1 - y0 + 1
            if not (0 <= x0 < x1 < HUD_W and 0 <= y0 < y1 < HUD_H):
                failures.append(f"{scr}.{bname}: out of 320x240 bounds ({x0},{y0},{x1},{y1})")
            elif w < 28 or h < 18:
                failures.append(f"{scr}.{bname}: hitbox too small ({w}x{h} < 28x18)")

        # Pairwise non-overlap
        items = list(boxes.items())
        for i in range(len(items)):
            for j in range(i + 1, len(items)):
                area = _rect_intersection(items[i][1], items[j][1])
                if area > 0:
                    failures.append(f"{scr}: '{items[i][0]}' overlaps '{items[j][0]}' by {area}px")

    # SPEC.md §3.2 geometry checks for SCR_MAIN
    if is_spec_v2:
        main_boxes = parsed.get("SCR_MAIN", {})
        spec_bounds: dict[str, tuple[tuple[int, int], tuple[int, int], tuple[int, int], tuple[int, int]]] = {
            "fl": ((2, 6), (52, 58), (140, 144), (159, 163)),
            "mute": ((58, 62), (110, 114), (140, 144), (159, 163)),
            "path_map": ((58, 62), (110, 114), (164, 168), (213, 219)),
            "scan": ((2, 6), (52, 58), (164, 168), (213, 219)),
            "sensor_menu": ((2, 6), (110, 114), (112, 122), (138, 141)),
            "set": ((208, 216), (244, 249), (0, 5), (18, 26)),
            "theme": ((246, 252), (315, 319), (0, 5), (18, 26)),
            "wave_2x2": ((214, 218), (315, 319), (24, 26), (96, 100)),
        }
        for bname, (rx0, rx1, ry0, ry1) in spec_bounds.items():
            if bname in main_boxes:
                bx0, by0, bx1, by1 = main_boxes[bname]
                if not (rx0[0] <= bx0 <= rx0[1] and rx1[0] <= bx1 <= rx1[1] and ry0[0] <= by0 <= ry0[1] and ry1[0] <= by1 <= ry1[1]):
                    failures.append(
                        f"SCR_MAIN.{bname}: hitbox ({bx0},{by0},{bx1},{by1}) mismatches SPEC §3.2 expected ranges"
                    )

    # Visual centroid alignment when screen captures exist
    if screen_frames:
        scr_to_frame: dict[str, Optional[np.ndarray]] = {
            "SCR_MAIN": screen_frames.get("scr_main"),
            "SCR_SENSORS": screen_frames.get("scr_sensors"),
            "SCR_DETAIL": next(
                (screen_frames[k] for k in SCREEN_KEYS if k.startswith("sens_") and k in screen_frames),
                None,
            ),
            "SCR_FLASHLIGHT": screen_frames.get("scr_flashlight"),
        }
        for scr, rgb in scr_to_frame.items():
            if rgb is None:
                continue
            bg = analyze_frame_base(rgb)["bg"]
            # Include card panel/border/text pixels (>6 RGB delta from canvas bg) for button centroid
            ui_mask = np.max(np.abs(rgb.astype(np.int16) - bg.astype(np.int16)), axis=-1) > 6
            for bname, (x0, y0, x1, y1) in parsed.get(scr, {}).items():
                sub = ui_mask[y0 : y1 + 1, x0 : x1 + 1]
                fg_r = float(np.mean(sub))
                if fg_r < 0.05:
                    failures.append(f"{scr}.{bname}: visual fg_ratio={fg_r:.2%} (<5%) inside hitbox")
                    continue
                ys, xs = np.where(sub)
                vis_cx = x0 + float(np.mean(xs))
                vis_cy = y0 + float(np.mean(ys))
                box_cx = 0.5 * (x0 + x1)
                box_cy = 0.5 * (y0 + y1)
                dist = math.hypot(vis_cx - box_cx, vis_cy - box_cy)
                if dist > 10.0:
                    failures.append(
                        f"{scr}.{bname}: visual centroid ({vis_cx:.1f},{vis_cy:.1f}) is {dist:.1f}px (>10px) from box center ({box_cx:.1f},{box_cy:.1f})"
                    )

    if failures:
        return CheckResult(
            "Tier 3",
            "T3.3",
            "Touch Hitbox Coverage & Alignment",
            "FAIL",
            "; ".join(failures[:5]),
            {"hitboxes_parsed": total_boxes},
        )
    return CheckResult(
        "Tier 3",
        "T3.3",
        "Touch Hitbox Coverage & Alignment",
        "PASS",
        f"Verified {total_boxes} touch hitboxes across SCR_MAIN/SCR_SENSORS/SCR_DETAIL"
        + ("/SCR_FLASHLIGHT" if "SCR_FLASHLIGHT" in required else "")
        + " (bounds, 0 overlap, alignment)",
        {"hitboxes_parsed": total_boxes},
    )


def run_tier3(
    repo_root: Path = REPO_ROOT,
    capture_dir: Optional[Path] = None,
    endian: str = "auto",
    strict: bool = False,
) -> list[CheckResult]:
    frames = _discover_named_pngs(capture_dir, endian=endian) if capture_dir else {}

    theme_frames: dict[int, np.ndarray] = {}
    wave_frames: dict[int, np.ndarray] = {}
    screen_frames: dict[str, np.ndarray] = {}

    for name, arr in frames.items():
        if "offline" in name or "flat_" in name or "pct_" in name or "all_negative" in name or "extreme" in name:
            continue
        m_th = re.search(r"theme_?([0-2])\b", name)
        if m_th and ("main" in name or name.startswith("theme")):
            theme_frames[int(m_th.group(1))] = arr
        m_wv = re.search(r"wave_?(?:src_?)?([0-3])\b", name)
        if m_wv:
            wave_frames[int(m_wv.group(1))] = arr
        if "flashlight" in name:
            screen_frames.setdefault("scr_flashlight", arr)
        for sk in SCREEN_KEYS:
            short = sk.replace("scr_", "").replace("sens_", "")
            if sk in name or (f"_{short}" in name) or name == short or name.endswith(short):
                # Avoid misclassifying theme1/2 as main if scr_main already present unless matching
                if sk == "scr_main" and "theme" in name and "theme0" not in name and "theme_0" not in name:
                    continue
                screen_frames.setdefault(sk, arr)

    results = [
        check_t3_1_themes(theme_frames),
        check_t3_2_screens_and_widgets(screen_frames, wave_frames),
        check_t3_3_touch_hitboxes(repo_root / "proj_cm33_ns" / "main.c", screen_frames or None),
    ]

    if strict:
        for r in results:
            if r.status == "SKIP":
                r.status = "FAIL"
                r.detail = f"[strict] {r.detail}"
    return results
