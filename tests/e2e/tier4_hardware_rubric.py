"""Tier 4 — Real-World Hardware, Compute Gate & Visual Rubric Packager.

Checks:
- T4.1: ModusToolbox 3.9 'make -j4 program' (strictly --hardware + --flash only)
- T4.2: COM14 @ 115200 telemetry, sensor sanity, CM33 < 35% & CM55 < 20% CPU budget, zero faults
- T4.3: Non-resetting SWD openocd framebuffer capture (work_fb/tile_fb + orb_fb @ 0x2631C120) -> PNG
- T4.4: Automated Visual Rubric Packager (screens/, contact_sheet_4x3.png, zoom_crops/,
        rubric_manifest.json, RUBRIC_REVIEW_TEMPLATE.md)
"""

from __future__ import annotations

import json
import statistics
from pathlib import Path
from typing import Any, Iterable, Optional

import numpy as np

from e2e_common import (
    CheckResult,
    HUD_H,
    HUD_W,
    ORB_H,
    ORB_W,
    REPO_ROOT,
    capture_swd_framebuffers,
    load_frame,
    make_contact_sheet,
    parse_telemetry_log,
    read_serial_lines,
    rgb565_bytes_to_rgb888,
    run_mtb_make,
    write_png,
    zoom_crops,
)

RUBRIC_CATEGORIES = [
    {"id": "graph_design", "name": "Graph Design & Readability", "weight": 0.25, "min_score": 8.0},
    {"id": "layout_hierarchy", "name": "Layout Hierarchy & Density", "weight": 0.25, "min_score": 8.0},
    {"id": "typography", "name": "Typography & Legibility", "weight": 0.20, "min_score": 8.0},
    {"id": "color_cohesion", "name": "Color & Aesthetic Cohesion", "weight": 0.15, "min_score": 8.0},
    {"id": "orb_widgets", "name": "Plasma Orb & Widget Polish", "weight": 0.15, "min_score": 8.0},
]


def evaluate_telemetry_gate(lines: Iterable[str]) -> CheckResult:
    """Evaluate COM14 serial log against Kepler-E84 compute, sensor, and fault acceptance gates."""
    parsed = parse_telemetry_log(lines)
    samples = parsed["telem_samples"]
    m33 = parsed["m33_pcts"]
    m55 = parsed["m55_pcts"]
    faults = parsed["faults"]
    boots = parsed["boot_count"]

    failures: list[str] = []
    if faults:
        failures.append(f"faults detected ({len(faults)}): {faults[0]}")
    if boots > 1:
        failures.append(f"unexpected reboots detected (boot_count={boots} > 1)")
    if len(samples) < 3:
        failures.append(f"insufficient telemetry samples ({len(samples)} < 3)")
    else:
        med_m33 = float(statistics.median(m33))
        med_m55 = float(statistics.median(m55))
        max_m55 = max(m55)
        if med_m33 >= 35.0:
            failures.append(f"CM33 median load {med_m33:.1f}% >= 35.0% budget")
        if med_m55 >= 20.0 or max_m55 >= 20:
            failures.append(f"CM55 load median={med_m55:.1f}%, max={max_m55}% >= 20% budget")

        for idx, s in enumerate(samples):
            if not (-10.0 <= s["temp_c"] <= 65.0):
                failures.append(f"sample {idx} temp_c={s['temp_c']} out of [-10, 65]")
                break
            if not (850.0 <= s["press_hpa"] <= 1100.0):
                failures.append(f"sample {idx} press_hpa={s['press_hpa']} out of [850, 1100]")
                break
            if not (0.2 <= s["accel_g"] <= 4.0):
                failures.append(f"sample {idx} accel_g={s['accel_g']} out of [0.2, 4.0]")
                break

    metrics = {
        "sample_count": len(samples),
        "m33_median": round(float(statistics.median(m33)), 2) if m33 else None,
        "m55_median": round(float(statistics.median(m55)), 2) if m55 else None,
        "fault_count": len(faults),
        "boot_count": boots,
    }
    if failures:
        return CheckResult("Tier 4", "T4.2", "COM14 Telemetry & Compute Gate", "FAIL", "; ".join(failures[:4]), metrics)
    return CheckResult(
        "Tier 4",
        "T4.2",
        "COM14 Telemetry & Compute Gate",
        "PASS",
        f"{len(samples)} samples: CM33 median={metrics['m33_median']}% (<35%), CM55 median={metrics['m55_median']}% (<20%), 0 faults",
        metrics,
    )


def package_rubric_artifacts(
    capture_dir: Path,
    out_dir: Optional[Path] = None,
    endian: str = "auto",
    objective_results: Optional[list[CheckResult]] = None,
) -> tuple[CheckResult, dict[str, Any]]:
    """Build screens/, contact_sheet_4x3.png, zoom_crops/, rubric_manifest.json, RUBRIC_REVIEW_TEMPLATE.md."""
    if not capture_dir.exists():
        res = CheckResult("Tier 4", "T4.4", "Visual Rubric Packager", "FAIL", f"Capture dir does not exist: {capture_dir}")
        return res, {}

    pack_dir = out_dir or (capture_dir / "rubric_pack")
    screens_dir = pack_dir / "screens"
    zoom_dir = pack_dir / "zoom_crops"
    screens_dir.mkdir(parents=True, exist_ok=True)
    zoom_dir.mkdir(parents=True, exist_ok=True)

    candidates = sorted(
        [
            fp
            for fp in capture_dir.rglob("*")
            if fp.is_file()
            and "rubric_pack" not in fp.parts
            and "zoom_crops" not in fp.parts
            and fp.suffix.lower() in (".png", ".bin", ".rgb565")
            and "contact_sheet" not in fp.name
            and "orb_fb" not in fp.name
        ]
    )

    loaded_tiles: list[tuple[str, np.ndarray, Path]] = []
    for fp in candidates:
        try:
            rgb = load_frame(fp, endian=endian)
            if rgb.shape == (HUD_H, HUD_W, 3):
                loaded_tiles.append((fp.stem, rgb, fp))
        except Exception:
            continue

    if not loaded_tiles:
        res = CheckResult("Tier 4", "T4.4", "Visual Rubric Packager", "FAIL", f"No valid 320x240 captures in {capture_dir}")
        return res, {}

    # Normalize up to 12 frames for the 4x3 contact sheet (keep all in screens/)
    screen_entries: list[dict[str, str]] = []
    sheet_tiles: list[tuple[str, np.ndarray]] = []
    for idx, (stem, rgb, src_fp) in enumerate(loaded_tiles, start=1):
        norm_name = f"{idx:02d}_{stem}.png"
        norm_path = screens_dir / norm_name
        write_png(norm_path, rgb)
        screen_entries.append({"index": str(idx), "label": stem, "source": str(src_fp), "png": str(norm_path)})
        if len(sheet_tiles) < 12:
            sheet_tiles.append((f"{idx:02d}:{stem[:16]}", rgb))

    sheet_img = make_contact_sheet(sheet_tiles, cols=4, pad=8, label_h=18)
    sheet_path = pack_dir / "contact_sheet_4x3.png"
    write_png(sheet_path, sheet_img)

    # Generate 2x nearest-neighbor zoom crops (full-frame 640x480 + key ROIs on main/detail screens)
    zoom_paths: list[str] = []
    for idx, (stem, rgb, _src) in enumerate(loaded_tiles[:6], start=1):
        rois: dict[str, tuple[int, int, int, int]] = {"full_2x": (0, 0, HUD_W, HUD_H)}
        low = stem.lower()
        if "main" in low or "theme" in low or idx == 1:
            rois["orb_well_2x"] = (116, 32, 96, 92)
            rois["wave_card_2x"] = (2, 22, 112, 100)
            rois["gauges_bars_2x"] = (114, 130, 204, 88)
        elif "mic" in low:
            rois["mic_eq_2x"] = (4, 24, 312, 120)
        elif "radar" in low:
            rois["radar_scope_2x"] = (4, 26, 152, 206)
        elif "mag" in low:
            rois["mag_compass_2x"] = (4, 26, 140, 206)

        crops = zoom_crops(rgb, rois, scale=2)
        for cname, carr in crops.items():
            zp = zoom_dir / f"{idx:02d}_{stem}_{cname}.png"
            write_png(zp, carr)
            zoom_paths.append(str(zp))

    # Optional orb_fb standalone conversion if present
    orb_png_path: Optional[str] = None
    orb_bin = capture_dir / "orb_fb.bin"
    if orb_bin.exists() and orb_bin.stat().st_size >= ORB_W * ORB_H * 2:
        orb_rgb = rgb565_bytes_to_rgb888(orb_bin.read_bytes(), width=ORB_W, height=ORB_H, endian=endian)
        op = pack_dir / "orb_fb_88x84.png"
        write_png(op, orb_rgb)
        orb_png_path = str(op)

    pre_scores = [r.to_dict() for r in (objective_results or [])]
    manifest = {
        "rubric_gate": {"composite_min": 9.0, "per_category_min": 8.0, "zero_overlaps_clips": True},
        "categories": RUBRIC_CATEGORIES,
        "contact_sheet": str(sheet_path),
        "contact_sheet_shape": [int(sheet_img.shape[0]), int(sheet_img.shape[1]), int(sheet_img.shape[2])],
        "screens": screen_entries,
        "zoom_crops": zoom_paths,
        "orb_fb_png": orb_png_path,
        "objective_checks": pre_scores,
    }
    manifest_path = pack_dir / "rubric_manifest.json"
    manifest_path.write_text(json.dumps(manifest, indent=2), encoding="utf-8")

    template_lines = [
        "# KEPLER-E84 Independent Visual Review Template",
        "",
        f"- Contact Sheet: `{sheet_path}`",
        f"- Screens Directory: `{screens_dir}` ({len(screen_entries)} PNGs)",
        f"- Zoom Crops (2x): `{zoom_dir}` ({len(zoom_paths)} PNGs)",
        "",
        "## Scoring Rubric (Pass Gate: Composite >= 9.0/10, Every Category >= 8.0/10, 0 Overlaps/Clips)",
        "",
        "| Category | Weight | Min | Score (0-10) | Notes / Evidence |",
        "|---|---:|---:|---:|---|",
    ]
    for cat in RUBRIC_CATEGORIES:
        template_lines.append(
            f"| {cat['name']} | {int(cat['weight']*100)}% | {cat['min_score']:.1f} | ___ | |"
        )
    template_lines.extend(["", "## Objective Pre-Check Summary", ""])
    for r in objective_results or []:
        template_lines.append(f"- **[{r.status}] {r.check_id} {r.title}**: {r.detail}")
    template_path = pack_dir / "RUBRIC_REVIEW_TEMPLATE.md"
    template_path.write_text("\n".join(template_lines) + "\n", encoding="utf-8")

    res = CheckResult(
        "Tier 4",
        "T4.4",
        "Visual Rubric Packager",
        "PASS",
        f"Packaged {len(screen_entries)} screens, {sheet_img.shape[1]}x{sheet_img.shape[0]} 4x3 contact sheet, {len(zoom_paths)} 2x zoom crops",
        {"pack_dir": str(pack_dir), "screen_count": len(screen_entries), "zoom_count": len(zoom_paths)},
    )
    return res, manifest


def run_tier4(
    repo_root: Path = REPO_ROOT,
    hardware: bool = False,
    flash: bool = False,
    capture_dir: Optional[Path] = None,
    endian: str = "auto",
    com_port: str = "COM14",
    baud: int = 115200,
    duration_s: float = 12.0,
    strict: bool = False,
    objective_results: Optional[list[CheckResult]] = None,
) -> list[CheckResult]:
    results: list[CheckResult] = []

    if not hardware:
        results.append(
            CheckResult(
                "Tier 4",
                "T4.1",
                "ModusToolbox Firmware Flash",
                "SKIP",
                "Skipped 'make program' (requires --hardware --flash)",
            )
        )
        results.append(
            CheckResult(
                "Tier 4",
                "T4.2",
                "COM14 Telemetry & Compute Gate",
                "SKIP",
                "Skipped live COM14 serial check (requires --hardware)",
            )
        )
        results.append(
            CheckResult(
                "Tier 4",
                "T4.3",
                "SWD OpenOCD Framebuffer Capture",
                "SKIP",
                "Skipped live SWD openocd capture (requires --hardware)",
            )
        )
        if capture_dir is not None and capture_dir.exists():
            pkg_res, _ = package_rubric_artifacts(capture_dir, endian=endian, objective_results=objective_results)
            results.append(pkg_res)
        else:
            results.append(
                CheckResult(
                    "Tier 4",
                    "T4.4",
                    "Visual Rubric Packager",
                    "FAIL" if strict else "SKIP",
                    "No --capture-dir provided for offline rubric packaging",
                )
            )
        return results

    # --hardware mode
    if flash:
        try:
            proc = run_mtb_make("program", jobs=4, repo_root=repo_root, allow_program=True)
            if proc.returncode == 0:
                results.append(CheckResult("Tier 4", "T4.1", "ModusToolbox Firmware Flash", "PASS", "make -j4 program succeeded"))
            else:
                tail = " | ".join((proc.stderr or proc.stdout).splitlines()[-5:])
                results.append(CheckResult("Tier 4", "T4.1", "ModusToolbox Firmware Flash", "FAIL", f"rc={proc.returncode}: {tail}"))
        except Exception as exc:
            results.append(CheckResult("Tier 4", "T4.1", "ModusToolbox Firmware Flash", "FAIL", str(exc)))
    else:
        results.append(
            CheckResult(
                "Tier 4",
                "T4.1",
                "ModusToolbox Firmware Flash",
                "SKIP",
                "Skipped 'make program' (--flash not set)",
            )
        )

    # T4.2 COM14 @ 115200
    try:
        lines = read_serial_lines(port=com_port, baud=baud, duration_s=duration_s, hardware_enabled=True)
        results.append(evaluate_telemetry_gate(lines))
    except Exception as exc:
        results.append(CheckResult("Tier 4", "T4.2", "COM14 Telemetry & Compute Gate", "FAIL", str(exc)))

    # T4.3 SWD OpenOCD non-resetting capture
    hw_cap_dir = capture_dir or (repo_root / "tests" / "e2e" / ".hw_captures")
    try:
        dumped = capture_swd_framebuffers(hw_cap_dir, repo_root=repo_root, hardware_enabled=True)
        hud_rgb = load_frame(dumped["hud_bin"], endian=endian)
        write_png(hw_cap_dir / "hw_live_main.png", hud_rgb)
        orb_rgb = rgb565_bytes_to_rgb888(dumped["orb_bin"].read_bytes(), width=ORB_W, height=ORB_H, endian=endian)
        write_png(hw_cap_dir / "hw_orb_88x84.png", orb_rgb)
        results.append(
            CheckResult(
                "Tier 4",
                "T4.3",
                "SWD OpenOCD Framebuffer Capture",
                "PASS",
                f"Captured live work_fb/tile_fb ({hud_rgb.shape[1]}x{hud_rgb.shape[0]}) and orb_fb ({ORB_W}x{ORB_H})",
            )
        )
    except Exception as exc:
        results.append(CheckResult("Tier 4", "T4.3", "SWD OpenOCD Framebuffer Capture", "FAIL", str(exc)))

    # T4.4 Rubric Packager
    pkg_res, _ = package_rubric_artifacts(hw_cap_dir, endian=endian, objective_results=objective_results)
    results.append(pkg_res)
    return results
