"""Tier 1 — Build, Pure HAL & Data/Code Integrity verification.

Checks:
- T1.1: Pure-C HAL isolation in common_ui/ + arm-none-eabi-gcc -fsyntax-only + const hud_state_t *
- T1.2: Zero fake/spoofed sensor data across common_ui/, proj_cm33_ns/, proj_cm55/
- T1.3: Zero verbatim font5x7 or extended ILI9341 init sequence dumps
- T1.4: proj_cm55/Makefile -O2, tests/e2e/ build isolation, optional --build, 320x240 frame sanity
"""

from __future__ import annotations

import re
import shutil
import subprocess
from pathlib import Path
from typing import Iterable, Optional

import numpy as np

from e2e_common import (
    ARM_GCC_EXE,
    CheckResult,
    HUD_H,
    HUD_W,
    REPO_ROOT,
    load_frame,
    modal_color,
    rgb_luma,
    run_mtb_make,
    strip_c_comments,
)

# ---------------------------------------------------------------------------
# Helpers & Pattern Definitions
# ---------------------------------------------------------------------------

EXCLUDED_DIR_PARTS = {"build", "deps", "libs", "espeak"}
EXCLUDED_FILES = {"sound_clip.h"}

RE_FORBIDDEN_HAL_INCLUDE = re.compile(
    r"#\s*include\s*[<\"](?:cy_pdl\.h|cybsp\.h|mtb_hal\.h|FreeRTOS\.h|"
    r"task\.h|semphr\.h|queue\.h|cycfg_[^\">]*\.h)[>\"]"
)
RE_FORBIDDEN_HAL_TOKENS = re.compile(
    r"\b(?:cy_pdl|Cy_SCB_\w*|Cy_GPIO_\w*|Cy_DMA_\w*|Cy_SysLib_\w*|"
    r"Cy_SysInt_\w*|Cy_PDM_\w*|Cy_AudioTDM_\w*|Cy_I3C_\w*|"
    r"SCB|SCB_\w+|GPIO|GPIO_\w+|scb_10_HW|scb_10_config|HSIOM_SEL_\w+|"
    r"DWT|CoreDebug|NVIC_\w+|AEGIS_TTS_IPC|__DSB)\b"
    r"|0x(?:26480000|26490000|262FC000|2633C000)\b"
)

RE_FAKE_IDENT = re.compile(
    r"\b(?:FAKE|MOCK|SPOOF|DUMMY|SIMULATED)_[A-Z0-9_]*\b"
    r"|\b(?:fake|mock|spoof|simulated)_(?:sensor|radar|imu|env|mag|mic|wifi|ble|"
    r"rssi|temp|hum|press|telemetry|data)\b",
    re.IGNORECASE,
)

_TELEM_FIELDS = (
    r"f_\w+|radar_\w+|ax|ay|az|gx|gy|gz|accel_g|temp_c|hum_pct|press_hpa|alt_m|"
    r"mag_\w+|heading_deg|mic_[lr]|wifi_\w+|ble_\w+"
)
RE_TRIG_OR_RNG = re.compile(r"\b(?:sinf|cosf|rand|srand|q15_sin|q15_cos)\b")
RE_TELEM_TRIG_ASSIGN = re.compile(
    rf"(?:st->|g_st\.)(?:{_TELEM_FIELDS})\s*(?:\[[^\]]+\]\s*)*=\s*[^;]*?"
    rf"(?:\bsinf\b|\bcosf\b|\brand\b|\bsrand\b|\bq15_sin\b|\bq15_cos\b)"
)
RE_PUSH_F_TRIG = re.compile(
    r"\bpush_f\s*\(\s*(?:st->|g_st\.)f_[^,]+,[^;]*?"
    r"(?:\bsinf\b|\bcosf\b|\brand\b|\bq15_sin\b|\bq15_cos\b)"
)

RE_OFFLINE_TELEM_WRITE = re.compile(
    r"(?:st->|g_st\.)(?P<field>f_\w+|wifi_aps|ble_devs|radar_motion|temp_c|hum_pct|"
    r"press_hpa|alt_m|ax|ay|az|gx|gy|gz|accel_g|mag_x|mag_y|mag_z|mag_tot|"
    r"heading_deg|mic_l|mic_r)\s*(?:\[[^\]]+\]\s*(?:\.\w+\s*)?)*=\s*(?P<rhs>[^;]+);"
)
RE_OFFLINE_PUSH_F = re.compile(r"\bpush_f\s*\(\s*(?:st->|g_st\.)f_[^,]+,\s*(?P<val>[^)]+)\)")

RE_FONT5X7_IDENT = re.compile(
    r"\b(?:font5x7|glcdfont|Adafruit_GFX_font|gfxfont_5x7)\b", re.IGNORECASE
)
RE_ILI_ADAF_MACROS = re.compile(
    r"\b(?:ILI9341_PWCTR1|ILI9341_GMCTRP1|ILI9341_GMCTRN1|TFT_INIT_DELAY)\b"
)

EXT_ILI_STRICT_OPCODES = {0xEF, 0xCF, 0xED, 0xE8, 0xCB, 0xF7, 0xEA, 0xF2, 0xE0, 0xE1}
EXT_ILI_BROAD_OPCODES = {
    0xC0, 0xC1, 0xC5, 0xC7, 0xB1, 0xB6, 0x26,
    0xE0, 0xE1, 0xEF, 0xCF, 0xED, 0xE8, 0xCB,
}


def _iter_project_c_files(repo_root: Path, dirs: Iterable[str]) -> list[Path]:
    files: list[Path] = []
    for d in dirs:
        base = repo_root / d
        if not base.exists():
            continue
        for p in sorted(base.rglob("*")):
            if not p.is_file():
                continue
            if p.suffix.lower() not in (".c", ".h"):
                continue
            rel_parts = set(p.relative_to(base).parts)
            if rel_parts & EXCLUDED_DIR_PARTS:
                continue
            if p.name in EXCLUDED_FILES:
                continue
            files.append(p)
    return files


def _find_arm_gcc() -> Optional[Path]:
    if ARM_GCC_EXE.exists():
        return ARM_GCC_EXE
    found = shutil.which("arm-none-eabi-gcc")
    return Path(found) if found else None


def _is_zero_literal(expr: str) -> bool:
    s = expr.strip()
    return bool(re.fullmatch(r"(?:0+(?:\.0+)?[uUlLfF]*|\{\s*0+\s*\}|false|NULL)", s))


def _extract_brace_blocks(text: str) -> list[tuple[int, str]]:
    """Return top-level and function-level brace blocks (start_line, block_text)."""
    blocks: list[tuple[int, str]] = []
    depth = 0
    start_idx = -1
    start_line = 1
    line = 1
    for i, ch in enumerate(text):
        if ch == "\n":
            line += 1
        elif ch == "{":
            if depth == 0:
                start_idx = i
                start_line = line
            depth += 1
        elif ch == "}":
            if depth > 0:
                depth -= 1
                if depth == 0 and start_idx >= 0:
                    blocks.append((start_line, text[start_idx : i + 1]))
                    start_idx = -1
    return blocks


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


def _find_offline_blocks(stripped: str) -> list[tuple[int, str]]:
    """Extract statements/blocks guarded by offline sensor checks (!*_ok or else of *_ok)."""
    ok_cond_re = re.compile(
        r"\bif\s*\(\s*(?P<neg>!)?\s*(?:g_st\.|st->)?(?P<flag>radar_stream_ok|radar_chip_ok|"
        r"imu_ok|mag_ok|wifi_init_ok|ble_init_ok|amp_ok)\b"
    )
    offline_chunks: list[tuple[int, str]] = []

    def _consume_stmt_or_block(pos: int) -> tuple[str, int]:
        n = len(stripped)
        while pos < n and stripped[pos].isspace():
            pos += 1
        if pos >= n:
            return "", pos
        if stripped[pos] == "{":
            depth = 0
            start = pos
            while pos < n:
                if stripped[pos] == "{":
                    depth += 1
                elif stripped[pos] == "}":
                    depth -= 1
                    if depth == 0:
                        return stripped[start : pos + 1], pos + 1
                pos += 1
            return stripped[start:], n
        # Single statement up to ';'
        end = stripped.find(";", pos)
        if end == -1:
            return stripped[pos:], n
        return stripped[pos : end + 1], end + 1

    for m in ok_cond_re.finditer(stripped):
        paren_open = stripped.find("(", m.start())
        paren_close = _find_matching_paren(stripped, paren_open)
        if paren_close < 0:
            continue
        cond_inner = stripped[paren_open + 1 : paren_close]
        # Skip compound conditions unless purely negating an ok flag
        is_neg = bool(m.group("neg"))
        line_no = stripped[: m.start()].count("\n") + 1
        then_body, after_then = _consume_stmt_or_block(paren_close + 1)

        if is_neg and "&&" not in cond_inner and "||" not in cond_inner:
            offline_chunks.append((line_no, then_body))
        elif not is_neg and "&&" not in cond_inner and "||" not in cond_inner:
            # Check for trailing 'else' branch
            rest = stripped[after_then:]
            em = re.match(r"\s*else\b(?!\s+if\b)", rest)
            if em:
                else_pos = after_then + em.end()
                else_body, _ = _consume_stmt_or_block(else_pos)
                else_line = stripped[:else_pos].count("\n") + 1
                offline_chunks.append((else_line, else_body))

    return offline_chunks


# ---------------------------------------------------------------------------
# Tier 1 Checks
# ---------------------------------------------------------------------------

def check_t1_1_pure_hal(repo_root: Path = REPO_ROOT) -> CheckResult:
    """T1.1: Pure-C HAL isolation in common_ui/ + arm-none-eabi-gcc syntax check."""
    common_dir = repo_root / "common_ui"
    hud_h = common_dir / "hud_render.h"
    orb_h = common_dir / "orb_render.h"

    missing = [str(p.relative_to(repo_root)) for p in (hud_h, orb_h) if not p.exists() or p.stat().st_size == 0]
    if missing:
        return CheckResult(
            "Tier 1",
            "T1.1",
            "Pure-C HAL Isolation (common_ui/)",
            "FAIL",
            f"Missing or empty pure rendering headers: {', '.join(missing)}",
        )

    violations: list[str] = []
    c_files = _iter_project_c_files(repo_root, ["common_ui"])
    for fpath in c_files:
        raw = fpath.read_text(encoding="utf-8", errors="ignore")
        clean = strip_c_comments(raw)
        rel = str(fpath.relative_to(repo_root))

        for m in RE_FORBIDDEN_HAL_INCLUDE.finditer(clean):
            ln = clean[: m.start()].count("\n") + 1
            violations.append(f"{rel}:{ln} forbidden include: {m.group(0).strip()}")

        for m in RE_FORBIDDEN_HAL_TOKENS.finditer(clean):
            ln = clean[: m.start()].count("\n") + 1
            violations.append(f"{rel}:{ln} forbidden HW/PDL token: {m.group(0)}")

    # Check const hud_state_t * contract in common_ui/hud_render.h
    hud_clean = strip_c_comments(hud_h.read_text(encoding="utf-8", errors="ignore"))
    if not re.search(r"\bconst\s+hud_state_t\s*\*", hud_clean):
        violations.append("common_ui/hud_render.h: missing 'const hud_state_t *' read-only state contract")
    if re.search(r"\bhud_(?:render_dynamic|draw_\w+)\s*\([^)]*(?<!const\s)hud_state_t\s*\*", hud_clean):
        violations.append("common_ui/hud_render.h: render/draw API takes non-const hud_state_t *")

    # Pure-C syntax smoke test via arm-none-eabi-gcc -fsyntax-only without PDL/BSP includes
    gcc_exe = _find_arm_gcc()
    gcc_status = "not_found"
    if gcc_exe is not None:
        smoke_src = '#include "hud_render.h"\n#include "orb_render.h"\n'
        proc = subprocess.run(
            [
                str(gcc_exe),
                "-fsyntax-only",
                "-std=c11",
                "-Wall",
                "-Wextra",
                f"-I{common_dir}",
                "-x",
                "c",
                "-",
            ],
            input=smoke_src,
            text=True,
            capture_output=True,
            timeout=30,
        )
        gcc_status = f"rc={proc.returncode}"
        if proc.returncode != 0:
            err_msg = (proc.stderr or proc.stdout).strip().splitlines()[:6]
            violations.append(f"arm-none-eabi-gcc -fsyntax-only failed: {' | '.join(err_msg)}")
    else:
        violations.append("arm-none-eabi-gcc not found for pure-C syntax smoke test")

    if violations:
        return CheckResult(
            "Tier 1",
            "T1.1",
            "Pure-C HAL Isolation (common_ui/)",
            "FAIL",
            "; ".join(violations[:5]),
            {"violation_count": len(violations), "gcc": gcc_status},
        )
    return CheckResult(
        "Tier 1",
        "T1.1",
        "Pure-C HAL Isolation (common_ui/)",
        "PASS",
        f"Verified {len(c_files)} common_ui files free of PDL/BSP/SPI/IPC deps; arm-none-eabi-gcc -fsyntax-only passed",
        {"files_checked": len(c_files), "gcc": gcc_status},
    )


def check_t1_2_no_fake_data(repo_root: Path = REPO_ROOT) -> CheckResult:
    """T1.2: False-positive-resistant scan for fake or spoofed sensor data in firmware."""
    files = _iter_project_c_files(repo_root, ["common_ui", "proj_cm33_ns", "proj_cm55"])
    if not files:
        return CheckResult("Tier 1", "T1.2", "Zero Fake/Spoofed Sensor Data", "FAIL", "No firmware source files found")

    violations: list[str] = []
    safe_line_ctx = ("q15_sin_lut", "s_q15_sin", "synth_sine_glide", "update_audio_spectrum", "orb_")

    for fpath in files:
        raw = fpath.read_text(encoding="utf-8", errors="ignore")
        clean = strip_c_comments(raw)
        rel = str(fpath.relative_to(repo_root))

        # 1. Forbidden identifiers
        for m in RE_FAKE_IDENT.finditer(clean):
            ln = clean[: m.start()].count("\n") + 1
            violations.append(f"{rel}:{ln} forbidden fake-data identifier '{m.group(0)}'")

        # 2. Trig/RNG assigned to sensor telemetry
        lines = clean.splitlines()
        in_allowed_fn = False
        brace_depth = 0
        for idx, line in enumerate(lines, start=1):
            if any(k in line for k in ("synth_sine_glide(", "update_audio_spectrum(", "cm55_render_orb(", "orb_init_lut(")):
                in_allowed_fn = True
                brace_depth = 0
            if in_allowed_fn:
                brace_depth += line.count("{") - line.count("}")
                if brace_depth <= 0 and "}" in line:
                    in_allowed_fn = False
                continue
            if any(ctx in line for ctx in safe_line_ctx):
                continue
            if RE_TELEM_TRIG_ASSIGN.search(line) or RE_PUSH_F_TRIG.search(line):
                violations.append(f"{rel}:{idx} trig/RNG assigned to sensor telemetry: {line.strip()[:80]}")

        # 3. Simulated fallback telemetry when sensor offline
        for base_line, block in _find_offline_blocks(clean):
            for wm in RE_OFFLINE_TELEM_WRITE.finditer(block):
                rhs = wm.group("rhs").strip()
                if not _is_zero_literal(rhs):
                    ln = base_line + block[: wm.start()].count("\n")
                    violations.append(
                        f"{rel}:{ln} non-zero sensor telemetry write inside offline branch: {wm.group(0).strip()[:70]}"
                    )
            for pm in RE_OFFLINE_PUSH_F.finditer(block):
                val = pm.group("val").strip()
                if not _is_zero_literal(val):
                    ln = base_line + block[: pm.start()].count("\n")
                    violations.append(
                        f"{rel}:{ln} non-zero push_f inside offline branch: {pm.group(0).strip()[:70]}"
                    )

        # 4. Hardcoded fake RF scan entries outside real scan callbacks
        for m in re.finditer(r'(?:wifi_aps\[[^\]]*\]\.ssid|ble_devs\[[^\]]*\]\.name)\s*,\s*"[^"]+"', clean):
            ln = clean[: m.start()].count("\n") + 1
            # Check surrounding 60 lines for real callback context
            ctx_start = max(0, ln - 60)
            ctx_block = "\n".join(lines[ctx_start:ln])
            if "wifi_scan_cb" not in ctx_block and "aegis_ble_scan_cback" not in ctx_block:
                violations.append(f"{rel}:{ln} hardcoded RF scan literal outside scan callback")

    if violations:
        return CheckResult(
            "Tier 1",
            "T1.2",
            "Zero Fake/Spoofed Sensor Data",
            "FAIL",
            "; ".join(violations[:5]),
            {"violation_count": len(violations), "files_scanned": len(files)},
        )
    return CheckResult(
        "Tier 1",
        "T1.2",
        "Zero Fake/Spoofed Sensor Data",
        "PASS",
        f"Scanned {len(files)} firmware/UI files: zero fake/spoofed sensor data or offline telemetry synthesis",
        {"files_scanned": len(files)},
    )


def check_t1_3_no_verbatim_dumps(repo_root: Path = REPO_ROOT) -> CheckResult:
    """T1.3: Zero verbatim font5x7 or extended ILI9341 init sequence dumps."""
    files = _iter_project_c_files(repo_root, ["common_ui", "proj_cm33_ns", "proj_cm55"])
    if not files:
        return CheckResult("Tier 1", "T1.3", "Zero font5x7 / Extended ILI9341 Dumps", "FAIL", "No source files found")

    violations: list[str] = []
    re_byte_array = re.compile(
        r"(?:uint8_t|unsigned\s+char)\s+\w+\s*\[[^\]]*\]\s*=\s*\{(?P<body>[^;]{800,})\}",
        re.DOTALL,
    )

    for fpath in files:
        raw = fpath.read_text(encoding="utf-8", errors="ignore")
        clean = strip_c_comments(raw)
        rel = str(fpath.relative_to(repo_root))

        # 1a. Verbatim font5x7 identifier
        for m in RE_FONT5X7_IDENT.finditer(clean):
            ln = clean[: m.start()].count("\n") + 1
            violations.append(f"{rel}:{ln} forbidden font5x7 identifier '{m.group(0)}'")

        # 1b. Large byte array containing Adafruit glcdfont 5-byte column signatures
        for m in re_byte_array.finditer(clean):
            body = m.group("body")
            hex_bytes = re.findall(r"0x[0-9a-fA-F]{1,2}\b|\b\d{1,3}\b", body)
            if len(hex_bytes) >= 400:
                norm = re.sub(r"\s+", "", body.upper())
                has_zero = "0X3E,0X51,0X49,0X45,0X3E" in norm
                has_a = "0X7E,0X11,0X11,0X11,0X7E" in norm
                has_bang = "0X00,0X00,0X5F,0X00,0X00" in norm
                if has_zero and (has_a or has_bang):
                    ln = clean[: m.start()].count("\n") + 1
                    violations.append(f"{rel}:{ln} verbatim glcdfont/font5x7 byte table detected")

        # 2. Extended ILI9341 init dumps (while permitting 7-cmd minimal init)
        # Skip Ethos-U55 Vela/TFLite neural-network model weight blobs (e.g. *_U55_*model*.c)
        if re.search(r"u55.*model|model_data", fpath.name, re.IGNORECASE):
            continue

        for m in RE_ILI_ADAF_MACROS.finditer(clean):
            ln = clean[: m.start()].count("\n") + 1
            violations.append(f"{rel}:{ln} Adafruit ILI9341 init macro '{m.group(0)}'")

        if re.search(r"0x0F\s*,\s*0x31\s*,\s*0x2B", clean, re.IGNORECASE) or re.search(
            r"0x00\s*,\s*0x0E\s*,\s*0x14", clean, re.IGNORECASE
        ):
            violations.append(f"{rel}: verbatim ILI9341 15-byte gamma curve array detected")

        for ln, block in _extract_brace_blocks(clean):
            hex_tokens = re.findall(r"0x([0-9a-fA-F]{2})[uUlL]*\b", block)
            # Ignore huge non-display binary blobs (e.g. ML weights >512 bytes without display context)
            if len(hex_tokens) > 512 and not re.search(r"(?:ILI9341|hud_tft_cmd|tft_cmd|writecommand|0x36|0x3A)", block, re.IGNORECASE):
                continue
            vals = {int(h, 16) for h in hex_tokens}
            strict_hits = vals & EXT_ILI_STRICT_OPCODES
            broad_hits = vals & EXT_ILI_BROAD_OPCODES
            if len(strict_hits) >= 3 or len(broad_hits) >= 5:
                hex_list = ", ".join(f"0x{v:02X}" for v in sorted(strict_hits or broad_hits))
                violations.append(f"{rel}:{ln} extended ILI9341 init opcode dump ({hex_list})")

    if violations:
        return CheckResult(
            "Tier 1",
            "T1.3",
            "Zero font5x7 / Extended ILI9341 Dumps",
            "FAIL",
            "; ".join(violations[:5]),
            {"violation_count": len(violations), "files_scanned": len(files)},
        )
    return CheckResult(
        "Tier 1",
        "T1.3",
        "Zero font5x7 / Extended ILI9341 Dumps",
        "PASS",
        f"Scanned {len(files)} files: zero verbatim font5x7 or extended ILI9341 dumps",
        {"files_scanned": len(files)},
    )


def check_t1_4_build_and_isolation(
    repo_root: Path = REPO_ROOT,
    run_build: bool = False,
    capture_dir: Optional[Path] = None,
    endian: str = "auto",
    strict: bool = False,
) -> list[CheckResult]:
    """T1.4: proj_cm55/Makefile -O2, tests/e2e/ isolation, optional --build & frame sanity."""
    results: list[CheckResult] = []

    # 1. proj_cm55/Makefile -O2 check
    cm55_mk = repo_root / "proj_cm55" / "Makefile"
    if not cm55_mk.exists():
        results.append(CheckResult("Tier 1", "T1.4a", "CM55 -O2 Optimization", "FAIL", "proj_cm55/Makefile missing"))
    else:
        mk_lines = [ln.split("#", 1)[0] for ln in cm55_mk.read_text(encoding="utf-8", errors="ignore").splitlines()]
        mk_clean = "\n".join(mk_lines)
        has_o2 = bool(re.search(r"^\s*CFLAGS\s*[:+]?=.*\s-O2\b|^\s*CFLAGS\s*[:+]?=\s*-O2\b", mk_clean, re.MULTILINE))
        cflags_file = repo_root / "proj_cm55" / "build" / ".cflags"
        cflags_note = "no .cflags"
        cflags_ok = True
        if cflags_file.exists():
            cf_txt = cflags_file.read_text(encoding="utf-8", errors="ignore")
            o2_idx = cf_txt.rfind("-O2")
            og_idx = max(cf_txt.rfind("-Og"), cf_txt.rfind("-O0"))
            if o2_idx == -1 or o2_idx < og_idx:
                cflags_ok = False
                cflags_note = ".cflags lacks trailing -O2"
            else:
                cflags_note = ".cflags -O2 active"

        cm55_main = repo_root / "proj_cm55" / "main.c"
        pragma_o2 = cm55_main.exists() and bool(
            re.search(r'#\s*pragma\s+GCC\s+optimize\s*\(\s*"O2"\s*\)', cm55_main.read_text(encoding="utf-8", errors="ignore"))
        )
        if (has_o2 and cflags_ok) or pragma_o2:
            results.append(
                CheckResult(
                    "Tier 1",
                    "T1.4a",
                    "CM55 -O2 Optimization",
                    "PASS",
                    f"CM55 -O2 active ({cflags_note if (has_o2 and cflags_ok) else 'pragma GCC optimize(O2) in proj_cm55/main.c'})",
                )
            )
        else:
            results.append(
                CheckResult(
                    "Tier 1",
                    "T1.4a",
                    "CM55 -O2 Optimization",
                    "FAIL",
                    f"proj_cm55/Makefile missing -O2 in CFLAGS ({cflags_note})",
                )
            )

    # 2. tests/e2e/ build isolation check
    iso_issues: list[str] = []
    for sub in ("proj_cm33_ns", "proj_cm33_s", "proj_cm55"):
        if (repo_root / sub / "tests" / "e2e").exists():
            iso_issues.append(f"tests/e2e found inside firmware subdir {sub}/")

    scan_paths: list[Path] = []
    for pat in ("Makefile", "*.mk", "proj_*/Makefile", "proj_*/build/.sources", "proj_*/build/.includes", "proj_*/build/compile_commands.json"):
        scan_paths.extend(repo_root.glob(pat))
    for sp in scan_paths:
        if not sp.is_file():
            continue
        txt = sp.read_text(encoding="utf-8", errors="ignore")
        if "tests/e2e" in txt or "tests\\e2e" in txt or re.search(r"(?:^|[/\s\"'])sim/", txt):
            iso_issues.append(f"Build metadata {sp.relative_to(repo_root)} references tests/e2e or sim/")

    if iso_issues:
        results.append(
            CheckResult("Tier 1", "T1.4b", "E2E Build Isolation", "FAIL", "; ".join(iso_issues[:4]))
        )
    else:
        results.append(
            CheckResult(
                "Tier 1",
                "T1.4b",
                "E2E Build Isolation",
                "PASS",
                f"Verified tests/e2e/ isolated from firmware Makefiles and {len(scan_paths)} build metadata files",
            )
        )

    # 3. Optional ModusToolbox 3.9 build check
    if run_build:
        try:
            proc = run_mtb_make("build", jobs=4, repo_root=repo_root, allow_program=False)
            elfs = [
                repo_root / "build" / "app_combined.hex",
                repo_root / "proj_cm33_ns" / "build" / "last_config" / "proj_cm33_ns.elf",
                repo_root / "proj_cm55" / "build" / "last_config" / "proj_cm55.elf",
            ]
            missing_art = [str(p.relative_to(repo_root)) for p in elfs if not p.exists()]
            if proc.returncode == 0 and not missing_art:
                results.append(
                    CheckResult(
                        "Tier 1",
                        "T1.4c",
                        "ModusToolbox 3.9 Build",
                        "PASS",
                        "make -j4 build succeeded with zero errors and produced all core artifacts",
                    )
                )
            else:
                tail = " | ".join((proc.stderr or proc.stdout).splitlines()[-5:])
                results.append(
                    CheckResult(
                        "Tier 1",
                        "T1.4c",
                        "ModusToolbox 3.9 Build",
                        "FAIL",
                        f"rc={proc.returncode}, missing={missing_art}; {tail}",
                    )
                )
        except Exception as exc:
            results.append(CheckResult("Tier 1", "T1.4c", "ModusToolbox 3.9 Build", "FAIL", str(exc)))
    else:
        results.append(
            CheckResult(
                "Tier 1",
                "T1.4c",
                "ModusToolbox 3.9 Build",
                "SKIP",
                "Skipped live make -j4 build (pass --build to execute)",
            )
        )

    # 4. Basic 320x240 capture sanity check (if capture_dir supplied)
    if capture_dir is not None and capture_dir.exists():
        frames = sorted(
            [p for p in capture_dir.rglob("*") if p.is_file() and p.suffix.lower() in (".png", ".bin", ".rgb565")]
        )
        # Skip rubric_pack artifacts if re-scanning a dir
        frames = [p for p in frames if "rubric_pack" not in p.parts and "orb_fb" not in p.name]
        if not frames:
            results.append(
                CheckResult(
                    "Tier 1",
                    "T1.4d",
                    "Capture Frame 320x240 Sanity",
                    "FAIL" if strict else "SKIP",
                    f"No 320x240 PNG/RGB565 captures found in {capture_dir}",
                )
            )
        else:
            bad: list[str] = []
            for fp in frames:
                try:
                    rgb = load_frame(fp, endian=endian)
                    if rgb.shape != (HUD_H, HUD_W, 3):
                        bad.append(f"{fp.name}: shape {rgb.shape} != (240, 320, 3)")
                        continue
                    bg = modal_color(rgb)
                    bg_luma = float(rgb_luma(bg))
                    fg_ratio = float(np.mean(np.max(np.abs(rgb.astype(np.int16) - bg.astype(np.int16)), axis=-1) > 20))
                    if bg_luma >= 45.0 or not (0.05 <= fg_ratio <= 0.92):
                        bad.append(f"{fp.name}: bg_luma={bg_luma:.1f}, fg_ratio={fg_ratio:.2%}")
                except Exception as exc:
                    bad.append(f"{fp.name}: {exc}")
            if bad:
                results.append(
                    CheckResult(
                        "Tier 1",
                        "T1.4d",
                        "Capture Frame 320x240 Sanity",
                        "FAIL",
                        "; ".join(bad[:4]),
                    )
                )
            else:
                results.append(
                    CheckResult(
                        "Tier 1",
                        "T1.4d",
                        "Capture Frame 320x240 Sanity",
                        "PASS",
                        f"Validated {len(frames)} 320x240 frames (dark bg, 5%..92% active pixels)",
                        {"frame_count": len(frames)},
                    )
                )
    else:
        results.append(
            CheckResult(
                "Tier 1",
                "T1.4d",
                "Capture Frame 320x240 Sanity",
                "FAIL" if strict else "SKIP",
                "No --capture-dir provided for 320x240 frame sanity check",
            )
        )

    return results


def run_tier1(
    repo_root: Path = REPO_ROOT,
    run_build: bool = False,
    capture_dir: Optional[Path] = None,
    endian: str = "auto",
    strict: bool = False,
) -> list[CheckResult]:
    results = [
        check_t1_1_pure_hal(repo_root),
        check_t1_2_no_fake_data(repo_root),
        check_t1_3_no_verbatim_dumps(repo_root),
    ]
    results.extend(check_t1_4_build_and_isolation(repo_root, run_build=run_build, capture_dir=capture_dir, endian=endian, strict=strict))
    return results
