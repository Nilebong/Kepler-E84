#!/usr/bin/env python3
"""Verify that common_ui/hud_render.h and common_ui/orb_render.h compile cleanly
as pure C11 without any BSP, PDL, FreeRTOS, stdio, or math.h dependencies.
"""

from pathlib import Path
import re
import subprocess
import sys

GCC_PATH = Path(r"E:/modustoobox/mtbgccpackage/gcc/bin/arm-none-eabi-gcc.exe")
REPO_ROOT = Path(__file__).resolve().parent.parent
COMMON_UI_DIR = REPO_ROOT / "common_ui"

FORBIDDEN_INCLUDES = (
    "cy_pdl.h",
    "cybsp.h",
    "FreeRTOS.h",
    "task.h",
    "semphr.h",
    "math.h",
    "stdio.h",
    "stdlib.h",
)

TEST_SNIPPET = r"""
#include "hud_render.h"
#include "orb_render.h"

static uint16_t s_static_fb[HUD_W * HUD_H];
static uint16_t s_work_fb[HUD_W * HUD_H];
static uint8_t  s_heat[ORB_RENDER_W * ORB_RENDER_H];
static uint16_t s_orb_fb[ORB_RENDER_W * ORB_RENDER_H];

void common_ui_purity_smoke(void)
{
    hud_state_t st;
    memset(&st, 0, sizeof(st));
    st.screen = SCR_MAIN;
    st.theme_id = 1U;
    st.orb_ack_seq = 1U;

    orb_render_params_t op;
    memset(&op, 0, sizeof(op));
    op.theme_id = 1U;
    op.pulse = 3U;
    op.frame_tick = 10U;
    orb_render_frame(&op, s_heat, s_orb_fb);

    hud_render_init_theme(st.theme_id);
    const hud_theme_t *th = hud_get_theme(st.theme_id);
    (void)th;

    hud_render_reset_cache();
    hud_render_chrome(s_static_fb, (uint8_t)st.screen, st.theme_id, (uint8_t)st.detail_id);

    hud_dirty_list_t dirty;
    hud_render_dynamic(&st, s_static_fb, s_work_fb, s_orb_fb, &dirty);
}
"""


def main() -> int:
    if not GCC_PATH.exists():
        print(f"ERROR: Compiler not found at {GCC_PATH}", file=sys.stderr)
        return 2

    for hdr in ("hud_render.h", "orb_render.h"):
        hdr_path = COMMON_UI_DIR / hdr
        if not hdr_path.exists():
            print(f"ERROR: Missing header {hdr_path}", file=sys.stderr)
            return 2
        text = hdr_path.read_text(encoding="utf-8")
        for inc in FORBIDDEN_INCLUDES:
            if re.search(rf'#\s*include\s*[<"]{re.escape(inc)}[>"]', text):
                print(f"ERROR: Forbidden include '{inc}' found in {hdr}", file=sys.stderr)
                return 1

    cmd = [
        str(GCC_PATH),
        "-mcpu=cortex-m33",
        "-mthumb",
        "-std=c11",
        "-fsyntax-only",
        "-Wall",
        "-Wextra",
        "-Werror",
        f"-I{COMMON_UI_DIR.as_posix()}",
        "-x",
        "c",
        "-",
    ]
    res = subprocess.run(cmd, input=TEST_SNIPPET, text=True, capture_output=True)
    if res.stdout:
        print(res.stdout, end="")
    if res.stderr:
        print(res.stderr, file=sys.stderr, end="")
    if res.returncode != 0:
        print(f"ERROR: Pure-C HAL check failed with exit code {res.returncode}", file=sys.stderr)
        return res.returncode

    print("PASS: common_ui/hud_render.h and common_ui/orb_render.h compiled cleanly as pure C11 (-Wall -Wextra -Werror).")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
