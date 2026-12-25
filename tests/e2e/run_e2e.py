"""Unified opaque-box E2E CLI runner for KEPLER-E84 TFT Dashboard & HUD."""

from __future__ import annotations

import argparse
import datetime
import json
import sys
import traceback
from pathlib import Path
from typing import Optional

# Ensure tests/e2e/ is importable regardless of cwd
E2E_DIR = Path(__file__).resolve().parent
if str(E2E_DIR) not in sys.path:
    sys.path.insert(0, str(E2E_DIR))

from e2e_common import CheckResult, REPO_ROOT  # noqa: E402
from tier1_integrity import run_tier1  # noqa: E402
from tier2_layout_bounds import run_tier2  # noqa: E402
from tier3_cross_feature import run_tier3  # noqa: E402
from tier4_hardware_rubric import run_tier4  # noqa: E402


def _write_reports(report_path: Path, results: list[CheckResult], args: argparse.Namespace) -> None:
    if report_path.suffix.lower() == ".json":
        json_path = report_path
        md_path = report_path.with_suffix(".md")
    elif report_path.suffix.lower() == ".md":
        md_path = report_path
        json_path = report_path.with_suffix(".json")
    else:
        json_path = report_path.with_suffix(".json")
        md_path = report_path.with_suffix(".md")

    json_path.parent.mkdir(parents=True, exist_ok=True)
    summary = {
        "timestamp_utc": datetime.datetime.now(datetime.timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ"),
        "mode": "hardware" if args.hardware else "offline",
        "tier": args.tier,
        "counts": {
            "pass": sum(1 for r in results if r.status == "PASS"),
            "fail": sum(1 for r in results if r.status == "FAIL"),
            "skip": sum(1 for r in results if r.status == "SKIP"),
        },
        "results": [r.to_dict() for r in results],
    }
    json_path.write_text(json.dumps(summary, indent=2), encoding="utf-8")

    md_lines = [
        "# KEPLER-E84 E2E Verification Report",
        "",
        f"- **Timestamp (UTC)**: {summary['timestamp_utc']}",
        f"- **Mode**: `{summary['mode']}` | **Tier**: `{args.tier}` | **Strict**: `{args.strict}`",
        f"- **Counts**: PASS={summary['counts']['pass']} | FAIL={summary['counts']['fail']} | SKIP={summary['counts']['skip']}",
        "",
        "| Tier | ID | Check | Status | Detail |",
        "|---|---|---|---|---|",
    ]
    for r in results:
        detail_esc = r.detail.replace("|", "\\|")
        md_lines.append(f"| {r.tier} | {r.check_id} | {r.title} | **{r.status}** | {detail_esc} |")
    md_path.write_text("\n".join(md_lines) + "\n", encoding="utf-8")


def _print_summary(results: list[CheckResult]) -> None:
    print("=" * 84)
    print("KEPLER-E84 E2E VERIFICATION SUMMARY")
    print("=" * 84)
    for r in results:
        print(f"[{r.status:4s}] {r.tier} {r.check_id:5s} | {r.title}: {r.detail}")
    p = sum(1 for r in results if r.status == "PASS")
    f = sum(1 for r in results if r.status == "FAIL")
    s = sum(1 for r in results if r.status == "SKIP")
    print("-" * 84)
    print(f"TOTAL: {len(results)} checks | PASS={p} | FAIL={f} | SKIP={s}")
    print("=" * 84)


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="KEPLER-E84 Opaque-Box E2E Test Runner")
    parser.add_argument("--tier", choices=("1", "2", "3", "4", "all"), default="all", help="Tier to execute")

    mode_grp = parser.add_mutually_exclusive_group()
    mode_grp.add_argument("--offline", action="store_true", help="Safe offline mode (default; never touches hardware)")
    mode_grp.add_argument("--hardware", action="store_true", help="Enable live KitProg3/SWD/COM14 hardware checks")

    parser.add_argument("--build", action="store_true", help="Run ModusToolbox make -j4 build in Tier 1")
    parser.add_argument("--flash", action="store_true", help="Run make -j4 program in Tier 4 (requires --hardware)")
    parser.add_argument("--self-test", action="store_true", help="Run isolated offline positive/negative self-test suite")
    parser.add_argument("--capture-dir", type=Path, default=None, help="Directory with 320x240 PNG/RGB565 captures")
    parser.add_argument("--strict", action="store_true", help="Fail if any check is skipped")
    parser.add_argument("--endian", choices=("auto", "big", "little"), default="auto", help="RGB565 byte order")
    parser.add_argument("--com-port", default="COM14", help="Serial port for hardware telemetry")
    parser.add_argument("--baud", type=int, default=115200, help="Serial baud rate")
    parser.add_argument("--duration", type=float, default=12.0, help="Serial capture duration in seconds")
    parser.add_argument("--report", type=Path, default=None, help="Output report path (.json / .md)")
    return parser


def main(argv: Optional[list[str]] = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)

    if args.self_test:
        import unittest
        import test_e2e_self

        suite = unittest.defaultTestLoader.loadTestsFromModule(test_e2e_self)
        runner = unittest.TextTestRunner(verbosity=2)
        res = runner.run(suite)
        return 0 if res.wasSuccessful() else 1

    if args.flash and not args.hardware:
        print("[FAIL] --flash requires --hardware (refusing to program board in --offline mode)")
        return 2

    results: list[CheckResult] = []
    tiers_to_run = {"1", "2", "3", "4"} if args.tier == "all" else {args.tier}

    try:
        if "1" in tiers_to_run:
            results.extend(
                run_tier1(
                    repo_root=REPO_ROOT,
                    run_build=args.build,
                    capture_dir=args.capture_dir,
                    endian=args.endian,
                    strict=args.strict,
                )
            )
        if "2" in tiers_to_run:
            results.extend(
                run_tier2(
                    capture_dir=args.capture_dir,
                    endian=args.endian,
                    strict=args.strict,
                )
            )
        if "3" in tiers_to_run:
            results.extend(
                run_tier3(
                    repo_root=REPO_ROOT,
                    capture_dir=args.capture_dir,
                    endian=args.endian,
                    strict=args.strict,
                )
            )
        if "4" in tiers_to_run:
            results.extend(
                run_tier4(
                    repo_root=REPO_ROOT,
                    hardware=args.hardware,
                    flash=args.flash,
                    capture_dir=args.capture_dir,
                    endian=args.endian,
                    com_port=args.com_port,
                    baud=args.baud,
                    duration_s=args.duration,
                    strict=args.strict,
                    objective_results=list(results),
                )
            )
    except Exception as exc:
        results.append(
            CheckResult(
                "Runner",
                "ERR",
                "Unhandled Runner Exception",
                "FAIL",
                f"{exc} ({traceback.format_exc().splitlines()[-1]})",
            )
        )

    _print_summary(results)

    if args.report is not None:
        try:
            _write_reports(args.report, results, args)
        except Exception as exc:
            print(f"[WARN] Failed to write report to {args.report}: {exc}")

    fail_count = sum(1 for r in results if r.status == "FAIL")
    skip_count = sum(1 for r in results if r.status == "SKIP")
    if fail_count > 0:
        return 1
    if args.strict and skip_count > 0:
        return 1
    if args.hardware:
        # In --hardware mode, T4.2/T4.3/T4.4 are required; T4.1 is required only if --flash
        req_hw_skips = [
            r for r in results if r.tier == "Tier 4" and r.status == "SKIP" and (r.check_id != "T4.1" or args.flash)
        ]
        if req_hw_skips:
            return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
