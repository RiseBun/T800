#!/usr/bin/env python3
"""Offline verification suite: syntax checks, UI DOM contract checks, and unit tests."""
from __future__ import annotations

import os
import py_compile
import re
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def check_python_syntax() -> list[str]:
    errors = []
    for folder in ("scripts", "voice", "src", "tests"):
        base = ROOT / folder
        if not base.is_dir():
            continue
        for pyf in sorted(base.rglob("*.py")):
            try:
                py_compile.compile(str(pyf), doraise=True)
            except py_compile.PyCompileError as exc:
                errors.append(f"{pyf.relative_to(ROOT)}: {exc}")
    return errors


def check_web_ui_contracts() -> list[str]:
    errors = []
    html = (ROOT / "web" / "index.html").read_text(encoding="utf-8")
    js = (ROOT / "web" / "app.js").read_text(encoding="utf-8")
    css = (ROOT / "web" / "style.css").read_text(encoding="utf-8")

    # 1. Verify every $('id') referenced in app.js exists in index.html
    html_ids = set(re.findall(r'\bid="([^"]+)"', html))
    js_ids = sorted(set(re.findall(r"\$\(\s*'([^']+)'\s*\)", js)))
    missing_ids = [i for i in js_ids if i not in html_ids]
    if missing_ids:
        errors.append(f"app.js references missing HTML IDs: {missing_ids}")

    # 2. Verify zero inline styles or external CDN URLs (strict offline CSP)
    if re.search(r'\sstyle="', html):
        errors.append("index.html contains inline style attributes (violates strict CSP)")
    for name, content in (("index.html", html), ("style.css", css), ("app.js", js)):
        if re.search(r"https?://(?:fonts\.googleapis|cdn\.|unpkg\.com|cdnjs\.)", content):
            errors.append(f"{name} references external CDN resources")

    # 3. Optional JS syntax check via node if available
    try:
        res = subprocess.run(["node", "--check", str(ROOT / "web" / "app.js")], capture_output=True, text=True, timeout=10)
        if res.returncode != 0:
            errors.append(f"app.js syntax error: {res.stderr.strip()}")
    except FileNotFoundError:
        pass

    return errors


def run_offline_unit_tests() -> tuple[list[str], list[tuple[str, str]]]:
    env = os.environ.copy()
    py_paths = [
        str(ROOT / "scripts"),
        str(ROOT / "voice"),
        str(ROOT / "src" / "embuddy_mapping"),
        str(ROOT / "src" / "embuddy_perception"),
    ]
    if env.get("PYTHONPATH"):
        py_paths.append(env["PYTHONPATH"])
    env["PYTHONPATH"] = os.pathsep.join(py_paths)

    selected = [
        "test_voice_and_paths.py",
        "validate_web_console.py",
        "validate_route_execution.py",
        "validate_route_path.py",
        "validate_route_simulation.py",
        "validate_route_obstacles.py",
        "validate_route_workflow.py",
        "validate_navigation_geometry.py",
        "validate_navigation_policy.py",
        "validate_cloud_exclusion.py",
        "validate_voxel_store.py",
        "validate_mapping_readiness.py",
        "validate_mapping_startup_guards.py",
        "validate_odin_recovery.py",
        "validate_tour_session.py",
        "validate_body_motion_state.py",
    ]
    passed, failed = [], []
    for name in selected:
        script = ROOT / "tests" / "offline" / name
        if not script.is_file():
            continue
        res = subprocess.run([sys.executable, str(script)], cwd=str(ROOT), env=env, capture_output=True, text=True, timeout=60)
        if res.returncode == 0:
            passed.append(name)
        else:
            detail = (res.stderr or res.stdout).strip().splitlines()[-3:]
            failed.append((name, " | ".join(detail)))
    return passed, failed


def main() -> int:
    print("[1/3] Checking Python syntax across all files...")
    syn_err = check_python_syntax()
    if syn_err:
        print("FAIL syntax:", *syn_err, sep="\n  ")
        return 1
    print("  OK: all Python files compiled cleanly.")

    print("[2/3] Checking Embuddy Web UI DOM & CSP contracts...")
    ui_err = check_web_ui_contracts()
    if ui_err:
        print("FAIL UI:", *ui_err, sep="\n  ")
        return 1
    print("  OK: all DOM IDs, CSP rules, and JS syntax verified.")

    print("[3/3] Running offline regression test suite...")
    passed, failed = run_offline_unit_tests()
    print(f"  Passed: {len(passed)}, Failed: {len(failed)}")
    for name, msg in failed:
        print(f"  FAIL {name}: {msg}")
    return 0 if not failed else 1


if __name__ == "__main__":
    raise SystemExit(main())
