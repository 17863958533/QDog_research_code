"""Check this tree offline. The optional ROS build has its own tests."""
from pathlib import Path
import argparse
import ast
import hashlib
import subprocess
import sys
import xml.etree.ElementTree as ET

import yaml

ROOT = Path(__file__).resolve().parents[1]


def check_sources():
    src = ROOT / "ros1" / "src"
    for path in [*src.glob("*/package.xml"), *src.rglob("*.launch")]:
        ET.parse(path)
    for path in src.rglob("*.yaml"):
        yaml.safe_load(path.read_text(encoding="utf-8"))
    for folder in ("evaluation", "ros1/src", "platform", "tests", "tools"):
        for path in (ROOT / folder).rglob("*.py"):
            ast.parse(path.read_bytes(), filename=str(path))
    manifest = ROOT / "docs" / "inputs.sha256"
    for line in manifest.read_text(encoding="utf-8").splitlines():
        expected, name = line.split("  ", 1)
        if hashlib.sha256((ROOT / name).read_bytes()).hexdigest() != expected:
            raise ValueError("Input changed: " + name)


def run(*args, cwd="."):
    print("\n[{}] {}".format(cwd, " ".join(args)), flush=True)
    subprocess.run([sys.executable, "-B", *args], cwd=ROOT / cwd, check=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--graph", type=Path, help="Path to the compiled check_graph executable")
    args = parser.parse_args()
    check_sources()
    run("tests/test_edits.py")
    for path in ("platform/mission", "platform/console", "platform/interlock",
                 "ros1/src/qdog_lidar_bridge"):
        run("-m", "unittest", "discover", "-s", "tests", cwd=path)
    run("tools/plan.py", "Stacked", "H01")
    run("evaluation/sensors/coverage.py")
    run("evaluation/registration/check.py")
    run("evaluation/building/check.py")
    run("evaluation/workshop/replay.py", "--check")
    run("evaluation/tracker/check.py")
    run("evaluation/benchmark/reproduce.py")
    if args.graph:
        run("tests/native/compare.py", str(args.graph.resolve()))
    print("\nOffline checks complete.")


if __name__ == "__main__":
    main()
