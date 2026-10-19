#!/usr/bin/env python3

import os
import shutil
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent

WORKSPACES = [
    "map_matching_ws",
    "navigator_ws",
    "osm_ws",
    "vascosim",
]

DIRS_TO_REMOVE = ["build", "install", "log"]


def clean_workspaces():
    print("\n========== PHASE 1: CLEAN ALL WORKSPACES ==========\n")

    for workspace in WORKSPACES:
        workspace_path = ROOT / workspace

        if not workspace_path.is_dir():
            print(f"[SKIP] Directory not found: {workspace_path}")
            continue

        print(f"\n[CLEAN] {workspace}")

        for directory in DIRS_TO_REMOVE:
            target = workspace_path / directory

            if target.exists() or target.is_symlink():
                print(f"  Removing {target}")
                if target.is_dir() and not target.is_symlink():
                    shutil.rmtree(target)
                else:
                    target.unlink()
            else:
                print(f"  Not found: {directory}")

    print("\n========== CLEANING COMPLETE ==========\n")


def build_workspaces():
    print("\n========== PHASE 2: SOURCE BASHRC ==========\n")

    # Source bashrc and build in the same shell so the
    # environment is available to every subsequent build.
    build_commands = [
        "source ~/.bashrc",
        "set -e",
    ]

    print("========== PHASE 3: BUILD ALL WORKSPACES ==========\n")

    for workspace in WORKSPACES:
        workspace_path = ROOT / workspace

        if not workspace_path.is_dir():
            continue

        if not (workspace_path / "src").is_dir():
            print(f"[SKIP] {workspace}: no src/ directory")
            continue

        print(f"\n[BUILD] {workspace}")
        print("=" * 60)

        command = (
            "source ~/.bashrc && "
            f"cd {str(workspace_path)!r} && "
            "colcon build --symlink-install"
        )

        result = subprocess.run(
            ["bash", "-c", command],
            cwd=ROOT,
        )

        if result.returncode != 0:
            print(
                f"\n[ERROR] Build failed for {workspace} "
                f"(exit code {result.returncode})."
            )
            sys.exit(result.returncode)

        print(f"\n[SUCCESS] {workspace} built successfully.")

    print("\n========== ALL BUILDS COMPLETE ==========\n")


if __name__ == "__main__":
    clean_workspaces()
    build_workspaces()
