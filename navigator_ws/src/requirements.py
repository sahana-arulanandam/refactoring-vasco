#!/usr/bin/env python3

"""
generate_requirements.py

Scan a Python project/workspace with pipreqs and generate a clean,
exact-version requirements.txt.

Usage:

    python3 generate_requirements.py /path/to/project

Example:

    python3 generate_requirements.py ./yolo_project

The script:

  1. Takes a directory as input.
  2. Recursively scans it using pipreqs.
  3. Ignores common generated/virtual-environment directories.
  4. Detects third-party Python imports.
  5. Resolves detected packages against the CURRENT Python environment.
  6. Pins them to exact versions using ==.
  7. Writes requirements.txt into the supplied directory.

Example output:

    numpy==2.3.2
    opencv-python==4.12.0.88
    requests==2.34.2
    ultralytics==8.3.203

IMPORTANT:

The versions in requirements.txt are the versions installed in the
Python environment running this script.

For example:

    /usr/bin/python3 generate_requirements.py ./yolo_project

uses packages available to /usr/bin/python3.

If you use a virtual environment:

    source .venv/bin/activate
    python generate_requirements.py ./yolo_project
"""

from __future__ import annotations

import argparse
import importlib.metadata
import re
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path


# ---------------------------------------------------------------------------
# Directories that should never be scanned.
#
# This is particularly useful for ROS workspaces, where there may be
# build/, install/, and log/ directories containing generated Python files.
# ---------------------------------------------------------------------------

EXCLUDED_DIRECTORIES = {
    ".git",
    ".hg",
    ".svn",

    ".venv",
    "venv",
    "env",
    ".env",

    "__pycache__",

    ".mypy_cache",
    ".pytest_cache",
    ".ruff_cache",
    ".tox",

    "build",
    "dist",
    "install",
    "log",

    "node_modules",

    ".eggs",
    "eggs",
}


# ---------------------------------------------------------------------------
# Common Python import name -> PyPI distribution name mappings.
#
# pipreqs handles many packages itself, but import names and PyPI package
# names are not always identical.
# ---------------------------------------------------------------------------

IMPORT_TO_PACKAGE = {
    "cv2": "opencv-python",
    "PIL": "Pillow",
    "sklearn": "scikit-learn",
    "yaml": "PyYAML",
    "dotenv": "python-dotenv",
    "bs4": "beautifulsoup4",
    "dateutil": "python-dateutil",
    "jwt": "PyJWT",
    "Crypto": "pycryptodome",
    "googleapiclient": "google-api-python-client",
    "OpenSSL": "pyOpenSSL",
    "serial": "pyserial",
    "multipart": "python-multipart",
    "MySQLdb": "mysqlclient",
    "psycopg2": "psycopg2-binary",
    "magic": "python-magic",
}


# ---------------------------------------------------------------------------
# Packages that are commonly installed as part of ROS/system Python and
# should NOT normally appear in a PyPI requirements.txt.
#
# This list is intentionally conservative.
#
# If your project actually gets one of these from PyPI, remove it from this
# list.
# ---------------------------------------------------------------------------

ROS_AND_SYSTEM_PACKAGES = {
    "rclpy",
    "rclcpp",

    "sensor-msgs",
    "std-msgs",
    "geometry-msgs",
    "nav-msgs",
    "vision-msgs",
    "builtin-interfaces",
    "action-msgs",
    "example-interfaces",

    "tf2-ros",
    "tf2-py",
    "tf2-geometry-msgs",

    "cv-bridge",
    "image-geometry",

    "ros2cli",
    "ros2pkg",
    "ros2run",
    "ros2topic",
    "ros2service",
    "ros2node",
    "ros2interface",
    "ros2param",
    "ros2action",
    "ros2launch",

    "ament-cmake",
    "ament-index-python",
    "catkin-pkg",

    "launch",
    "launch-ros",
    "launch-testing",
    "launch-testing-ros",

    "rosidl-runtime-py",
    "rosidl-parser",
    "rosidl-generator-py",

    "nav2-simple-commander",

    "setuptools",
}


# ---------------------------------------------------------------------------
# Helpers
# ---------------------------------------------------------------------------

def normalize_name(name: str) -> str:
    """
    Normalize a Python package/distribution name according to the
    normalization used by Python packaging.
    """

    return re.sub(r"[-_.]+", "-", name).lower()


def find_pipreqs() -> str:
    """
    Locate the pipreqs executable.

    We intentionally DO NOT use:

        python -m pipreqs

    because pipreqs 0.4.13 does not provide pipreqs.__main__.
    """

    executable = shutil.which("pipreqs")

    if executable:
        return executable

    candidates = [
        "/usr/local/bin/pipreqs",
        "/usr/bin/pipreqs",
    ]

    for candidate in candidates:
        path = Path(candidate)

        if path.is_file() and path.stat().st_mode & 0o111:
            return str(path)

    raise RuntimeError(
        "Could not find the pipreqs executable.\n\n"
        "Try:\n"
        "    python3 -m pip install pipreqs\n\n"
        "Then verify:\n"
        "    which pipreqs\n"
        "    pipreqs --version"
    )


def check_pipreqs() -> str:
    """
    Check that pipreqs is installed and return its executable path.
    """

    executable = find_pipreqs()

    try:
        result = subprocess.run(
            [executable, "--version"],
            capture_output=True,
            text=True,
            check=False,
        )
    except OSError as exc:
        raise RuntimeError(
            f"Could not execute pipreqs at {executable}: {exc}"
        )

    if result.returncode != 0:
        raise RuntimeError(
            f"pipreqs was found at {executable}, but could not be executed.\n"
            f"{result.stderr.strip()}"
        )

    version = result.stdout.strip() or result.stderr.strip()

    print(f"Using pipreqs: {executable}")
    print(f"pipreqs version: {version}")

    return executable


def find_python_files(workspace: Path) -> list[Path]:
    """
    Recursively find Python files while skipping excluded directories.
    """

    python_files: list[Path] = []

    for path in workspace.rglob("*.py"):

        # Check every parent directory relative to workspace.
        try:
            relative = path.relative_to(workspace)
        except ValueError:
            continue

        if any(
            part in EXCLUDED_DIRECTORIES
            for part in relative.parts[:-1]
        ):
            continue

        python_files.append(path)

    return sorted(python_files)


def run_pipreqs(
    pipreqs_executable: str,
    workspace: Path,
    output_file: Path,
) -> None:
    """
    Run pipreqs against the supplied workspace.

    pipreqs 0.4.13 is invoked through its console executable.
    """

    print()
    print("Running pipreqs...")

    command = [
        pipreqs_executable,
        str(workspace),
        "--force",
        "--savepath",
        str(output_file),
        "--ignore",
        ",".join(sorted(EXCLUDED_DIRECTORIES)),
    ]

    print("Command:")
    print("  " + " ".join(command))
    print()

    try:
        result = subprocess.run(
            command,
            capture_output=True,
            text=True,
            check=False,
        )
    except OSError as exc:
        raise RuntimeError(
            f"Failed to execute pipreqs: {exc}"
        )

    if result.stdout.strip():
        print(result.stdout.strip())

    if result.stderr.strip():
        print(result.stderr.strip())

    if result.returncode != 0:
        raise RuntimeError(
            f"pipreqs failed with exit code {result.returncode}."
        )


def parse_pipreqs_output(path: Path) -> list[str]:
    """
    Read package names from pipreqs output.

    Handles lines such as:

        numpy
        requests==2.31.0
        opencv-python>=4.0
    """

    if not path.exists():
        return []

    packages: list[str] = []

    for raw_line in path.read_text(
        encoding="utf-8",
        errors="replace",
    ).splitlines():

        line = raw_line.strip()

        if not line:
            continue

        if line.startswith("#"):
            continue

        # Remove inline comments.
        line = line.split("#", 1)[0].strip()

        if not line:
            continue

        # Remove version constraints.
        #
        # Examples:
        #
        #   numpy==1.25
        #   requests>=2.0
        #   pandas~=2.0
        #
        package = re.split(
            r"[<>=!~\[]",
            line,
            maxsplit=1,
        )[0].strip()

        if package:
            packages.append(package)

    return sorted(
        set(packages),
        key=str.lower,
    )


def distribution_for_package(
    package_name: str,
) -> importlib.metadata.Distribution | None:
    """
    Find the installed distribution corresponding to a package/import name.
    """

    # First try explicit mapping.
    mapped_name = IMPORT_TO_PACKAGE.get(
        package_name,
        package_name,
    )

    candidates = [
        package_name,
        mapped_name,
    ]

    for candidate in candidates:
        try:
            return importlib.metadata.distribution(candidate)
        except importlib.metadata.PackageNotFoundError:
            pass

    # Finally compare normalized names against every installed package.
    wanted = normalize_name(mapped_name)

    for distribution in importlib.metadata.distributions():

        name = distribution.metadata.get("Name")

        if not name:
            continue

        if normalize_name(name) == wanted:
            return distribution

    return None


def is_ros_or_system_package(name: str) -> bool:
    """
    Determine whether a package should be omitted from the PyPI
    requirements file.
    """

    normalized = normalize_name(name)

    if normalized in {
        normalize_name(x)
        for x in ROS_AND_SYSTEM_PACKAGES
    }:
        return True

    # ROS distributions commonly contain ros/ament identifiers.
    if normalized.startswith("ros-"):
        return True

    if normalized.startswith("ros2-"):
        return True

    if normalized.startswith("ament-"):
        return True

    return False


def pin_packages(
    packages: list[str],
) -> tuple[list[str], list[str], list[str]]:
    """
    Resolve discovered package names to exact installed versions.

    Returns:

        pinned
        missing
        skipped
    """

    pinned: list[str] = []
    missing: list[str] = []
    skipped: list[str] = []

    for package in packages:

        if is_ros_or_system_package(package):
            skipped.append(package)
            continue

        distribution = distribution_for_package(package)

        if distribution is None:
            missing.append(package)
            continue

        distribution_name = (
            distribution.metadata.get("Name")
            or IMPORT_TO_PACKAGE.get(package, package)
        )

        version = distribution.version

        pinned.append(
            f"{distribution_name}=={version}"
        )

    pinned = sorted(
        set(pinned),
        key=str.lower,
    )

    missing = sorted(
        set(missing),
        key=str.lower,
    )

    skipped = sorted(
        set(skipped),
        key=str.lower,
    )

    return pinned, missing, skipped


def write_requirements(
    output_file: Path,
    requirements: list[str],
) -> None:
    """
    Write the final requirements.txt.
    """

    text = ""

    if requirements:
        text = "\n".join(requirements) + "\n"

    output_file.write_text(
        text,
        encoding="utf-8",
    )


# ---------------------------------------------------------------------------
# Main
# ---------------------------------------------------------------------------

def main() -> int:

    parser = argparse.ArgumentParser(
        description=(
            "Recursively scan a Python workspace with pipreqs and "
            "generate a pinned requirements.txt."
        )
    )

    parser.add_argument(
        "folder",
        type=Path,
        help="Folder/workspace to scan",
    )

    args = parser.parse_args()

    workspace = args.folder.expanduser().resolve()

    print("=" * 70)
    print("Python requirements.txt generator")
    print("=" * 70)

    # -----------------------------------------------------------------------
    # Validate workspace
    # -----------------------------------------------------------------------

    if not workspace.exists():
        print(
            f"\nERROR: Folder does not exist:\n  {workspace}",
            file=sys.stderr,
        )
        return 1

    if not workspace.is_dir():
        print(
            f"\nERROR: Path is not a directory:\n  {workspace}",
            file=sys.stderr,
        )
        return 1

    print(f"\nWorkspace:")
    print(f"  {workspace}")

    # -----------------------------------------------------------------------
    # Show Python environment being used
    # -----------------------------------------------------------------------

    print("\nPython:")
    print(f"  {sys.executable}")
    print(f"  Python {sys.version.split()[0]}")

    # -----------------------------------------------------------------------
    # Find Python files ourselves.
    #
    # This gives the user visibility into what is actually being scanned.
    # -----------------------------------------------------------------------

    python_files = find_python_files(workspace)

    print("\nPython files found:")

    if not python_files:
        print("  None")

        print(
            "\nNo Python files were found in the supplied workspace."
        )

        return 0

    print(f"  {len(python_files)} files")

    # -----------------------------------------------------------------------
    # Find pipreqs
    # -----------------------------------------------------------------------

    try:
        pipreqs_executable = check_pipreqs()
    except RuntimeError as exc:
        print(f"\nERROR: {exc}", file=sys.stderr)
        return 1

    # -----------------------------------------------------------------------
    # Temporary file for raw pipreqs output.
    # -----------------------------------------------------------------------

    with tempfile.TemporaryDirectory(
        prefix="requirements-generator-"
    ) as temp_dir:

        raw_requirements = (
            Path(temp_dir) / "requirements.raw.txt"
        )

        # ---------------------------------------------------------------
        # Run pipreqs
        # ---------------------------------------------------------------

        try:
            run_pipreqs(
                pipreqs_executable,
                workspace,
                raw_requirements,
            )
        except RuntimeError as exc:
            print(f"\nERROR: {exc}", file=sys.stderr)
            return 1

        # ---------------------------------------------------------------
        # Read detected packages
        # ---------------------------------------------------------------

        detected_packages = parse_pipreqs_output(
            raw_requirements
        )

        print("\nPackages detected by pipreqs:")

        if detected_packages:
            for package in detected_packages:
                print(f"  {package}")
        else:
            print("  None")

        # ---------------------------------------------------------------
        # Resolve exact installed versions
        # ---------------------------------------------------------------

        pinned, missing, skipped = pin_packages(
            detected_packages
        )

        # ---------------------------------------------------------------
        # Write final requirements.txt
        # ---------------------------------------------------------------

        output_file = workspace / "requirements.txt"

        write_requirements(
            output_file,
            pinned,
        )

    # -----------------------------------------------------------------------
    # Summary
    # -----------------------------------------------------------------------

    print()
    print("=" * 70)
    print("RESULT")
    print("=" * 70)

    print(f"\nOutput:")
    print(f"  {output_file}")

    print(f"\nPinned packages: {len(pinned)}")

    if pinned:
        print("\nrequirements.txt:")
        print("-" * 70)

        for requirement in pinned:
            print(requirement)

        print("-" * 70)

    # -----------------------------------------------------------------------
    # ROS/system packages
    # -----------------------------------------------------------------------

    if skipped:
        print()
        print(
            "Skipped ROS/system packages:"
        )

        for package in skipped:
            print(f"  {package}")

        print(
            "\nThese were detected but intentionally omitted from "
            "requirements.txt because they are normally provided by "
            "ROS/Ubuntu rather than PyPI."
        )

    # -----------------------------------------------------------------------
    # Missing packages
    # -----------------------------------------------------------------------

    if missing:
        print()
        print(
            "WARNING: Detected packages not installed in the current "
            "Python environment:"
        )

        for package in missing:
            print(f"  {package}")

        print(
            "\nThese packages were NOT added to requirements.txt because "
            "there is no installed version available to pin."
        )

    print()
    print("Done.")

    return 0


if __name__ == "__main__":
    raise SystemExit(main())

