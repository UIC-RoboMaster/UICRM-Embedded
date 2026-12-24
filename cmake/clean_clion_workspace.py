#!/usr/bin/env python3
"""Remove stale local CLion workspace entries that clash with OpenOCD run configurations.

Close CLion before running this script: CLion rewrites .idea/workspace.xml when it
exits and would overwrite changes made while the project is open.
"""

from __future__ import annotations

import argparse
import re
import shutil
import sys
from pathlib import Path

OPENOCD_CONFIG_TYPE = "com.jetbrains.cidr.embedded.openocd.conf.type"
CMAKE_RUN_CONFIGURATION_TYPE = "CMakeRunConfiguration"

CONFIGURATION_BLOCK = re.compile(
    r"[ \t]*<configuration\b[^>]*?(?:/>|>.*?</configuration>)[ \t]*\r?\n?",
    re.DOTALL,
)
NAME_ATTRIBUTE = re.compile(r'\bname="([^"]*)"')
TYPE_ATTRIBUTE = re.compile(r'\btype="([^"]*)"')


def _run_configuration_names(project_dir: Path) -> set[str]:
    names = set()
    config_dir = project_dir / ".idea" / "runConfigurations"
    if not config_dir.is_dir():
        return names
    for xml_file in config_dir.glob("*.xml"):
        content = xml_file.read_text(encoding="utf-8")
        match = re.search(r"<configuration\b[^>]*>", content, re.DOTALL)
        if not match or OPENOCD_CONFIG_TYPE not in match.group(0):
            continue
        name_match = NAME_ATTRIBUTE.search(match.group(0))
        if name_match:
            names.add(name_match.group(1))
    return names


def clean_workspace(
    project_dir: Path,
    remove_duplicate_cmake: bool = False,
    dry_run: bool = False,
) -> dict[str, int]:
    workspace = project_dir / ".idea" / "workspace.xml"
    if not workspace.is_file():
        raise FileNotFoundError(f"workspace.xml not found: {workspace}")

    content = workspace.read_text(encoding="utf-8")
    openocd_config_names = _run_configuration_names(project_dir)
    removed_openocd = 0
    removed_cmake = 0

    def replace(match: re.Match[str]) -> str:
        nonlocal removed_openocd, removed_cmake
        block = match.group(0)
        type_match = TYPE_ATTRIBUTE.search(block)
        if not type_match:
            return block
        config_type = type_match.group(1)
        if config_type == OPENOCD_CONFIG_TYPE:
            removed_openocd += 1
            return ""
        if config_type == CMAKE_RUN_CONFIGURATION_TYPE and remove_duplicate_cmake:
            name_match = NAME_ATTRIBUTE.search(block)
            if name_match and name_match.group(1) in openocd_config_names:
                removed_cmake += 1
                return ""
        return block

    updated = CONFIGURATION_BLOCK.sub(replace, content)
    backup = workspace.with_name(workspace.name + ".uicrm.bak")
    if updated != content and not dry_run:
        shutil.copy2(workspace, backup)
        workspace.write_text(updated, encoding="utf-8")

    return {
        "removed_openocd": removed_openocd,
        "removed_cmake": removed_cmake,
        "backup_written": int(updated != content and not dry_run),
    }


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("project", nargs="?", default=".", help="CLion project directory")
    parser.add_argument(
        "--remove-duplicate-cmake",
        action="store_true",
        help="also remove local CMake Application configs with the same name as an OpenOCD config",
    )
    parser.add_argument("--dry-run", action="store_true", help="only report what would be removed")
    args = parser.parse_args(argv)

    project_dir = Path(args.project).resolve()
    try:
        result = clean_workspace(project_dir, args.remove_duplicate_cmake, args.dry_run)
    except (FileNotFoundError, OSError) as error:
        print(error, file=sys.stderr)
        return 1

    action = "Would remove" if args.dry_run else "Removed"
    print(
        f"{action} {result['removed_openocd']} local OpenOCD and "
        f"{result['removed_cmake']} duplicate CMake Application configuration(s) from "
        f"{project_dir / '.idea' / 'workspace.xml'}"
    )
    if result["backup_written"]:
        print(f"Backup written to {project_dir / '.idea' / 'workspace.xml.uicrm.bak'}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
