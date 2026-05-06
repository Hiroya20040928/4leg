#!/usr/bin/env python3
"""Generate a simulation-safe A1 URDF without optional Unitree Gazebo plugins.

The upstream Unitree A1 URDF references several Gazebo plugins. Some are generic
ROS/Gazebo plugins and some are Unitree-specific visualization/contact plugins.
For this repository's dry-run path we need the A1 geometry/inertial model to
spawn in Gazebo without pulling in hardware-facing packages or Unitree controller
launch files. This script keeps links, joints, inertials, transmissions, meshes,
and non-plugin Gazebo friction/material tags, while removing all <plugin> tags.
"""

from __future__ import annotations

import argparse
import xml.etree.ElementTree as ET
from pathlib import Path


def strip_plugins(element: ET.Element) -> int:
    removed = 0
    for child in list(element):
        if child.tag == "plugin":
            element.remove(child)
            removed += 1
        else:
            removed += strip_plugins(child)
    return removed


def prune_empty_extensions(element: ET.Element) -> None:
    for child in list(element):
        prune_empty_extensions(child)
        empty_text = child.text is None or not child.text.strip()
        if child.tag in {"gazebo", "visual"} and not child.attrib and not list(child) and empty_text:
            element.remove(child)


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--input", required=True, type=Path)
    parser.add_argument("--output", required=True, type=Path)
    args = parser.parse_args()

    tree = ET.parse(args.input)
    root = tree.getroot()
    removed = strip_plugins(root)
    prune_empty_extensions(root)

    args.output.parent.mkdir(parents=True, exist_ok=True)
    ET.indent(tree, space="  ")
    tree.write(args.output, encoding="utf-8", xml_declaration=True)

    note = args.output.with_suffix(args.output.suffix + ".meta")
    note.write_text(
        "status: simulation not-hardware-tested\n"
        f"source_urdf: {args.input}\n"
        f"removed_plugin_tags: {removed}\n"
        "reason: avoid optional Unitree/Gazebo plugins and hardware-adjacent launch dependencies during dry-run\n",
        encoding="utf-8",
    )
    print(f"wrote {args.output} with {removed} plugin tags removed")


if __name__ == "__main__":
    main()
