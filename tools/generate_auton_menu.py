"""Discover global, parameterless *_auton definitions in src/autons.cpp."""
import json
import re
import sys
from pathlib import Path

from rec_to_auton import mask_cpp


def generate(source):
    masked = mask_cpp(source)
    routes = []
    depth = 0
    end = 0
    for match in re.finditer(r"(?m)^[ \t]*void\s+(\w+_auton)\s*\(\s*(?:void\s*)?\)\s*\{", masked):
        before = masked[end:match.start()]
        depth += before.count("{") - before.count("}")
        end = match.start()
        if depth:
            continue
        name = match[1]
        previous = source[:end].rstrip().splitlines()[-1:] or [""]
        label = re.fullmatch(r"\s*// menu:\s*(.+?)\s*", previous[0])
        title = label[1] if label else name[:-6].replace("_", " ")
        if title != "hidden":
            routes.append((name, title[0].upper() + title[1:]))
    if not routes:
        raise ValueError("No global void *_auton() routes in src/autons.cpp")
    lines = ["// Generated from src/autons.cpp by make.", "#pragma once"]
    lines += [f"void {name}();" for name, _ in routes]
    lines += ["namespace auton_menu {", "constexpr const char* names[] = {"]
    lines += [f"    {json.dumps(title)}," for _, title in routes]
    lines += ["};", "constexpr int count = sizeof(names) / sizeof(names[0]);",
              "inline void run(int index) {", "  static void (*const routes[])() = {"]
    lines += [f"      {name}," for name, _ in routes]
    return "\n".join(lines + ["  };", "  if (index >= 0 && index < count) routes[index]();", "}", "}", ""])


if __name__ == "__main__":
    src, dst = map(Path, sys.argv[1:])
    dst.write_text(generate(src.read_text()))
