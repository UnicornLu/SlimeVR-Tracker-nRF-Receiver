#!/usr/bin/env python3
"""Host tests for the antenna diversity measurement policy (pure integer logic)."""

import os
import re
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
SRC = ROOT / "src" / "connection"


def strip_includes(text):
    return "\n".join(
        line for line in text.splitlines() if not re.match(r"\s*#include", line)
    )


def compiler():
    for candidate in (os.environ.get("CC"), "cc", "gcc", "clang"):
        if candidate and shutil.which(candidate):
            return candidate
    sys.exit("no C compiler found (set CC)")


def main():
    header = strip_includes((SRC / "antenna_div_policy.h").read_text())
    source = strip_includes((SRC / "antenna_div_policy.c").read_text())
    fixture = strip_includes((HERE / "fixture.c").read_text())

    unit = "\n".join(
        [
            "#include <stdbool.h>",
            "#include <stddef.h>",
            "#include <stdint.h>",
            "#include <stdio.h>",
            "#include <string.h>",
            header,
            source,
            fixture,
        ]
    )

    with tempfile.TemporaryDirectory() as tmp:
        c_file = Path(tmp) / "unit.c"
        exe = Path(tmp) / "test_antenna_div"
        c_file.write_text(unit)
        flags = [compiler(), "-std=c11", "-Wall", "-Wextra", "-Werror"]
        if os.environ.get("NO_SANITIZE") in (None, "", "0"):
            flags += ["-fsanitize=address,undefined", "-fno-omit-frame-pointer"]
        flags += ["-fno-pie", "-no-pie", str(c_file), "-o", str(exe)]
        subprocess.run(flags, check=True)
        subprocess.run([str(exe)], check=True)


if __name__ == "__main__":
    main()
