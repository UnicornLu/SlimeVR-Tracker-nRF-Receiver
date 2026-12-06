#!/usr/bin/env python3
"""Host-side simulators for the SE2431L antenna-diversity code.

Three programs are built from tests/host/antenna_div/sim/ and run here:

  policy_sim.c    synthetic 10-tracker ESB TDMA fleet against the real
                  src/connection/antenna_div_policy.c
  hw_sim.c        the real src/connection/antenna_div.c compiled against a
                  minimal Zephyr stub (-DCONFIG_ANT_DIV=1), deterministic
                  window/ALT/wrap/reset/set_mode scenarios
  hw_fault_sim.c  the same module with a GPIO that is never ready, or that
                  fails to configure

Usage (from the repository root):

    python tests/host/antenna_div/sim/run.py
    NO_SANITIZE=1 python tests/host/antenna_div/sim/run.py

The MinGW toolchain used on Windows has no AddressSanitizer runtime, so the
sanitizer build is attempted first and silently retried without sanitizers if
the link fails; NO_SANITIZE=1 skips the attempt entirely.
"""

import os
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[3]
SRC = ROOT / "src" / "connection"
STUB = HERE / "stub"

BASE_FLAGS = [
    "-std=c11",
    "-Wall",
    "-Wextra",
    "-Werror",
    f"-I{SRC}",
    f"-I{HERE}",
    f"-I{STUB}",
]

HW_DEFS = [
    "-DCONFIG_ANT_DIV=1",
    "-DCONFIG_ANT_DIV_WINDOW_MS=2000",
    "-DCONFIG_ANT_DIV_ALT_PACKETS=32",
    # Adaptive-mode defaults copied from Kconfig so the sim builds the same
    # numbers the firmware ships with.
    "-DCONFIG_ANT_DIV_AUTO_DWELL_MS=600",
    "-DCONFIG_ANT_DIV_AUTO_PERIOD_MS=30000",
    "-DCONFIG_ANT_DIV_AUTO_COOLDOWN_MS=15000",
    "-DCONFIG_ANT_DIV_AUTO_LOSS_TRIGGER_PMT=100",
    "-DCONFIG_ANT_DIV_AUTO_MIN_SAMPLES=16",
    "-DCONFIG_ANT_DIV_AUTO_HYSTERESIS_DB=3",
    "-DCONFIG_ANT_DIV_AUTO_CONFIRM_ROUNDS=2",
    "-DCONFIG_ANT_DIV_AUTO_MAJORITY_PCT=60",
    "-DCONFIG_ANT_DIV_AUTO_SILENCE_MS=5000",
]

POLICY_C = str(SRC / "antenna_div_policy.c")

TARGETS = [
    # name, sources, extra flags, libs
    ("policy", ["policy_sim.c", POLICY_C], [], ["-lm"]),
    ("hw", ["hw_sim.c", "stub/stub_impl.c", POLICY_C], HW_DEFS, ["-lm"]),
    (
        "hw_gpio_device_not_ready",
        ["hw_fault_sim.c", "stub/stub_impl.c", POLICY_C],
        HW_DEFS + ["-DSTUB_DEVICE_READY_DEFAULT=0"],
        ["-lm"],
    ),
    (
        "hw_gpio_configure_failed",
        ["hw_fault_sim.c", "stub/stub_impl.c", POLICY_C],
        HW_DEFS + ["-DSTUB_CONFIGURE_RET_DEFAULT=-5", "-DSTUB_EXPECT_CONFIGURE_FAIL=1"],
        ["-lm"],
    ),
]


def find_compiler():
    for cand in (os.environ.get("CC"), "cc", "gcc", "clang"):
        if cand and shutil.which(cand):
            return cand
    sys.exit("error: no C compiler found (tried $CC, cc, gcc, clang)")


def sanitizers_wanted():
    return os.environ.get("NO_SANITIZE", "") not in ("1", "true", "yes")


def build(cc, name, sources, extra, libs, san, build_dir):
    exe = build_dir / (name + (".exe" if os.name == "nt" else ""))
    cmd = [cc, *BASE_FLAGS, *extra, *sources, "-o", str(exe), *libs]
    if san:
        cmd += ["-fsanitize=address,undefined", "-fno-omit-frame-pointer",
                "-fno-pie", "-no-pie"]
    proc = subprocess.run(cmd, cwd=HERE, capture_output=True, text=True)
    return cmd, proc, exe


def main():
    cc = find_compiler()
    want_san = sanitizers_wanted()
    build_dir = Path(tempfile.mkdtemp(prefix="antdiv_sim_"))
    failures = []

    print(f"compiler: {cc}")
    print(f"sanitizers: {'on' if want_san else 'off (NO_SANITIZE)'}")
    print()

    for name, sources, extra, libs in TARGETS:
        cmd, proc, exe = build(cc, name, sources, extra, libs, want_san, build_dir)

        if proc.returncode != 0 and want_san:
            print(f"  note: sanitizer build of {name} failed, retrying without")
            cmd, proc, exe = build(cc, name, sources, extra, libs, False, build_dir)

        if proc.returncode != 0:
            print(f"FAIL {name}: compile error")
            print("  " + " ".join(cmd))
            print(proc.stderr.rstrip())
            failures.append(name)
            continue

        run = subprocess.run([str(exe)], capture_output=True, text=True)
        print(run.stdout.rstrip())
        if run.stderr:
            print(run.stderr.rstrip())
        if run.returncode != 0:
            print(f"FAIL {name}: exit {run.returncode}")
            failures.append(name)
        else:
            print(f"PASS {name}")
        print()

    shutil.rmtree(build_dir, ignore_errors=True)

    if failures:
        print("FAILED: " + ", ".join(failures))
        return 1

    print("all antenna-diversity simulators passed")
    return 0


if __name__ == "__main__":
    sys.exit(main())
