"""Replay the EPSS driver logic with mock MMIO and compile the real source fragments.

This test never opens a device. It extracts the production LUT, vote, and
telemetry functions from ``src/SM8550Perf.c`` and links them with the host
MMIO model in ``epss_host.c``. Set ``EPSS_CC`` to a C compiler executable, or
``ZIG_EXE`` to a Zig executable when running on a machine without clang.
"""

from pathlib import Path
import os
import shutil
import subprocess
import tempfile
import time
import unittest


ROOT = Path(__file__).resolve().parents[1]
SOURCE = ROOT / "src" / "SM8550Perf.c"
HOST = ROOT / "tests" / "epss_host.c"


def source_part(source: str, start: str, end: str) -> str:
    begin = source.index(start)
    finish = source.index(end, begin)
    return source[begin:finish]


def compiler_command() -> list[str]:
    explicit = os.environ.get("EPSS_CC")
    if explicit:
        return [explicit]
    zig = os.environ.get("ZIG_EXE") or shutil.which("zig")
    if zig:
        return [zig, "cc"]
    clang = shutil.which("clang") or shutil.which("clang-cl")
    if clang:
        return [clang]
    raise unittest.SkipTest("set EPSS_CC or ZIG_EXE, or install clang/zig")


class TestEpss(unittest.TestCase):
    def test_boost_feedback_replay(self) -> None:
        production = SOURCE.read_text(encoding="utf-8")
        host = HOST.read_text(encoding="utf-8")

        self.assertNotIn("best_non_turbo", production)
        self.assertIn("best_requestable", production)
        self.assertIn("#define IOCTL_PERF_GET_EPSS", production)
        self.assertNotIn("IOCTL_PERF_SAMPLE_IRQ", production)
        self.assertNotIn("EPSS_REG_INTR_STATUS", production)

        types = source_part(
            production,
            "/* Read-only, fixed-size cached telemetry.",
            "#define SYS_INFO_PROC_PERF",
        )
        fragments = (
            source_part(production, "static inline ULONG epss_lut_khz", "static void read_rpmh_rec"),
            source_part(production, "static void discover_epss_luts", "static BOOLEAN read_tsens_sensor_mc"),
            source_part(production, "static void write_epss_locked", "static void vote_l3_from_clusters"),
            source_part(production, "static ULONG compute_domain_max_idx", "static void apply_epss_pct"),
        )
        replay = host.replace("/* TYPES */", types).replace("/* DRV */", "\n".join(fragments))

        directory = Path(tempfile.mkdtemp(prefix="sm8550perf-epss-"))
        try:
            root = directory
            c_file = root / "replay.c"
            exe = root / ("replay.exe" if os.name == "nt" else "replay")
            c_file.write_text(replay, encoding="utf-8")
            command = compiler_command() + [
                "-O2",
                "-Wall",
                "-Wextra",
                "-Werror",
                "-UNDEBUG",
                "-I",
                str(ROOT / "src"),
                str(c_file),
                "-o",
                str(exe),
            ]
            subprocess.run(command, check=True)
            subprocess.run([str(exe)], check=True)
        finally:
            # Windows Defender can briefly retain a handle to a freshly
            # generated executable after the child exits. Retry before
            # ignoring cleanup so a transient AV handle cannot fail the test.
            for _ in range(10):
                try:
                    shutil.rmtree(directory)
                    break
                except PermissionError:
                    time.sleep(0.25)
            else:
                shutil.rmtree(directory, ignore_errors=True)


if __name__ == "__main__":
    unittest.main()
