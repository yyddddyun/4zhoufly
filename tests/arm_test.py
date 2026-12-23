"""Build the same Cortex-M3 C sources as the bench without leaving a flash image."""
import hashlib
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import zipfile

TESTS = Path(__file__).resolve().parent
SRC = TESTS.parent / "src"
BIN = Path(os.environ.get("TOYFC_ARMCLANG_BIN_DIR", r"C:\keil5\ARM\ARMCLANG\bin"))


def emulator_env(tmp):
    # The board owner's Windows account may not be able to read a cache
    # installed by another user. Never change ACLs or overwrite that cache.
    build = TESTS.parent / "build"
    try:
        with (build / "pydeps/unicorn/__init__.py").open("rb"):
            return None
    except (FileNotFoundError, PermissionError):
        pass
    wheel = build / "unicorn-2.1.3-cp312-cp312-win_amd64.whl"
    if sys.version_info[:2] != (3, 12) or sys.platform != "win32" or not wheel.is_file():
        return None
    with wheel.open("rb") as f:
        if hashlib.file_digest(f, "sha256").hexdigest() != (
                "1b23084ab42fa32ce8758004ce8f3eebbd70106ca6c6deb438a292d5107f01d6"):
            raise RuntimeError("Unrecognized offline Unicorn wheel")
        f.seek(0)
        with zipfile.ZipFile(f) as archive:
            archive.extractall(tmp)
    # The parent deletes the temp directory after the child releases its DLL.
    return dict(os.environ, TOYFC_TEST_DEPS=tmp)


def run_test(code, *modules, defines=()):
    with tempfile.TemporaryDirectory(prefix="toyfc-test-") as tmp:
        def run(tool, *args):
            subprocess.run([BIN / (tool + ".exe"), *args], cwd=tmp, check=True)

        harness = Path(tmp) / "harness.c"
        harness.write_text(code, encoding="ascii")
        sources = [SRC / (m + ".c") for m in ("startup", *modules)] + [harness]
        for src in sources:
            # Only the harness needs strict IEEE mode to inject NaN/Inf.
            flags = ["-fno-fast-math"] if src == harness else []
            run("armclang", "--target=arm-arm-none-eabi", "-mcpu=cortex-m3", "-mthumb",
                "-mfloat-abi=soft", "-std=c11", "-O2", "-Wall", "-Wextra", "-Werror",
                *flags, *("-D" + d for d in defines), "-D__MICROLIB", "-I", SRC,
                "-c", src, "-o", src.stem + ".o")
        run("armlink", "--cpu=Cortex-M3", "--library_type=microlib", "--entry=Reset_Handler",
            f"--scatter={TESTS / 'test.sct'}", "--output=test.axf",
            *(s.stem + ".o" for s in sources))
        run("fromelf", "--bin", "--output=test.bin", "test.axf")
        return subprocess.run([sys.executable, "-B", TESTS / "run_unicorn.py", "test.bin"],
                              cwd=tmp, env=emulator_env(tmp)).returncode
