"""Compile and run the balance controller on the host, without ESP-IDF or serial I/O."""
import os
from pathlib import Path
import subprocess
import tempfile

TEST = Path(__file__).resolve().parent
MAIN = "../../firmware/balance-stand/main"


def main():
    cc = os.environ.get("CC", "gcc")
    arch = subprocess.check_output([cc, "-dumpmachine"], text=True).strip().split("-")[0]
    # Keep constants and function arguments at the same precision on 32-bit x86.
    flags = ["-msse2", "-mfpmath=sse"] if arch in {"mingw32", "i386", "i486", "i586", "i686"} else []
    with tempfile.TemporaryDirectory() as work:
        exe = Path(work) / ("balance.exe" if os.name == "nt" else "balance")
        for source in ("test_control.c", "test_cascade.c"):
            subprocess.run([cc, *flags, "-std=c11", "-Wall", "-Wextra", "-Werror",
                            "-I" + MAIN, source, MAIN + "/control.c",
                            "-lm", "-o", str(exe)], cwd=TEST, check=True)
            subprocess.run([str(exe)], cwd=TEST, check=True, timeout=10)


if __name__ == "__main__":
    main()
