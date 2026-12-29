"""Run the RAM firmware and serial monitor without a board or wall-clock delays."""
import contextlib
import io
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
from types import SimpleNamespace
from unittest.mock import patch

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[1] / "tools"))
import balance_stand as balance


def compile_session(tmp):
    for header in ("driver/gpio.h", "driver/uart.h", "esp_timer.h",
                   "freertos/FreeRTOS.h", "freertos/task.h"):
        path = tmp / header
        path.parent.mkdir(exist_ok=True)
        path.touch()
    (tmp / "driver/i2c_master.h").write_text(
        "typedef void *i2c_master_dev_handle_t, *i2c_master_bus_handle_t;\n")
    (tmp / "esp_err.h").write_text("#pragma once\ntypedef int esp_err_t;\n#define ESP_OK 0\n")
    exe = tmp / ("session.exe" if os.name == "nt" else "session")
    subprocess.run([os.environ.get("CC", "gcc"), "-std=c11", "-Wall", "-Wextra", "-Werror",
                    "-I", str(tmp), "-I../../firmware/components/p4_devices/include",
                    "test_session.c", "../../firmware/balance-stand/main/control.c",
                    "-lm", "-o", str(exe)], cwd=HERE, check=True)
    return exe


class Replay:
    """Replay LIVE at 2 Hz so a fixed 14-second host deadline would fail."""
    in_waiting = 1
    now = 0

    def __init__(self, data):
        self.lines = iter(data.splitlines(keepends=True))
        self.sent = []

    def read(self, n):
        line = next(self.lines)
        if line.startswith(b"LIVE "):
            self.now += 0.5
        return line

    def write(self, data):
        self.sent.append(data)


def check_monitor_stop(tmp, action):
    # Simulate the stop request after the first LIVE, or stall the serial link.
    folder = tmp / action
    folder.mkdir()
    uart = Replay(b"BALANCE READY EN=0,0\nLIVE ms=500 EN=1,1\nOFF abort EN=0,0 samples=0\nDONE\n")
    read = uart.read

    def trigger(n):
        line = read(n)
        if line.startswith(b"LIVE "):
            if action == "signal":
                signal.getsignal(signal.SIGINT)(signal.SIGINT, None)
            elif action == "file":
                next(folder.glob("*.log")).with_suffix(".stop").touch()
        if action == "timeout" and line.startswith(b"OFF "):
            uart.now += 3
            return b""
        return line

    args = SimpleNamespace(mode="stand", image=folder/"build"/"test.bin", port=None, mac=None)
    before = signal.getsignal(signal.SIGINT)
    uart.read = trigger
    with patch.object(balance, "boot", return_value=contextlib.nullcontext(uart)), \
         patch.object(balance.time, "monotonic", side_effect=lambda: uart.now), \
         contextlib.redirect_stdout(io.StringIO()):
        try:
            log = balance.capture(args, "STAND")
        except TimeoutError:
            assert action == "timeout"
        else:
            assert action != "timeout" and log.read_bytes().rstrip().endswith(b"DONE")
    assert uart.sent[-1] == b"!" and signal.getsignal(signal.SIGINT) == before


def main():
    with tempfile.TemporaryDirectory() as work:
        tmp = Path(work)
        exe = compile_session(tmp)
        for action in ("signal", "file", "timeout"):
            check_monitor_stop(tmp, action)
        for mode, reason in (("stand","abort"), ("hold","abort"), ("align","timer"),
                             ("loss","abort"), ("current","current")):
            data = subprocess.check_output([str(exe), mode], timeout=10)
            assert f"OFF {reason} EN=0,0 ".encode() in data and data.rstrip().endswith(b"DONE")
            if mode in ("stand", "hold"):
                uart = Replay(data)
                args = SimpleNamespace(mode=mode, image=tmp/"build"/"test.bin", port=None, mac=None)
                with patch.object(balance, "boot", return_value=contextlib.nullcontext(uart)), \
                     patch.object(balance.time, "monotonic", side_effect=lambda: uart.now), \
                     contextlib.redirect_stdout(io.StringIO()):
                    log = balance.capture(args, mode.upper())
                assert uart.now > 14 and b"!" not in uart.sent
                if mode == "stand":
                    frames = balance.rows(log, reason)
                    assert len(frames)==1700 and frames[0][0]==7500000 and frames[-1][0]==15995000
                else:
                    assert b"samples=0" in data
            print(mode, next(line.decode() for line in data.splitlines() if line.startswith(b"OFF ")))


if __name__ == "__main__":
    main()
