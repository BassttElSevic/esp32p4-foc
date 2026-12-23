"""Run real device drivers against a deterministic fake board. No IDF/serial port required."""
import os
from pathlib import Path
import subprocess
import tempfile

TEST = Path(__file__).resolve().parent
COMPONENT = "../../firmware/components/p4_devices"
HEADERS = """
esp_log.h esp_check.h esp_err.h esp_timer.h freertos/FreeRTOS.h freertos/task.h
driver/gpio.h driver/i2c_master.h driver/ledc.h driver/rmt_tx.h driver/rmt_encoder.h
esp_adc/adc_oneshot.h esp_adc/adc_cali_scheme.h
""".split()


def main():
    with tempfile.TemporaryDirectory() as work:
        for filename in HEADERS:
            path = Path(work) / filename
            path.parent.mkdir(exist_ok=True)
            path.write_text('#include "fake_idf.h"\n', encoding="ascii")
        exe = Path(work) / ("devices.exe" if os.name == "nt" else "devices")
        subprocess.run([os.environ.get("CC", "gcc"), "-std=c11", "-Wall", "-Wextra",
                        "-Werror", "-I.", "-I" + work, "-I" + COMPONENT,
                        "-I" + COMPONENT + "/include", "test_board.c", "-lm", "-o", str(exe)],
                       cwd=TEST, check=True)
        subprocess.run([str(exe)], check=True, cwd=TEST, timeout=10)


if __name__ == "__main__":
    main()
