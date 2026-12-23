"""Read two wheel baselines. --run requests one 20-second lifted-wheel test."""
import argparse
from pathlib import Path
import re
import time

import serial


def capture(port, run):
    name = Path(time.strftime("direction-%Y%m%d-%H%M%S.log"))
    print(name, flush=True)
    with name.open("xb") as log, serial.Serial(port, 115200, timeout=0.15) as uart:
        uart.dtr = False
        uart.rts = True
        time.sleep(0.15)
        uart.reset_input_buffer()
        uart.rts = False

        def wait(marker, duration):
            data = bytearray()
            until = time.monotonic() + duration
            while time.monotonic() < until:
                line = uart.readline()
                if not line:
                    continue
                data.extend(line)
                log.write(line)
                log.flush()
                print(line.decode("ascii", "backslashreplace").rstrip(), flush=True)
                if marker in data:
                    return bytes(data)
                if b"Returned from app_main()" in data or b"RX rejected" in data:
                    raise RuntimeError("Board exited before " + marker.decode())
            raise TimeoutError(f"No {marker!r} on {port}")

        wait(b"PAIR READY EN=0,0", 7)
        if not run:
            return
        stopped = False
        try:
            time.sleep(0.15)
            uart.write(b"PAIR-ONCE\n")
            result = wait(b"PAIR OFF", 24)
            stopped = True
        finally:
            if not stopped:
                uart.write(b"!")
        report(result.decode("ascii", "replace"))


def report(data):
    windows = [tuple(map(int, row)) for row in
               re.findall(r"PAIR ms=(\d+) ticks=(-?\d+),(-?\d+)", data)]
    end = re.search(r"END timer ms=(\d+) ticks=(-?\d+),(-?\d+).+ EN=0,0", data)
    if not end:
        raise RuntimeError("Incomplete run or EN readback failed")
    rows = [row for row in windows if row[0] >= 1000] + [tuple(map(int, end.groups()))]
    if len(rows) < 4 or rows[-1][0] <= rows[0][0]:
        raise RuntimeError("Insufficient steady-state encoder samples")
    for axis in (1, 2):
        deltas = [b[axis]-a[axis] for a, b in zip(rows, rows[1:])]
        if not (all(d > 0 for d in deltas) or all(d < 0 for d in deltas)):
            raise RuntimeError(f"M{axis} direction changed during steady state")
        rpm = sum(deltas) * 60000 / (4096 * (rows[-1][0]-rows[0][0]))
        print(f"M{axis}: net={rows[-1][axis]/4096:+.4f} rev, steady={rpm:+.2f} rpm")
    sign = (rows[-1][1]-rows[0][1]) * (rows[-1][2]-rows[0][2])
    print("Encoder signs:", "same" if sign > 0 else "opposite")
    if not re.search(r"REST ticks=-?\d+,-?\d+ EN=0,0", data):
        raise RuntimeError("Missing post-stop measurement")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("port")
    parser.add_argument("--run", action="store_true")
    args = parser.parse_args()
    capture(args.port, args.run)
