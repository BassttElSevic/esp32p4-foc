"""Run one P4 bench session from RAM with ESP-IDF's esptool 4.x."""
import argparse
import json
from pathlib import Path
import time
from types import SimpleNamespace
from math import atan2, degrees, hypot, isfinite, radians, tau
import cmath
import re

CALIBRATION = Path(__file__).resolve().parents[1] / "firmware/balance/calibration.json"


def boot(port, image, mac):
    import esptool
    from serial.tools.list_ports import comports

    info = esptool.bin_image.LoadFirmwareImage("ESP32-P4", str(image))
    if info.calc_digest != info.stored_digest or not info.append_digest:
        raise ValueError("bad image digest")
    if not (0x4ff00000 <= info.entrypoint < 0x4ffa0000):
        raise ValueError("expected a RAM build")
    if port not in [p.device for p in comports()]:
        raise ValueError("serial device not found")
    esp = esptool.detect_chip(port, connect_attempts=3)
    try:
        actual = bytes(esp.read_mac()).hex(":")
        print(esp.CHIP_NAME, actual)
        if esp.CHIP_NAME != "ESP32-P4" or actual != mac.lower():
            raise ValueError("unexpected board")
        esp.change_baud(460800)
        esptool.cmds.load_ram(esp, SimpleNamespace(filename=str(image)))
        esp._port.baudrate = 115200
        esp._port.timeout = 0.020
        return esp._port
    except BaseException:
        esp._port.close()
        raise


def capture(args, command):
    path = args.image.parent.parent / time.strftime(args.mode+"-%Y%m%d-%H%M%S.log")
    print(path, flush=True)
    stop = path.with_suffix(".stop")
    if args.mode == "hold":
        print("Create this file to stop:", stop, flush=True)
    with path.open("xb") as log, boot(args.port, args.image, args.mac) as uart:
        sent = off = stopping = False
        deadline = time.monotonic()+8
        due = 0
        buf = bytearray()
        try:
            while time.monotonic() < deadline:
                now = time.monotonic()
                if not off and not stopping and now >= due:
                    if args.mode == "hold" and stop.exists():
                        if not sent:
                            raise SystemExit("Cancelled before start")
                        stopping = True
                        uart.write(b"!")
                        deadline = now+2
                    elif sent:
                        uart.write(b".")
                    due = now+0.04
                buf.extend(uart.read(uart.in_waiting or 1))
                while b"\n" in buf:
                    end = buf.index(10)+1
                    raw = buf[:end]
                    del buf[:end]
                    log.write(raw)
                    line = raw.decode("ascii","replace").strip()
                    if line.startswith("D,"):
                        continue
                    print(line,flush=True)
                    log.flush()
                    if line == "BALANCE READY EN=0,0" and not sent:
                        if stop.exists():
                            raise SystemExit("Cancelled before start")
                        uart.write((command+"\n").encode("ascii"))
                        sent = True
                        deadline = now+(156 if args.mode=="axis" else 14)
                    elif args.mode=="hold" and sent and not off and not stopping and line.startswith("LIVE "):
                        if not line.endswith(" EN=1,1"):
                            raise RuntimeError("gate readback failed")
                        deadline = now+2
                    elif line.startswith("OFF ") and " EN=0,0 " in line:
                        off = True
                        deadline = now+24
                    elif line == "DONE" and off:
                        return path
                    elif "INIT failed" in line or "panic" in line:
                        raise RuntimeError(line)
            raise TimeoutError("session incomplete")
        finally:
            if sent and not off:
                uart.write(b"!")


def rows(path, reason):
    text = path.read_text(encoding="ascii", errors="replace")
    off = re.search(r"^OFF "+reason+r" EN=0,0 samples=(\d+)",text,re.M)
    if not off or not text.rstrip().endswith("DONE"):
        raise ValueError("incomplete run or missing EN readback")
    data = []
    for line in text.splitlines():
        if not line.startswith("D,"):
            continue
        try:
            row = list(map(float,line.split(",")[1:]))
        except ValueError:
            continue
        if len(row)==15 and all(map(isfinite,row)):
            data.append(row)
    if not data or abs(len(data)-int(off[1]))>1:
        raise ValueError("missing samples")
    if any(not 0<b[0]-a[0]<=45000 for j,(a,b) in enumerate(zip(data,data[1:])) if reason!='passive' or j!=7):
        raise ValueError("time gap")
    return data


def diff(ticks):
    return ((ticks+2048)%4096-2048)*tau/4096


def align(path):
    data = rows(path,"timer")
    if not 770 <= len(data) <= 820 or data[-1][0] < 3980000:
        raise ValueError("need a complete alignment sweep")
    zero = []
    for i, sign in ((1,-1),(2,1)):
        passes = []
        for start, end, direction in ((600000,2000000,1),(2200000,3600000,-1)):
            segment = [r for r in data if start<=r[0]<end]
            turn = diff(segment[-1][i]-segment[0][i])*sign*direction*7/tau
            z = sum(cmath.exp(1j*(r[9]-sign*7*diff(r[i]))) for r in segment)/len(segment)
            if not (0.75<turn<1.25 and abs(z)>0.90):
                raise ValueError(f"M{i} did not track the field")
            passes.append(z/abs(z))
        lag = abs(cmath.phase(passes[0]/passes[1]))
        if lag > radians(38):
            raise ValueError(f"M{i} sweep disagreement")
        zero.append(cmath.phase(sum(passes)))
        print(f"M{i} offset {degrees(zero[-1]):.2f} deg, sweep difference {degrees(lag):.2f} deg")
    return zero


def dot(a,b):
    return sum(x*y for x,y in zip(a,b))


def unit(a):
    return [x/hypot(*a) for x in a]


def cross(a,b):
    return [a[i-2]*b[i-1]-a[i-1]*b[i-2] for i in range(3)]


def mounting(path):
    data = rows(path, "passive")
    baseline = re.search(r"^STATIC id=(?:70|68) a=([^ ]+)", path.read_text(), re.M)
    if not baseline or len(data)<60:
        raise ValueError("missing upright reference or motion data")
    up = list(map(float, baseline[1].split(",")))
    if len(up)!=3 or not 9.1<hypot(*up)<10.5:
        raise ValueError("bad static gravity")
    up = unit(up)
    # Within each 400 ms window, relative rotor motion is opposite to body
    # rotation if tires stay put. Use increments so slip between poses is not
    # integrated forever. Require independent support from both encoders.
    windows = []
    for i in range(8,len(data)-20):
        start,end = data[i],data[i+20]
        rotation = [sum((r[k]+s[k])*0.5e-6*(s[0]-r[0])
                        for r,s in zip(data[i:i+20],data[i+1:i+21])) for k in (6,7,8)]
        if hypot(*rotation) >= radians(1.5):
            windows.append((rotation, diff(end[1]-start[1]), -diff(end[2]-start[2])))
    if len(windows)<6:
        raise ValueError("no clear tilt detected")
    signed = [sum(v[k]*(a+b) for v,a,b in windows) for k in range(3)]
    if hypot(*signed)<1e-5:
        raise ValueError("no consistent encoder motion")
    axis = unit(signed)
    projected = [dot(axis,row[0]) for row in windows]
    energy = dot(projected,projected)
    if abs(dot(up,axis))>0.15 or energy<0.90*sum(dot(v,v) for v,_,_ in windows):
        raise ValueError("tilt is not around a single horizontal axis")
    for j in (1,2):
        delta = [row[j] for row in windows]
        slope = dot(projected,delta)/energy
        corr = dot(projected,delta)/(hypot(*delta)*hypot(*projected) or 1)
        print(f"M{j} pitch slope={slope:.3f}, correlation={corr:.3f}")
        if not (0.65<slope<1.35 and corr>0.90):
            raise ValueError("inconsistent pitch direction or excessive wheel slip")
    # A single convenient side suffices. Only use low-rate intervals to check
    # inclination against gravity, independently of the angle turned by hand.
    tilts = []
    for r in data[8:]:
        if hypot(*r[6:9])<0.12 and 9.3<hypot(*r[3:6])<10.3:
            a = unit(r[3:6])
            tilts.append(atan2(dot(axis,cross(a,up)),dot(a,up)-dot(axis,a)*dot(axis,up)))
    if len(tilts)<8 or sum(abs(p)>radians(3) for p in tilts)<5:
        raise ValueError("inclination could not be verified with gravity")
    print("Pitch axis",axis,"up",up,"measured range (deg)",degrees(min(tilts)),degrees(max(tilts)))
    return axis+up


def stand_command(mac, alignment=None, pose=None, *, hold=False, profile=CALIBRATION):
    cal = json.loads(profile.read_text(encoding="utf-8"))
    if cal["mac"].lower() != mac.lower():
        raise ValueError("the balance calibration belongs to another board")
    zero, axis = cal["electrical_offset_rad"], cal["pitch_axis"]
    up, bias = cal["upright"], cal["gyro_bias_rad_s"]
    if alignment:
        zero = align(alignment)
    if pose:
        # A new passive tilt measures the axle and gyro, not equilibrium.
        axis = mounting(pose)[:3]
        match = re.search(r"^STATIC .* bias=([^ ]+)",pose.read_text(),re.M)
        if not match:
            raise ValueError("missing gyro calibration")
        bias = list(map(float,match[1].split(",")))
    values = zero+axis+up+bias
    if ([len(v) for v in (zero,axis,up,bias)] != [2,3,3,3] or not all(map(isfinite,values))
            or hypot(*bias)>=0.08 or max(map(abs,zero))>3.142
            or abs(dot(up,up)-1)>=0.01 or abs(dot(axis,axis)-1)>=0.01
            or abs(dot(axis,up))>=0.15):
        raise ValueError("invalid balance calibration")
    print(f"Fixed upright atan2(az,ax)={degrees(atan2(up[2],up[0])):.3f} deg")
    return ("HOLD " if hold else "STAND ")+" ".join(f"{v:.7f}" for v in values)


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("port")
    ap.add_argument("image",type=Path)
    ap.add_argument("--mac",required=True)
    ap.add_argument("--mode",choices=["check","align","axis","stand","hold"],default="check")
    ap.add_argument("--alignment",type=Path)
    ap.add_argument("--mounting",type=Path)
    ap.add_argument("--calibration",type=Path,default=CALIBRATION)
    args = ap.parse_args()
    command = args.mode.upper()
    if args.mode in ("stand","hold"):
        command = stand_command(args.mac,args.alignment,args.mounting,
                                hold=args.mode=="hold",profile=args.calibration)
    log = capture(args,command)
    if args.mode=="hold":
        return  # capture requires OFF and both EN low before returning
    expected = {"check":"checked", "align":"timer", "axis":"passive", "stand":"timer"}
    if f"OFF {expected[args.mode]} EN=0,0 " not in log.read_text(errors="replace"):
        raise SystemExit("Attempt stopped early. See OFF reason above.")
    if args.mode=="align":
        align(log)
    elif args.mode=="axis":
        mounting(log)
    elif args.mode=="stand":
        data = rows(log,"timer")
        print("Peak tilt (deg)",degrees(max(abs(r[9]) for r in data)))


if __name__=="__main__":
    main()
