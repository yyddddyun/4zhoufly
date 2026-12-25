"""ToyFC: read-only nRF serial receiver for height and attitude PID traces."""
import argparse
import base64
import csv
import math
import os
from pathlib import Path
import re
import statistics
import struct
import subprocess
import sys
from datetime import datetime

BUILD = Path(__file__).resolve().parents[1] / "build"
AXES = ("roll", "pitch", "yaw")
HALF, LAST, LIVE = 512, 1024, 2048
HEIGHT_MARKERS = (b"@", b"#")

# Use the Windows serial driver without pyserial. No UART writes or AT commands.
SERIAL = r"""
$ErrorActionPreference='Stop'
$ports = @([System.IO.Ports.SerialPort]::GetPortNames())
$name = $env:TOYFC_PORT
if (!$name) {
    if ($ports.Count -ne 1) { throw "Specify --port COMx. Available: $ports" }
    $name = $ports[0]
}
if ($name -notin $ports) { throw "Port not found: $name. Available: $ports" }
$s = [System.IO.Ports.SerialPort]::new($name, [int]$env:TOYFC_BAUD)
$s.ReadTimeout = 200
try {
    $s.Open()
    [Console]::Error.WriteLine("Listening: $name $($s.BaudRate) 8N1, RX only")
    $t = [Diagnostics.Stopwatch]::StartNew()
    while ($t.Elapsed.TotalSeconds -lt [int]$env:TOYFC_SECONDS) {
        try { [Console]::WriteLine($s.ReadLine()) } catch [TimeoutException] {}
    }
} finally { $s.Dispose() }
"""


def crc8(data, crc=0):
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = ((crc << 1) ^ (7 if crc & 128 else 0)) & 255
    return crc


def unpack(data):
    *v, dt, scale = struct.unpack_from("<7hHB", data)
    q = [x / 32767 for x in v[:4]]
    gyro = [x / 16 for x in v[4:]]
    v = struct.unpack_from("<6h", data, 17)
    sp = [x / 128 for x in v[:3]]
    pid = [x * 1000 / 32767 for x in v[3:]]
    pwm = [data[29+i] + (((data[33] >> (2*i)) & 3) << 8) for i in range(4)]
    if not (0.99 < sum(x*x for x in q) < 1.01 and dt and max(pwm) <= 1000):
        return None
    m1, m2, m3, m4 = pwm
    applied = [(-m1+m2+m3-m4)/4, (-m1-m2+m3+m4)/4, (m1-m2+m3-m4)/4]
    row = dict(dt_us=dt, mix_scale=scale / 255, common_pm=sum(pwm)/4)
    row.update(zip(("qw", "qx", "qy", "qz"), q))
    for i, axis in enumerate(AXES):
        row.update({axis+"_sp_dps": sp[i], axis+"_gyro_dps": gyro[i],
                    axis+"_error_dps": sp[i]-gyro[i], axis+"_pid_pm": pid[i],
                    axis+"_applied_pm": applied[i]})
    row.update(zip(("m1_pm", "m2_pm", "m3_pm", "m4_pm"), pwm))
    return row


def unpack_height(data, marker=b"@"):
    """Decode both height formats. Unknown measurements stay blank."""
    (dt, target, z, baro, speed, vz, az, p, i, d, pid, request, h, base,
     packed, lift, age, scale, flags) = struct.unpack("<H12h2H4B", data)
    pwm_sum, roll, pitch = packed & 4095, (packed >> 12) & 3, packed >> 14
    recenter, lift = lift >> 7, lift & 127
    # Old recordings have zero in all five extension bits.
    if bool(roll) != bool(pitch) or (recenter and not roll):
        return None
    valid, closed, hold = (bool(flags & bit) for bit in (1, 2, 4))
    tilt = dwell = lateral = release = None
    if marker == b"#" and hold:
        tilt, dwell = (base >> 10) & 1, (base >> 11) & 1
        lateral, release = ((base >> 12) & 7)/7, base >> 15
        base = (base & 1023)*10
    if (not dt or lift > 100 or base > 10000 or not 0 <= pwm_sum <= 4000 or
            (hold and not closed) or (closed and not valid) or (flags & 48) == 48):
        return None
    return dict(
        dt_us=dt, mode="hold" if hold else ("speed" if closed else "manual"),
        capture_mode="xy_release" if marker == b"#" else "first_hold",
        lift=lift, roll_dir=roll-2 if roll else None, pitch_dir=pitch-2 if pitch else None,
        recenter_active=recenter if roll else None,
        tilt_over_5deg=tilt, lean_confirmed=dwell, lateral=lateral, xy_release=release,
        height_valid=int(valid), handoff=int(bool(flags & 8)),
        z_sp_m=target/1000 if hold else None, z_m=z/1000 if valid else None,
        z_error_m=(target-z)/1000 if hold else None,
        baro_z_m=baro/1000 if valid else None, baro_age_ms=age*4,
        vz_sp_mps=speed/1000 if closed else None, vz_mps=vz/1000 if valid else None,
        vz_error_mps=(speed-vz)/1000 if closed else None, az_mps2=az/100 if valid else None,
        p_pm=p/10, i_pm=i/10, d_pm=d/10, pid_pm=pid/10, ff_pm=(request-pid)/10,
        h_request_pm=request/10, h_pm=h/10,
        h_limit="upper" if flags & 16 else ("lower" if flags & 32 else "none"),
        i_rollback=int(bool(flags & 64)), base_pm=base/10, common_pm=pwm_sum/4,
        mix_scale=scale/255, trace_clipped=int(bool(flags & 128)))


class Receiver:
    def __init__(self):
        self.session = self.total = None
        self.marker = None
        self.rows, self.parts = {}, {}
        self.preview = None
        self.bad = 0

    @property
    def complete(self):
        return self.total is not None and set(self.rows) == set(range(self.total))

    def feed(self, line):
        # Resynchronize at the next marker even after losing a newline.
        for marker, payload in re.findall(rb"([!@#])([A-Za-z0-9+/]{28})", line):
            raw = base64.b64decode(payload)
            height = marker in HEIGHT_MARKERS
            if crc8(raw[:-1], marker[0] if height else 0) != raw[-1]:
                self.bad += 1
                continue
            tag = int.from_bytes(raw[:3], "little")
            session, index = tag >> 12, tag & 511
            side = int(bool(tag & HALF))
            if tag & LIVE:
                if not side:
                    self.preview = (marker, tag, raw[3:20])
                elif self.preview and self.preview[:2] == (marker, tag ^ HALF):
                    data = self.preview[2] + raw[3:20]
                    row = unpack_height(data, marker) if height else unpack(data)
                    self.preview = None
                    if row is not None:
                        yield "preview", row
                continue
            if index >= 375:
                self.bad += 1
                continue
            if self.session is None:
                self.session = session
                self.marker = marker
            if (self.session, self.marker) != (session, marker):
                raise ValueError("New flight ID or format; do not combine two recordings.")
            if tag & LAST:
                self.total = index + 1
            if index in self.rows:
                continue
            pair = self.parts.setdefault(index, [None, None])
            pair[side] = raw[3:20]
            if all(pair):
                data = pair[0] + pair[1]
                row = unpack_height(data, marker) if height else unpack(data)
                del self.parts[index]
                if row is None:
                    self.bad += 1
                else:
                    self.rows[index] = row
                    yield "trace", row


def rms(values):
    return math.sqrt(statistics.fmean(x*x for x in values))


def peak_hz(values, dt):
    # Windowed DFT, using MCU sample times, never serial reception times.
    if len(values) < 100 or max(dt) > 1.1 * min(dt):
        return None
    avg = statistics.fmean(values)
    n = len(values)
    x = [(v-avg)*(0.5-0.5*math.cos(2*math.pi*i/(n-1))) for i, v in enumerate(values)]
    if rms(x) < 0.05:
        return None
    t = [0]
    for d in dt[1:]:
        t.append(t[-1] + d)
    duration = sum(dt)
    def power(k):
        w = 2*math.pi*k/duration
        return abs(sum(v*complex(math.cos(w*s), math.sin(w*s)) for v, s in zip(x, t)))
    k = max(range(max(1, math.ceil(5*duration)), n//2 + 1), key=power)
    return k / duration


def report_motion(rows):
    """Describe the first recorded return without inferring true altitude."""
    if rows[0]["roll_dir"] is None:
        print("No right-stick data in this legacy recording.")
        return
    start = None
    for i, row in enumerate(rows):
        if row["mode"] != "hold":
            start = None
        elif row["roll_dir"] or row["pitch_dir"]:
            if start is None:
                start = i
        elif start is not None:
            moved = rows[start:i]
            duration = row["t_s"] - moved[0]["t_s"]
            start = None
            if row["xy_release"] == 0 or (row["xy_release"] is None and duration < .079):
                continue
            axes = "+".join(a for a in ("roll", "pitch") if any(m[a+"_dir"] for m in moved))
            print(f"XY {axes} release at {row['t_s']:.3f}s, observed input {duration:.3f}s, "
                  f"recenter_active={row['recenter_active']}")
            if moved[0]["lateral"] is not None:
                print(f"Hold: lean_confirmed={max(m['lean_confirmed'] for m in moved)}, "
                      f"max lateral={max(m['lateral'] for m in moved):.2f}")
            for label, group in (("moving", moved), ("after", rows[i:i+51])):
                valid = [m for m in group if m["mode"] == "hold" and not m["trace_clipped"]]
                if valid:
                    gaps = [m["baro_z_m"]-m["z_m"] for m in valid]
                    pwm = [m["common_pm"]/10 for m in valid]
                    print(f"{label}: baro minus estimate {min(gaps):+.3f}..{max(gaps):+.3f} m, "
                          f"mean motor PWM {min(pwm):.1f}..{max(pwm):.1f}%")
            return
    print("No sustained right-stick release found in this trace.")


def save(rx, path):
    rows = [dict(index=i, **rx.rows[i]) for i in sorted(rx.rows)]
    if rx.marker in HEIGHT_MARKERS:
        # Each contiguous run has its own MCU time origin. Never close a gap
        # by assuming samples that were not received lasted exactly 20 ms.
        segment = elapsed = 0
        previous = None
        for row in rows:
            if previous is not None and row["index"] != previous+1:
                segment += 1
                elapsed = 0
            elif previous is not None:
                elapsed += row["dt_us"]
            row.update(segment=segment, t_s=elapsed/1e6)
            previous = row["index"]
        if path.name.startswith("pid_"):
            path = path.with_name("height_" + path.name)
    with path.open("x", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=rows[0])
        writer.writeheader()
        writer.writerows(rows)
    print(f"{path} | ID={rx.session} samples={len(rows)}/{rx.total or '?'} bad={rx.bad}")
    if not rx.complete:
        print("Incomplete recording: no spectrum or PID estimate.")
        return
    if rx.marker in HEIGHT_MARKERS:
        report_motion(rows)
        hold = [r for r in rows if r["mode"] == "hold" and not r["trace_clipped"]]
        print(f"Height PID: {rows[-1]['t_s']:.3f} s, hold={len(hold)}, "
              f"clipped telemetry={sum(r['trace_clipped'] for r in rows)}")
        if hold:
            print(f"Hold RMS: z={rms(r['z_error_m'] for r in hold):.3f} m, "
                  f"vz={rms(r['vz_error_mps'] for r in hold):.3f} m/s, "
                  f"H upper/lower={sum(r['h_limit']=='upper' for r in hold)}/"
                  f"{sum(r['h_limit']=='lower' for r in hold)}")
        return
    dt = [r["dt_us"] * 1e-6 for r in rows]
    limited = statistics.fmean(r["mix_scale"] < 1 for r in rows)
    print(f"Rate={1/statistics.fmean(dt):.1f} Hz, max dt={max(dt)*1e3:.3f} ms, mixer limited={limited:.1%}")
    for axis in AXES:
        err = rms(r[axis+"_error_dps"] for r in rows)
        pid = rms(r[axis+"_pid_pm"] for r in rows)
        applied = rms(r[axis+"_applied_pm"] for r in rows)
        hz = peak_hz([r[axis+"_gyro_dps"] for r in rows], dt)
        peak = f"{hz:.1f} Hz" if hz else "n/a"
        print(f"{axis}: error RMS={err:.2f} deg/s, PID -> PWM RMS={pid:.1f} -> {applied:.1f} permille, gyro peak={peak}")


def receive(stream, output, probe):
    rx = Receiver()
    live = 0
    for line in stream:
        for kind, row in rx.feed(line):
            if kind == "preview":
                if rx.rows and not probe:
                    # Firmware has completed all replay passes.
                    save(rx, output)
                    return 1
                live += 1
                if live in (1, 10):
                    if "height_valid" in row:
                        print(f"Height preview {live}: capture={row['capture_mode']} valid={row['height_valid']} "
                              f"roll_dir={row['roll_dir']} pitch_dir={row['pitch_dir']} "
                              f"z={row['z_m']} m, baro={row['baro_z_m']} m, "
                              f"vz={row['vz_mps']} m/s", flush=True)
                    else:
                        gyro = tuple(row[a+"_gyro_dps"] for a in AXES)
                        print(f"Preview {live}: gyro={gyro}, qw={row['qw']:.4f}, dt={row['dt_us']} us", flush=True)
                if probe and live >= 10:
                    return 0
            elif not probe:
                if len(rx.rows) == 1 or len(rx.rows) % 50 == 0:
                    mode = "height" if rx.marker in HEIGHT_MARKERS else "attitude"
                    print(f"Receiving {mode}: {len(rx.rows)} unique samples", flush=True)
                if rx.complete:
                    save(rx, output)
                    return 0
    if rx.rows and not probe:
        save(rx, output)
    else:
        print(f"No complete trace. Preview samples={live}, bad packets={rx.bad}.")
    return 1


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    src = parser.add_mutually_exclusive_group()
    src.add_argument("--port", help="COM3, etc. Default: only available port")
    src.add_argument("--file", type=Path, help="offline raw serial capture")
    parser.add_argument("--probe", action="store_true", help="stop after ten locked preview samples")
    parser.add_argument("--baud", type=int, default=9600)
    parser.add_argument("--seconds", type=int, default=150)
    args = parser.parse_args()
    BUILD.mkdir(exist_ok=True)
    output = BUILD / datetime.now().strftime("pid_%Y%m%d_%H%M%S_%f.csv")
    if args.file:
        with args.file.open("rb") as stream:
            return receive(stream, output, args.probe)
    env = dict(os.environ, TOYFC_PORT=args.port or "", TOYFC_BAUD=str(args.baud),
               TOYFC_SECONDS=str(args.seconds))
    with subprocess.Popen(["powershell.exe", "-NoProfile", "-NonInteractive", "-Command", SERIAL],
                          env=env, stdout=subprocess.PIPE, creationflags=subprocess.CREATE_NO_WINDOW) as proc:
        try:
            return receive(proc.stdout, output, args.probe)
        finally:
            if proc.poll() is None:
                proc.terminate()


if __name__ == "__main__":
    try:
        sys.exit(main())
    except (ValueError, OSError) as e:
        sys.exit(str(e))
