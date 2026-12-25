"""Compare the Cortex-M3 recorder and the PC receiver with the same wire samples."""
import base64
import csv
import math
from pathlib import Path
import struct
import sys
import tempfile
from arm_test import run_test

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
import pid_radio as radio


def frame(tag, step):
    # Four different high PWM bits: 0, 1, 1, 3.
    sample = struct.pack("<7hHB6h5B", 16384, -16384, 16384, 16384, 24, -2, 32,
                         4000 + step, 128, 400, -30720, 0, 32767, 0, -32767,
                         0, 0, 255, 232, 212)
    part = sample[17:] if tag & radio.HALF else sample[:17]
    b = tag.to_bytes(3, "little") + part
    return b"!" + base64.b64encode(b + bytes([radio.crc8(b)])) + b"\r\n"


HARNESS = r"""
#include "pid_trace.h"
#include <string.h>
static Drive d = {.report.duty={0,256,511,1000}};
static Remote r;
static Pipeline p = {
    .attitude_valid=true, .control_valid=true,
    .attitude.q={.5f,-.5f,.5f,.5f},
    .output={.rate_sp_dps={3.125f,-240,0},.torque={1,0,-1}}
};
static uint8_t line[PID_TRACE_LINE];

static int tick(unsigned now, unsigned step)
{
    return pid_trace_tick(line, now, 4000+step, &d, &r, &p, (Vec){1.5f,-.125f,2}, .5f);
}

static int expect(const char *data)
{
    return memcmp(line, data, PID_TRACE_LINE) == 0;
}

int main(void)
{
    int fail=0;
    fail += !tick(10,0) || !expect("LIVE0");
    fail += !tick(20,9) || !expect("LIVE1");
    r.pressing=true;
    fail += tick(30,0);
    r.pressing=false;
    r.safety=RC_ARMED;
    fail += tick(40,0);
    d.lift_started=true;
    fail += tick(41,0);
    d.lift_started=false;
    fail += tick(42,0);
    d.lift_started=true;
    for (unsigned i=0;i<500;++i) {
        r.tracking_height=i>=100;
        fail += tick(43+i,i);
    }
    r.safety=RC_LOCKED;
    r.pressing=true;
    fail += tick(550,0);
    r.pressing=false;
    for (unsigned n=0;n<2250;n++) {
        fail += !tick(560+10*n,0);
        if (n%750==0) fail += !expect("FIRST0");
        if (n%750==1) fail += !expect("FIRST1");
        if (n%750==748) fail += !expect("LAST0");
        if (n%750==749) fail += !expect("LAST1");
    }
    // New arming cycle interrupts preview. ESTOP must not inhibit the dump.
    r.safety=RC_ARMED;
    fail += tick(23060,7);
    r.safety=RC_ESTOP;
    fail += !tick(23070,8) || !expect("SHORT0");
    fail += !tick(23080,9) || !expect("SHORT1");
    r.safety=RC_ARMED;
    d.lift_started=false;
    fail += tick(23090,0);
    *(volatile uint32_t*)0x50000004=fail ? 1u : 0u;
    for (;;) {}
}
"""


def height_frame(tag, step, dt, hold, *, directions=None, recenter=False, marker=b"@", event=False):
    # Signed I was used before rollback; -100 PID + 10 FF -> -90 -> -80 floor.
    packed = 800
    if directions:
        packed |= ((directions[0]+2) << 12) | ((directions[1]+2) << 14)
    base = 2800
    if marker == b"#" and hold:
        base = 280 | ((1 + 2 + 4*4) << 10) | (int(event) << 15)
    data = struct.pack("<H12h2H4B", dt, 750 if hold else 0, 1000, step, -250, -250, -150,
                       0, -1000, 0, -1000, -900, -800, base, packed,
                       (50 if hold else 40) | (128 if recenter else 0), 3, 255, 99 | (4 if hold else 0))
    b = tag.to_bytes(3, "little") + (data[17:] if tag & radio.HALF else data[:17])
    return marker + base64.b64encode(b + bytes([radio.crc8(b, marker[0])])) + b"\r\n"


def test_height_trace():
    code = r"""
#include "pid_trace.h"
#include <string.h>
static Drive d = {.lift_started=true, .lean_s=.08f, .report.duty={100,200,200,300},
    .height_trace={.base_pm=280,.used_i=-.1f,.pid=-.1f,.request=-.09f}};
static Remote r = {.safety=RC_ARMED,.target.height_m=.75f};
static Pipeline p = {.attitude_valid=true,.control_valid=true,.height_valid=true,
    .vertical={.z=1.f,.vz=-.25f,.az=-1.5f,.age=.012f,.lateral=.55f},
    .output={.vz_sp=-.25f,.thrust_delta=-.08f}};
static uint8_t line[PID_TRACE_LINE];
static int tick(unsigned t) {
    return pid_trace_tick(line,t,4000,&d,&r,&p,(Vec){0},1.f);
}
static int replay(unsigned start, unsigned samples, unsigned scenario) {
    int fail=0;
    r.safety=RC_ESTOP;
    for(unsigned i=0;i<2*samples;++i) {
        fail+=!tick(start+10*i);
        switch(scenario*1000+i) {
            CHECKS
        }
    }
    return fail;
}
int main(void) {
    int fail=0;
    // No lateral movement in hold. Preserve the last hover through descent.
    for(unsigned i=0;i<2200;++i) {
        r.tracking_height=i>=403 && i<1899;
        r.sticks.lift=r.tracking_height?50:40;
        r.sticks.roll=i<403?44:45;
        r.sticks.pitch=i<403?56:55;
        p.vertical.recenter=i==403?1.f:0.f;
        p.vertical.baro_z=.001f*i;
        fail+=tick(100+i);
    }
    fail+=replay(2300,375,0);

    // Long hover. Ignore a 76 ms nudge, capture the 80 ms roll release at
    // 12.012 s between sample slots even with no pressure guard activation.
    r.safety=RC_ARMED;
    r.tracking_height=true;
    r.sticks.lift=50;
    for(unsigned i=0;i<5000;++i) {
        r.sticks.roll=(i>=2983 && i<3003)?56:55;
        r.sticks.pitch=((i>=100 && i<119) || (i>=3100 && i<3200))?44:45;
        p.vertical.baro_z=.001f*i;
        fail+=tick(10000+i);
    }
    fail+=replay(15000,375,1);

    // Interrupted hold: start afresh after the gap. Stop only 40 ms after
    // pitch release; dump all remaining samples, with the real last tag.
    r.safety=RC_ARMED;
    for(unsigned i=0;i<=233;++i) {
        r.tracking_height=i<120 || i>=200;
        r.sticks.lift=r.tracking_height?50:40;
        r.sticks.pitch=(i>=200 && i<223)?44:45;
        p.vertical.recenter=i>=223?1.f:0.f;
        p.vertical.baro_z=.001f*i;
        fail+=tick(23000+i);
    }
    fail+=replay(23240,8,2);

    // Manual throttle without a height lock still retains the latest ring.
    r.safety=RC_ARMED;
    r.tracking_height=false;
    r.sticks.lift=40;
    p.vertical.recenter=0;
    for(unsigned i=0;i<1889;++i) {
        p.vertical.baro_z=.001f*i;
        fail+=tick(24000+i);
    }
    fail+=replay(25900,375,3);
    *(volatile uint32_t*)0x50000004=fail ? 1u : 0u;
    for(;;){}
}
"""
    checks, stream = [], []
    def expect(scenario, start, last, index, step, dt=20000, hold=True, directions=(0, 0), recenter=False):
        tag = ((start & 4095) << 12) | index | (radio.LAST if index == last else 0)
        for side in (0, 1):
            packet = height_frame(tag | side*radio.HALF, step, dt, hold,
                                  directions=directions, recenter=recenter, marker=b"#",
                                  event=(scenario, index) in ((1, 224), (2, 5)))
            wire = packet[:-2].decode() + r"\r\n"
            case = scenario*1000 + 2*index + side
            checks.append(f'case {case}: fail+=memcmp(line,"{wire}",31)!=0; break;')
            if scenario == 0:
                stream.append(packet)

    expect(0, 100, 374, 0, 30, hold=False, directions=(-1, 1))
    expect(0, 100, 374, 75, 403, 12000, recenter=True)
    expect(0, 100, 374, 374, 1898)
    expect(1, 10000, 374, 0, 1885)
    expect(1, 10000, 374, 223, 3000, directions=(1, 0))
    expect(1, 10000, 374, 224, 3003, 12000)
    expect(1, 10000, 374, 374, 3753)
    expect(2, 23000, 7, 0, 200, 4000, directions=(0, -1))
    expect(2, 23000, 7, 4, 220, directions=(0, -1))
    expect(2, 23000, 7, 5, 223, 12000, recenter=True)
    expect(2, 23000, 7, 7, 233, recenter=True)
    expect(3, 24000, 374, 0, 15, hold=False)
    expect(3, 24000, 374, 374, 1885, hold=False)
    rc = run_test(code.replace("CHECKS", "\n".join(checks)), "pid_trace",
                  defines=("RF_TELEMETRY=1", "MANUAL_THROTTLE=1", "RF_PID_HEIGHT=1",
                           "ENABLE_MOTORS=1", "DRIVE_idle=0", "DRIVE_ceiling=1000"))
    assert rc == 0, "height recorder wire mismatch"
    rx = radio.Receiver()
    assert not list(rx.feed(b"!" + stream[0][1:])) and rx.bad == 1
    assert not list(rx.feed(b"@" + stream[0][1:])) and rx.bad == 2
    for marker, mode in ((b"@", "first_hold"), (b"#", "xy_release")):
        preview = [height_frame(radio.LIVE | side, 0, 4000, False, directions=(0, 0),
                                marker=marker) for side in (0, radio.HALF)]
        assert not list(rx.feed(preview[0]))
        kind, row = next(rx.feed(preview[1]))
        assert kind == "preview" and row["capture_mode"] == mode and row["roll_dir"] == 0
        assert row["xy_release"] is None and not rx.rows
    for packet in reversed(stream):
        list(rx.feed(packet))
    assert rx.rows[0]["z_sp_m"] is None and rx.rows[0]["mode"] == "speed"
    assert (rx.rows[0]["roll_dir"], rx.rows[0]["pitch_dir"]) == (-1, 1)
    r = rx.rows[75]
    assert (r["lift"], r["roll_dir"], r["pitch_dir"], r["recenter_active"]) == (50, 0, 0, 1)
    assert r["tilt_over_5deg"] == r["lean_confirmed"] == 1 and r["lateral"] == 4/7
    assert r["base_pm"] == 280 and r["xy_release"] == 0
    assert rx.rows[374]["recenter_active"] == 0
    assert r["mode"] == "hold" and r["dt_us"] == 12000 and r["baro_z_m"] == .403
    assert r["z_error_m"] == -.25 and r["az_mps2"] == -1.5 and r["baro_age_ms"] == 12
    assert r["i_pm"] == -100 and r["i_rollback"] and r["ff_pm"] == 10
    assert r["h_limit"] == "lower" and r["h_pm"] == -80 and r["common_pm"] == 200
    with tempfile.TemporaryDirectory() as tmp:
        out = Path(tmp) / "pid_test.csv"
        first = 100 << 12
        packets = [height_frame(first | i | side | (radio.LAST if i else 0),
                                i, 20000, bool(i)) for i in range(2) for side in (0, radio.HALF)]
        assert radio.receive(packets, out, False) == 0
        with out.with_name("height_pid_test.csv").open() as f:
            rows = list(csv.DictReader(f))
        assert rows[0]["z_sp_m"] == "" and rows[1]["t_s"] == "0.02"
        assert rows[1]["roll_dir"] == rows[1]["pitch_dir"] == rows[1]["recenter_active"] == ""
        assert rows[1]["xy_release"] == "" and rows[1]["base_pm"] == "280.0"
        assert rows[1]["capture_mode"] == "first_hold"
        out = Path(tmp) / "pid_move.csv"
        packets = [height_frame(first | i | side | (radio.LAST if i == 8 else 0),
                                i, 20000, True, marker=b"#", event=i==5,
                                directions=(1, 0) if i<5 else (0, 0))
                   for i in range(9) for side in (0, radio.HALF)]
        assert radio.receive(packets, out, False) == 0
        with out.with_name("height_pid_move.csv").open() as f:
            rows = list(csv.DictReader(f))
        assert rows[5]["xy_release"] == "1" and rows[5]["recenter_active"] == "0"
        assert rows[5]["capture_mode"] == "xy_release"
        assert rows[5]["base_pm"] == "280.0" and rows[5]["common_pm"] == "200.0"
    print("PASS height: late roll/pitch release, short replay, hover and manual windows, CRC and CSV")


def main():
    code = HARNESS
    first = 40 << 12
    last = first | 374 | radio.LAST
    for name, tag, step in [("LIVE", radio.LIVE, 0), ("FIRST", first, 38),
                            ("LAST", last, 412), ("SHORT", ((23060 & 4095) << 12) | radio.LAST, 7)]:
        for side in (0, 1):
            line = frame(tag | side*radio.HALF, step)
            assert len(line) == 31
            code = code.replace(name+str(side), line[:-2].decode() + r"\r\n")
    rc = run_test(code, "pid_trace", defines=("RF_TELEMETRY=1", "MANUAL_THROTTLE=1", "RF_PID_HEIGHT=0",
                                              "ENABLE_MOTORS=1", "DRIVE_idle=0", "DRIVE_ceiling=1000"))
    if rc:
        return rc
    print("PASS ARM same-tick preview, armed silence, trigger, ring wrap, replay and ESTOP")
    rx = radio.Receiver()
    assert not list(rx.feed(frame(radio.LIVE, 0)))
    assert list(rx.feed(frame(radio.LIVE | radio.HALF, 0)))[0][0] == "preview"
    assert not rx.rows
    bad = bytearray(frame(first, 38))
    bad[6] = ord("Z")
    assert not list(rx.feed(bad)) and rx.bad == 1
    for i in range(375):
        tag = first | i | (radio.LAST if i == 374 else 0)
        for side in (1, 0):
            if i != 3 or side:
                list(rx.feed(frame(tag | (side << 9), i+38)))
    assert not rx.complete and len(rx.rows) == 374
    list(rx.feed(b"broken" + frame(first | 3, 41) + frame(first | 3, 41)))
    assert rx.complete and len(rx.rows) == 375
    r = rx.rows[3]
    assert r["dt_us"] == 4041 and r["roll_gyro_dps"] == 1.5 and r["pitch_sp_dps"] == -240
    assert r["yaw_pid_pm"] == -1000 and r["m3_pm"] == 511 and r["m4_pm"] == 1000
    assert r["roll_applied_pm"] == -58.25 and r["yaw_applied_pm"] == -186.25
    assert abs(radio.peak_hz([math.sin(2*math.pi*40*i/250) for i in range(375)],
                             [.004]*375) - 40) < .01
    print("PASS PC CRC, reordered halves, missing packet recovery, PWM inversion and 40 Hz signal")
    test_height_trace()
    return 0


if __name__ == "__main__":
    sys.exit(main())
