"""Target C test of phase coverage and the SWD-only RAM stop record."""
from arm_test import run_test

CHECKS = r"""
#include "stop_log.h"
static unsigned failed;
static void check(bool ok,const char *msg)
{
    volatile uint32_t *log=(volatile uint32_t*)0x50000000;
    const char *p=ok?"PASS log: ":"FAIL log: ";
    while (*p) *log=*p++;
    while (*msg) *log=*msg++;
    *log=10;
    if (!ok) failed++;
}
static DriveEvents e={.landing={.phase_before=DRIVE_HOLD,.reason=D_LOW,.ms=500,.mv=3320},
                      .stop={.phase_before=DRIVE_LAND,.reason=D_LOW,.ms=1000,.mv=3700}};
static StopTrace trace={.arm_mv=4150};
int main(void)
{
    BatteryFilter f={0};
    BatteryReading v={0};
    unsigned mask=0;
    for(unsigned n=0;n<25;n++) {
        unsigned cnt=(n*883u)%3000u;
        unsigned delay=battery_phase_delay(n,cnt,3000u);
        unsigned phase=(cnt+delay)%3000u;
        if(delay>=3000 || phase%120) failed++;
        mask|=1u<<(phase/120);
        battery_push(&f,&v,phase<600 ? 1900 : 2500);
        if (n<24 && v.status!=VBAT_WAIT) failed++;
    }
    check(mask==0x1ffffff && !f.count && v.mv==battery_mv(2380,1) &&
          f.min_raw==1900 && f.max_raw==2500,"25 phase targets average ripple, not one trough");
    for(unsigned i=0;i<25;i++) battery_push(&f,&v,2050);
    check(v.mv<3400 && f.max_raw==2050,"sustained low remains visible");
    for(unsigned i=0;i<10;i++) trace_window(&trace,&f,3410-10*i);
    StopHistory history={0};
    for (unsigned i=0;i<5;i++) {
        e.stop.ms=1000+i;
        history.slots[history.count++%4u]=stop_encode(&e,&trace);
    }
    const uint16_t *w=history.slots[0].w;
    check(w[31]==STOP_COMMIT && stop_crc(&history.slots[0])==w[30] &&
          w[14]==DRIVE_HOLD && w[17]==504 && history.slots[1].w[17]==501 &&
          w[4]==3700 && w[16]==3320 && w[22]==3390 && w[29]==3320,
          "four RAM stops, landing and rebound, 8-window history");
    history.slots[0].w[4]^=1u;
    check(stop_crc(&history.slots[0])!=w[30],"corrupt record fails CRC");
    *(volatile uint32_t*)0x50000004=failed;
    for (;;) {}
}
"""
if __name__ == "__main__":
    raise SystemExit(run_test(CHECKS, defines=(
        "MANUAL_THROTTLE=1", "ENABLE_MOTORS=1", "DRIVE_idle=0", "DRIVE_ceiling=1000")))
