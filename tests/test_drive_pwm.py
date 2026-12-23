"""Run the PWM driver with RAM registers; syntax-check the real STM32 path."""
from arm_test import BIN, SRC, run_test
import subprocess

def compile_branch(manual=False):
    cube = SRC.parent / "cubemx" / "ToyFC"
    includes = [SRC, cube / "Core/Inc", cube / "Drivers/STM32F1xx_HAL_Driver/Inc",
                cube / "Drivers/STM32F1xx_HAL_Driver/Inc/Legacy",
                cube / "Drivers/CMSIS/Device/ST/STM32F1xx/Include", cube / "Drivers/CMSIS/Include"]
    # Check each real HAL path, no emitted firmware.
    if manual:
        profile = ["-DDRIVE_hold_base_permille=280", "-DDRIVE_armed_idle_permille=50"]
    else:
        profile = [f"-DDRIVE_{k}=0" for k in ("hover", "cutoff_mv", "land_mv", "arm_mv", "max_mv")]
    subprocess.run([BIN/"armclang.exe", "--target=arm-arm-none-eabi", "-mcpu=cortex-m3",
                    "-mthumb", "-std=gnu11", "-fsyntax-only", "-Wall", "-Wextra", "-Werror",
                    "-DUSE_HAL_DRIVER", "-DSTM32F103xB", "-D__MICROLIB", "-DTOYFC_BENCH=1",
                    "-DENABLE_MOTORS=1", "-DRF_TELEMETRY=1", "-DENABLE_LEDS=1", "-DENABLE_IWDG=1",
                    "-DDRIVE_idle=0", "-DDRIVE_ceiling=1000",
                    f"-DMANUAL_THROTTLE={int(manual)}",
                    *profile, *[f"-I{x}" for x in includes],
                    SRC/"bench.c", SRC/"drive_pwm.c", SRC/("drive.c" if manual else "drive_auto.c"), SRC/"pipeline.c", SRC/"board.c",
                    cube/"Core/Src/stm32f1xx_it.c"], check=True)
    print(f"PASS drive: STM32 HAL syntax, manual={manual} (no emitted image)", flush=True)

MOCK = r"""
#define ENABLE_MOTORS 1
#include <stdint.h>
static struct {uint32_t CR1,CCER,CCR1,CCR2,CCR3,CCR4,PSC,ARR,EGR,CCMR1,CCMR2;} timer;
static struct {uint32_t CRL,BSRR;} gpio;
static struct {uint32_t MAPR;} afio;
static unsigned mock_mask;
#define TIM2 (&timer)
#define GPIOA (&gpio)
#define AFIO (&afio)
#define TIM_CR1_CEN 1u
#define TIM_CR1_UDIS 2u
#define TIM_CR1_DIR 16u
#define TIM_CR1_CMS 96u
#define TIM_CR1_OPM 8u
#define TIM_EGR_UG 1u
#define AFIO_MAPR_TIM2_REMAP 0x300u
#define __get_PRIMASK() mock_mask
#define __disable_irq() (mock_mask=1)
#define __set_PRIMASK(x) (mock_mask=(x))
"""

CHECKS = r"""
static unsigned errors;
static void check(bool ok,const char *name)
{
    volatile uint32_t *log=(volatile uint32_t *)0x50000000;
    const char *prefix=ok?"PASS drive: ":"FAIL drive: ";
    if (!ok) ++errors;
    while (*prefix) *log=*prefix++;
    while (*name) *log=*name++;
    *log=10;
}
static bool off(void)
{
    return !(timer.CCER|timer.CCR1|timer.CCR2|timer.CCR3|timer.CCR4|lease) &&
           !(timer.CR1&1) && gpio.CRL==0x12343333 && gpio.BSRR==0xf0000;
}
int main(void)
{
    uint32_t a[]={100,200,300,400}, z[4]={0};
    gpio.CRL=0x1234ffff;
    timer.CCMR1=timer.CCMR2=0x6868;
    timer.ARR=1799;
    motors_init();
    check(off(),"boot low; PA4..7 preserved");
    check(motors_apply(a,600) && !mock_mask && timer.CCER==0x1111 && timer.CR1==1 &&
          gpio.CRL==0x1234bbbb && timer.CCR1==180 && timer.CCR2==360 &&
          timer.CCR3==540 && timer.CCR4==720,"PCB order and compare scaling");
    check(motors_apply(z,600) && off(),"zero command disables counter and pins");
    uint32_t full[]={0,300,750,1000};
    check(motors_apply(full,1000) && !timer.CCR1 && timer.CCR2==540 &&
          timer.CCR3==1350 && timer.CCR4==1800 && motors_apply(z,1000) && off(),
          "40 kHz manual PWM endpoints 0 and 100 percent, followed by off");
    uint32_t duty[]={50,280,502,503};
    check(motors_apply(duty,1000) && timer.CCR1==90 && timer.CCR2==504 &&
          timer.CCR3==904 && timer.CCR4==905,"idle, hover and nearest-tick rounding");
    timer.ARR=2999;
    check(!motors_apply(a,600) && off(),"stale 24 kHz period refused");
    failed=false;
    timer.ARR=1199;
    check(!motors_apply(a,600) && off(),"stale 60 kHz period refused");
    failed=false;
    timer.ARR=1799;
    mock_mask=1;
    bool ok=motors_apply(a,600) && mock_mask;
    for(int i=0;i<15;++i) motors_timeout_tick();
    ok &= timer.CCER!=0;
    motors_timeout_tick();
    check(ok && off() && !motors_apply(a,600) && off(),"stale output latched off, interrupt mask restored");
    failed=false; // simulated power cycle
    check(motors_apply(a,600) && !motors_apply(a,350) && off(),"one excessive channel stops all");
    failed=false;
    afio.MAPR=0x100;
    check(!motors_apply(a,600) && off(),"unexpected timer mapping refused");
    failed=false;
    afio.MAPR=0;
    timer.CCMR1=0;
    check(!motors_apply(a,600) && off(),"wrong PWM preload/mode refused");
    *(volatile uint32_t *)0x50000004=errors;
    for (;;) {}
}
"""
if __name__ == "__main__":
    compile_branch()
    compile_branch(True)
    body = (SRC/"drive_pwm.c").read_text(encoding="ascii").replace('#include "main.h"', '')
    raise SystemExit(run_test(MOCK + body + CHECKS))
