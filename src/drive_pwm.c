#include "board.h"
#include "main.h"
#if PROPS_OFF_CHECK
#include "props_check.h"
#endif

// CubeMX sets up TIM2 in PWM1, active high, with channel preloads.
// A missing update lease or bad output request latches the port off until reset.
static volatile uint32_t lease;
static volatile bool failed;

void motors_off(void)
{
    lease=0;
    GPIOA->BSRR=0x000f0000u;
    GPIOA->CRL=(GPIOA->CRL & 0xffff0000u) | 0x3333u;
    TIM2->CCER=0;
    TIM2->CR1 &= ~(TIM_CR1_CEN | TIM_CR1_UDIS);
    TIM2->CCR1=TIM2->CCR2=TIM2->CCR3=TIM2->CCR4=0;
    TIM2->EGR=TIM_EGR_UG;
}

void motors_init(void) { motors_off(); }

void motors_timeout_tick(void)
{
    if (lease && --lease==0) {
        failed=true;
        motors_off();
    }
}

bool motors_apply(const uint32_t d[4], uint32_t ceiling)
{
#if ENABLE_MOTORS
    uint32_t irq=__get_PRIMASK();
    __disable_irq();
    uint32_t channels=0x1111u, pin_modes=0xbbbbu;
#if PROPS_OFF_CHECK
    channels=0;
    pin_modes=0x3333u;
    if (d) for (unsigned i=0;i<4;++i) {
        if (d[i]) {
            if (channels) failed=true;
            channels=1u<<(4u*i);
            pin_modes |= 8u<<(4u*i);
        }
    }
    if (ceiling!=CHECK_CAP) failed=true;
#endif
    if (!d || !ceiling || ceiling>1000u || TIM2->PSC || TIM2->ARR!=PWM_COUNTS-1u ||
        (AFIO->MAPR & AFIO_MAPR_TIM2_REMAP) ||
        (TIM2->CCMR1 & 0xffffu)!=0x6868u || (TIM2->CCMR2 & 0xffffu)!=0x6868u ||
        (TIM2->CR1 & (TIM_CR1_UDIS|TIM_CR1_DIR|TIM_CR1_CMS|TIM_CR1_OPM)) ||
        (lease && channels && (TIM2->CCER!=channels || !(TIM2->CR1 & TIM_CR1_CEN) ||
                   (GPIOA->CRL & 0xffffu)!=pin_modes))) failed=true;
    uint32_t counts[4]={0};
    if (!failed) {
        for (int i=0;i<4;++i) {
            if (d[i]>ceiling) failed=true;
            else counts[i]=(PWM_COUNTS*d[i]+500u)/1000u; // Round to the nearest TIM2 tick.
        }
    }
    if (failed || !(counts[0]|counts[1]|counts[2]|counts[3])) {
        motors_off();
    } else {
        // Inhibit shadow transfers until all four compares are ready.
        TIM2->CR1 |= TIM_CR1_UDIS;
        TIM2->CCR1=counts[0]; TIM2->CCR2=counts[1];
        TIM2->CCR3=counts[2]; TIM2->CCR4=counts[3];
        TIM2->CR1 &= ~TIM_CR1_UDIS;
        if (!lease) {
            TIM2->EGR=TIM_EGR_UG;
            TIM2->CCER=channels;
            TIM2->CR1 |= TIM_CR1_CEN;
            GPIOA->CRL=(GPIOA->CRL & 0xffff0000u) | pin_modes;
        }
        lease=16;
    }
    __set_PRIMASK(irq);
    return !failed;
#else
    (void)d;
    (void)ceiling;
    motors_off();
    return false;
#endif
}
