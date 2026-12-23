#include "actuator.h"

_Static_assert(MOTOR_PIN_FL < 4 && MOTOR_PIN_FR < 4 &&
               MOTOR_PIN_RR < 4 && MOTOR_PIN_RL < 4,
               "Motor channels must be in 0..3");
_Static_assert(MOTOR_PIN_FL != MOTOR_PIN_FR && MOTOR_PIN_FL != MOTOR_PIN_RR &&
               MOTOR_PIN_FL != MOTOR_PIN_RL && MOTOR_PIN_FR != MOTOR_PIN_RR &&
               MOTOR_PIN_FR != MOTOR_PIN_RL && MOTOR_PIN_RR != MOTOR_PIN_RL,
               "Motor channel mapping must be a permutation");

uint16_t actuator_duty_counts(uint16_t permille)
{
    uint32_t v = permille;
    if (v > 1000u) {
        v = 1000u;
    }
    return (uint16_t)((v * PWM_COUNTS) / 1000u);
}

void actuator_map_motors(const FC *fc, uint16_t hw[4])
{
    hw[0] = 0u;
    hw[1] = 0u;
    hw[2] = 0u;
    hw[3] = 0u;
    hw[MOTOR_PIN_FL] = fc->motor[0];
    hw[MOTOR_PIN_FR] = fc->motor[1];
    hw[MOTOR_PIN_RR] = fc->motor[2];
    hw[MOTOR_PIN_RL] = fc->motor[3];
}

