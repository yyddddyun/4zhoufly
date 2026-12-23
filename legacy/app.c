#include "app.h"
#include "board.h"
#include "clock.h"
#include "config.h"
#include "flight.h"
#include "i2c.h"
#include "mpu6500.h"
#include "rc_uart.h"
#include "rf24.h"
#include "uart.h"

#if MOTOR_TEST && !ENABLE_MOTORS
#error "MOTOR_TEST requires ENABLE_MOTORS=1"
#endif

#if !MOTOR_TEST
static void telemetry_report(const FC *fc, uint32_t now_us,
                             bool imu_ok, bool link_ok)
{
    uart_puts_all("T,");
    uart_put_u32_all(now_us / 1000u);
    uart_puts_all(",");
    uart_put_u32_all((uint32_t)fc->mode);
    uart_puts_all(",");
    uart_put_i32_all((int32_t)(fc->roll * 10.0f));
    uart_puts_all(",");
    uart_put_i32_all((int32_t)(fc->pitch * 10.0f));
    uart_puts_all(",");
    if (fc->have_rx) {
        uart_put_u32_all((now_us - fc->last_rx) / 1000u);
    } else {
        uart_put_i32_all(-1);
    }
    for (uint32_t i = 0; i < 4u; i++) {
        uart_puts_all(",");
        uart_put_u32_all(fc->motor[i]);
    }
    uart_puts_all(",");
    uart_put_u32_all(imu_ok ? 1u : 0u);
    uart_puts_all(",");
    uart_put_u32_all(link_ok ? 1u : 0u);
    uart_puts_all("\r\n");
}

static void status_leds_update(const FC *fc, uint32_t now_us,
                               bool imu_ok, bool link_ok)
{
    /* LED1: 1 Hz heartbeat, proving the main loop is alive. */
    bool heartbeat = ((now_us / 500000u) & 1u) != 0u;

    /* LED3: solid while fresh RC frames arrive; slow blink while waiting. */
    bool link_led = false;
    if (link_ok) {
#if RF_TELEMETRY
        if (rf_tx_link_ok(now_us)) {
            link_led = true;
        } else {
            link_led = ((now_us / 250000u) & 1u) != 0u;
        }
#else
        if (fc->have_rx) {
            link_led = true;
        } else {
            link_led = ((now_us / 250000u) & 1u) != 0u;
        }
#endif
    }

    /* LED4: off=LOCKED, slow blink=READY, fast blink=HOLD, solid=ARMED. */
    bool arm_led = false;
    switch (fc->mode) {
    case READY:
        arm_led = ((now_us / 250000u) & 1u) != 0u;
        break;
    case HOLD:
        arm_led = ((now_us / 100000u) & 1u) != 0u;
        break;
    case ARMED:
        arm_led = true;
        break;
    case LOCKED:
    default:
        arm_led = false;
        break;
    }

    leds_status_write(heartbeat, imu_ok, link_led, arm_led);
}
#endif

#if MOTOR_TEST
static void motor_test_main(void)
{
    static const char *const labels[4] = {
        "M1 FL / PWM1\r\n", "M2 FR / PWM2\r\n",
        "M3 RR / PWM3\r\n", "M4 RL / PWM4\r\n"
    };
    FC out = {0};
    for (;;) {
        for (uint32_t i = 0; i < 4u; i++) {
            out.motor[0] = out.motor[1] = out.motor[2] = out.motor[3] = 0u;
            motors_write(&out);
            leds_write(&out);
            delay_ms(1000u);
            uart_puts_all("TEST 10%: ");
            uart_puts_all(labels[i]);
            out.motor[i] = 100u;
            motors_write(&out);
            leds_write(&out);
            delay_ms(1000u);
        }
    }
}
#endif

void toyfc_app_main(void)
{
    /*
     * CubeMX-generated main.c already called HAL_Init(), SystemClock_Config(),
     * MX_GPIO_Init(), MX_TIM2_Init(), MX_TIM3_Init() and the UART init
     * functions before entering this application entry point.
     */
    motors_init(); /* first app action: gates low or PWM started at 0% */
    leds_init();
    time_init();
    uart_init();

#if MOTOR_TEST
    motor_test_main();
#else
    /* LED1 steady on while the receiver/gyro is being calibrated. */
    leds_status_write(true, false, false, false);
    delay_ms(50u);
    uart_puts_all("BOOT ToyFC\r\n");

    i2c_init();
    bool imu_present = false;
    for (uint32_t attempt = 0; attempt < 3u && !imu_present; attempt++) {
        imu_present = mpu6500_init();
        if (!imu_present) {
            delay_ms(50u);
        }
    }

    bool imu_ok = false;
    if (imu_present) {
        bool cal_led = true;
        /*
         * Motor gates are still off and the watchdog is not armed yet.
         * Retry until the airframe is stationary at power-up.
         */
        while (!imu_ok) {
            uart_puts_all("CAL keep still\r\n");
            imu_ok = mpu6500_calibrate();
            if (!imu_ok) {
                uart_puts_all("CAL retry\r\n");
                cal_led = !cal_led;
                leds_status_write(cal_led, false, false, false);
                delay_ms(300u);
            }
        }
        uart_puts_all("CAL ok\r\n");
        leds_status_write(false, true, false, false);
    } else {
        uart_puts_all("IMU missing: locked\r\n");
    }

    bool link_ok = false;
#if RF_TELEMETRY
    link_ok = rf_tx_init();
    uart_puts_all(link_ok ? "LINK NRF TX\r\n" : "NRF TX missing: locked\r\n");
#elif RC_SOURCE_UART
    link_ok = true; /* serial link on USART1, 115200 8N1 */
    uart_puts_all("LINK UART\r\n");
#else
    link_ok = rf24_init();
    uart_puts_all(link_ok ? "LINK RF24\r\n" : "RF24 missing: locked\r\n");
#endif

    watchdog_init();
    FC fc = {0};
    uint32_t last_cycles = time_cycles();
    uint32_t subcycles = 0u;
    uint32_t now_us = 0u;
    uint32_t last_us = 0u;
    uint32_t next_us = LOOP_US;
    uint32_t last_telemetry_us = 0u;
#if RF_TELEMETRY
    uint32_t last_rf_telemetry_us = 0u;
#endif
#if !RC_SOURCE_UART
    uint32_t last_link_try_us = 0u;
#endif

    for (;;) {
        /* DWT is extended in software to a continuous 32-bit microsecond clock. */
        for (;;) {
            time_advance(&last_cycles, &subcycles, &now_us);
            if ((int32_t)(now_us - next_us) >= 0) {
                break;
            }
        }

#if RF_TELEMETRY
        if (!link_ok) {
            if ((uint32_t)(now_us - last_link_try_us) >= 1000000u) {
                last_link_try_us = now_us;
                link_ok = rf_tx_init();
            }
        } else {
            rf_tx_service(now_us);
        }
#elif RC_SOURCE_UART
        (void)rc_uart_poll(&fc, now_us);
#else
        if (!link_ok) {
            if ((uint32_t)(now_us - last_link_try_us) >= 1000000u) {
                last_link_try_us = now_us;
                link_ok = rf24_init();
            }
        } else {
            (void)rf24_poll(&fc, now_us);
        }
#endif

        Sample sample = {{0.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 0.0f}};
        bool sample_ok = imu_ok && mpu6500_read(&sample);
        uint32_t dt_us = now_us - last_us;
        last_us = now_us;
        update(&fc, sample, sample_ok, now_us, dt_us);

#if RF_TELEMETRY
        if (link_ok && sample_ok &&
            (uint32_t)(now_us - last_rf_telemetry_us) >= RF_TELEMETRY_PERIOD_US) {
            last_rf_telemetry_us = now_us;
            rf_tx_send_sensor(&fc, &sample);
            rf_tx_service(now_us);
        }
#endif

        /*
         * motors_write() is a no-op unless the firmware was built with
         * ENABLE_MOTORS=1. Normal builds show debug status on LEDPWM1..4;
         * only the motor-test build mirrors the selected motor channel.
         */
        motors_write(&fc);
        status_leds_update(&fc, now_us, sample_ok, link_ok);
        uart_service();
        watchdog_feed();

        if ((uint32_t)(now_us - last_telemetry_us) >= 200000u) {
            last_telemetry_us = now_us;
            telemetry_report(&fc, now_us, sample_ok, link_ok);
        }

        next_us += LOOP_US;
        if ((int32_t)(now_us - next_us) >= 0) {
            next_us = now_us + LOOP_US; /* recover after a late tick */
        }
    }
#endif
}

